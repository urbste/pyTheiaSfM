// Copyright (C) 2026, Steffen Urban
// All rights reserved.

#include "theia/sfm/global_pose_estimation/glomap_position_estimator.h"

#include <Eigen/Core>
#include <algorithm>
#include <glog/logging.h>
#include <limits>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "theia/math/rotation_utils.h"
#include "theia/opt/cost_function.h"
#include "theia/opt/loss_function.h"
#include "theia/opt/problem.h"
#include "theia/opt/solver.h"
#include "theia/sfm/camera/camera.h"
#include "theia/sfm/feature.h"
#include "theia/sfm/global_pose_estimation/pairwise_translation_error.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/track.h"
#include "theia/sfm/twoview_info.h"
#include "theia/sfm/view.h"
#include "theia/util/map_util.h"
#include "theia/util/random.h"

namespace theia {
namespace {

using Eigen::Matrix3d;
using Eigen::Vector3d;

class GlomapRayError final : public theia::opt::SizedCostFunction<3, 3, 3, 1> {
 public:
  GlomapRayError(const Vector3d& ray, const double weight)
      : ray_(ray), weight_(weight) {}
  ~GlomapRayError() override = default;

  bool Evaluate(double const* const* parameters,
                double* residuals,
                double** jacobians) const override {
    const double* c = parameters[0];
    const double* x = parameters[1];
    const double d = parameters[2][0];

    const double dx = x[0] - c[0];
    const double dy = x[1] - c[1];
    const double dz = x[2] - c[2];

    residuals[0] = weight_ * (ray_.x() - d * dx);
    residuals[1] = weight_ * (ray_.y() - d * dy);
    residuals[2] = weight_ * (ray_.z() - d * dz);

    if (jacobians != nullptr) {
      const double wd = weight_ * d;
      if (jacobians[0] != nullptr) {
        double* j0 = jacobians[0];
        j0[0] = wd;  j0[1] = 0.0; j0[2] = 0.0;
        j0[3] = 0.0; j0[4] = wd;  j0[5] = 0.0;
        j0[6] = 0.0; j0[7] = 0.0; j0[8] = wd;
      }
      if (jacobians[1] != nullptr) {
        double* j1 = jacobians[1];
        j1[0] = -wd; j1[1] = 0.0; j1[2] = 0.0;
        j1[3] = 0.0; j1[4] = -wd; j1[5] = 0.0;
        j1[6] = 0.0; j1[7] = 0.0; j1[8] = -wd;
      }
      if (jacobians[2] != nullptr) {
        double* j2 = jacobians[2];
        j2[0] = -weight_ * dx;
        j2[1] = -weight_ * dy;
        j2[2] = -weight_ * dz;
      }
    }
    return true;
  }

  static theia::opt::CostFunction* Create(const Vector3d& ray,
                                          const double weight) {
    return new GlomapRayError(ray, weight);
  }

 private:
  const Vector3d ray_;
  const double weight_;
};

// Residual enforcing c_view - c_anchor = delta for a rig constraint.
class RigOffsetError final : public theia::opt::SizedCostFunction<3, 3, 3> {
 public:
  RigOffsetError(const Vector3d& delta, const double weight)
      : delta_(delta), weight_(weight) {}
  ~RigOffsetError() override = default;

  bool Evaluate(double const* const* parameters,
                double* residuals,
                double** jacobians) const override {
    const double* view_pos = parameters[0];
    const double* anchor_pos = parameters[1];

    residuals[0] = weight_ * (view_pos[0] - anchor_pos[0] - delta_.x());
    residuals[1] = weight_ * (view_pos[1] - anchor_pos[1] - delta_.y());
    residuals[2] = weight_ * (view_pos[2] - anchor_pos[2] - delta_.z());

    if (jacobians != nullptr) {
      if (jacobians[0] != nullptr) {
        double* j0 = jacobians[0];
        j0[0] = weight_; j0[1] = 0.0;     j0[2] = 0.0;
        j0[3] = 0.0;     j0[4] = weight_; j0[5] = 0.0;
        j0[6] = 0.0;     j0[7] = 0.0;     j0[8] = weight_;
      }
      if (jacobians[1] != nullptr) {
        double* j1 = jacobians[1];
        j1[0] = -weight_; j1[1] = 0.0;      j1[2] = 0.0;
        j1[3] = 0.0;      j1[4] = -weight_; j1[5] = 0.0;
        j1[6] = 0.0;      j1[7] = 0.0;      j1[8] = -weight_;
      }
    }
    return true;
  }

  static theia::opt::CostFunction* Create(const Vector3d& delta,
                                          const double weight) {
    return new RigOffsetError(delta, weight);
  }

 private:
  const Vector3d delta_;
  const double weight_;
};

struct TrackObservation {
  ViewId view_id;
  TrackId track_id;
  Vector3d ray;
};

Matrix3d AngleAxisToRotationMatrix(const Vector3d& angle_axis) {
  Matrix3d rotation;
  theia::AngleAxisToRotationMatrix(
      angle_axis.data(), theia::ColumnMajorAdapter3x3(rotation.data()));
  return rotation;
}

Vector3d WorldRayFromFeature(const Camera& camera,
                             const Matrix3d& rot_transpose,
                             const Feature& feature) {
  return (rot_transpose * camera.PixelToNormalizedCoordinates(feature.point_))
      .normalized();
}

ViewId SmallestViewId(
    const std::unordered_map<ViewId, Vector3d>& positions) {
  ViewId smallest_view_id = kInvalidViewId;
  for (const auto& position : positions) {
    if (smallest_view_id == kInvalidViewId ||
        position.first < smallest_view_id) {
      smallest_view_id = position.first;
    }
  }
  return smallest_view_id;
}

// Initial position for the scale-prior problem: chain the metric displacements
// (scale * translation direction for scale-prior edges, rig offsets for rig
// constraints) along a breadth-first tree rooted at |root|. Starting from the
// metric chain instead of random positions avoids converging to a shrunken
// solution. Views that are not reached keep their current position.
void InitializePositionsFromMetricChain(
    const std::unordered_map<ViewIdPair, TwoViewInfo>& view_pairs,
    const std::unordered_map<ViewId, Matrix3d>& rot_transpose,
    const std::vector<std::pair<ViewId, RigOffsetConstraint>>& rig_constraints,
    const ViewId root,
    std::unordered_map<ViewId, Vector3d>* positions) {
  // Edge (other, displacement): position(other) = position(self) + displacement.
  std::unordered_map<ViewId, std::vector<std::pair<ViewId, Vector3d>>> edges;
  for (const auto& view_pair : view_pairs) {
    const ViewId first = view_pair.first.first;
    const ViewId second = view_pair.first.second;
    if (view_pair.second.scale_estimate <= 0.0 ||
        !ContainsKey(*positions, first) || !ContainsKey(*positions, second)) {
      continue;
    }
    const Matrix3d* rt = FindOrNull(rot_transpose, first);
    if (rt == nullptr) {
      continue;
    }
    const Vector3d displacement =
        view_pair.second.scale_estimate * ((*rt) * view_pair.second.position_2);
    edges[first].emplace_back(second, displacement);
    edges[second].emplace_back(first, -displacement);
  }
  for (const auto& constraint : rig_constraints) {
    const ViewId view_id = constraint.first;
    const RigOffsetConstraint& rig = constraint.second;
    edges[rig.anchor].emplace_back(view_id, rig.delta);
    edges[view_id].emplace_back(rig.anchor, -rig.delta);
  }

  std::unordered_set<ViewId> visited;
  std::queue<ViewId> frontier;
  visited.insert(root);
  frontier.push(root);
  while (!frontier.empty()) {
    const ViewId current = frontier.front();
    frontier.pop();
    const auto it = edges.find(current);
    if (it == edges.end()) {
      continue;
    }
    const Vector3d current_position = FindOrDie(*positions, current);
    for (const auto& edge : it->second) {
      if (visited.count(edge.first) > 0) {
        continue;
      }
      visited.insert(edge.first);
      (*positions)[edge.first] = current_position + edge.second;
      frontier.push(edge.first);
    }
  }
}

}  // namespace

GlomapPositionEstimator::GlomapPositionEstimator(
    const Options& options, Reconstruction* reconstruction)
    : options_(options), reconstruction_(CHECK_NOTNULL(reconstruction)) {
  CHECK_GT(options_.num_threads, 0);
  CHECK_GT(options_.max_num_iterations, 0);
  CHECK_GT(options_.robust_loss_width, 0.0);
  CHECK_GE(options_.min_track_length, 2);
  CHECK_GT(options_.pairwise_scale_prior_weight, 0.0);
  CHECK_GT(options_.rig_constraint_weight, 0.0);

  if (options_.rng.get() == nullptr) {
    rng_ = std::make_shared<RandomNumberGenerator>();
  } else {
    rng_ = options_.rng;
  }
}

bool GlomapPositionEstimator::EstimatePositions(
    const std::unordered_map<ViewIdPair, TwoViewInfo>& view_pairs,
    const std::unordered_map<ViewId, Vector3d>& orientations,
    std::unordered_map<ViewId, Vector3d>* positions) {
  CHECK_NOTNULL(positions)->clear();
  if (orientations.empty()) {
    return false;
  }

  // Precompute R^T once per view to avoid repeated AngleAxisToRotationMatrix
  // conversions and Camera copies on every track observation and edge.
  std::unordered_map<ViewId, Matrix3d> rot_transpose;
  rot_transpose.reserve(orientations.size());
  for (const auto& entry : orientations) {
    rot_transpose.emplace(entry.first,
                          AngleAxisToRotationMatrix(entry.second).transpose());
  }

  std::vector<TrackObservation> observations;
  std::unordered_map<TrackId, Vector3d> points;
  std::unordered_set<ViewId> constrained_views;
  const std::vector<TrackId> track_ids = reconstruction_->TrackIds();
  observations.reserve(track_ids.size() * options_.min_track_length);
  points.reserve(track_ids.size());

  std::vector<TrackObservation> track_observations;
  for (const TrackId track_id : track_ids) {
    if (options_.max_num_tracks > 0 &&
        static_cast<int>(points.size()) >= options_.max_num_tracks) {
      break;
    }

    const Track* track = reconstruction_->Track(track_id);
    if (track == nullptr ||
        track->NumViews() < options_.min_track_length) {
      continue;
    }

    track_observations.clear();
    track_observations.reserve(track->NumViews());
    for (const ViewId view_id : track->ViewIds()) {
      const View* view = reconstruction_->View(view_id);
      const Matrix3d* rt = FindOrNull(rot_transpose, view_id);
      if (view == nullptr || rt == nullptr) {
        continue;
      }
      const Feature* feature = view->GetFeature(track_id);
      if (feature == nullptr) {
        continue;
      }

      track_observations.push_back(
          {view_id,
           track_id,
           WorldRayFromFeature(view->Camera(), *rt, *feature)});
    }

    if (track_observations.size() <
        static_cast<size_t>(options_.min_track_length)) {
      continue;
    }

    points[track_id] = rng_->RandVector3d(-1.0, 1.0);
    for (const TrackObservation& observation : track_observations) {
      constrained_views.insert(observation.view_id);
      observations.push_back(observation);
    }
  }

  if (points.empty() || constrained_views.size() < 2 || observations.empty()) {
    VLOG(2) << "Insufficient tracks or views for GLOMAP positioning.";
    return false;
  }

  positions->reserve(constrained_views.size());
  for (const ViewId view_id : constrained_views) {
    (*positions)[view_id] = rng_->RandVector3d(-1.0, 1.0);
  }

  // Rig constraints: both the constrained view and its anchor must be
  // optimized, even if they have few (or no) feature observations.
  std::vector<std::pair<ViewId, RigOffsetConstraint>> valid_rig_constraints;
  for (const auto& constraint : rig_constraints_) {
    const ViewId view_id = constraint.first;
    const RigOffsetConstraint& rig = constraint.second;
    if (view_id == rig.anchor || reconstruction_->View(view_id) == nullptr ||
        reconstruction_->View(rig.anchor) == nullptr) {
      continue;
    }
    valid_rig_constraints.push_back(constraint);
  }
  for (const auto& constraint : valid_rig_constraints) {
    if (!ContainsKey(*positions, constraint.first) &&
        !ContainsKey(*positions, constraint.second.anchor)) {
      (*positions)[constraint.second.anchor] = rng_->RandVector3d(-1.0, 1.0);
    }
  }
  for (const auto& constraint : valid_rig_constraints) {
    const ViewId view_id = constraint.first;
    const RigOffsetConstraint& rig = constraint.second;
    if (!ContainsKey(*positions, view_id)) {
      (*positions)[view_id] =
          FindOrDie(*positions, rig.anchor) + rig.delta;
    } else if (!ContainsKey(*positions, rig.anchor)) {
      (*positions)[rig.anchor] = FindOrDie(*positions, view_id) - rig.delta;
    }
  }

  const ViewId fixed_view_id = SmallestViewId(*positions);
  FindOrDie(*positions, fixed_view_id).setZero();
  if (options_.use_pairwise_scale_priors) {
    InitializePositionsFromMetricChain(
        view_pairs, rot_transpose, valid_rig_constraints, fixed_view_id,
        positions);
  }

  std::vector<double> inverse_depths(observations.size(), 1.0);
  theia::opt::Problem problem;
  for (size_t i = 0; i < observations.size(); ++i) {
    const TrackObservation& observation = observations[i];
    theia::opt::CostFunction* cost_function =
        GlomapRayError::Create(observation.ray, 1.0);
    problem.AddResidualBlock(
        cost_function,
        new theia::opt::HuberLoss(options_.robust_loss_width),
        FindOrDie(*positions, observation.view_id).data(),
        FindOrDie(points, observation.track_id).data(),
        &inverse_depths[i]);
    problem.SetParameterLowerBound(&inverse_depths[i], 0, 0.0);
  }

  problem.SetParameterBlockConstant(
      FindOrDie(*positions, fixed_view_id).data());

  if (options_.use_pairwise_scale_priors) {
    for (const auto& view_pair : view_pairs) {
      if (view_pair.second.scale_estimate <= 0.0) {
        continue;
      }
      Vector3d* pos1 = FindOrNull(*positions, view_pair.first.first);
      Vector3d* pos2 = FindOrNull(*positions, view_pair.first.second);
      const Matrix3d* rt = FindOrNull(rot_transpose, view_pair.first.first);
      if (pos1 == nullptr || pos2 == nullptr || rt == nullptr) {
        continue;
      }

      const Vector3d translation_direction =
          (*rt) * view_pair.second.position_2;
      theia::opt::CostFunction* cost_function = PairwiseTranslationError::Create(
          translation_direction,
          options_.pairwise_scale_prior_weight,
          view_pair.second.scale_estimate);
      problem.AddResidualBlock(
          cost_function,
          new theia::opt::HuberLoss(options_.robust_loss_width),
          pos1->data(),
          pos2->data());
    }
  }

  // Hard (high-weight, no robust loss) rig offset constraints. No gauge
  // normalization of the output is performed in this estimator, so the metric
  // scale fixed by these constraints is preserved.
  for (const auto& constraint : valid_rig_constraints) {
    theia::opt::CostFunction* cost_function = RigOffsetError::Create(
        constraint.second.delta, options_.rig_constraint_weight);
    problem.AddResidualBlock(
        cost_function,
        nullptr,
        FindOrDie(*positions, constraint.first).data(),
        FindOrDie(*positions, constraint.second.anchor).data());
  }

  theia::opt::Solver::Options solver_options;
  solver_options.num_threads = options_.num_threads;
  solver_options.max_num_iterations = options_.max_num_iterations;
  solver_options.linear_solver_type = theia::opt::SPARSE_NORMAL_CHOLESKY;
  solver_options.minimizer_progress_to_stdout = false;

  theia::opt::Solver::Summary summary;
  theia::opt::Solve(solver_options, &problem, &summary);
  VLOG(2) << summary.FullReport();
  if (!summary.IsSolutionUsable()) {
    return false;
  }

  if (options_.write_points_to_reconstruction) {
    for (const auto& point : points) {
      Track* track = reconstruction_->MutableTrack(point.first);
      if (track == nullptr) {
        continue;
      }
      *track->MutablePoint() = point.second.homogeneous();
      track->SetEstimated(true);
    }
  }

  return true;
}

std::unordered_map<ViewId, Vector3d>
GlomapPositionEstimator::EstimatePositionsWrapper(
    const std::unordered_map<ViewIdPair, TwoViewInfo>& view_pairs,
    const std::unordered_map<ViewId, Vector3d>& orientations) {
  std::unordered_map<ViewId, Vector3d> positions;
  EstimatePositions(view_pairs, orientations, &positions);
  return positions;
}

}  // namespace theia
