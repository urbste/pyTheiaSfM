// Copyright (C) 2015 The Regents of the University of California (Regents).
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are
// met:
//
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//
//     * Redistributions in binary form must reproduce the above
//       copyright notice, this list of conditions and the following
//       disclaimer in the documentation and/or other materials provided
//       with the distribution.
//
//     * Neither the name of The Regents or University of California nor the
//       names of its contributors may be used to endorse or promote products
//       derived from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDERS OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
//
// Please contact the author of this library if you have any questions.
// Author: Chris Sweeney (cmsweeney@cs.ucsb.edu)

#include "theia/sfm/global_pose_estimation/nonlinear_position_estimator.h"

#include <Eigen/Core>
#include <algorithm>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "theia/math/rotation_utils.h"
#include "theia/opt/cost_function.h"
#include "theia/opt/loss_function.h"
#include "theia/opt/problem.h"
#include "theia/opt/solver.h"
#include "theia/sfm/global_pose_estimation/pairwise_translation_error.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/types.h"
#include "theia/util/map_util.h"
#include "theia/util/random.h"
#include "theia/util/util.h"

namespace theia {
namespace {

using Eigen::Matrix3d;
using Eigen::Vector3d;

Matrix3d AngleAxisToRotationMatrixTranspose(const Vector3d& angle_axis) {
  Matrix3d rotation;
  theia::AngleAxisToRotationMatrix(
      angle_axis.data(),
      theia::ColumnMajorAdapter3x3(rotation.data()));
  return rotation.transpose();
}

Vector3d GetRotatedFeatureRay(const Camera& camera,
                              const Vector3d& orientation,
                              const Feature& feature) {
  // Get the image ray rotated into the world reference frame without copying
  // the Camera object.
  return (AngleAxisToRotationMatrixTranspose(orientation) *
          camera.PixelToNormalizedCoordinates(feature.point_))
      .normalized();
}

// Sorts the pairs such that the number of views (i.e. the int) is sorted in
// descending order.
bool CompareViewsPerTrack(const std::pair<TrackId, int>& t1,
                          const std::pair<TrackId, int>& t2) {
  return t1.second > t2.second;
}

// Analytic residual w * (c_view - c_anchor - delta) for a rigid rig offset.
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

    residuals[0] = weight_ * (view_pos[0] - anchor_pos[0] - delta_[0]);
    residuals[1] = weight_ * (view_pos[1] - anchor_pos[1] - delta_[1]);
    residuals[2] = weight_ * (view_pos[2] - anchor_pos[2] - delta_[2]);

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

}  // namespace

NonlinearPositionEstimator::NonlinearPositionEstimator(
    const NonlinearPositionEstimator::Options& options,
    const Reconstruction& reconstruction)
    : options_(options), reconstruction_(reconstruction) {
  CHECK_GT(options_.num_threads, 0);
  CHECK_GE(options_.min_num_points_per_view, 0);
  CHECK_GT(options_.point_to_camera_weight, 0);
  CHECK_GT(options_.robust_loss_width, 0);
  CHECK_GT(options_.rig_constraint_weight, 0);

  if (options_.rng.get() == nullptr) {
    rng_ = std::make_shared<RandomNumberGenerator>();
  } else {
    rng_ = options_.rng;
  }
}

bool NonlinearPositionEstimator::EstimateRemainingPositionsInRecon(
    const std::set<ViewId>& fixed_views,
    const std::unordered_set<ViewId>& views_in_subrecon,
    const std::unordered_map<ViewIdPair, TwoViewInfo>& view_pairs_sub_recon,
    std::unordered_map<ViewId, Eigen::Vector3d>* positions) {
  triangulated_points_.clear();

  // first grab a subreconstruction
  Reconstruction sub_reconstruction;
  reconstruction_.GetSubReconstruction(views_in_subrecon, &sub_reconstruction);

  const auto view_ids = sub_reconstruction.ViewIds();
  std::unordered_map<ViewId, Vector3d> orientations;
  // get last view id as we assume sequential processing
  for (auto& v_id : view_ids) {
      orientations[v_id] = sub_reconstruction.View(v_id)->Camera().GetOrientationAsAngleAxis();
      (*positions)[v_id] = sub_reconstruction.View(v_id)->Camera().GetPosition();
  }

  // assigning fixed views
  fixed_views_ = fixed_views;

  return EstimatePositions(view_pairs_sub_recon, orientations, positions);
}

std::pair<bool, std::unordered_map<ViewId, Eigen::Vector3d>> NonlinearPositionEstimator::EstimateRemainingPositionsInReconWrapper(
    const std::set<ViewId>& fixed_views,
    const std::unordered_set<ViewId>& views_in_subrecon,
    const std::unordered_map<ViewIdPair, TwoViewInfo>& view_pairs_sub_recon) {
  std::unordered_map<ViewId, Eigen::Vector3d> positions;
  bool success = EstimateRemainingPositionsInRecon(fixed_views, views_in_subrecon, view_pairs_sub_recon, &positions);
  return std::make_pair(success, positions);
}

bool NonlinearPositionEstimator::EstimatePositions(
    const std::unordered_map<ViewIdPair, TwoViewInfo>& view_pairs,
    const std::unordered_map<ViewId, Vector3d>& orientations,
    std::unordered_map<ViewId, Vector3d>* positions) {
  CHECK_NOTNULL(positions);
  if (view_pairs.empty() || orientations.empty()) {
    VLOG(2) << "Number of view_pairs = " << view_pairs.size()
            << " Number of orientations = " << orientations.size();
    return false;
  }
  triangulated_points_.clear();
  problem_.reset(new theia::opt::Problem());
  view_pairs_ = &view_pairs;

  // Iterative schur is only used if the problem is large enough, otherwise
  // sparse schur is used.
  static const int kMinNumCamerasForIterativeSolve = 1000;

  // Initialize positions to be random.
  if (fixed_views_.size() == 0) {
    InitializeRandomPositions(orientations, positions);
  }

  // Make sure rig-constrained views (and their anchors) have initial positions
  // so that they are part of the problem even if they have few pairwise edges.
  InitializeRigConstrainedPositions(orientations, positions);

  // Add the constraints to the problem.
  AddCameraToCameraConstraints(orientations, positions);
  if (options_.min_num_points_per_view > 0) {
    AddPointToCameraConstraints(orientations, positions);
    AddCamerasAndPointsToParameterGroups(positions);
  }
  // Added after the pairwise/point constraints so that the point weighting
  // (which depends on the residual count) is unchanged.
  AddRigConstraintResiduals(positions);

  // If the user did not specify fixed cams set one camera to be at the
  // origin to remove the ambiguity of the origin.
  if (fixed_views_.size() == 0) {
    positions->begin()->second.setZero();
    fixed_views_.insert(positions->begin()->first);
  } else {
    for (const auto& v_id : fixed_views_) {
      problem_->SetParameterBlockConstant(
          FindOrDie(*positions, v_id).data());
    }
  }

  // Set the solver options.
  theia::opt::Solver::Summary summary;
  solver_options_.num_threads = options_.num_threads;
  solver_options_.max_num_iterations = options_.max_num_iterations;

  // Choose the type of linear solver. For sufficiently large problems, we want
  // to use iterative methods (e.g., Conjugate Gradient or Iterative Schur);
  // however, we only want to use a Schur solver if 3D points are used in the
  // optimization.
  if (positions->size() > kMinNumCamerasForIterativeSolve) {
    if (options_.min_num_points_per_view > 0) {
      solver_options_.linear_solver_type = theia::opt::ITERATIVE_SCHUR;
      solver_options_.preconditioner_type = theia::opt::SCHUR_JACOBI;
    } else {
      solver_options_.linear_solver_type = theia::opt::CGNR;
      solver_options_.preconditioner_type = theia::opt::JACOBI;
    }
  } else {
    if (options_.min_num_points_per_view > 0) {
      solver_options_.linear_solver_type = theia::opt::SPARSE_SCHUR;
    } else {
      solver_options_.linear_solver_type = theia::opt::SPARSE_NORMAL_CHOLESKY;
    }
  }

  theia::opt::Solve(solver_options_, problem_.get(), &summary);
  LOG(INFO) << summary.FullReport();
  return summary.IsSolutionUsable();
}

void NonlinearPositionEstimator::InitializeRandomPositions(
    const std::unordered_map<ViewId, Vector3d>& orientations,
    std::unordered_map<ViewId, Vector3d>* positions) {
  std::unordered_set<ViewId> constrained_positions;
  constrained_positions.reserve(orientations.size());
  for (const auto& view_pair : *view_pairs_) {
    constrained_positions.insert(view_pair.first.first);
    constrained_positions.insert(view_pair.first.second);
  }

  positions->reserve(orientations.size());
  for (const auto& orientation : orientations) {
    if (ContainsKey(constrained_positions, orientation.first)) {
      (*positions)[orientation.first] = 100.0 * rng_->RandVector3d();
    }
  }
}

void NonlinearPositionEstimator::InitializeRigConstrainedPositions(
    const std::unordered_map<ViewId, Vector3d>& orientations,
    std::unordered_map<ViewId, Vector3d>* positions) {
  for (const auto& constraint : rig_constraints_) {
    const ViewId view_id = constraint.first;
    const RigOffsetConstraint& rig = constraint.second;
    if (rig.anchor == view_id ||
        !ContainsKey(orientations, view_id) ||
        !ContainsKey(orientations, rig.anchor)) {
      continue;
    }

    if (!ContainsKey(*positions, rig.anchor)) {
      (*positions)[rig.anchor] = 100.0 * rng_->RandVector3d();
    }
    if (!ContainsKey(*positions, view_id)) {
      (*positions)[view_id] = FindOrDie(*positions, rig.anchor) + rig.delta;
    }
  }
}

void NonlinearPositionEstimator::AddRigConstraintResiduals(
    std::unordered_map<ViewId, Vector3d>* positions) {
  int num_added = 0;
  for (const auto& constraint : rig_constraints_) {
    const ViewId view_id = constraint.first;
    const RigOffsetConstraint& rig = constraint.second;
    if (rig.anchor == view_id) {
      continue;
    }
    Vector3d* view_position = FindOrNull(*positions, view_id);
    Vector3d* anchor_position = FindOrNull(*positions, rig.anchor);
    if (view_position == nullptr || anchor_position == nullptr) {
      continue;
    }

    problem_->AddResidualBlock(
        RigOffsetError::Create(rig.delta, options_.rig_constraint_weight),
        nullptr,
        view_position->data(),
        anchor_position->data());
    ++num_added;
  }

  VLOG(2) << num_added << " rig offset constraints were added to the position "
          << "estimation problem.";
}

void NonlinearPositionEstimator::AddCameraToCameraConstraints(
    const std::unordered_map<ViewId, Vector3d>& orientations,
    std::unordered_map<ViewId, Vector3d>* positions) {
  // Precompute R^T once per positioned view instead of per pairwise edge.
  std::unordered_map<ViewId, Matrix3d> rot_transpose;
  rot_transpose.reserve(positions->size());
  for (const auto& entry : orientations) {
    if (ContainsKey(*positions, entry.first)) {
      rot_transpose.emplace(entry.first,
                            AngleAxisToRotationMatrixTranspose(entry.second));
    }
  }

  for (const auto& view_pair : *view_pairs_) {
    const ViewId view_id1 = view_pair.first.first;
    const ViewId view_id2 = view_pair.first.second;
    Vector3d* position1 = FindOrNull(*positions, view_id1);
    Vector3d* position2 = FindOrNull(*positions, view_id2);

    // Do not add this view pair if one or both of the positions do not exist.
    if (position1 == nullptr || position2 == nullptr) {
      continue;
    }

    // Rotate the relative translation so that it is aligned to the global
    // orientation frame.
    const Vector3d translation_direction =
        FindOrDie(rot_transpose, view_id1) * view_pair.second.position_2;

    theia::opt::CostFunction* cost_function =
        PairwiseTranslationError::Create(translation_direction, 1.0, view_pair.second.scale_estimate);

    problem_->AddResidualBlock(cost_function,
                               new theia::opt::HuberLoss(options_.robust_loss_width),
                               position1->data(),
                               position2->data());
  }

  VLOG(2) << problem_->NumResidualBlocks()
          << " camera to camera constraints "
             "were added to the position "
             "estimation problem.";
}

void NonlinearPositionEstimator::AddPointToCameraConstraints(
    const std::unordered_map<ViewId, Eigen::Vector3d>& orientations,
    std::unordered_map<ViewId, Eigen::Vector3d>* positions) {
  const int num_camera_to_camera_constraints = problem_->NumResidualBlocks();
  std::unordered_map<TrackId, bool> tracks_to_add;
  const int num_point_to_camera_constraints =
      FindTracksForProblem(*positions, &tracks_to_add);
  if (num_point_to_camera_constraints == 0) {
    return;
  }

  const double point_to_camera_weight =
      options_.point_to_camera_weight *
      static_cast<double>(num_camera_to_camera_constraints) /
      static_cast<double>(num_point_to_camera_constraints);

  // Precompute R^T once per positioned view for estimated track rays.
  std::unordered_map<ViewId, Matrix3d> rot_transpose;
  bool rot_transpose_built = false;

  triangulated_points_.reserve(tracks_to_add.size());
  for (const auto& track : tracks_to_add) {
    // if track is estimated
    if (track.second) {
      if (!rot_transpose_built) {
        rot_transpose.reserve(positions->size());
        for (const auto& entry : orientations) {
          if (ContainsKey(*positions, entry.first)) {
            rot_transpose.emplace(
                entry.first, AngleAxisToRotationMatrixTranspose(entry.second));
          }
        }
        rot_transpose_built = true;
      }

      Vector3d& point = triangulated_points_[track.first];
      point = reconstruction_.Track(track.first)->Point().hnormalized();

      for (const ViewId view_id : reconstruction_.Track(track.first)->ViewIds()) {
        Vector3d* camera_position = FindOrNull(*positions, view_id);
        if (camera_position == nullptr) {
          continue;
        }
        const View* view = reconstruction_.View(view_id);
        const Vector3d feature_ray =
            (FindOrDie(rot_transpose, view_id) *
             view->Camera().PixelToNormalizedCoordinates(
                 view->GetFeature(track.first)->point_))
                .normalized();

        theia::opt::CostFunction* cost_function =
            PairwiseTranslationError::Create(
                feature_ray, point_to_camera_weight, -1.0);
        problem_->AddResidualBlock(
            cost_function,
            new theia::opt::HuberLoss(options_.robust_loss_width),
            camera_position->data(),
            point.data());
      }
    } else {
      triangulated_points_[track.first] = 100.0 * rng_->RandVector3d();
    }
  }

  VLOG(2) << num_point_to_camera_constraints
          << " point to camera constriants "
             "were added to the position "
             "estimation problem.";
}

int NonlinearPositionEstimator::FindTracksForProblem(
    const std::unordered_map<ViewId, Eigen::Vector3d>& positions,
    std::unordered_map<TrackId, bool>* tracks_to_add) {
  CHECK_NOTNULL(tracks_to_add)->clear();

  std::unordered_map<ViewId, int> tracks_per_camera;
  tracks_per_camera.reserve(positions.size());
  for (const auto& position : positions) {
    tracks_per_camera[position.first] = 0;
  }

  // Add the tracks that see the most views until each camera has the minimum
  // number of tracks.
  for (const auto& position : positions) {
    if (tracks_per_camera[position.first] >= options_.min_num_points_per_view) {
      continue;
    }
    const View* view = reconstruction_.View(position.first);
    if (view == nullptr ||
        view->NumFeatures() < options_.min_num_points_per_view) {
      continue;
    }

    // Get the tracks in sorted order so that we add the tracks that see the
    // most cameras first.
    const std::vector<TrackId> sorted_tracks =
        GetTracksSortedByNumViews(reconstruction_, *view, *tracks_to_add);

    for (size_t i = 0;
         i < sorted_tracks.size() &&
         tracks_per_camera[position.first] < options_.min_num_points_per_view;
         i++) {
      // Update the number of point to camera constraints for each camera.
      const Track* track = reconstruction_.Track(sorted_tracks[i]);
      (*tracks_to_add)[sorted_tracks[i]] = track->IsEstimated();
      for (const ViewId view_id : track->ViewIds()) {
        if (!ContainsKey(positions, view_id)) {
          continue;
        }
        ++tracks_per_camera[view_id];
      }
    }
  }

  int num_point_to_camera_constraints = 0;
  for (const auto& tracks_in_camera : tracks_per_camera) {
    num_point_to_camera_constraints += tracks_in_camera.second;
  }
  return num_point_to_camera_constraints;
}

std::vector<TrackId> NonlinearPositionEstimator::GetTracksSortedByNumViews(
    const Reconstruction& reconstruction,
    const View& view,
    const std::unordered_map<TrackId, bool>& existing_tracks) {
  std::vector<std::pair<TrackId, int> > views_per_track;
  views_per_track.reserve(view.NumFeatures());
  for (const auto& feature_entry : view.Features()) {
    const TrackId track_id = feature_entry.first;
    if (ContainsKey(existing_tracks, track_id)) {
      continue;
    }
    const Track* track = reconstruction.Track(track_id);
    if (track == nullptr) {
      continue;
    }
    views_per_track.emplace_back(track_id, track->NumViews());
  }

  // Return an empty array if no tracks could be found for this view.
  std::vector<TrackId> sorted_tracks;
  if (views_per_track.empty()) {
    return sorted_tracks;
  }

  // Sort the tracks by the number of views. Only sort the first few tracks
  // since those are the ones that will be added to the problem.
  const int num_tracks_to_sort =
      std::min(static_cast<int>(views_per_track.size()),
               options_.min_num_points_per_view);
  std::partial_sort(views_per_track.begin(),
                    views_per_track.begin() + num_tracks_to_sort,
                    views_per_track.end(),
                    CompareViewsPerTrack);

  sorted_tracks.resize(num_tracks_to_sort);
  for (int i = 0; i < num_tracks_to_sort; i++) {
    sorted_tracks[i] = views_per_track[i].first;
  }
  return sorted_tracks;
}

void NonlinearPositionEstimator::AddTrackToProblem(
    const TrackId track_id,
    const std::unordered_map<ViewId, Vector3d>& orientations,
    const double point_to_camera_weight,
    std::unordered_map<ViewId, Vector3d>* positions) {
  Vector3d& point = FindOrDie(triangulated_points_, track_id);
  // For each view in the track add the point to camera correspondences.
  for (const ViewId view_id : reconstruction_.Track(track_id)->ViewIds()) {
    Vector3d* camera_position = FindOrNull(*positions, view_id);
    if (camera_position == nullptr) {
      continue;
    }
    const View* view = reconstruction_.View(view_id);

    // Rotate the feature ray to be in the global orientation frame.
    const Vector3d feature_ray = GetRotatedFeatureRay(
        view->Camera(),
        FindOrDie(orientations, view_id),
        *view->GetFeature(track_id));

    // Rotate the relative translation so that it is aligned to the global
    // orientation frame.
    theia::opt::CostFunction* cost_function =
        PairwiseTranslationError::Create(feature_ray, point_to_camera_weight, -1.0);

    // Add the residual block
    problem_->AddResidualBlock(cost_function,
                               new theia::opt::HuberLoss(options_.robust_loss_width),
                               camera_position->data(),
                               point.data());
  }
}

void NonlinearPositionEstimator::AddCamerasAndPointsToParameterGroups(
    std::unordered_map<ViewId, Vector3d>* positions) {
  CHECK_GT(triangulated_points_.size(), 0)
      << "Cannot set the Ceres parameter groups for Schur based solvers "
         "because there are no triangulated points.";

  // Create a custom ordering for Schur-based problems.
  solver_options_.linear_solver_ordering.reset(
      new theia::opt::ParameterBlockOrdering);
  theia::opt::ParameterBlockOrdering* parameter_ordering =
      solver_options_.linear_solver_ordering.get();
  // Add point parameters to group 0.
  for (auto& point : triangulated_points_) {
    parameter_ordering->AddElementToGroup(point.second.data(), 0);
  }

  // Add camera parameters to group 1.
  for (auto& position : *positions) {
    parameter_ordering->AddElementToGroup(position.second.data(), 1);
  }
}

std::unordered_map<ViewId, Eigen::Vector3d>
NonlinearPositionEstimator::EstimatePositionsWrapper(
    const std::unordered_map<ViewIdPair, TwoViewInfo>& view_pairs,
    const std::unordered_map<ViewId, Eigen::Vector3d>& orientation) {
  std::unordered_map<ViewId, Eigen::Vector3d> positions;
  EstimatePositions(view_pairs, orientation, &positions);
  return positions;
}

}  // namespace theia
