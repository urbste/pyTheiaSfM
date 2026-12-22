// Copyright (C) 2014 The Regents of the University of California (Regents).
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

#include "theia/sfm/estimate_track.h"

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <vector>

#include "theia/math/util.h"
#include "theia/sfm/bundle_adjustment/analytic_reprojection_error.h"
#include "theia/sfm/bundle_adjustment/bundle_adjustment.h"
#include "theia/sfm/estimators/estimate_triangulation.h"
#include "theia/sfm/feature.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/reconstruction_estimator_utils.h"
#include "theia/sfm/track.h"
#include "theia/sfm/triangulation/triangulation.h"
#include "theia/sfm/types.h"
#include "theia/util/map_util.h"
#include "theia/util/parallel_for.h"

namespace theia {

namespace {

void GetObservationsFromTrackViews(
    const TrackId track_id,
    const Track& track,
    const Reconstruction& reconstruction,
    std::vector<const Camera*>* cameras,
    std::vector<const Feature*>* features,
    std::vector<Eigen::Vector3d>* origins,
    std::vector<Eigen::Matrix3d>* rotations,
    std::vector<Eigen::Vector3d>* ray_directions) {
  const size_t max_obs = track.NumViews();
  cameras->reserve(max_obs);
  features->reserve(max_obs);
  origins->reserve(max_obs);
  rotations->reserve(max_obs);
  ray_directions->reserve(max_obs);

  for (const ViewId view_id : track.ViewIds()) {
    const View* view = reconstruction.View(view_id);

    // Skip this view if it does not exist or has not been estimated yet.
    if (view == nullptr || !view->IsEstimated()) {
      continue;
    }

    // If the feature is not in the view then we have an ill-formed
    // reconstruction.
    const Feature* feature = CHECK_NOTNULL(view->GetFeature(track_id));
    const Camera& camera = view->Camera();
    const Eigen::Matrix3d rotation = camera.GetOrientationAsRotationMatrix();
    const Eigen::Vector3d ray_dir =
        (rotation.transpose() *
         camera.PixelToNormalizedCoordinates(feature->point_))
            .normalized();

    cameras->emplace_back(&camera);
    features->emplace_back(feature);
    origins->emplace_back(camera.GetPosition());
    rotations->emplace_back(rotation);
    ray_directions->emplace_back(ray_dir);
  }
}

inline bool IsAnalyticCameraModel(const CameraIntrinsicsModelType type) {
  switch (type) {
    case CameraIntrinsicsModelType::PINHOLE:
    case CameraIntrinsicsModelType::PINHOLE_RADIAL_TANGENTIAL:
    case CameraIntrinsicsModelType::FISHEYE:
    case CameraIntrinsicsModelType::DOUBLE_SPHERE:
    case CameraIntrinsicsModelType::EXTENDED_UNIFIED:
    case CameraIntrinsicsModelType::FOV:
    case CameraIntrinsicsModelType::DIVISION_UNDISTORTION:
    case CameraIntrinsicsModelType::FULL_OPENCV:
    case CameraIntrinsicsModelType::RADIAL_FISHEYE:
    case CameraIntrinsicsModelType::THIN_PRISM_FISHEYE:
    case CameraIntrinsicsModelType::RAD_TAN_THIN_PRISM_FISHEYE:
      return true;
    default:
      return false;
  }
}

inline bool ProjectCameraPoint(const CameraIntrinsicsModelType type,
                               const double* intrinsics,
                               const Eigen::Vector3d& q,
                               Eigen::Vector2d* pix,
                               Eigen::Matrix<double, 2, 3>* Jq) {
  switch (type) {
    case CameraIntrinsicsModelType::PINHOLE: {
      if (std::abs(q[2]) < 1e-12) return false;
      analytic::Mat2N<PinholeCameraModel::kIntrinsicsSize> dummy_jk;
      return analytic::AnalyticModel<PinholeCameraModel>::Project(
          intrinsics, q.data(), pix->data(), Jq, Jq ? &dummy_jk : nullptr);
    }
    case CameraIntrinsicsModelType::PINHOLE_RADIAL_TANGENTIAL: {
      if (std::abs(q[2]) < 1e-12) return false;
      analytic::Mat2N<PinholeRadialTangentialCameraModel::kIntrinsicsSize>
          dummy_jk;
      return analytic::AnalyticModel<
          PinholeRadialTangentialCameraModel>::Project(
          intrinsics, q.data(), pix->data(), Jq, Jq ? &dummy_jk : nullptr);
    }
    case CameraIntrinsicsModelType::FISHEYE: {
      analytic::Mat2N<FisheyeCameraModel::kIntrinsicsSize> dummy_jk;
      return analytic::AnalyticModel<FisheyeCameraModel>::Project(
          intrinsics, q.data(), pix->data(), Jq, Jq ? &dummy_jk : nullptr);
    }
    case CameraIntrinsicsModelType::DOUBLE_SPHERE: {
      analytic::Mat2N<DoubleSphereCameraModel::kIntrinsicsSize> dummy_jk;
      return analytic::AnalyticModel<DoubleSphereCameraModel>::Project(
          intrinsics, q.data(), pix->data(), Jq, Jq ? &dummy_jk : nullptr);
    }
    case CameraIntrinsicsModelType::EXTENDED_UNIFIED: {
      analytic::Mat2N<ExtendedUnifiedCameraModel::kIntrinsicsSize> dummy_jk;
      return analytic::AnalyticModel<ExtendedUnifiedCameraModel>::Project(
          intrinsics, q.data(), pix->data(), Jq, Jq ? &dummy_jk : nullptr);
    }
    case CameraIntrinsicsModelType::FOV: {
      if (std::abs(q[2]) < 1e-12) return false;
      analytic::Mat2N<FOVCameraModel::kIntrinsicsSize> dummy_jk;
      return analytic::AnalyticModel<FOVCameraModel>::Project(
          intrinsics, q.data(), pix->data(), Jq, Jq ? &dummy_jk : nullptr);
    }
    case CameraIntrinsicsModelType::DIVISION_UNDISTORTION: {
      if (std::abs(q[2]) < 1e-12) return false;
      analytic::Mat2N<DivisionUndistortionCameraModel::kIntrinsicsSize>
          dummy_jk;
      return analytic::AnalyticModel<DivisionUndistortionCameraModel>::Project(
          intrinsics, q.data(), pix->data(), Jq, Jq ? &dummy_jk : nullptr);
    }
    case CameraIntrinsicsModelType::FULL_OPENCV: {
      if (std::abs(q[2]) < 1e-12) return false;
      analytic::Mat2N<FullOpenCVCameraModel::kIntrinsicsSize> dummy_jk;
      return analytic::AnalyticModel<FullOpenCVCameraModel>::Project(
          intrinsics, q.data(), pix->data(), Jq, Jq ? &dummy_jk : nullptr);
    }
    case CameraIntrinsicsModelType::RADIAL_FISHEYE: {
      if (std::abs(q[2]) < 1e-12) return false;
      analytic::Mat2N<RadialFisheyeCameraModel::kIntrinsicsSize> dummy_jk;
      return analytic::AnalyticModel<RadialFisheyeCameraModel>::Project(
          intrinsics, q.data(), pix->data(), Jq, Jq ? &dummy_jk : nullptr);
    }
    case CameraIntrinsicsModelType::THIN_PRISM_FISHEYE: {
      if (std::abs(q[2]) < 1e-12) return false;
      analytic::Mat2N<ThinPrismFisheyeCameraModel::kIntrinsicsSize> dummy_jk;
      return analytic::AnalyticModel<ThinPrismFisheyeCameraModel>::Project(
          intrinsics, q.data(), pix->data(), Jq, Jq ? &dummy_jk : nullptr);
    }
    case CameraIntrinsicsModelType::RAD_TAN_THIN_PRISM_FISHEYE: {
      if (std::abs(q[2]) < 1e-12) return false;
      analytic::Mat2N<RadTanThinPrismFisheyeCameraModel::kIntrinsicsSize>
          dummy_jk;
      return analytic::AnalyticModel<
          RadTanThinPrismFisheyeCameraModel>::Project(
          intrinsics, q.data(), pix->data(), Jq, Jq ? &dummy_jk : nullptr);
    }
    default:
      return false;
  }
}

inline void EvaluateRobustLoss(const LossFunctionType loss_type,
                               const double a,
                               const double s,
                               double* rho0,
                               double* rho1) {
  switch (loss_type) {
    case LossFunctionType::TRIVIAL: {
      *rho0 = s;
      *rho1 = 1.0;
      return;
    }
    case LossFunctionType::HUBER: {
      const double b = a * a;
      if (s > b) {
        const double r = std::sqrt(s);
        *rho0 = 2.0 * a * r - b;
        *rho1 = std::max(std::numeric_limits<double>::min(), a / r);
      } else {
        *rho0 = s;
        *rho1 = 1.0;
      }
      return;
    }
    case LossFunctionType::SOFTLONE: {
      const double b = a * a;
      const double sum = 1.0 + s / b;
      const double tmp = std::sqrt(sum);
      *rho0 = 2.0 * b * (tmp - 1.0);
      *rho1 = std::max(std::numeric_limits<double>::min(), 1.0 / tmp);
      return;
    }
    case LossFunctionType::CAUCHY: {
      const double b = a * a;
      const double sum = 1.0 + s / b;
      *rho0 = b * std::log(sum);
      *rho1 = std::max(std::numeric_limits<double>::min(), 1.0 / sum);
      return;
    }
    case LossFunctionType::ARCTAN: {
      const double sum = 1.0 + (s * s) / (a * a);
      *rho0 = a * std::atan(s / a);
      *rho1 = std::max(std::numeric_limits<double>::min(), 1.0 / sum);
      return;
    }
    case LossFunctionType::TUKEY: {
      const double b = a * a;
      if (s <= b) {
        const double value = 1.0 - s / b;
        const double value_sq = value * value;
        *rho0 = (b / 3.0) * (1.0 - value_sq * value);
        *rho1 = value_sq;
      } else {
        *rho0 = b / 3.0;
        *rho1 = 0.0;
      }
      return;
    }
    case LossFunctionType::TRUNCATED: {
      const double b = a * a;
      *rho0 = std::min(s, b);
      *rho1 = s < b ? 1.0 : 0.0;
      return;
    }
    default: {
      *rho0 = s;
      *rho1 = 1.0;
      return;
    }
  }
}

// Fast stack-allocated 3x3 Levenberg-Marquardt optimizer for refining a single
// 3D track point against constant cameras. Matches the reprojection residuals,
// feature covariance whitening, and IRLS robust loss weighting of
// BundleAdjustTrack while avoiding the overhead of constructing a full
// BundleAdjuster / opt::Problem per track.
bool FastBundleAdjustTrack(
    const BundleAdjustmentOptions& ba_options,
    const std::vector<const Camera*>& cameras,
    const std::vector<const Feature*>& features,
    const std::vector<Eigen::Vector3d>& origins,
    const std::vector<Eigen::Matrix3d>& rotations,
    Eigen::Vector4d* point) {
  const size_t num_obs = cameras.size();
  constexpr size_t kStackCapacity = 32;

  CameraIntrinsicsModelType stack_types[kStackCapacity];
  const double* stack_intrinsics[kStackCapacity];
  Eigen::Matrix2d stack_sqrt_infos[kStackCapacity];

  std::vector<CameraIntrinsicsModelType> heap_types;
  std::vector<const double*> heap_intrinsics;
  std::vector<Eigen::Matrix2d> heap_sqrt_infos;

  CameraIntrinsicsModelType* model_types = stack_types;
  const double** intrinsics = stack_intrinsics;
  if (num_obs > kStackCapacity) {
    heap_types.resize(num_obs);
    heap_intrinsics.resize(num_obs);
    model_types = heap_types.data();
    intrinsics = heap_intrinsics.data();
  }

  bool any_non_identity_cov = false;
  for (size_t i = 0; i < num_obs; ++i) {
    model_types[i] = cameras[i]->GetCameraIntrinsicsModelType();
    intrinsics[i] = cameras[i]->intrinsics();
    const Eigen::Matrix2d& cov = features[i]->covariance_;
    if (cov(0, 0) != 1.0 || cov(0, 1) != 0.0 ||
        cov(1, 0) != 0.0 || cov(1, 1) != 1.0) {
      any_non_identity_cov = true;
    }
  }

  Eigen::Matrix2d* sqrt_infos = stack_sqrt_infos;
  if (any_non_identity_cov) {
    if (num_obs > kStackCapacity) {
      heap_sqrt_infos.resize(num_obs);
      sqrt_infos = heap_sqrt_infos.data();
    }
    for (size_t i = 0; i < num_obs; ++i) {
      sqrt_infos[i] = features[i]->SqrtInformation();
    }
  }

  const LossFunctionType loss_type = ba_options.loss_function_type;
  const double loss_width = ba_options.robust_loss_width;

  auto eval_cost_and_normal = [&](const Eigen::Vector3d& x,
                                  double* out_cost,
                                  Eigen::Matrix3d* out_H,
                                  Eigen::Vector3d* out_g) -> bool {
    double total_cost = 0.0;
    if (out_H != nullptr) {
      out_H->setZero();
      out_g->setZero();
    }
    for (size_t i = 0; i < num_obs; ++i) {
      const Eigen::Vector3d p = x - origins[i];
      if (p.squaredNorm() < 1e-8) {
        return false;
      }
      const Eigen::Vector3d q = rotations[i] * p;
      Eigen::Vector2d pix;
      Eigen::Matrix<double, 2, 3> Jq;
      if (!ProjectCameraPoint(model_types[i],
                              intrinsics[i],
                              q,
                              &pix,
                              out_H != nullptr ? &Jq : nullptr) ||
          !pix.allFinite()) {
        return false;
      }
      Eigen::Vector2d r = pix - features[i]->point_;
      if (any_non_identity_cov) {
        r = sqrt_infos[i] * r;
      }
      const double s = r.squaredNorm();
      double rho0 = 0.0;
      double rho1 = 1.0;
      EvaluateRobustLoss(loss_type, loss_width, s, &rho0, &rho1);
      total_cost += 0.5 * rho0;

      if (out_H != nullptr && rho1 > 0.0 && std::isfinite(rho1)) {
        if (!Jq.allFinite()) {
          return false;
        }
        const Eigen::Matrix<double, 2, 3> J =
            any_non_identity_cov ? ((sqrt_infos[i] * Jq) * rotations[i]).eval()
                                 : (Jq * rotations[i]).eval();
        out_H->noalias() += rho1 * (J.transpose() * J);
        out_g->noalias() += rho1 * (J.transpose() * r);
      }
    }
    if (!std::isfinite(total_cost)) {
      return false;
    }
    *out_cost = total_cost;
    return true;
  };

  Eigen::Vector3d X = point->head<3>() / (*point)[3];
  double cost = 0.0;
  Eigen::Matrix3d H;
  Eigen::Vector3d g;
  if (!eval_cost_and_normal(X, &cost, &H, &g)) {
    return false;
  }

  const int max_iterations = std::max(1, ba_options.max_num_iterations);
  const double func_tol = ba_options.function_tolerance;
  const double grad_tol = ba_options.gradient_tolerance;
  const double param_tol = ba_options.parameter_tolerance;

  double lambda = 1e-4;
  double nu = 2.0;
  constexpr double kMinLambda = 1e-12;
  constexpr double kMaxLambda = 1e12;

  for (int iter = 0; iter < max_iterations; ++iter) {
    if (g.lpNorm<Eigen::Infinity>() <= grad_tol) {
      break;
    }

    bool step_accepted = false;
    bool converged = false;
    while (lambda <= kMaxLambda) {
      const Eigen::Vector3d diag_damping(lambda * std::max(H(0, 0), 1e-6),
                                         lambda * std::max(H(1, 1), 1e-6),
                                         lambda * std::max(H(2, 2), 1e-6));
      Eigen::Matrix3d H_damped = H;
      H_damped(0, 0) += diag_damping(0);
      H_damped(1, 1) += diag_damping(1);
      H_damped(2, 2) += diag_damping(2);

      Eigen::LDLT<Eigen::Matrix3d> ldlt(H_damped);
      if (ldlt.info() != Eigen::Success) {
        lambda *= nu;
        nu *= 2.0;
        continue;
      }
      const Eigen::Vector3d dx = ldlt.solve(-g);
      if (!dx.allFinite()) {
        lambda *= nu;
        nu *= 2.0;
        continue;
      }

      if (dx.norm() <= param_tol * (X.norm() + param_tol)) {
        converged = true;
        break;
      }

      const Eigen::Vector3d X_trial = X + dx;
      double trial_cost = 0.0;
      if (eval_cost_and_normal(X_trial, &trial_cost, nullptr, nullptr) &&
          trial_cost < cost) {
        const double cost_decrease = cost - trial_cost;
        const double pred_decrease =
            0.5 * dx.dot(diag_damping.cwiseProduct(dx) - g);
        const double rho_gain =
            (pred_decrease > 0.0) ? (cost_decrease / pred_decrease) : 1.0;

        const double prev_cost = cost;
        X = X_trial;
        cost = trial_cost;

        const double t = 2.0 * rho_gain - 1.0;
        lambda = std::max(
            kMinLambda, lambda * std::max(1.0 / 3.0, 1.0 - t * t * t));
        nu = 2.0;
        step_accepted = true;

        if (cost_decrease <= func_tol * std::max(prev_cost, 1e-12)) {
          converged = true;
        }
        break;
      }

      lambda *= nu;
      nu *= 2.0;
    }

    if (converged || !step_accepted) {
      break;
    }

    if (!eval_cost_and_normal(X, &cost, &H, &g)) {
      break;
    }
  }

  if (!X.allFinite()) {
    return false;
  }
  *point = X.homogeneous();
  return true;
}

// Returns false if the reprojection error of the triangulated point is greater
// than the max allowable reprojection error or if the point projects behind any
// camera, and true otherwise.
bool AcceptableReprojectionError(
    const Eigen::Vector4d& point,
    const std::vector<const Camera*>& cameras,
    const std::vector<const Feature*>& features,
    const std::vector<Eigen::Vector3d>& origins,
    const std::vector<Eigen::Matrix3d>& rotations,
    const double sq_max_reprojection_error_pixels) {
  double mean_sq_reprojection_error = 0.0;
  for (size_t i = 0; i < cameras.size(); ++i) {
    const Eigen::Vector3d adjusted_point =
        point.head<3>() - point[3] * origins[i];
    const Eigen::Vector3d rotated_point = rotations[i] * adjusted_point;
    if (rotated_point[2] / point[3] < 0.0) {
      return false;
    }
    const Eigen::Vector2d reprojection =
        cameras[i]->CameraIntrinsics()->CameraToImageCoordinates(rotated_point);
    mean_sq_reprojection_error +=
        (features[i]->point_ - reprojection).squaredNorm();
  }

  return (mean_sq_reprojection_error / static_cast<double>(cameras.size())) <
         sq_max_reprojection_error_pixels;
}

}  // namespace

// Estimate only the tracks supplied by the user.
TrackEstimator::Summary TrackEstimator::EstimateAllTracks() {
  // Estimate all tracks that are seen by estimated views.
  const auto& view_ids = reconstruction_->ViewIds();
  std::unordered_set<TrackId> tracks;
  for (const ViewId view_id : view_ids) {
    const View* view = reconstruction_->View(view_id);
    if (view == nullptr || !view->IsEstimated()) {
      continue;
    }
    const auto& tracks_in_view = view->TrackIds();
    tracks.insert(tracks_in_view.begin(), tracks_in_view.end());
  }

  return EstimateTracks(tracks);
}

TrackEstimator::Summary TrackEstimator::EstimateTracks(
    const std::unordered_set<TrackId>& track_ids) {
  tracks_to_estimate_.clear();
  summary_ = TrackEstimator::Summary();
  num_bad_angles_ = 0;
  num_failed_triangulations_ = 0;
  num_bad_reprojections_ = 0;

  // Get all unestimated track ids.
  tracks_to_estimate_.reserve(track_ids.size());
  for (const TrackId track_id : track_ids) {
    Track* track = reconstruction_->MutableTrack(track_id);
    if (!track->IsEstimated()) {
      tracks_to_estimate_.emplace_back(track_id);
    }
  }
  summary_.input_num_estimated_tracks =
      track_ids.size() - tracks_to_estimate_.size();
  summary_.num_triangulation_attempts = tracks_to_estimate_.size();

  // Exit early if there are no tracks to estimate.
  if (tracks_to_estimate_.empty()) {
    return summary_;
  }

  // Estimate tracks in parallel chunks using a lock-free per-track flag array,
  // avoiding per-chunk hash sets and mutex contention.
  const size_t num_tracks = tracks_to_estimate_.size();
  std::vector<uint8_t> estimated(num_tracks, 0);
  const int num_threads = std::max(
      1, std::min(options_.num_threads, static_cast<int>(num_tracks)));
  const size_t step_size = static_cast<size_t>(std::max(
      1,
      std::min(options_.multithreaded_step_size,
               static_cast<int>(num_tracks) / num_threads)));
  const size_t num_chunks = (num_tracks + step_size - 1) / step_size;

  ParallelFor(num_threads, num_chunks, [&](const size_t chunk) {
    const size_t start = chunk * step_size;
    const size_t end = std::min(num_tracks, start + step_size);
    for (size_t i = start; i < end; ++i) {
      if (EstimateTrack(tracks_to_estimate_[i])) {
        estimated[i] = 1;
      }
    }
  });

  size_t num_estimated = 0;
  for (const uint8_t flag : estimated) {
    num_estimated += flag;
  }
  summary_.estimated_tracks.reserve(num_estimated);
  for (size_t i = 0; i < num_tracks; ++i) {
    if (estimated[i]) {
      summary_.estimated_tracks.emplace(tracks_to_estimate_[i]);
    }
  }

  LOG(INFO) << summary_.estimated_tracks.size() << " tracks were estimated of "
            << summary_.num_triangulation_attempts << " possible tracks. "
            << num_bad_angles_
            << " triangulations failed due to bad triangulation angles and "
            << num_bad_reprojections_
            << " triangulations failed with too high reprojection errors.";
  return summary_;
}

void TrackEstimator::EstimateTrackSet(const int start, const int end) {
  std::unordered_set<TrackId> estimated_tracks;
  for (int i = start; i < end; i++) {
    if (EstimateTrack(tracks_to_estimate_[i])) {
      estimated_tracks.emplace(tracks_to_estimate_[i]);
    }
  }

  // Add the estimated tracks to the output summary.
  std::lock_guard<std::mutex> guard(summary_mutex_);
  summary_.estimated_tracks.insert(estimated_tracks.begin(),
                                   estimated_tracks.end());
}

bool TrackEstimator::EstimateTrack(const TrackId track_id) {
  static const int kMinNumObservationsForTriangulation = 2;

  Track* track = reconstruction_->MutableTrack(track_id);
  if (track->IsEstimated()) {
    return true;
  }

  // Gather observations from estimated views without computing projection
  // matrices until needed.
  std::vector<const Camera*> cameras;
  std::vector<const Feature*> features;
  std::vector<Eigen::Vector3d> origins;
  std::vector<Eigen::Matrix3d> rotations;
  std::vector<Eigen::Vector3d> ray_directions;
  GetObservationsFromTrackViews(track_id,
                                *track,
                                *reconstruction_,
                                &cameras,
                                &features,
                                &origins,
                                &rotations,
                                &ray_directions);

  // Check the angle between views before computing projection matrices or
  // triangulating.
  if (cameras.size() < kMinNumObservationsForTriangulation ||
      !SufficientTriangulationAngle(ray_directions,
                                    options_.min_triangulation_angle_degrees)) {
    num_bad_angles_.fetch_add(1, std::memory_order_relaxed);
    return false;
  }

  // Triangulate the track.
  if (options_.triangulation_method == TriangulationMethodType::SVD ||
      options_.triangulation_method ==
          TriangulationMethodType::L2_MINIMIZATION) {
    std::vector<Matrix3x4d> norm_proj_matrices(cameras.size());
    std::vector<Eigen::Vector2d> feature_points(cameras.size());
    for (size_t i = 0; i < cameras.size(); ++i) {
      cameras[i]->GetProjectionMatrix(&norm_proj_matrices[i]);
      feature_points[i] = features[i]->point_;
    }
    const bool triangulated =
        (options_.triangulation_method == TriangulationMethodType::SVD)
            ? TriangulateNViewSVD(
                  norm_proj_matrices, feature_points, track->MutablePoint())
            : TriangulateNView(
                  norm_proj_matrices, feature_points, track->MutablePoint());
    if (!triangulated) {
      num_failed_triangulations_.fetch_add(1, std::memory_order_relaxed);
      return false;
    }
  } else {
    if (!TriangulateMidpoint(origins, ray_directions, track->MutablePoint())) {
      num_failed_triangulations_.fetch_add(1, std::memory_order_relaxed);
      return false;
    }
  }

  // Set the reference view, the reference bearing vector and the inverse depth
  // of the track from the triangulated point.
  if (options_.ba_options.use_inverse_depth_parametrization) {
    if (!reconstruction_->InitializeTrackInverseDepth(track_id)) {
      track->SetEstimated(false);
      return false;
    }
  }

  // Bundle adjust the track.
  if (options_.bundle_adjustment) {
    bool use_fast_ba =
        !options_.ba_options.use_inverse_depth_parametrization &&
        (!options_.ba_options.use_point_priors || !track->HasPositionPrior()) &&
        !options_.ba_options.orthographic_camera &&
        (options_.ba_options.loss_function_type == LossFunctionType::TRIVIAL ||
         options_.ba_options.robust_loss_width > 0.0) &&
        track->Point().allFinite() && std::abs(track->Point()[3]) >= 1e-12;
    if (use_fast_ba) {
      for (const Camera* cam : cameras) {
        if (!IsAnalyticCameraModel(cam->GetCameraIntrinsicsModelType())) {
          use_fast_ba = false;
          break;
        }
      }
    }

    if (use_fast_ba) {
      if (!FastBundleAdjustTrack(options_.ba_options,
                                 cameras,
                                 features,
                                 origins,
                                 rotations,
                                 track->MutablePoint())) {
        return false;
      }
    } else {
      track->SetEstimated(true);
      const BundleAdjustmentSummary summary =
          BundleAdjustTrack(options_.ba_options, track_id, reconstruction_);
      track->SetEstimated(false);
      if (options_.ba_options.use_inverse_depth_parametrization) {
        if (track->InverseDepth() <= 0.0) {
          track->SetEstimated(false);
          return false;
        }
      }
      if (!summary.success) {
        return false;
      }
    }
  }

  // Ensure the reprojection errors are acceptable.
  const double sq_max_reprojection_error_pixels =
      options_.max_acceptable_reprojection_error_pixels *
      options_.max_acceptable_reprojection_error_pixels;

  if (!AcceptableReprojectionError(track->Point(),
                                   cameras,
                                   features,
                                   origins,
                                   rotations,
                                   sq_max_reprojection_error_pixels)) {
    num_bad_reprojections_.fetch_add(1, std::memory_order_relaxed);
    return false;
  }

  track->SetEstimated(true);

  return true;
}

}  // namespace theia
