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

#include "theia/sfm/global_reconstruction_estimator.h"

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <iostream>
#include <cmath>
#include <memory>
#include <sstream>  // NOLINT

#include "theia/math/rotation_utils.h"
#include "theia/math/util.h"
#include "theia/sfm/bundle_adjustment/bundle_adjustment.h"
#include "theia/sfm/estimate_track.h"
#include "theia/sfm/extract_maximally_parallel_rigid_subgraph.h"
#include "theia/sfm/filter_view_graph_cycles_by_rotation.h"
#include "theia/sfm/filter_view_graph_by_relative_inliers.h"
#include "theia/sfm/filter_view_pairs_from_orientation.h"
#include "theia/sfm/filter_view_pairs_from_relative_translation.h"
#include "theia/sfm/global_pose_estimation/LiGT_position_estimator.h"
#include "theia/sfm/global_pose_estimation/glomap_position_estimator.h"
#include "theia/sfm/global_pose_estimation/hybrid_rotation_estimator.h"
#include "theia/sfm/global_pose_estimation/lagrange_dual_rotation_estimator.h"
#include "theia/sfm/global_pose_estimation/least_unsquared_deviation_position_estimator.h"
#include "theia/sfm/global_pose_estimation/linear_position_estimator.h"
#include "theia/sfm/global_pose_estimation/linear_rotation_estimator.h"
#include "theia/sfm/global_pose_estimation/nonlinear_position_estimator.h"
#include "theia/sfm/global_pose_estimation/nonlinear_rotation_estimator.h"
#include "theia/sfm/global_pose_estimation/position_estimator.h"
#include "theia/sfm/global_pose_estimation/robust_rotation_estimator.h"
#include "theia/sfm/global_pose_estimation/rotation_only_refiner.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/reconstruction_estimator_options.h"
#include "theia/sfm/reconstruction_estimator_utils.h"
#include "theia/sfm/select_good_tracks_for_bundle_adjustment.h"
#include "theia/sfm/set_camera_intrinsics_from_priors.h"
#include "theia/sfm/set_outlier_tracks_to_unestimated.h"
#include "theia/sfm/twoview_info.h"
#include "theia/sfm/view_graph/is_view_graph_parallel_rigid.h"
#include "theia/sfm/view_graph/orientations_from_maximum_spanning_tree.h"
#include "theia/sfm/view_graph/remove_disconnected_view_pairs.h"
#include "theia/sfm/view_graph/view_graph.h"
#include "theia/solvers/sample_consensus_estimator.h"
#include "theia/util/map_util.h"
#include "theia/util/random.h"
#include "theia/util/timer.h"

namespace theia {

using Eigen::Vector3d;

namespace {

// All times are given in seconds.
struct GlobalReconstructionEstimatorTimings {
  double initial_view_graph_filtering_time = 0.0;
  double camera_intrinsics_calibration_time = 0.0;
  double rotation_estimation_time = 0.0;
  double rotation_filtering_time = 0.0;
  double rotation_refinement_time = 0.0;
  double relative_translation_optimization_time = 0.0;
  double relative_translation_filtering_time = 0.0;
  double position_estimation_time = 0.0;
};

FilterViewPairsFromRelativeTranslationOptions
SetRelativeTranslationFilterintheiaions(
    const ReconstructionEstimatorOptions& options) {
  FilterViewPairsFromRelativeTranslationOptions fvpfrt_options;
  fvpfrt_options.num_threads = options.num_threads;
  fvpfrt_options.num_iterations = options.translation_filtering_num_iterations;
  fvpfrt_options.translation_projection_tolerance =
      options.translation_filtering_projection_tolerance;
  return fvpfrt_options;
}

void SetUnderconstrainedAsUnestimated(Reconstruction* reconstruction) {
  int num_underconstrained_views = -1;
  int num_underconstrained_tracks = -1;
  while (num_underconstrained_views != 0 && num_underconstrained_tracks != 0) {
    num_underconstrained_views =
        SetUnderconstrainedViewsToUnestimated(reconstruction);
    num_underconstrained_tracks =
        SetUnderconstrainedTracksToUnestimated(reconstruction);
  }
}

// Whether at least three views have translation directions which are all nearly
// parallel, e.g. cameras on a line. Such directions leave the spacing of the
// cameras free although the view graph may be parallel rigid, which only holds
// for positions in general configuration.
bool HasOnlyParallelTranslationDirections(
    const std::unordered_map<ViewIdPair, TwoViewInfo>& view_pairs,
    const std::unordered_map<ViewId, Vector3d>& orientations) {
  // The root mean square angle to the common axis below which the directions
  // count as parallel: of the order of the error of an estimated relative
  // translation direction, so smaller angles do not tell the spacing.
  static const double kMaxRmsAngleDegrees = 3.0;
  std::unordered_set<ViewId> views;
  Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
  for (const auto& [view_ids, info] : view_pairs) {
    Eigen::Matrix3d rotation;
    AngleAxisToRotationMatrix(
        FindOrDie(orientations, view_ids.first).data(), rotation.data());
    const Vector3d direction =
        (rotation.transpose() * info.position_2).normalized();
    scatter += direction * direction.transpose();
    views.insert(view_ids.first);
    views.insert(view_ids.second);
  }
  if (views.size() < 3) {
    return false;
  }
  // The largest eigenvalue of the normalized scatter matrix is the mean squared
  // cosine of the angles to the common axis.
  const double mean_squared_cosine =
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(scatter /
                                                     view_pairs.size())
          .eigenvalues()
          .maxCoeff();
  const double max_sine = std::sin(DegToRad(kMaxRmsAngleDegrees));
  return 1.0 - mean_squared_cosine < max_sine * max_sine;
}

}  // namespace

GlobalReconstructionEstimator::GlobalReconstructionEstimator(
    const ReconstructionEstimatorOptions& options) {
  options_ = options;
  translation_filter_options_ =
      SetRelativeTranslationFilterintheiaions(options);
  options_.nonlinear_position_estimator_options.rng = options.rng;
  options_.nonlinear_position_estimator_options.num_threads =
      options_.num_threads;
  options_.linear_triplet_position_estimator_options.num_threads =
      options_.num_threads;
  options_.glomap_position_estimator_options.num_threads =
      options_.num_threads;
  options_.ligt_position_estimator_options.num_threads = options_.num_threads;
  options_.art_position_estimator_options.num_threads = options_.num_threads;
  ransac_params_ = SetRansacParameters(options);
}

// The pipeline for estimating camera poses and structure is as follows:
//   1) Filter potentially bad pairwise geometries by enforcing a loop
//      constaint on rotations that form a triplet.
//   2) Initialize focal lengths.
//   3) Estimate the global rotation for each camera.
//   4) Remove any pairwise geometries where the relative rotation is not
//      consistent with the global rotation.
//   5) Optimize the relative translation given the known rotations.
//   6) Filter potentially bad relative translations.
//   7) Estimate positions.
//   8) Estimate structure.
//   9) Bundle adjustment.
//   10) Retriangulate, and bundle adjust.
//
// After each filtering step we remove any views which are no longer connected
// to the largest connected component in the view graph.
ReconstructionEstimatorSummary GlobalReconstructionEstimator::Estimate(
    ViewGraph* view_graph, Reconstruction* reconstruction) {
  CHECK_NOTNULL(reconstruction);
  reconstruction_ = reconstruction;
  view_graph_ = view_graph;
  orientations_.clear();
  positions_.clear();

  ReconstructionEstimatorSummary summary;
  GlobalReconstructionEstimatorTimings global_estimator_timings;
  Timer total_timer;
  Timer timer;

  // Step 1. Filter the initial view graph and remove any bad two view
  // geometries.
  LOG(INFO) << "Filtering the intial view graph.";
  timer.Reset();
  if (!FilterInitialViewGraph()) {
    LOG(INFO) << "Insufficient view pairs to perform estimation.";
    return summary;
  }
  global_estimator_timings.initial_view_graph_filtering_time =
      timer.ElapsedTimeInSeconds();

  // The global estimator always starts from scratch. Poses and points of an
  // earlier estimate would otherwise abort it or be kept.
  SetReconstructionAsUnestimated(reconstruction_);

  // Step 2. Calibrate any uncalibrated cameras.
  LOG(INFO) << "Calibrating any uncalibrated cameras.";
  timer.Reset();
  CalibrateCameras();
  summary.camera_intrinsics_calibration_time = timer.ElapsedTimeInSeconds();

  // Step 3. Estimate global rotations.
  LOG(INFO) << "Estimating the global rotations of all cameras.";
  timer.Reset();
  if (!EstimateGlobalRotations()) {
    LOG(WARNING) << "Rotation estimation failed!";
    summary.success = false;
    return summary;
  }
  global_estimator_timings.rotation_estimation_time =
      timer.ElapsedTimeInSeconds();

  // Step 4. Filter bad rotations.
  LOG(INFO) << "Filtering any bad rotation estimations.";
  timer.Reset();
  FilterRotations();
  global_estimator_timings.rotation_filtering_time =
      timer.ElapsedTimeInSeconds();

  // Step 4b. Refine the rotations with the rotation-only reprojection error
  // (MORE). On failure the unrefined rotations are kept.
  if (options_.refine_rotations_with_rotation_only_error) {
    LOG(INFO) << "Refining the rotations with the rotation-only error (MORE).";
    timer.Reset();
    RotationOnlyRefinerOptions refiner_options =
        options_.rotation_only_refiner_options;
    refiner_options.num_threads = options_.num_threads;
    const bool refined = RefineRotationsWithRotationOnlyError(
        refiner_options, *reconstruction_, view_graph_->GetAllEdges(),
        &orientations_);
    global_estimator_timings.rotation_refinement_time =
        timer.ElapsedTimeInSeconds();
    if (refined) {
      LOG(INFO) << "Rotation refinement (MORE) finished in "
                << global_estimator_timings.rotation_refinement_time
                << " s for " << orientations_.size() << " rotations.";
    } else {
      LOG(WARNING) << "Rotation refinement (MORE) failed after "
                   << global_estimator_timings.rotation_refinement_time
                   << " s; continuing with the unrefined rotations.";
    }
  }

  const bool use_glomap_scale_priors =
      options_.global_position_estimator_type ==
          GlobalPositionEstimatorType::GLOMAP &&
      options_.glomap_position_estimator_options.use_pairwise_scale_priors;
  if (options_.global_position_estimator_type ==
          GlobalPositionEstimatorType::LIGT ||
      options_.global_position_estimator_type ==
          GlobalPositionEstimatorType::ART ||
      (options_.global_position_estimator_type ==
           GlobalPositionEstimatorType::GLOMAP &&
       !use_glomap_scale_priors)) {
    LOG(INFO) << "Track-based position estimator selected. Skipping pairwise "
                 "translation estimation and filtering.";
  } else {
    // Step 5. Optimize relative translations.
    LOG(INFO) << "Optimizing the pairwise translation estimations.";
    timer.Reset();
    OptimizePairwiseTranslations();
    global_estimator_timings.relative_translation_optimization_time =
        timer.ElapsedTimeInSeconds();

    // Step 6. Filter bad relative translations.
    LOG(INFO) << "Filtering any bad relative translations.";
    timer.Reset();
    FilterRelativeTranslation();
    global_estimator_timings.relative_translation_filtering_time =
        timer.ElapsedTimeInSeconds();
  }
  // Step 7. Estimate global positions.
  LOG(INFO) << "Estimating the positions of all cameras.";
  timer.Reset();
  if (!EstimatePosition()) {
    LOG(WARNING) << "Position estimation failed!";
    summary.success = false;
    return summary;
  }
  LOG(INFO) << positions_.size()
            << " camera positions were estimated successfully.";
  global_estimator_timings.position_estimation_time =
      timer.ElapsedTimeInSeconds();

  summary.pose_estimation_time =
      global_estimator_timings.rotation_estimation_time +
      global_estimator_timings.rotation_filtering_time +
      global_estimator_timings.rotation_refinement_time +
      global_estimator_timings.relative_translation_optimization_time +
      global_estimator_timings.relative_translation_filtering_time +
      global_estimator_timings.position_estimation_time;

  // Set the poses in the reconstruction object.
  SetReconstructionFromEstimatedPoses(
      orientations_, positions_, reconstruction_);

  // Always triangulate once, then retriangulate and remove outliers depending
  // on the reconstruciton estimator options.
  for (int i = 0; i < options_.num_retriangulation_iterations + 1; i++) {
    // Step 8. Triangulate features.
    LOG(INFO) << "Triangulating all features.";
    timer.Reset();
    EstimateStructure();
    summary.triangulation_time += timer.ElapsedTimeInSeconds();

    SetUnderconstrainedAsUnestimated(reconstruction_);

    // Do a single step of bundle adjustment where only the camera positions and
    // 3D points are refined. This is only done for the very first bundle
    // adjustment iteration.
    if (i == 0 &&
        options_.refine_camera_positions_and_points_after_position_estimation) {
      LOG(INFO) << "Performing partial bundle adjustment to optimize only the "
                   "camera positions and 3d points.";
      timer.Reset();
      BundleAdjustCameraPositionsAndPoints();
      summary.bundle_adjustment_time += timer.ElapsedTimeInSeconds();
    }

    // Step 9. Bundle Adjustment.
    LOG(INFO) << "Performing bundle adjustment.";
    timer.Reset();
    if (!BundleAdjustment()) {
      summary.success = false;
      LOG(WARNING) << "Bundle adjustment failed!";
      return summary;
    }
    summary.bundle_adjustment_time += timer.ElapsedTimeInSeconds();

    int num_points_removed =
        SetOutlierTracksToUnestimated(options_.max_reprojection_error_in_pixels,
                                      options_.min_triangulation_angle_degrees,
                                      reconstruction_,
                                      options_.num_threads);
    LOG(INFO) << num_points_removed << " outlier points were removed.";
  }

  // Set the output parameters.
  GetEstimatedViewsFromReconstruction(*reconstruction_,
                                      &summary.estimated_views);
  GetEstimatedTracksFromReconstruction(*reconstruction_,
                                       &summary.estimated_tracks);
  // Fewer than two views are not a reconstruction.
  summary.success = summary.estimated_views.size() >= 2;
  summary.total_time = total_timer.ElapsedTimeInSeconds();

  // Output some timing statistics.
  std::ostringstream string_stream;
  string_stream
      << "Global Reconstruction Estimator timings:"
      << "\n\tInitial view graph filtering time = "
      << global_estimator_timings.initial_view_graph_filtering_time
      << "\n\tCamera intrinsic calibration time = "
      << summary.camera_intrinsics_calibration_time
      << "\n\tRotation estimation time = "
      << global_estimator_timings.rotation_estimation_time
      << "\n\tRotation filtering time = "
      << global_estimator_timings.rotation_filtering_time
      << "\n\tRotation refinement time = "
      << global_estimator_timings.rotation_refinement_time
      << "\n\tRelative translation optimization time = "
      << global_estimator_timings.relative_translation_optimization_time
      << "\n\tRelative translation filtering time = "
      << global_estimator_timings.relative_translation_filtering_time
      << "\n\tPosition estimation time = "
      << global_estimator_timings.position_estimation_time;
  summary.message = string_stream.str();

  return summary;
}

bool GlobalReconstructionEstimator::FilterInitialViewGraph() {
  FilterViewGraphForEstimation(
      options_.view_graph_min_relative_inliers,
      options_.view_graph_max_cycle_rotation_error_degrees, view_graph_,
      reconstruction_);
  // Remove any view pairs that do not have a sufficient number of inliers, and
  // the track observations that only they supported.
  FilterViewGraphByNumInliers(
      options_.min_num_two_view_inliers, view_graph_, reconstruction_);

  // Only reconstruct the largest connected component.
  RemoveDisconnectedViewPairs(view_graph_);
  return view_graph_->NumEdges() >= 1;
}

void GlobalReconstructionEstimator::CalibrateCameras() {
  SetCameraIntrinsicsFromPriors(reconstruction_);
}

bool GlobalReconstructionEstimator::EstimateGlobalRotations() {
  const auto& view_pairs = view_graph_->GetAllEdges();

  // Choose the global rotation estimation type.
  std::unique_ptr<RotationEstimator> rotation_estimator;
  switch (options_.global_rotation_estimator_type) {
    case GlobalRotationEstimatorType::ROBUST_L1L2: {
      // Initialize the orientation estimations by walking along the maximum
      // spanning tree.
      OrientationsFromMaximumSpanningTree(*view_graph_, &orientations_);
      RobustRotationEstimator::Options robust_rotation_estimator_options;
      rotation_estimator.reset(
          new RobustRotationEstimator(robust_rotation_estimator_options));
      break;
    }
    case GlobalRotationEstimatorType::NONLINEAR: {
      // Initialize the orientation estimations by walking along the maximum
      // spanning tree.
      OrientationsFromMaximumSpanningTree(*view_graph_, &orientations_);
      rotation_estimator.reset(new NonlinearRotationEstimator());
      break;
    }
    case GlobalRotationEstimatorType::LINEAR: {
      // Set the constructor variable to true to weigh each term by the inlier
      // count.
      rotation_estimator.reset(new LinearRotationEstimator());
      break;
    }
    case GlobalRotationEstimatorType::LAGRANGE_DUAL: {
      OrientationsFromMaximumSpanningTree(*view_graph_, &orientations_);
      rotation_estimator.reset(new LagrangeDualRotationEstimator());
      break;
    }
    case GlobalRotationEstimatorType::HYBRID: {
      OrientationsFromMaximumSpanningTree(*view_graph_, &orientations_);
      rotation_estimator.reset(new HybridRotationEstimator());
      break;
    }
    default: {
      LOG(FATAL) << "Invalid type of global rotation estimation chosen.";
      break;
    }
  }

  return rotation_estimator->EstimateRotations(view_pairs, &orientations_);
}

void GlobalReconstructionEstimator::FilterRotations() {
  // Filter view pairs based on the relative rotation and the estimated global
  // orientations.
  FilterViewPairsFromOrientation(
      orientations_,
      options_.rotation_filtering_max_difference_degrees,
      view_graph_);
  // Remove any disconnected views from the estimation.
  const std::unordered_set<ViewId> removed_views =
      RemoveDisconnectedViewPairs(view_graph_);
  for (const ViewId removed_view : removed_views) {
    orientations_.erase(removed_view);
  }
}

void GlobalReconstructionEstimator::OptimizePairwiseTranslations() {
  if (options_.refine_relative_translations_after_rotation_estimation) {
    RefineRelativeTranslationsWithKnownRotations(
        *reconstruction_, orientations_, options_.num_threads, view_graph_);
  }
}

void GlobalReconstructionEstimator::FilterRelativeTranslation() {
  if (options_.extract_maximal_rigid_subgraph) {
    LOG(INFO) << "Extracting maximal rigid component of viewing graph to "
                 "determine which cameras are well-constrained for position "
                 "estimation.";
    ExtractMaximallyParallelRigidSubgraph(orientations_, view_graph_);
  }

  // Filter potentially bad relative translations.
  if (options_.filter_relative_translations_with_1dsfm) {
    LOG(INFO) << "Filtering relative translations with 1DSfM filter.";
    FilterViewPairsFromRelativeTranslation(
        translation_filter_options_, orientations_, view_graph_);
  }
  // Remove any disconnected views from the estimation.
  const std::unordered_set<ViewId> removed_views =
      RemoveDisconnectedViewPairs(view_graph_);
  for (const ViewId removed_view : removed_views) {
    orientations_.erase(removed_view);
  }
}

bool GlobalReconstructionEstimator::EstimatePosition() {
  // Estimate position.
  const auto& view_pairs = view_graph_->GetAllEdges();
  std::unique_ptr<PositionEstimator> position_estimator;

  // Choose the global position estimation type.
  switch (options_.global_position_estimator_type) {
    case GlobalPositionEstimatorType::LEAST_UNSQUARED_DEVIATION: {
      position_estimator.reset(new LeastUnsquaredDeviationPositionEstimator(
          options_.least_unsquared_deviation_position_estimator_options));
      break;
    }
    case GlobalPositionEstimatorType::NONLINEAR: {
      position_estimator.reset(new NonlinearPositionEstimator(
          options_.nonlinear_position_estimator_options, *reconstruction_));
      break;
    }
    case GlobalPositionEstimatorType::LINEAR_TRIPLET: {
      position_estimator.reset(new LinearPositionEstimator(
          options_.linear_triplet_position_estimator_options,
          *reconstruction_));
      break;
    }
    case GlobalPositionEstimatorType::LIGT: {
      position_estimator.reset(new LiGTPositionEstimator(
          options_.ligt_position_estimator_options, *reconstruction_));
      break;
    }
    case GlobalPositionEstimatorType::ART: {
      position_estimator.reset(new ARTPositionEstimator(
          options_.art_position_estimator_options, *reconstruction_));
      break;
    }
    case GlobalPositionEstimatorType::GLOMAP: {
      position_estimator.reset(new GlomapPositionEstimator(
          options_.glomap_position_estimator_options, reconstruction_));
      break;
    }
    default: {
      LOG(FATAL) << "Invalid type of global position estimation chosen.";
      break;
    }
  }

  // Directions alone cannot determine the positions of a view graph which is
  // not parallel rigid; the tracks can.
  const GlobalPositionEstimatorType type =
      options_.global_position_estimator_type;
  const bool directions_only =
      (type == GlobalPositionEstimatorType::LEAST_UNSQUARED_DEVIATION &&
       !options_.least_unsquared_deviation_position_estimator_options
            .use_scale_estimates) ||
      type == GlobalPositionEstimatorType::NONLINEAR;
  if (options_.use_tracks_for_non_rigid_view_graph && directions_only &&
      EstimatePositionsOfNonRigidViewGraph()) {
    return true;
  }

  return position_estimator->EstimatePositions(
      view_pairs, orientations_, &positions_);
}

bool GlobalReconstructionEstimator::EstimatePositionsOfNonRigidViewGraph() {
  // A view with a single view pair is never determined by the directions, but it
  // does not affect the other views and bundle adjustment corrects its
  // distance. Only the rest of the view graph is tested.
  const auto& view_pairs = view_graph_->GetAllEdges();
  std::unordered_map<ViewIdPair, TwoViewInfo> core = view_pairs;
  std::unordered_map<ViewId, int> degree;
  size_t num_edges;
  do {
    num_edges = core.size();
    degree.clear();
    for (const auto& view_pair : core) {
      ++degree[view_pair.first.first];
      ++degree[view_pair.first.second];
    }
    for (auto it = core.begin(); it != core.end();) {
      if (degree[it->first.first] < 2 || degree[it->first.second] < 2) {
        it = core.erase(it);
      } else {
        ++it;
      }
    }
  } while (core.size() < num_edges);
  const bool collinear =
      HasOnlyParallelTranslationDirections(view_pairs, orientations_);
  if (!collinear) {
    if (IsViewGraphParallelRigid(core)) {
      return false;
    }
    // ART is expensive on large view graphs and then rarely places every view.
    // A few loose views are not worth it: bundle adjustment corrects them.
    const int num_views = degree.size();
    const int num_loose_views = num_views - NumViewsInLargeRigidSubgraph(core);
    if (num_loose_views <=
        options_.min_loose_view_fraction_for_tracks * num_views) {
      LOG(INFO) << "The view graph is not parallel rigid, but only "
                << num_loose_views << " of " << num_views
                << " views are loose; using the chosen position estimator.";
      return false;
    }
  }

  LOG(INFO) << (collinear ? "All translation directions are nearly parallel."
                          : "The view graph is not parallel rigid.")
            << " Estimating the positions with ART from the tracks.";
  ARTPositionEstimator position_estimator(
      options_.art_position_estimator_options, *reconstruction_);
  std::unordered_map<ViewId, Eigen::Vector3d> positions;
  bool success = position_estimator.EstimatePositions(
      view_pairs, orientations_, &positions);
  // The tracks do not always reach all views either. Views with a single view
  // pair only matter if the directions determine none of the positions.
  for (const auto& view_pair : collinear ? view_pairs : core) {
    success = success && ContainsKey(positions, view_pair.first.first) &&
              ContainsKey(positions, view_pair.first.second);
  }
  if (success) {
    positions_.swap(positions);
  } else {
    LOG(INFO) << "ART could not estimate all positions; using the chosen "
                 "position estimator.";
  }
  return success;
}

void GlobalReconstructionEstimator::EstimateStructure() {
  // Estimate all tracks.
  TrackEstimator::Options triangulation_options;
  triangulation_options.max_acceptable_reprojection_error_pixels =
      options_.triangulation_max_reprojection_error_in_pixels;
  triangulation_options.min_triangulation_angle_degrees =
      options_.min_triangulation_angle_degrees;
  triangulation_options.bundle_adjustment = options_.bundle_adjust_tracks;
  triangulation_options.ba_options = SetBundleAdjustmentOptions(options_, 0);
  triangulation_options.ba_options.num_threads = 1;
  triangulation_options.ba_options.dense_linear_algebra_library_type =
      theia::opt::EIGEN;
  triangulation_options.ba_options.linear_solver_type = theia::opt::DENSE_QR;
  triangulation_options.ba_options.verbose = false;
  triangulation_options.num_threads = options_.num_threads;
  triangulation_options.triangulation_method = options_.triangulation_method;
  TrackEstimator track_estimator(triangulation_options, reconstruction_);
  const TrackEstimator::Summary summary = track_estimator.EstimateAllTracks();
}

bool GlobalReconstructionEstimator::BundleAdjustment() {
  // Bundle adjustment.
  bundle_adjustment_options_ =
      SetBundleAdjustmentOptions(options_, positions_.size());

  // If desired, select good tracks to optimize for BA. This dramatically
  // reduces the number of parameters in bundle adjustment, and does a decent
  // job of filtering tracks with outliers that may slow down the nonlinear
  // optimization.
  std::unordered_set<TrackId> tracks_to_optimize;
  if (options_.subsample_tracks_for_bundle_adjustment &&
      SelectGoodTracksForBundleAdjustment(
          *reconstruction_,
          options_.track_subset_selection_long_track_length_threshold,
          options_.track_selection_image_grid_cell_size_pixels,
          options_.min_num_optimized_tracks_per_view,
          &tracks_to_optimize)) {
    // Set all tracks that were not chosen for BA to be unestimated so that they
    // do not affect the bundle adjustment optimization.
    const auto& view_ids = reconstruction_->ViewIds();
    SetTracksInViewsToUnestimated(
        view_ids, tracks_to_optimize, reconstruction_);
  } else {
    GetEstimatedTracksFromReconstruction(*reconstruction_, &tracks_to_optimize);
  }
  LOG(INFO) << "Selected " << tracks_to_optimize.size()
            << " tracks to optimize.";

  std::unordered_set<ViewId> views_to_optimize;
  GetEstimatedViewsFromReconstruction(*reconstruction_, &views_to_optimize);
  const auto& bundle_adjustment_summary =
      BundleAdjustPartialReconstruction(bundle_adjustment_options_,
                                        views_to_optimize,
                                        tracks_to_optimize,
                                        reconstruction_);

  return bundle_adjustment_summary.success;
}

bool GlobalReconstructionEstimator::BundleAdjustCameraPositionsAndPoints() {
  bundle_adjustment_options_ =
      SetBundleAdjustmentOptions(options_, positions_.size());
  bundle_adjustment_options_.constant_camera_orientation = true;
  bundle_adjustment_options_.constant_camera_position = false;
  bundle_adjustment_options_.intrinsics_to_optimize =
      OptimizeIntrinsicsType::NONE;
  std::unordered_set<TrackId> tracks_to_optimize;
  // If desired, select good tracks to optimize for BA. This dramatically
  // reduces the number of parameters in bundle adjustment, and does a decent
  // job of filtering tracks with outliers that may slow down the nonlinear
  // optimization.
  if (!options_.subsample_tracks_for_bundle_adjustment ||
      !SelectGoodTracksForBundleAdjustment(
          *reconstruction_,
          options_.track_subset_selection_long_track_length_threshold,
          options_.track_selection_image_grid_cell_size_pixels,
          options_.min_num_optimized_tracks_per_view,
          &tracks_to_optimize)) {
    GetEstimatedTracksFromReconstruction(*reconstruction_, &tracks_to_optimize);
  }
  LOG(INFO) << "Selected " << tracks_to_optimize.size()
            << " tracks to optimize.";

  std::unordered_set<ViewId> views_to_optimize;
  GetEstimatedViewsFromReconstruction(*reconstruction_, &views_to_optimize);

  const auto& bundle_adjustment_summary =
      BundleAdjustPartialReconstruction(bundle_adjustment_options_,
                                        views_to_optimize,
                                        tracks_to_optimize,
                                        reconstruction_);
  return bundle_adjustment_summary.success;
}

}  // namespace theia
