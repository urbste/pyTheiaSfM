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

#include "theia/sfm/init_free/parallel_for.h"
#include "theia/sfm/bundle_adjustment/bundle_adjustment.h"

#include <glog/logging.h>
#include <cmath>
#include <vector>
#include <unordered_set>

#include "theia/sfm/bundle_adjustment/bundle_adjuster.h"
#include "theia/sfm/bundle_adjustment/fast_bundle_adjuster.h"
#include "theia/sfm/bundle_adjustment/fast_rig_bundle_adjuster.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/types.h"

namespace theia {


namespace {

// Writes the 3D points of the given tracks from their inverse depth
// parametrization: X = c_ref + R_ref^T * bearing / inverse_depth. Only used for
// tracks that were part of the optimization, so stale inverse depths never
// overwrite a valid point.
void UpdateHomogeneousPoint(
  const std::vector<theia::TrackId>& track_ids,
  theia::Reconstruction& recon) {
  for (const auto& track_id : track_ids) {
    theia::Track* mutable_track = recon.MutableTrack(track_id);
    if (mutable_track == nullptr || !mutable_track->IsEstimated()) {
      continue;
    }

    const theia::View* ref_view = recon.View(mutable_track->ReferenceViewId());
    if (ref_view == nullptr) {
      continue;
    }
    const theia::Camera& ref_cam = ref_view->Camera();
    const double inverse_depth = mutable_track->InverseDepth();
    if (!std::isfinite(inverse_depth) || inverse_depth < 0.0 ||
        !mutable_track->ReferenceBearingVector().allFinite()) {
      continue;
    }

    const Eigen::Matrix3d R_c_w = ref_cam.GetOrientationAsRotationMatrix();
    const Eigen::Vector3d bearing = mutable_track->ReferenceBearingVector();
    if (inverse_depth > 1e-12) {
      const Eigen::Vector3d p_world =
          R_c_w.transpose() * (bearing / inverse_depth) + ref_cam.GetPosition();
      *mutable_track->MutablePoint() = p_world.homogeneous();
    } else {
      // Point at infinity.
      *mutable_track->MutablePoint() << R_c_w.transpose() * bearing, 0.0;
    }
  }
}

// Refreshes the reference bearing vector and the inverse depth from the 3D
// points. Tracks that can not be represented keep their previous values.
// The tracks must be distinct: each one is written by one thread only.
void UpdateInverseDepth(
  const std::vector<theia::TrackId>& track_ids,
  theia::Reconstruction& recon,
  const int num_threads = 1) {
  ParallelFor(
      std::max(1, num_threads), static_cast<int>(track_ids.size()), 1024,
      [&](const int begin, const int end, const int) {
        for (int i = begin; i < end; ++i) {
          const theia::Track* track = recon.Track(track_ids[i]);
          if (track == nullptr || !track->IsEstimated()) {
            continue;
          }
          recon.InitializeTrackInverseDepth(track_ids[i]);
        }
      });
}

// Same as UpdateInverseDepth for all tracks whose reference view is one of the
// given views.
void UpdateInverseDepthViews(
  const std::vector<ViewId>& view_ids,
  theia::Reconstruction& recon) {
  std::vector<TrackId> track_ids;
  for (const auto& view_id : view_ids) {
    const theia::View* view = recon.View(view_id);
    if (view == nullptr) {
      continue;
    }
    for (const auto& track_id : view->TrackIds()) {
      const theia::Track* track = recon.Track(track_id);
      if (track != nullptr && track->ReferenceViewId() == view_id) {
        track_ids.push_back(track_id);
      }
    }
  }
  UpdateInverseDepth(track_ids, recon);
}

std::vector<TrackId> OptimizedTrackIdVector(const BundleAdjuster& adjuster) {
  const auto& ids = adjuster.OptimizedTrackIds();
  return std::vector<TrackId>(ids.begin(), ids.end());
}

}  // namespace

// Bundle adjust the specified views and tracks.
BundleAdjustmentSummary BundleAdjustPartialReconstruction(
    const BundleAdjustmentOptions& options,
    const std::unordered_set<ViewId>& view_ids,
    const std::unordered_set<TrackId>& track_ids,
    Reconstruction* reconstruction) {
  CHECK_NOTNULL(reconstruction);

  if (options.backend != BundleAdjustmentBackend::GENERAL) {
    BundleAdjustmentSummary fast_summary;
    const std::unordered_set<ViewId> empty_const_views;
    const std::unordered_set<TrackId> empty_const_tracks;
    const std::vector<RelativePoseConstraint> empty_rel;
    if (TryFastBundleAdjust(options, view_ids, empty_const_views, track_ids,
                            empty_const_tracks, empty_rel, reconstruction,
                            &fast_summary)) {
      const std::vector<TrackId> tracks(track_ids.begin(), track_ids.end());
      UpdateInverseDepth(tracks, *reconstruction, options.num_threads);
      return fast_summary;
    }
  }

  BundleAdjuster bundle_adjuster(options, reconstruction);
  if (options.use_inverse_depth_parametrization) {
    // Only the requested views are optimized; all other observing views stay
    // constant (same semantics as the XYZ parametrization).
    for (const TrackId track_id : track_ids) {
      bundle_adjuster.AddInvTrack(track_id, false, &view_ids);
    }
    bundle_adjuster.AddViewPriors();
  } else {
    for (const ViewId view_id : view_ids) {
      bundle_adjuster.AddView(view_id);
    }
    for (const TrackId track_id : track_ids) {
      bundle_adjuster.AddTrack(track_id);
    }
  }
  BundleAdjustmentSummary summary = bundle_adjuster.Optimize();

  const std::vector<TrackId> tracks(track_ids.begin(), track_ids.end());
  if (options.use_inverse_depth_parametrization) {
    UpdateHomogeneousPoint(OptimizedTrackIdVector(bundle_adjuster),
                           *reconstruction);
  } else {
    UpdateInverseDepth(tracks, *reconstruction, options.num_threads);
  }

  return summary;
}

namespace {

void SetupPartialViewsConstantBundleAdjuster(
    const BundleAdjustmentOptions& options,
    const std::vector<ViewId>& var_view_ids,
    const std::vector<ViewId>& const_view_ids,
    Reconstruction* reconstruction,
    BundleAdjuster* bundle_adjuster);

}  // namespace

// Bundle adjust the specified views.
BundleAdjustmentSummary
BundleAdjustPartialViewsConstant(const BundleAdjustmentOptions &options,
                                 const std::vector<ViewId> &var_view_ids,
                                 const std::vector<ViewId> &const_view_ids,
                                 Reconstruction *reconstruction) {
  CHECK_NOTNULL(reconstruction);

  if (options.backend != BundleAdjustmentBackend::GENERAL) {
    BundleAdjustmentSummary fast_summary;
    const std::unordered_set<ViewId> var_set(var_view_ids.begin(),
                                             var_view_ids.end());
    const std::unordered_set<ViewId> const_set(const_view_ids.begin(),
                                               const_view_ids.end());
    const auto& all_tids = reconstruction->TrackIds();
    const std::unordered_set<TrackId> track_set(all_tids.begin(),
                                                all_tids.end());
    const std::unordered_set<TrackId> empty_const_tracks;
    const std::vector<RelativePoseConstraint> empty_rel;
    if (TryFastBundleAdjust(options, var_set, const_set, track_set,
                            empty_const_tracks, empty_rel, reconstruction,
                            &fast_summary)) {
      UpdateInverseDepth(all_tids, *reconstruction);
      return fast_summary;
    }
  }

  BundleAdjuster bundle_adjuster(options, reconstruction);
  
  BundleAdjustmentSummary summary;
  SetupPartialViewsConstantBundleAdjuster(
      options, var_view_ids, const_view_ids, reconstruction, &bundle_adjuster);
  summary = bundle_adjuster.Optimize();

  if (options.use_inverse_depth_parametrization) {
    UpdateHomogeneousPoint(OptimizedTrackIdVector(bundle_adjuster),
                           *reconstruction);
  } else {
    UpdateInverseDepth(reconstruction->TrackIds(), *reconstruction);
  }

  return summary;
}

// Bundle adjust all estimated views and tracks while holding the specified
// tracks constant. AddView() adds every camera with all its reprojection
// residuals and marks the observed tracks constant; AddTrack() then promotes a
// track to a variable. By skipping AddTrack() for the constant tracks those
// points stay fixed and act as control points pinning the cameras into their
// coordinate frame through reprojection.
BundleAdjustmentSummary BundleAdjustReconstructionWithConstantTracks(
    const BundleAdjustmentOptions& options,
    const std::unordered_set<TrackId>& constant_track_ids,
    Reconstruction* reconstruction) {
  CHECK_NOTNULL(reconstruction);

  const auto& view_ids = reconstruction->ViewIds();
  const auto& track_ids = reconstruction->TrackIds();

  // The constant tracks act as fixed control points. With the inverse depth
  // parametrization a point is anchored to its reference camera and would move
  // with it, so this entry point always optimizes XYZ points.
  BundleAdjustmentOptions ba_options = options;
  ba_options.use_inverse_depth_parametrization = false;

  if (ba_options.backend != BundleAdjustmentBackend::GENERAL) {
    BundleAdjustmentSummary fast_summary;
    const std::unordered_set<ViewId> var_views(view_ids.begin(),
                                               view_ids.end());
    const std::unordered_set<ViewId> empty_const_views;
    std::unordered_set<TrackId> var_tracks;
    var_tracks.reserve(track_ids.size());
    for (const TrackId tid : track_ids) {
      if (constant_track_ids.count(tid) == 0) var_tracks.insert(tid);
    }
    const std::vector<RelativePoseConstraint> empty_rel;
    if (TryFastBundleAdjust(ba_options, var_views, empty_const_views,
                            var_tracks, constant_track_ids, empty_rel,
                            reconstruction, &fast_summary)) {
      UpdateInverseDepth(track_ids, *reconstruction);
      return fast_summary;
    }
  }

  BundleAdjuster bundle_adjuster(ba_options, reconstruction);
  for (const ViewId view_id : view_ids) {
    const View* view = reconstruction->View(view_id);
    if (view != nullptr && view->IsEstimated()) {
      bundle_adjuster.AddView(view_id);
    }
  }
  for (const TrackId track_id : track_ids) {
    if (constant_track_ids.count(track_id) != 0) {
      continue;
    }
    // Skip tracks that were not (re)triangulated; adding an unestimated track
    // injects an uninitialized 3D point and breaks the solve.
    const Track* track = reconstruction->Track(track_id);
    if (track != nullptr && track->IsEstimated()) {
      bundle_adjuster.AddTrack(track_id);
    }
  }

  BundleAdjustmentSummary summary = bundle_adjuster.Optimize();

  UpdateInverseDepth(track_ids, *reconstruction);

  return summary;
}

namespace {

void AddRelativePoseConstraintsToBundleAdjuster(
    BundleAdjuster* bundle_adjuster,
    const std::vector<RelativePoseConstraint>& relative_pose_constraints,
    const Reconstruction* reconstruction) {
  CHECK_NOTNULL(bundle_adjuster);
  CHECK_NOTNULL(reconstruction);
  for (const RelativePoseConstraint& edge : relative_pose_constraints) {
    const View* view_i = reconstruction->View(edge.view_id_i);
    const View* view_j = reconstruction->View(edge.view_id_j);
    if (view_i == nullptr || view_j == nullptr || !view_i->IsEstimated() ||
        !view_j->IsEstimated()) {
      continue;
    }
    if (edge.scale_invariant_translation) {
      bundle_adjuster->AddScaledRelativePoseConstraint(
          edge.view_id_i,
          edge.view_id_j,
          edge.rotation_sqrt_weight,
          edge.translation_direction_sqrt_weight,
          edge.translation_magnitude_sqrt_weight);
    } else {
      Matrix6d sqrt_information = Matrix6d::Zero();
      // Sophus SE3 tangent order: [translation(3), rotation(3)].
      sqrt_information.diagonal().head<3>().setConstant(
          edge.translation_sqrt_weight);
      sqrt_information.diagonal().tail<3>().setConstant(
          edge.rotation_sqrt_weight);
      bundle_adjuster->AddRelativePoseConstraint(
          edge.view_id_i, edge.view_id_j, sqrt_information);
    }
  }
}

void SetupPartialViewsConstantBundleAdjuster(
    const BundleAdjustmentOptions& options,
    const std::vector<ViewId>& var_view_ids,
    const std::vector<ViewId>& const_view_ids,
    Reconstruction* reconstruction,
    BundleAdjuster* bundle_adjuster) {
  CHECK_NOTNULL(reconstruction);
  CHECK_NOTNULL(bundle_adjuster);
  if (options.use_inverse_depth_parametrization) {
    // Views that are neither variable nor constant observe the tracks as
    // constant views, like in the XYZ parametrization.
    const std::unordered_set<ViewId> variable_views(var_view_ids.begin(),
                                                    var_view_ids.end());
    for (const TrackId track_id : reconstruction->TrackIds()) {
      const Track* track = reconstruction->Track(track_id);
      if (track != nullptr && track->IsEstimated()) {
        bundle_adjuster->AddInvTrack(track_id, false, &variable_views);
      }
    }
    for (const ViewId view_id : const_view_ids) {
      bundle_adjuster->EnsureViewExtrinsicsInProblem(view_id);
      bundle_adjuster->SetCameraExtrinsicsConstant(view_id);
    }
    bundle_adjuster->AddViewPriors();
  } else {
    for (const ViewId view_id : var_view_ids) {
      bundle_adjuster->AddView(view_id);
    }
    for (const ViewId view_id : const_view_ids) {
      bundle_adjuster->AddView(view_id);
      bundle_adjuster->SetCameraExtrinsicsConstant(view_id);
    }
    for (const TrackId track_id : reconstruction->TrackIds()) {
      bundle_adjuster->AddTrack(track_id);
    }
  }
}

BundleAdjustmentSummary FinalizeBundleAdjustment(
    const BundleAdjustmentOptions& options,
    const std::vector<TrackId>& track_ids,
    Reconstruction* reconstruction,
    BundleAdjuster* bundle_adjuster) {
  BundleAdjustmentSummary summary = bundle_adjuster->Optimize();
  if (options.use_inverse_depth_parametrization) {
    UpdateHomogeneousPoint(OptimizedTrackIdVector(*bundle_adjuster),
                           *reconstruction);
  } else {
    UpdateInverseDepth(track_ids, *reconstruction);
  }
  return summary;
}

}  // namespace

// Full reconstruction BA (cameras + points + priors) plus SE3 relative pose
// edges. AddView()/AddTrack() set up the standard problem (and per-view priors);
// the relative edges are then added between the requested view pairs, snapshot-
// ting the current relative poses as their measurements.
BundleAdjustmentSummary BundleAdjustReconstructionWithRelativePoseEdges(
    const BundleAdjustmentOptions& options,
    const std::vector<RelativePoseConstraint>& relative_pose_constraints,
    Reconstruction* reconstruction) {
  CHECK_NOTNULL(reconstruction);

  const auto& view_ids = reconstruction->ViewIds();
  const auto& track_ids = reconstruction->TrackIds();

  // Relative pose edges couple two camera parameter blocks, which breaks the
  // independent-set requirement for Ceres inner iterations (they assume each
  // group's blocks share no residual). Disable inner iterations when edges are
  // present so the solve does not fail during setup.
  BundleAdjustmentOptions ba_options = options;
  if (!relative_pose_constraints.empty()) {
    ba_options.use_inner_iterations = false;
  }

  if (ba_options.backend != BundleAdjustmentBackend::GENERAL) {
    BundleAdjustmentSummary fast_summary;
    const std::unordered_set<ViewId> var_views(view_ids.begin(),
                                               view_ids.end());
    const std::unordered_set<ViewId> empty_const_views;
    const std::unordered_set<TrackId> var_tracks(track_ids.begin(),
                                                 track_ids.end());
    const std::unordered_set<TrackId> empty_const_tracks;
    if (TryFastBundleAdjust(ba_options, var_views, empty_const_views,
                            var_tracks, empty_const_tracks,
                            relative_pose_constraints, reconstruction,
                            &fast_summary)) {
      UpdateInverseDepth(track_ids, *reconstruction);
      return fast_summary;
    }
  }

  BundleAdjuster bundle_adjuster(ba_options, reconstruction);
  if (ba_options.use_inverse_depth_parametrization) {
    for (const TrackId track_id : track_ids) {
      const Track* track = reconstruction->Track(track_id);
      if (track != nullptr && track->IsEstimated()) {
        bundle_adjuster.AddInvTrack(track_id, false);
      }
    }
    bundle_adjuster.AddViewPriors();
  } else {
    for (const ViewId view_id : view_ids) {
      const View* view = reconstruction->View(view_id);
      if (view != nullptr && view->IsEstimated()) {
        bundle_adjuster.AddView(view_id);
      }
    }
    for (const TrackId track_id : track_ids) {
      const Track* track = reconstruction->Track(track_id);
      if (track != nullptr && track->IsEstimated()) {
        bundle_adjuster.AddTrack(track_id);
      }
    }
  }

  AddRelativePoseConstraintsToBundleAdjuster(
      &bundle_adjuster, relative_pose_constraints, reconstruction);

  return FinalizeBundleAdjustment(
      options, track_ids, reconstruction, &bundle_adjuster);
}

BundleAdjustmentSummary BundleAdjustPartialViewsConstantWithRelativePoseEdges(
    const BundleAdjustmentOptions& options,
    const std::vector<ViewId>& var_view_ids,
    const std::vector<ViewId>& const_view_ids,
    const std::vector<RelativePoseConstraint>& relative_pose_constraints,
    Reconstruction* reconstruction) {
  CHECK_NOTNULL(reconstruction);

  const auto& track_ids = reconstruction->TrackIds();

  BundleAdjustmentOptions ba_options = options;
  if (!relative_pose_constraints.empty()) {
    ba_options.use_inner_iterations = false;
  }

  if (ba_options.backend != BundleAdjustmentBackend::GENERAL) {
    BundleAdjustmentSummary fast_summary;
    const std::unordered_set<ViewId> var_set(var_view_ids.begin(),
                                             var_view_ids.end());
    const std::unordered_set<ViewId> const_set(const_view_ids.begin(),
                                               const_view_ids.end());
    const std::unordered_set<TrackId> var_tracks(track_ids.begin(),
                                                 track_ids.end());
    const std::unordered_set<TrackId> empty_const_tracks;
    if (TryFastBundleAdjust(ba_options, var_set, const_set, var_tracks,
                            empty_const_tracks, relative_pose_constraints,
                            reconstruction, &fast_summary)) {
      UpdateInverseDepth(track_ids, *reconstruction);
      return fast_summary;
    }
  }

  BundleAdjuster bundle_adjuster(ba_options, reconstruction);
  SetupPartialViewsConstantBundleAdjuster(
      ba_options, var_view_ids, const_view_ids, reconstruction, &bundle_adjuster);
  AddRelativePoseConstraintsToBundleAdjuster(
      &bundle_adjuster, relative_pose_constraints, reconstruction);

  return FinalizeBundleAdjustment(
      options, track_ids, reconstruction, &bundle_adjuster);
}

// Bundle adjust the entire reconstruction.
BundleAdjustmentSummary BundleAdjustReconstruction(
    const BundleAdjustmentOptions& options, Reconstruction* reconstruction) {
  const auto& view_ids = reconstruction->ViewIds();
  const auto& track_ids = reconstruction->TrackIds();

  if (options.backend != BundleAdjustmentBackend::GENERAL) {
    BundleAdjustmentSummary fast_summary;
    const std::unordered_set<ViewId> var_views(view_ids.begin(),
                                               view_ids.end());
    const std::unordered_set<ViewId> empty_const_views;
    const std::unordered_set<TrackId> var_tracks(track_ids.begin(),
                                                 track_ids.end());
    const std::unordered_set<TrackId> empty_const_tracks;
    const std::vector<RelativePoseConstraint> empty_rel;
    if (TryFastBundleAdjust(options, var_views, empty_const_views, var_tracks,
                            empty_const_tracks, empty_rel, reconstruction,
                            &fast_summary)) {
      UpdateInverseDepth(track_ids, *reconstruction);
      return fast_summary;
    }
  }

  BundleAdjuster bundle_adjuster(options, reconstruction);
  if (options.use_inverse_depth_parametrization) {
    for (const TrackId track_id : track_ids) {
      bundle_adjuster.AddInvTrack(track_id, false);
    } 
    bundle_adjuster.AddViewPriors();
  } else {
    for (const ViewId view_id : view_ids) {
      bundle_adjuster.AddView(view_id);
    }
    for (const TrackId track_id : track_ids) {
      bundle_adjuster.AddTrack(track_id);
    }
  }

  BundleAdjustmentSummary summary = bundle_adjuster.Optimize();
  
  if (options.use_inverse_depth_parametrization) {
    UpdateHomogeneousPoint(OptimizedTrackIdVector(bundle_adjuster),
                           *reconstruction);
  } else {
    UpdateInverseDepth(reconstruction->TrackIds(), *reconstruction);
  }

  return summary;
}

// Rig-constrained bundle adjustment of the entire reconstruction.
BundleAdjustmentSummary BundleAdjustRigReconstruction(
    const BundleAdjustmentOptions& options, Reconstruction* reconstruction) {
  CHECK_NOTNULL(reconstruction);

  // The rig residual only exists for XYZ points.
  BundleAdjustmentOptions ba_options = options;
  ba_options.use_inverse_depth_parametrization = false;

  const auto& view_ids = reconstruction->ViewIds();
  const auto& track_ids = reconstruction->TrackIds();

  if (ba_options.backend != BundleAdjustmentBackend::GENERAL) {
    BundleAdjustmentSummary fast_summary;
    if (TryFastRigBundleAdjust(ba_options, reconstruction, &fast_summary)) {
      UpdateInverseDepth(track_ids, *reconstruction);
      return fast_summary;
    }
  }

  BundleAdjuster bundle_adjuster(ba_options, reconstruction);
  // Register the rig captures before the views and tracks: member views are
  // then excluded from AddView() and attached to the capture poses by AddTrack().
  for (const CaptureId capture_id : reconstruction->CaptureIds()) {
    bundle_adjuster.AddRigCapture(capture_id);
  }
  for (const ViewId view_id : view_ids) {
    if (!bundle_adjuster.IsViewInRigCapture(view_id)) {
      bundle_adjuster.AddView(view_id);
    }
  }
  for (const TrackId track_id : track_ids) {
    bundle_adjuster.AddTrack(track_id);
  }

  BundleAdjustmentSummary summary = bundle_adjuster.Optimize();

  bundle_adjuster.UpdateRigCapturePoses();
  UpdateInverseDepth(track_ids, *reconstruction);

  return summary;
}

// Bundle adjust a single view.
BundleAdjustmentSummary BundleAdjustView(const BundleAdjustmentOptions& options,
                                         const ViewId view_id,
                                         Reconstruction* reconstruction) {
  BundleAdjustmentOptions ba_options = options;
  ba_options.linear_solver_type = theia::opt::DENSE_QR;
  ba_options.use_inner_iterations = false;
  ba_options.use_inverse_depth_parametrization = false;

  BundleAdjuster bundle_adjuster(ba_options, reconstruction);
  bundle_adjuster.AddView(view_id);

  BundleAdjustmentSummary summary = bundle_adjuster.Optimize();

  UpdateInverseDepthViews({view_id}, *reconstruction);

  return summary;
}

// Bundle adjust views.
BundleAdjustmentSummary BundleAdjustViews(
    const BundleAdjustmentOptions& options,
    const std::vector<ViewId>& view_ids_to_optimize,
    Reconstruction* reconstruction) {
  BundleAdjustmentOptions ba_options = options;
  ba_options.linear_solver_type = theia::opt::DENSE_QR;
  ba_options.use_inner_iterations = false;
  ba_options.use_inverse_depth_parametrization = false;

  BundleAdjuster bundle_adjuster(ba_options, reconstruction);
  for (const auto& view_id : view_ids_to_optimize) {
    bundle_adjuster.AddView(view_id);
  }

  BundleAdjustmentSummary summary = bundle_adjuster.Optimize();

  UpdateInverseDepthViews(view_ids_to_optimize, *reconstruction);

  return summary;
}

// Bundle adjust a single track.
BundleAdjustmentSummary BundleAdjustTrack(
    const BundleAdjustmentOptions& options,
    const TrackId track_id,
    Reconstruction* reconstruction) {
  BundleAdjustmentOptions ba_options = options;
  ba_options.linear_solver_type = theia::opt::DENSE_QR;
  ba_options.use_inner_iterations = false;

  BundleAdjuster bundle_adjuster(ba_options, reconstruction);
  if (options.use_inverse_depth_parametrization) {
    bundle_adjuster.AddInvTrack(track_id, true);
  } else {
    bundle_adjuster.AddTrack(track_id);
  }

  BundleAdjustmentSummary summary = bundle_adjuster.Optimize();
  
  if (options.use_inverse_depth_parametrization) {
    UpdateHomogeneousPoint(OptimizedTrackIdVector(bundle_adjuster),
                           *reconstruction);
  } else {
    UpdateInverseDepth({track_id}, *reconstruction);
  }

  return summary;
}

// Bundle adjust a single track.
BundleAdjustmentSummary BundleAdjustTrack(
    const BundleAdjustmentOptions& options,
    const TrackId track_id,
    Reconstruction* reconstruction,
    Matrix3d* empirical_covariance_matrix,
    double* empirical_variance_factor) {
  BundleAdjustmentOptions ba_options = options;
  ba_options.linear_solver_type = theia::opt::DENSE_QR;
  ba_options.use_inner_iterations = false;
  ba_options.use_homogeneous_point_parametrization = true;
  ba_options.use_inverse_depth_parametrization = false;

  BundleAdjuster bundle_adjuster(ba_options, reconstruction);
  bundle_adjuster.AddTrack(track_id);

  BundleAdjustmentSummary summary = bundle_adjuster.Optimize();
  if (!summary.success) {
    *empirical_covariance_matrix = Matrix3d::Identity();
  } else {
    if (!bundle_adjuster.GetCovarianceForTrack(track_id,
                                               empirical_covariance_matrix)) {
      summary.success = false;
      *empirical_variance_factor = 1.0;
    } else {
      // now get redundancy
      const double redundancy =
          reconstruction->Track(track_id)->NumViews() * 2 - 3;
      *empirical_variance_factor = (2.0 * summary.final_cost) / redundancy;
      *empirical_covariance_matrix *= *empirical_variance_factor;
    }
  }

  // This overload always optimizes XYZ points (the covariance is defined on the
  // homogeneous point), so only the inverse depths need to be refreshed.
  UpdateInverseDepth({track_id}, *reconstruction);

  return summary;
}

// Bundle adjust tracks.
BundleAdjustmentSummary BundleAdjustTracks(
    const BundleAdjustmentOptions& options,
    const std::vector<TrackId>& tracks_to_optimize,
    Reconstruction* reconstruction,
    std::map<TrackId, Eigen::Matrix3d>* empirical_covariance_matrices,
    double* empirical_variance_factor) {
  BundleAdjustmentOptions ba_options = options;
  ba_options.linear_solver_type = theia::opt::DENSE_QR;
  ba_options.use_inner_iterations = false;
  ba_options.use_homogeneous_point_parametrization = true;
  ba_options.use_inverse_depth_parametrization = false; 

  BundleAdjuster bundle_adjuster(ba_options, reconstruction);
  for (const auto& track_id : tracks_to_optimize) {
    // set homogeneous representation to true. otherwise covariance matrix will
    // be singular
    bundle_adjuster.AddTrack(track_id);
  }
  BundleAdjustmentSummary summary = bundle_adjuster.Optimize();

  if (!summary.success) {
    return summary;
  } else {
    if (!bundle_adjuster.GetCovarianceForTracks(
            tracks_to_optimize, empirical_covariance_matrices)) {
      summary.success = false;
      *empirical_variance_factor = 1.0;
    } else {
      // now get redundancy to calculate empirical covariance matrix
      int nr_obs = 0;
      double total_nr_vars = tracks_to_optimize.size() * 3.0;
      for (const auto& t : tracks_to_optimize) {
        nr_obs += reconstruction->Track(t)->NumViews();
      }
      const double redundancy = nr_obs * 2 - total_nr_vars;

      *empirical_variance_factor = (2.0 * summary.final_cost) / redundancy;
      for (auto& cov : *empirical_covariance_matrices) {
        cov.second *= *empirical_variance_factor;
      }
      LOG(INFO) << "Redundancy in BundleAdjustTracks: " << redundancy << "\n"
                << ", final cost: " << summary.final_cost
                << ", root mean square reprojection error: "
                << std::sqrt(summary.final_cost * 2.0 / nr_obs)
                << ", empirical variance factor: " << *empirical_variance_factor
                << "\n";
    }
  }

  // This overload always optimizes XYZ points (the covariance is defined on the
  // homogeneous point), so only the inverse depths need to be refreshed.
  UpdateInverseDepth(tracks_to_optimize, *reconstruction);

  return summary;
}

// Bundle adjust tracks.
BundleAdjustmentSummary BundleAdjustTracks(
    const BundleAdjustmentOptions& options,
    const std::vector<TrackId>& tracks_to_optimize,
    Reconstruction* reconstruction) {
  BundleAdjustmentOptions ba_options = options;
  ba_options.linear_solver_type = theia::opt::DENSE_QR;
  ba_options.use_inner_iterations = false;

  BundleAdjuster bundle_adjuster(ba_options, reconstruction);
  if (options.use_inverse_depth_parametrization) {
    for (const auto& track_id : tracks_to_optimize) {
      bundle_adjuster.AddInvTrack(track_id, true);
    } 
    bundle_adjuster.AddViewPriors();
  } else {
    for (const auto& track_id : tracks_to_optimize) {
      bundle_adjuster.AddTrack(track_id);
    }
  }

  BundleAdjustmentSummary summary = bundle_adjuster.Optimize();

  if (options.use_inverse_depth_parametrization) {
    UpdateHomogeneousPoint(OptimizedTrackIdVector(bundle_adjuster),
                           *reconstruction);
  } else {
    UpdateInverseDepth(tracks_to_optimize, *reconstruction);
  }

  return summary;
}

BundleAdjustmentSummary BundleAdjustView(const BundleAdjustmentOptions& options,
                                         const ViewId view_id,
                                         Reconstruction* reconstruction,
                                         Matrix6d* empirical_covariance_matrix,
                                         double* empirical_variance_factor) {
  BundleAdjustmentOptions ba_options = options;
  ba_options.linear_solver_type = theia::opt::DENSE_QR;
  ba_options.use_inner_iterations = false;
  ba_options.use_inverse_depth_parametrization = false;

  BundleAdjuster bundle_adjuster(ba_options, reconstruction);
  bundle_adjuster.AddView(view_id);

  BundleAdjustmentSummary summary = bundle_adjuster.Optimize();
  if (!summary.success) {
    *empirical_covariance_matrix = Matrix6d::Identity();
    return summary;
  } else {
    if (!bundle_adjuster.GetCovarianceForView(view_id,
                                              empirical_covariance_matrix)) {
      summary.success = false;
      *empirical_variance_factor = 1.0;
    } else {
      // now get redundancy
      const double redundancy =
          reconstruction->View(view_id)->NumFeatures() * 2 - 6;
      *empirical_variance_factor = (2.0 * summary.final_cost) / redundancy;
      *empirical_covariance_matrix *= *empirical_variance_factor;
    }
  }
  return summary;
}

BundleAdjustmentSummary BundleAdjustViews(
    const BundleAdjustmentOptions& options,
    const std::vector<ViewId>& view_ids,
    Reconstruction* reconstruction,
    std::map<ViewId, Matrix6d>* empirical_covariance_matrices,
    double* empirical_variance_factor) {
  BundleAdjustmentOptions ba_options = options;
  ba_options.linear_solver_type = theia::opt::DENSE_QR;
  ba_options.use_inner_iterations = false;
  ba_options.use_inverse_depth_parametrization = false;

  BundleAdjuster bundle_adjuster(ba_options, reconstruction);
  for (const auto& vid : view_ids) {
    bundle_adjuster.AddView(vid);
  }

  BundleAdjustmentSummary summary = bundle_adjuster.Optimize();
  if (!summary.success) {
    return summary;
  } else {
    if (!bundle_adjuster.GetCovarianceForViews(view_ids,
                                               empirical_covariance_matrices)) {
      summary.success = false;
      *empirical_variance_factor = 1.0;
    } else {
      // now get redundancy to calculate empirical covariance matrix
      int nr_obs = 0;
      double total_nr_vars = view_ids.size() * 6.0;
      for (const auto& v : view_ids) {
        nr_obs += reconstruction->View(v)->NumFeatures();
      }
      const double redundancy = nr_obs * 2 - total_nr_vars;

      *empirical_variance_factor = (2.0 * summary.final_cost) / redundancy;
      for (auto& cov : *empirical_covariance_matrices) {
        cov.second *= *empirical_variance_factor;
      }
      LOG(INFO) << "Redundancy in BundleAdjustViews: " << redundancy << "\n"
                << ", final cost: " << summary.final_cost
                << ", root mean square reprojection error: "
                << std::sqrt(summary.final_cost * 2.0 / nr_obs)
                << ", empirical variance factor: " << *empirical_variance_factor
                << "\n";
    }
  }
  return summary;
}

}  // namespace theia
