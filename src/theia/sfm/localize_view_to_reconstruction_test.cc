// Copyright (C) 2026 The pyTheiaSfM authors. All rights reserved.
// Use of this source code is governed by the license of the project.

#include <glog/logging.h>

#include <Eigen/Core>

#include <vector>

#include "gtest/gtest.h"

#include "theia/sfm/localize_view_to_reconstruction.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/reconstruction_estimator_utils.h"
#include "theia/sfm/track.h"
#include "theia/sfm/types.h"
#include "theia/util/random.h"

namespace theia {

// The pose is refined after RANSAC. Wrong correspondences can be arbitrarily far
// off (e.g. a point next to the camera plane) and must not take part in that.
TEST(LocalizeViewToReconstruction, PoseRefinementIgnoresOutliers) {
  static const int kNumInliers = 200;
  static const int kNumOutliers = 40;
  static const double kFocalLength = 1000.0;
  RandomNumberGenerator rng(54);

  Reconstruction reconstruction;
  const ViewId view_id = reconstruction.AddView("0", 0.0);
  View* view = reconstruction.MutableView(view_id);
  CameraIntrinsicsPrior prior;
  prior.focal_length.is_set = true;
  prior.focal_length.value[0] = kFocalLength;
  prior.principal_point.is_set = true;
  prior.principal_point.value[0] = 500.0;
  prior.principal_point.value[1] = 500.0;
  prior.image_width = 1000;
  prior.image_height = 1000;
  prior.camera_intrinsics_model_type = "PINHOLE";
  view->SetCameraIntrinsicsPrior(prior);
  view->MutableCamera()->SetFromCameraIntrinsicsPriors(prior);

  // The true pose is the identity.
  for (int i = 0; i < kNumInliers + kNumOutliers; ++i) {
    const bool is_inlier = i < kNumInliers;
    Eigen::Vector3d point(
        rng.RandDouble(-2.0, 2.0), rng.RandDouble(-2.0, 2.0), 8.0);
    point.z() += rng.RandDouble(-2.0, 2.0);
    Eigen::Vector2d pixel =
        kFocalLength * point.hnormalized() + Eigen::Vector2d(500.0, 500.0);
    if (!is_inlier) {
      point.z() = rng.RandDouble(0.001, 0.01);
      pixel = Eigen::Vector2d(rng.RandDouble(0.0, 1000.0),
                              rng.RandDouble(0.0, 1000.0));
    }
    const TrackId track_id = reconstruction.AddTrack();
    reconstruction.AddObservation(view_id, track_id, Feature(pixel));
    Track* track = reconstruction.MutableTrack(track_id);
    track->SetPoint(point.homogeneous());
    track->SetEstimated(true);
  }

  LocalizeViewToReconstructionOptions options;
  options.reprojection_error_threshold_pixels = 4.0;
  options.min_num_inliers = 30;
  options.ransac_params.failure_probability = 1e-4;
  options.ransac_params.max_iterations = 10000;
  options.ransac_params.rng = std::make_shared<RandomNumberGenerator>(55);
  options.bundle_adjust_view = true;
  options.ba_options.loss_function_type = LossFunctionType::HUBER;
  options.ba_options.robust_loss_width = 1.0;
  options.ba_options.intrinsics_to_optimize = OptimizeIntrinsicsType::NONE;

  RansacSummary summary;
  ASSERT_TRUE(LocalizeViewToReconstruction(
      view_id, options, &reconstruction, &summary));
  EXPECT_GE(summary.inliers.size(), kNumInliers);
  const Camera& camera = reconstruction.View(view_id)->Camera();
  EXPECT_LT(camera.GetPosition().norm(), 1e-3);
  EXPECT_LT(camera.GetOrientationAsAngleAxis().norm(), 1e-3);

  // The outlier tracks are still estimated.
  for (const TrackId track_id : reconstruction.TrackIds()) {
    EXPECT_TRUE(reconstruction.Track(track_id)->IsEstimated());
  }
}

}  // namespace theia
