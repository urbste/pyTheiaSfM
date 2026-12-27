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
// Author: Steffen Urban, urbste@gmail.com

#include <Eigen/Core>
#include <Eigen/LU>
#include <algorithm>
#include <glog/logging.h>

#include "theia/matching/feature_correspondence.h"
#include "theia/math/util.h"
#include "theia/sfm/bundle_adjustment/bundle_adjuster.h"
#include "theia/sfm/bundle_adjustment/bundle_adjustment.h"
#include "theia/sfm/camera/camera.h"
#include "theia/sfm/pose/test_util.h"
#include "theia/sfm/reconstruction.h"
#include "theia/util/random.h"
#include "gtest/gtest.h"
#include "theia/sfm/reconstruction_estimator_options.h"

namespace theia {

namespace {
RandomNumberGenerator rng(52);

Camera RandomCamera() {
  Camera camera;
  camera.SetPosition(rng.RandVector3d());
  camera.SetOrientationFromAngleAxis(0.2 * rng.RandVector3d());
  camera.SetImageSize(1000, 1000);
  camera.SetFocalLength(500);
  camera.SetPrincipalPoint(500, 500);
  return camera;
}

Camera FixCamera(const Eigen::Vector3d& position) {
  Camera camera;
  camera.SetPosition(position);
  camera.SetOrientationFromAngleAxis(0.001 * rng.RandVector3d());
  camera.SetImageSize(1000, 1000);
  camera.SetFocalLength(500);
  camera.SetPrincipalPoint(500, 500);
  return camera;
}

void TestOptimizeView(const int kNumPoints, const double kPixelNoise) {
  // Set up random cameras.
  Camera camera1 = RandomCamera();
  Reconstruction reconstruction;
  ViewId vid = reconstruction.AddView("0", 0, 0.0);
  reconstruction.MutableView(vid)->MutableCamera()->DeepCopy(camera1);
  reconstruction.MutableView(vid)->SetEstimated(true);
  // Set up random points.
  for (int i = 0; i < kNumPoints; i++) {
    Eigen::Vector3d point(rng.RandDouble(-5.0, 5.0),
                          rng.RandDouble(-5.0, 5.0),
                          rng.RandDouble(4.0, 10.0));
    TrackId tid = reconstruction.AddTrack();
    reconstruction.MutableTrack(tid)->SetPoint(point.homogeneous());
    reconstruction.MutableTrack(tid)->SetEstimated(true);

    Eigen::Vector2d pixel;
    double depth = reconstruction.View(vid)->Camera().ProjectPoint(
        point.homogeneous(), &pixel);
    if (kPixelNoise > 0.0) {
      AddNoiseToProjection(kPixelNoise, &rng, &pixel);
    }
    if (depth > 0.0) {
      reconstruction.AddObservation(vid, tid, Feature(pixel));
    }
  }

  BundleAdjustmentOptions opts;
  BundleAdjustmentSummary sum = BundleAdjustView(opts, vid, &reconstruction);
  std::cout << "Success: " << sum.success << "\n";
  std::cout << "Final squared reprojection error: " << 2.0 * sum.final_cost
            << "\n";
  if (kPixelNoise == 0.0) {
    EXPECT_TRUE(2.0 * sum.final_cost / reconstruction.View(vid)->NumFeatures() <
                1e-15);
  } else {
    EXPECT_TRUE(2.0 * sum.final_cost / reconstruction.View(vid)->NumFeatures() <
                kPixelNoise);
  }
}

void TestOptimizeTracks(const int kNumPoints, const double kPixelNoise, 
  const TrackParametrizationType& track_type) {
  // Set up random cameras.
  Camera camera1 = FixCamera(Eigen::Vector3d(0.0,0.0,0.0));
  Camera camera2 = FixCamera(Eigen::Vector3d(1.0,0.0,0.0));
  Camera camera3 = FixCamera(Eigen::Vector3d(-1.0,0.0,0.0));
  Reconstruction reconstruction;
  ViewId vid1 = reconstruction.AddView("0", 0, 0.0);
  ViewId vid2 = reconstruction.AddView("1", 0, 1.0);
  ViewId vid3 = reconstruction.AddView("2", 0, 2.0);
  reconstruction.MutableView(vid1)->MutableCamera()->DeepCopy(camera1);
  reconstruction.MutableView(vid1)->SetEstimated(true);
  reconstruction.MutableView(vid2)->MutableCamera()->DeepCopy(camera2);
  reconstruction.MutableView(vid2)->SetEstimated(true);
  reconstruction.MutableView(vid3)->MutableCamera()->DeepCopy(camera3);
  reconstruction.MutableView(vid3)->SetEstimated(true);

  // Set up random points.
  for (int i = 0; i < kNumPoints; i++) {
    Eigen::Vector3d point(rng.RandDouble(-5.0, 5.0),
                          rng.RandDouble(-5.0, 5.0),
                          rng.RandDouble(4.0, 10.0));
    TrackId tid = reconstruction.AddTrack();
    const auto track = reconstruction.MutableTrack(tid);
    track->SetPoint(point.homogeneous());

    Eigen::Vector2d pixel1, pixel2, pixel3;
    double depth1 = reconstruction.View(vid1)->Camera().ProjectPoint(
        point.homogeneous(), &pixel1);
    double depth2 = reconstruction.View(vid2)->Camera().ProjectPoint(
        point.homogeneous(), &pixel2);
    double depth3 = reconstruction.View(vid3)->Camera().ProjectPoint(
        point.homogeneous(), &pixel3);    
    if (kPixelNoise > 0.0) {
      AddNoiseToProjection(kPixelNoise, &rng, &pixel1);
      AddNoiseToProjection(kPixelNoise, &rng, &pixel2);
      AddNoiseToProjection(kPixelNoise, &rng, &pixel3);

    }
    if (depth1 > 0.0 && depth2 > 0.0 && depth3 > 0.0) {
      reconstruction.AddObservation(vid1, tid, Feature(pixel1));
      reconstruction.AddObservation(vid2, tid, Feature(pixel2));
      reconstruction.AddObservation(vid3, tid, Feature(pixel3));
      track->SetEstimated(true);

      Eigen::Vector2d tmp;
      const ViewId ref_view_id = track->ReferenceViewId();
      const View* ref_view = reconstruction.View(ref_view_id);
      const Camera ref_cam = ref_view->Camera();
      const double depth = ref_cam.ProjectPoint(point.homogeneous(), &tmp);
      const Feature* reference_obs = ref_view->GetFeature(tid);
      const Eigen::Vector3d bearing_vector = ref_cam.PixelToNormalizedCoordinates(reference_obs->point_);
      track->SetReferenceBearingVector(bearing_vector);
      track->SetInverseDepth(1.0/depth);
    }
  }

  BundleAdjustmentOptions opts;
  if (track_type == TrackParametrizationType::XYZW) {
    opts.use_inverse_depth_parametrization = false;
    opts.use_homogeneous_point_parametrization = false;
  }else if (track_type == TrackParametrizationType::INVERSE_DEPTH) {
    opts.use_inverse_depth_parametrization = true;
    opts.use_homogeneous_point_parametrization = false;
  } else if(track_type == TrackParametrizationType::XYZW_MANIFOLD) {
    opts.use_inverse_depth_parametrization = false;
    opts.use_homogeneous_point_parametrization = true;
  } else {
    LOG(FATAL) << "Unknown track parametrization type.";
  }

  opts.verbose = true;
  BundleAdjustmentSummary sum = BundleAdjustTracks(opts, 
    reconstruction.TrackIds(), &reconstruction);

  size_t num_obs = 0;
  for (auto v_id : reconstruction.ViewIds()) {
    num_obs += reconstruction.View(v_id)->NumFeatures();
  }

  std::cout << "Success: " << sum.success << "\n";
  std::cout << "Final squared reprojection error: " << 2.0 * sum.final_cost / num_obs
            << "\n";
  if (kPixelNoise == 0.0) {
    EXPECT_TRUE(2.0 * sum.final_cost / num_obs <
                1e-15);
  } else {
    EXPECT_TRUE(2.0 * sum.final_cost / num_obs <
                kPixelNoise);
  }
}


}  // namespace

TEST(OptimizeView, NoNoise) {
  static const double kPixelNoise = 0.0;
  static const int kNumPoints = 100;
  TestOptimizeView(kNumPoints, kPixelNoise);
}

TEST(OptimizeView, Noise) {
  static const double kPixelNoise = 0.1;
  static const int kNumPoints = 100;
  TestOptimizeView(kNumPoints, kPixelNoise);
}

TEST(OptimizeTracks, NoNoise_XYZW) {
  static const double kPixelNoise = 0.0;
  static const int kNumPoints = 100;
  TestOptimizeTracks(kNumPoints, kPixelNoise, TrackParametrizationType::XYZW);
}

TEST(OptimizeTracks, NoNoise_XYZW_MANIFOLD) {
  static const double kPixelNoise = 0.0;
  static const int kNumPoints = 100;
  TestOptimizeTracks(kNumPoints, kPixelNoise, TrackParametrizationType::XYZW_MANIFOLD);
}

TEST(OptimizeTracks, NoNoise_INVERSE_DEPTH) {
  static const double kPixelNoise = 0.0;
  static const int kNumPoints = 100;
  TestOptimizeTracks(kNumPoints, kPixelNoise, TrackParametrizationType::INVERSE_DEPTH);
}

TEST(OptimizeTracks, Noise_XYZW) {
  static const double kPixelNoise = 0.5;
  static const int kNumPoints = 100;
  TestOptimizeTracks(kNumPoints, kPixelNoise, TrackParametrizationType::XYZW);
}

TEST(OptimizeTracks, Noise_XYZW_MANIFOLD) {
  static const double kPixelNoise = 0.5;
  static const int kNumPoints = 100;
  TestOptimizeTracks(kNumPoints, kPixelNoise, TrackParametrizationType::XYZW_MANIFOLD);
}

TEST(OptimizeTracks, Noise_INVERSE_DEPTH) {
  static const double kPixelNoise = 0.5;
  static const int kNumPoints = 100;
  TestOptimizeTracks(kNumPoints, kPixelNoise, TrackParametrizationType::INVERSE_DEPTH);
}
// Three cameras and noisy observations of num_points points, the same for every
// call.
void CovarianceScene(const int num_points, Reconstruction* reconstruction) {
  RandomNumberGenerator scene_rng(7);
  std::vector<ViewId> view_ids;
  for (int i = 0; i < 3; i++) {
    const ViewId vid = reconstruction->AddView(std::to_string(i), 0, i);
    Camera* camera = reconstruction->MutableView(vid)->MutableCamera();
    camera->SetImageSize(1000, 1000);
    camera->SetFocalLength(500);
    camera->SetPrincipalPoint(500, 500);
    camera->SetPosition(Eigen::Vector3d(i - 1.0, 0.0, 0.0));
    reconstruction->MutableView(vid)->SetEstimated(true);
    view_ids.push_back(vid);
  }
  for (int i = 0; i < num_points; i++) {
    const Eigen::Vector3d point(scene_rng.RandDouble(-2.0, 2.0),
                                scene_rng.RandDouble(-2.0, 2.0),
                                scene_rng.RandDouble(4.0, 10.0));
    const TrackId tid = reconstruction->AddTrack();
    reconstruction->MutableTrack(tid)->SetPoint(point.homogeneous());
    reconstruction->MutableTrack(tid)->SetEstimated(true);
    for (const ViewId vid : view_ids) {
      Eigen::Vector2d pixel;
      reconstruction->View(vid)->Camera().ProjectPoint(point.homogeneous(),
                                                       &pixel);
      AddNoiseToProjection(0.5, &scene_rng, &pixel);
      reconstruction->AddObservation(vid, tid, Feature(pixel));
    }
  }
}

// The covariance of a track is that of the Euclidean point, whether its block is
// optimized on the sphere or as a plain 4-vector.
TEST(BundleAdjustment, TrackCovarianceIsEuclidean) {
  // 60 tracks take the sparse path of the covariance estimation.
  for (const int num_points : {1, 60}) {
    std::map<TrackId, Eigen::Matrix3d> covariances[2];
    for (const bool homogeneous : {false, true}) {
      Reconstruction reconstruction;
      CovarianceScene(num_points, &reconstruction);
      BundleAdjustmentOptions options;
      options.use_homogeneous_point_parametrization = homogeneous;
      options.function_tolerance = 1e-12;
      BundleAdjuster bundle_adjuster(options, &reconstruction);
      const std::vector<TrackId> track_ids = reconstruction.TrackIds();
      for (const TrackId tid : track_ids) bundle_adjuster.AddTrack(tid);
      EXPECT_TRUE(bundle_adjuster.Optimize().success);
      EXPECT_EQ(bundle_adjuster.Redundancy(), num_points * (3 * 2 - 3) +
                                                  (homogeneous ? 0 : -num_points));
      EXPECT_TRUE(bundle_adjuster.GetCovarianceForTracks(
          track_ids, &covariances[homogeneous]));
      Eigen::Matrix3d single;
      EXPECT_TRUE(
          bundle_adjuster.GetCovarianceForTrack(track_ids[0], &single));
      EXPECT_TRUE(single.isApprox(covariances[homogeneous][track_ids[0]], 1e-6));
    }
    EXPECT_EQ(covariances[0].size(), num_points);
    for (const auto& id_and_covariance : covariances[0]) {
      const Eigen::Matrix3d& euclidean =
          covariances[1].at(id_and_covariance.first);
      EXPECT_TRUE(id_and_covariance.second.isApprox(euclidean, 1e-4))
          << id_and_covariance.second << "\n\n" << euclidean;
    }
  }
}

TEST(BundleAdjustment, NoTrackCovarianceWithoutEuclideanPoint) {
  Reconstruction reconstruction;
  CovarianceScene(2, &reconstruction);
  const std::vector<TrackId> track_ids = reconstruction.TrackIds();
  BundleAdjustmentOptions options;
  options.use_inverse_depth_parametrization = true;
  BundleAdjuster bundle_adjuster(options, &reconstruction);
  EXPECT_TRUE(bundle_adjuster.AddInvTrack(track_ids[0], true));
  Eigen::Matrix3d covariance;
  std::map<TrackId, Eigen::Matrix3d> covariances;
  EXPECT_FALSE(
      bundle_adjuster.GetCovarianceForTrack(track_ids[0], &covariance));
  EXPECT_FALSE(
      bundle_adjuster.GetCovarianceForTrack(track_ids[1], &covariance));
  EXPECT_FALSE(
      bundle_adjuster.GetCovarianceForTracks(track_ids, &covariances));
}

}  // namespace theia
