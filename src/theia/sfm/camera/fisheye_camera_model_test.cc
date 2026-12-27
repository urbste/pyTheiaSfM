// Copyright (C) 2016 The Regents of the University of California (Regents).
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

#include <Eigen/Dense>

#include "gtest/gtest.h"
#include <math.h>
#include <vector>

#include "theia/math/jet.h"
#include "theia/sfm/bundle_adjustment/analytic_reprojection_error.h"
#include "theia/sfm/camera/fisheye_camera_model.h"
#include "theia/test/test_utils.h"
#include "theia/util/random.h"

namespace theia {

using Eigen::AngleAxisd;
using Eigen::Matrix;
using Eigen::Matrix3d;
using Eigen::Vector2d;
using Eigen::Vector3d;
using Eigen::Vector4d;

TEST(FisheyeCameraModel, InternalParameterGettersAndSetters) {
  FisheyeCameraModel camera;

  EXPECT_EQ(camera.Type(), CameraIntrinsicsModelType::FISHEYE);

  // Check that default values are set
  EXPECT_EQ(camera.FocalLength(), 1.0);
  EXPECT_EQ(camera.AspectRatio(), 1.0);
  EXPECT_EQ(camera.Skew(), 0.0);
  EXPECT_EQ(camera.PrincipalPointX(), 0.0);
  EXPECT_EQ(camera.PrincipalPointY(), 0.0);
  EXPECT_EQ(camera.RadialDistortion1(), 0.0);
  EXPECT_EQ(camera.RadialDistortion2(), 0.0);
  EXPECT_EQ(camera.RadialDistortion3(), 0.0);
  EXPECT_EQ(camera.RadialDistortion4(), 0.0);

  // Set parameters to different values.
  camera.SetFocalLength(600.0);
  camera.SetAspectRatio(0.9);
  camera.SetSkew(0.01);
  camera.SetPrincipalPoint(300.0, 400.0);
  camera.SetRadialDistortion(0.01, 0.001, 0.002, 0.003);

  // Check that the values were updated.
  EXPECT_EQ(camera.FocalLength(), 600.0);
  EXPECT_EQ(camera.AspectRatio(), 0.9);
  EXPECT_EQ(camera.Skew(), 0.01);
  EXPECT_EQ(camera.PrincipalPointX(), 300.0);
  EXPECT_EQ(camera.PrincipalPointY(), 400.0);
  EXPECT_EQ(camera.RadialDistortion1(), 0.01);
  EXPECT_EQ(camera.RadialDistortion2(), 0.001);
  EXPECT_EQ(camera.RadialDistortion3(), 0.002);
  EXPECT_EQ(camera.RadialDistortion4(), 0.003);
}

// Test to ensure that the camera intrinsics are being set appropriately.
void TestSetFromCameraintrinsicsPrior(const CameraIntrinsicsPrior& prior) {
  const FisheyeCameraModel default_camera;
  FisheyeCameraModel camera;
  camera.SetFromCameraIntrinsicsPriors(prior);

  if (prior.focal_length.is_set) {
    EXPECT_EQ(camera.FocalLength(), prior.focal_length.value[0]);
  } else {
    EXPECT_EQ(camera.FocalLength(), default_camera.FocalLength());
  }

  if (prior.principal_point.is_set) {
    EXPECT_EQ(camera.PrincipalPointX(), prior.principal_point.value[0]);
    EXPECT_EQ(camera.PrincipalPointY(), prior.principal_point.value[1]);
  } else {
    EXPECT_EQ(camera.PrincipalPointX(), default_camera.PrincipalPointX());
    EXPECT_EQ(camera.PrincipalPointY(), default_camera.PrincipalPointY());
  }

  if (prior.aspect_ratio.is_set) {
    EXPECT_EQ(camera.AspectRatio(), prior.aspect_ratio.value[0]);
  } else {
    EXPECT_EQ(camera.AspectRatio(), default_camera.AspectRatio());
  }

  if (prior.skew.is_set) {
    EXPECT_EQ(camera.Skew(), prior.skew.value[0]);
  } else {
    EXPECT_EQ(camera.Skew(), default_camera.Skew());
  }

  if (prior.radial_distortion.is_set) {
    EXPECT_EQ(camera.RadialDistortion1(), prior.radial_distortion.value[0]);
    EXPECT_EQ(camera.RadialDistortion2(), prior.radial_distortion.value[1]);
    EXPECT_EQ(camera.RadialDistortion3(), prior.radial_distortion.value[2]);
    EXPECT_EQ(camera.RadialDistortion4(), prior.radial_distortion.value[3]);
  } else {
    EXPECT_EQ(camera.RadialDistortion1(), default_camera.RadialDistortion1());
    EXPECT_EQ(camera.RadialDistortion2(), default_camera.RadialDistortion2());
    EXPECT_EQ(camera.RadialDistortion3(), default_camera.RadialDistortion3());
    EXPECT_EQ(camera.RadialDistortion4(), default_camera.RadialDistortion4());
  }
}

// Gradually add one prior at a time and ensure that the method still works. We
// test before and after setting the "is_set" member variable to true to ensure
// that setting the value of priors when is_set=false is handled properly.
TEST(FisheyeCameraModel, SetFromCameraIntrinsicsPriors) {
  CameraIntrinsicsPrior prior;
  prior.focal_length.value[0] = 1000.0;
  prior.principal_point.value[0] = 400.0;
  prior.principal_point.value[1] = 300.0;
  prior.aspect_ratio.value[0] = 1.01;
  prior.skew.value[0] = 0.01;
  prior.radial_distortion.value[0] = 0.01;
  prior.radial_distortion.value[1] = 0.001;
  prior.radial_distortion.value[2] = 0.001;
  prior.radial_distortion.value[3] = 0.001;

  TestSetFromCameraintrinsicsPrior(prior);

  prior.focal_length.is_set = true;
  TestSetFromCameraintrinsicsPrior(prior);

  prior.principal_point.is_set = true;
  TestSetFromCameraintrinsicsPrior(prior);

  prior.aspect_ratio.is_set = true;
  TestSetFromCameraintrinsicsPrior(prior);

  prior.skew.is_set = true;
  TestSetFromCameraintrinsicsPrior(prior);

  prior.radial_distortion.is_set = true;
  TestSetFromCameraintrinsicsPrior(prior);
}

TEST(FisheyeCameraModel, GetSubsetFromOptimizeIntrinsicsType) {
  FisheyeCameraModel camera;
  std::vector<int> constant_subset;

  constant_subset =
      camera.GetSubsetFromOptimizeIntrinsicsType(OptimizeIntrinsicsType::NONE);
  EXPECT_EQ(constant_subset.size(), camera.NumParameters());

  // Test that optimizing for focal length works correctly.
  constant_subset = camera.GetSubsetFromOptimizeIntrinsicsType(
      OptimizeIntrinsicsType::FOCAL_LENGTH);
  EXPECT_EQ(constant_subset.size(), camera.NumParameters() - 1);
  for (int i = 0; i < constant_subset.size(); i++) {
    EXPECT_NE(constant_subset[i], FisheyeCameraModel::FOCAL_LENGTH);
  }

  // Test that optimizing for principal_points works correctly.
  constant_subset = camera.GetSubsetFromOptimizeIntrinsicsType(
      OptimizeIntrinsicsType::PRINCIPAL_POINTS);
  EXPECT_EQ(constant_subset.size(), camera.NumParameters() - 2);
  for (int i = 0; i < constant_subset.size(); i++) {
    EXPECT_NE(constant_subset[i], FisheyeCameraModel::PRINCIPAL_POINT_X);
    EXPECT_NE(constant_subset[i], FisheyeCameraModel::PRINCIPAL_POINT_Y);
  }

  // Test that optimizing for aspect ratio works correctly.
  constant_subset = camera.GetSubsetFromOptimizeIntrinsicsType(
      OptimizeIntrinsicsType::ASPECT_RATIO);
  EXPECT_EQ(constant_subset.size(), camera.NumParameters() - 1);
  for (int i = 0; i < constant_subset.size(); i++) {
    EXPECT_NE(constant_subset[i], FisheyeCameraModel::ASPECT_RATIO);
  }

  // Test that optimizing for skew works correctly.
  constant_subset =
      camera.GetSubsetFromOptimizeIntrinsicsType(OptimizeIntrinsicsType::SKEW);
  EXPECT_EQ(constant_subset.size(), camera.NumParameters() - 1);
  for (int i = 0; i < constant_subset.size(); i++) {
    EXPECT_NE(constant_subset[i], FisheyeCameraModel::SKEW);
  }

  // Test that optimizing for radial distortion works correctly.
  constant_subset = camera.GetSubsetFromOptimizeIntrinsicsType(
      OptimizeIntrinsicsType::RADIAL_DISTORTION);
  EXPECT_EQ(constant_subset.size(), camera.NumParameters() - 4);
  for (int i = 0; i < constant_subset.size(); i++) {
    EXPECT_NE(constant_subset[i], FisheyeCameraModel::RADIAL_DISTORTION_1);
    EXPECT_NE(constant_subset[i], FisheyeCameraModel::RADIAL_DISTORTION_2);
    EXPECT_NE(constant_subset[i], FisheyeCameraModel::RADIAL_DISTORTION_3);
    EXPECT_NE(constant_subset[i], FisheyeCameraModel::RADIAL_DISTORTION_4);
  }

  // Test that optimizing for tangential distortion does not optimize any
  // parameters.
  constant_subset = camera.GetSubsetFromOptimizeIntrinsicsType(
      OptimizeIntrinsicsType::TANGENTIAL_DISTORTION);
  EXPECT_EQ(constant_subset.size(), camera.NumParameters());
}

void ReprojectionTest(const FisheyeCameraModel& camera) {
  static const double kTolerance = 1e-5;
  const double kNormalizedTolerance = kTolerance / camera.FocalLength();
  static const int kImageWidth = 1200;
  static const int kImageHeight = 980;
  static const double kMinDepth = 2.0;
  static const double kMaxDepth = 25.0;

  // Ensure the image -> camera -> image transformation works.
  for (double x = 0.0; x < kImageWidth; x += 10.0) {
    for (double y = 0.0; y < kImageHeight; y += 10.0) {
      const Eigen::Vector2d pixel(x, y);
      // Get the normalized ray of that pixel.
      const Vector3d normalized_ray = camera.ImageToCameraCoordinates(pixel);

      // Test the reprojection at several depths.
      for (double depth = kMinDepth; depth < kMaxDepth; depth += 1.0) {
        // Convert it to a full 3D point in the camera coordinate system.
        const Vector3d point = normalized_ray * depth;
        const Vector2d reprojected_pixel =
            camera.CameraToImageCoordinates(point);

        // Expect the reprojection to be close.
        EXPECT_LT((pixel - reprojected_pixel).norm(), kTolerance)
            << "gt pixel: " << pixel.transpose()
            << "\nreprojected pixel: " << reprojected_pixel.transpose();
      }
    }
  }

  // Ensure the camera -> image -> camera transformation works.
  for (double x = -0.8; x < 0.8; x += 0.1) {
    for (double y = -0.8; y < 0.8; y += 0.1) {
      for (double depth = kMinDepth; depth < kMaxDepth; depth += 1.0) {
        const Eigen::Vector3d point(x, y, depth);
        const Vector2d pixel = camera.CameraToImageCoordinates(point);

        // Get the normalized ray of that pixel.
        const Vector3d normalized_ray = camera.ImageToCameraCoordinates(pixel);

        // Convert it to a full 3D point in the camera coordinate system.
        const Vector3d reprojected_point = normalized_ray * depth;

        // Expect the reprojection to be close.
        EXPECT_LT((point - reprojected_point).norm(), kNormalizedTolerance)
            << "gt pixel: " << point.transpose()
            << "\nreprojected pixel: " << reprojected_point.transpose();
      }
    }
  }
}

TEST(FisheyeCameraModel, ReprojectionNoDistortion) {
  static const double kPrincipalPoint[2] = {600.0, 400.0};
  static const double kFocalLength = 1200;
  FisheyeCameraModel camera;
  camera.SetFocalLength(kFocalLength);
  camera.SetPrincipalPoint(kPrincipalPoint[0], kPrincipalPoint[1]);
  camera.SetRadialDistortion(0, 0, 0, 0);
  ReprojectionTest(camera);
}

TEST(FisheyeCameraModel, ReprojectionOneDistortion) {
  static const double kPrincipalPoint[2] = {600.0, 400.0};
  static const double kFocalLength = 1200;
  FisheyeCameraModel camera;
  camera.SetFocalLength(kFocalLength);
  camera.SetPrincipalPoint(kPrincipalPoint[0], kPrincipalPoint[1]);
  camera.SetRadialDistortion(0.01, 0.0, 0.0, 0.0);
  ReprojectionTest(camera);
}

TEST(FisheyeCameraModel, ReprojectionTwoDistortion) {
  static const double kPrincipalPoint[2] = {600.0, 400.0};
  static const double kFocalLength = 1200;
  FisheyeCameraModel camera;
  camera.SetFocalLength(kFocalLength);
  camera.SetPrincipalPoint(kPrincipalPoint[0], kPrincipalPoint[1]);
  camera.SetRadialDistortion(0.01, 0.001, 0.0, 0.0);
  ReprojectionTest(camera);
}

TEST(FisheyeCameraModel, ReprojectionThreeDistortion) {
  static const double kPrincipalPoint[2] = {600.0, 400.0};
  static const double kFocalLength = 1200;
  FisheyeCameraModel camera;
  camera.SetFocalLength(kFocalLength);
  camera.SetPrincipalPoint(kPrincipalPoint[0], kPrincipalPoint[1]);
  camera.SetRadialDistortion(0.01, 0.001, 0.001, 0.0);
  ReprojectionTest(camera);
}

TEST(FisheyeCameraModel, ReprojectionFourDistortion) {
  static const double kPrincipalPoint[2] = {600.0, 400.0};
  static const double kFocalLength = 1200;
  FisheyeCameraModel camera;
  camera.SetFocalLength(kFocalLength);
  camera.SetPrincipalPoint(kPrincipalPoint[0], kPrincipalPoint[1]);
  camera.SetRadialDistortion(0.01, 0.001, 0.001, 0.001);
  ReprojectionTest(camera);
}

FisheyeCameraModel NearAxisCamera() {
  FisheyeCameraModel camera;
  camera.SetFocalLength(1000.0);
  camera.SetAspectRatio(1.1);
  camera.SetSkew(0.01);
  camera.SetPrincipalPoint(600.0, 400.0);
  camera.SetRadialDistortion(0.01, 0.001, 0.001, 0.001);
  return camera;
}

TEST(FisheyeCameraModel, ProjectionIndependentOfRayLength) {
  const FisheyeCameraModel camera = NearAxisCamera();
  // Rays (x / z, y / z) on, near and away from the optical axis.
  const std::vector<Vector2d> rays = {{0.0, 0.0},
                                      {1e-10, 0.0},
                                      {2e-9, -3e-9},
                                      {3e-8, 1e-8},
                                      {3e-5, -4e-5},
                                      {0.05, 0.0},
                                      {0.5, -0.3}};
  const std::vector<double> scales = {
      1e-6, 1e-4, 0.0019, 0.0021, 1.0, 1e3, 1e6};
  for (const Vector2d& ray : rays) {
    const Vector3d point(ray.x(), ray.y(), 1.0);
    const Vector2d expected = camera.CameraToImageCoordinates(point);
    for (const double scale : scales) {
      // A negative scale gives a point with z < 0 on the same line.
      for (const double sign : {1.0, -1.0}) {
        const Vector2d pixel =
            camera.CameraToImageCoordinates(sign * scale * point);
        EXPECT_LT((pixel - expected).norm(), 1e-8)
            << "ray: " << ray.transpose() << " scale: " << sign * scale;
      }
    }
  }

  // The camera center has no projection and maps to the principal point.
  EXPECT_EQ(camera.CameraToImageCoordinates(Vector3d::Zero()),
            Vector2d(600.0, 400.0));
}

TEST(FisheyeCameraModel, ContinuousAcrossNearAxisThreshold) {
  const FisheyeCameraModel camera = NearAxisCamera();
  for (const double z : {1e-3, 1.0, 1e3, -1.0}) {
    const double threshold = 1e-8 * std::abs(z);
    const Vector3d inside(0.6 * threshold * (1.0 - 1e-6),
                          0.8 * threshold * (1.0 - 1e-6),
                          z);
    const Vector3d outside(0.6 * threshold * (1.0 + 1e-6),
                           0.8 * threshold * (1.0 + 1e-6),
                           z);
    EXPECT_LT((camera.CameraToImageCoordinates(inside) -
               camera.CameraToImageCoordinates(outside))
                  .norm(),
              1e-9)
        << "z: " << z;
  }
}

TEST(FisheyeCameraModel, NearAxisDerivatives) {
  static const int kNumIntrinsics = FisheyeCameraModel::kIntrinsicsSize;
  using JetT = theia::Jet<double, 3 + kNumIntrinsics>;
  const FisheyeCameraModel camera = NearAxisCamera();
  const std::vector<Vector3d> points = {{0.0, 0.0, 2.0},
                                        {0.0, 0.0, -2.0},
                                        {0.0, 0.0, 1e-3},
                                        {1e-9, -2e-9, 1.5},
                                        {1e-9, -2e-9, -1.5},
                                        {3e-8, 0.0, 1.5},
                                        {1e-5, 2e-5, 0.5},
                                        {9.5e-5, 0.0, 0.0019},
                                        {9.5e-5, 0.0, -0.0019}};
  for (const Vector3d& point : points) {
    double intrinsics[kNumIntrinsics];
    JetT jet_intrinsics[kNumIntrinsics];
    for (int i = 0; i < kNumIntrinsics; i++) {
      intrinsics[i] = camera.GetParameter(i);
      jet_intrinsics[i] = JetT(intrinsics[i], 3 + i);
    }
    const JetT jet_point[3] = {
        JetT(point.x(), 0), JetT(point.y(), 1), JetT(point.z(), 2)};
    JetT jet_pixel[2];
    ASSERT_TRUE(FisheyeCameraModel::CameraToPixelCoordinates(
        jet_intrinsics, jet_point, jet_pixel));

    double pixel[2];
    Eigen::Matrix<double, 2, 3> point_jacobian;
    Eigen::Matrix<double, 2, kNumIntrinsics> intrinsics_jacobian;
    ASSERT_TRUE(analytic::AnalyticModel<FisheyeCameraModel>::Project(
        intrinsics,
        point.data(),
        pixel,
        &point_jacobian,
        &intrinsics_jacobian));

    // On the axis the projection is (x / z, y / z) to first order.
    if (point.x() == 0.0 && point.y() == 0.0) {
      Eigen::Matrix<double, 2, 3> expected;
      expected << 1000.0, 0.01, 0.0, 0.0, 1100.0, 0.0;
      expected /= point.z();
      EXPECT_LT((point_jacobian - expected).norm(), 1e-9 * expected.norm())
          << point.transpose();
    }

    // The point derivatives scale with focal length / depth.
    const double tolerance = 1e-6 * 1000.0 / std::abs(point.z());
    const double step = 1e-6 * std::abs(point.z());
    for (int row = 0; row < 2; row++) {
      EXPECT_NEAR(jet_pixel[row].a, pixel[row], 1e-8) << point.transpose();
      for (int i = 0; i < 3; i++) {
        const Vector3d offset = step * Vector3d::Unit(i);
        const double numeric =
            (camera.CameraToImageCoordinates(point + offset)[row] -
             camera.CameraToImageCoordinates(point - offset)[row]) /
            (2.0 * step);
        EXPECT_NEAR(jet_pixel[row].v[i], point_jacobian(row, i), tolerance)
            << point.transpose() << " d" << row << " / dq" << i;
        EXPECT_NEAR(numeric, point_jacobian(row, i), tolerance)
            << point.transpose() << " d" << row << " / dq" << i;
      }
      for (int i = 0; i < kNumIntrinsics; i++) {
        EXPECT_NEAR(
            jet_pixel[row].v[3 + i], intrinsics_jacobian(row, i), 1e-8)
            << point.transpose() << " d" << row << " / dK" << i;
      }
    }
  }
}

}  // namespace theia
