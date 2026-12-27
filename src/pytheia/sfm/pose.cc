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
// Author: Steffen Urban (urbse@googlemail.com), Shengyu Yin

#include "pytheia/sfm/sfm.h"

#include "theia/sfm/pose/pose_wrapper.h"
#include "theia/sfm/pose/upnp.h"

namespace pytheia {
namespace sfm {

void BindPose(nb::module_& m) {
  m.def("PoseFromThreePoints", theia::PoseFromThreePointsWrapper,
        nb::arg("feature_points_in"), nb::arg("points_3d_in"));
  m.def("MLPnP", theia::MLPnPWrapper,
        "Maximum-likelihood PnP. Requires at least six normalized 2D-3D "
        "correspondences (see kMLPnPMinimumPoints).",
        nb::arg("norm_feature_points"), nb::arg("feature_covariances"),
        nb::arg("world_points"), ReleaseGil());
  m.def("UPMLPnP",
        [](const std::vector<Eigen::Vector2d>& norm_feature_points,
           const std::vector<Eigen::Matrix3d>& feature_covariances,
           const std::vector<Eigen::Vector3d>& world_points,
           const Eigen::Vector3d& gravity_camera,
           const Eigen::Vector3d& gravity_world,
           const Eigen::Matrix2d& gravity_covariance,
           Bool run_refinement) {
          return theia::UPMLPnPWrapper(norm_feature_points,
                    feature_covariances,
                    world_points,
                    gravity_camera,
                    gravity_world,
                    gravity_covariance,
                    run_refinement);
        },
        "Upright maximum-likelihood PnP with gravity and per-feature "
        "uncertainty. Requires at least three normalized 2D-3D correspondences "
        "(see kUPMLPnPMinimumPoints).",
        nb::arg("norm_feature_points"), nb::arg("feature_covariances"),
        nb::arg("world_points"), nb::arg("gravity_camera"),
        nb::arg("gravity_world"), nb::arg("gravity_covariance"),
        nb::arg("run_refinement"), ReleaseGil());
  m.def("UPMLPnPWithCovariance",
        [](const std::vector<Eigen::Vector2d>& norm_feature_points,
           const std::vector<Eigen::Matrix3d>& feature_covariances,
           const std::vector<Eigen::Vector3d>& world_points,
           const Eigen::Vector3d& gravity_camera,
           const Eigen::Vector3d& gravity_world,
           const Eigen::Matrix2d& gravity_covariance,
           Bool run_refinement) {
          return theia::UPMLPnPWithCovarianceWrapper(norm_feature_points,
                    feature_covariances,
                    world_points,
                    gravity_camera,
                    gravity_world,
                    gravity_covariance,
                    run_refinement);
        },
        "UPMLPnP with a 6x6 posterior pose covariance (Laplace approximation).",
        nb::arg("norm_feature_points"), nb::arg("feature_covariances"),
        nb::arg("world_points"), nb::arg("gravity_camera"),
        nb::arg("gravity_world"), nb::arg("gravity_covariance"),
        nb::arg("run_refinement"), ReleaseGil());
  m.def("NormalizedEightPointFundamentalMatrix",
        theia::NormalizedEightPointFundamentalMatrixWrapper,
        nb::arg("image_1_points"), nb::arg("image_2_points"));
  m.def("FivePointRelativePose", theia::FivePointRelativePoseWrapper,
        nb::arg("image1_points"), nb::arg("image2_points"));
  m.def("FivePointOnePointGeneralizedRelativePose",
        theia::FivePointOnePointGeneralizedRelativePoseWrapper,
        nb::arg("origins1"), nb::arg("directions1"), nb::arg("origins2"),
        nb::arg("directions2"));
  m.def("FourPointUprightGeneralizedRelativePose",
        theia::FourPointUprightGeneralizedRelativePoseWrapper,
        nb::arg("gravity_axis"), nb::arg("origins1"), nb::arg("directions1"),
        nb::arg("origins2"), nb::arg("directions2"));
  m.def("FourPointPoseAndFocalLength",
        theia::FourPointPoseAndFocalLengthWrapper,
        nb::arg("feature_vectors"), nb::arg("world_points"));
  m.def("FourPointHomography", theia::FourPointHomographyWrapper,
        nb::arg("image_1_points"), nb::arg("image_2_points"));
  m.def("FourPointsPoseFocalLengthRadialDistortion",
        theia::FourPointsPoseFocalLengthRadialDistortionWrapper,
        nb::arg("feature_vectors"), nb::arg("world_points"),
        nb::arg("settings"));
  m.def("FourPointRelativePosePartialRotation",
        theia::FourPointRelativePosePartialRotationWrapper,
        nb::arg("rotation_axis"), nb::arg("image_one_ray_directions_in"),
        nb::arg("image_one_ray_origins_in"),
        nb::arg("image_two_ray_directions_in"),
        nb::arg("image_two_ray_origins_in"));
  m.def("FivePointFocalLengthRadialDistortion",
        theia::FivePointFocalLengthRadialDistortionWrapper,
        nb::arg("feature_positions"), nb::arg("world_points"),
        nb::arg("num_radial_distortion_params"));
  m.def("ThreePointRelativePosePartialRotation",
        theia::ThreePointRelativePosePartialRotationWrapper,
        nb::arg("rotation_axis"), nb::arg("image_1_rays_in"),
        nb::arg("image_2_rays_in"));
  m.def("TwoPointPosePartialRotation",
        theia::TwoPointPosePartialRotationWrapper,
        nb::arg("axis"), nb::arg("model_point_1"), nb::arg("model_point_2"),
        nb::arg("image_ray_1"), nb::arg("image_ray_2"));
  m.def("DlsPnp", theia::DlsPnpWrapper, nb::arg("feature_positions"),
        nb::arg("world_point"), ReleaseGil());
  m.def("SQPnP", theia::SQPnPWrapper, nb::arg("feature_positions"),
        nb::arg("world_point"), ReleaseGil());
  m.def("PositionFromTwoRays", theia::PositionFromTwoRaysWrapper,
        nb::arg("rotated_feature1"), nb::arg("point1"),
        nb::arg("rotated_feature2"), nb::arg("point2"));
  m.def("RelativePoseFromTwoPointsWithKnownRotation",
        theia::RelativePoseFromTwoPointsWithKnownRotationWrapper,
        nb::arg("rotated_features1_in"), nb::arg("rotated_features2_in"));
  m.def("SevenPointFundamentalMatrix",
        theia::SevenPointFundamentalMatrixWrapper,
        nb::arg("image1_points"), nb::arg("image2_points"));
  m.def("SimTransformPartialRotation",
        theia::SimTransformPartialRotationWrapper,
        nb::arg("rotation_axis"), nb::arg("image_one_ray_directions_in"),
        nb::arg("image_one_ray_origins_in"),
        nb::arg("image_two_ray_directions_in"),
        nb::arg("image_two_ray_origins_in"));
  m.def("DecomposeEssentialMatrix", theia::DecomposeEssentialMatrixWrapper,
        nb::arg("essential_matrix"));
  m.def("EssentialMatrixFromTwoProjectionMatrices",
        theia::EssentialMatrixFromTwoProjectionMatricesWrapper,
        nb::arg("pose1"), nb::arg("pose2"));
  m.def("GetBestPoseFromEssentialMatrix",
        theia::GetBestPoseFromEssentialMatrixWrapper,
        nb::arg("essential_matrix"), nb::arg("normalized_correspondences"));
  m.def("FocalLengthsFromFundamentalMatrix",
        theia::FocalLengthsFromFundamentalMatrixWrapper, nb::arg("fmatrix"));
  m.def("SharedFocalLengthsFromFundamentalMatrix",
        theia::SharedFocalLengthsFromFundamentalMatrixWrapper,
        nb::arg("fmatrix"));
  m.def("ProjectionMatricesFromFundamentalMatrix",
        theia::ProjectionMatricesFromFundamentalMatrixWrapper,
        nb::arg("fmatrix"));
  m.def("FundamentalMatrixFromProjectionMatrices",
        theia::FundamentalMatrixFromProjectionMatricesWrapper,
        nb::arg("pmatrix1"), nb::arg("pmatrix2"));
  m.def("EssentialMatrixFromFundamentalMatrix",
        theia::EssentialMatrixFromFundamentalMatrixWrapper,
        nb::arg("fmatrix"), nb::arg("focal_length1"), nb::arg("focal_length2"));
  m.def("ComposeFundamentalMatrix", theia::ComposeFundamentalMatrixWrapper,
        nb::arg("focal_length1"), nb::arg("focal_length2"),
        nb::arg("rotation"), nb::arg("translation"));
  m.def("PlanarUncalibratedOrthographicPose",
        theia::PlanarUncalibratedOrthographicPoseWrapper,
        nb::arg("correspondences"), nb::arg("principal_point"));
}

}  // namespace sfm
}  // namespace pytheia
