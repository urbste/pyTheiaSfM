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

void BindPose(py::module& m) {
  m.def("PoseFromThreePoints", theia::PoseFromThreePointsWrapper,
        py::arg("feature_points_in"), py::arg("points_3d_in"));
  m.def("MLPnP", theia::MLPnPWrapper,
        "Maximum-likelihood PnP. Requires at least six normalized 2D-3D "
        "correspondences (see kMLPnPMinimumPoints).",
        py::arg("norm_feature_points"), py::arg("feature_covariances"),
        py::arg("world_points"));
  m.def("UPMLPnP", theia::UPMLPnPWrapper,
        "Upright maximum-likelihood PnP with gravity and per-feature "
        "uncertainty. Requires at least three normalized 2D-3D correspondences "
        "(see kUPMLPnPMinimumPoints).",
        py::arg("norm_feature_points"), py::arg("feature_covariances"),
        py::arg("world_points"), py::arg("gravity_camera"),
        py::arg("gravity_world"), py::arg("gravity_covariance"),
        py::arg("run_refinement"));
  m.def("UPMLPnPWithCovariance", theia::UPMLPnPWithCovarianceWrapper,
        "UPMLPnP with a 6x6 posterior pose covariance (Laplace approximation).",
        py::arg("norm_feature_points"), py::arg("feature_covariances"),
        py::arg("world_points"), py::arg("gravity_camera"),
        py::arg("gravity_world"), py::arg("gravity_covariance"),
        py::arg("run_refinement"));
  m.def("NormalizedEightPointFundamentalMatrix",
        theia::NormalizedEightPointFundamentalMatrixWrapper,
        py::arg("image_1_points"), py::arg("image_2_points"));
  m.def("FivePointRelativePose", theia::FivePointRelativePoseWrapper,
        py::arg("image1_points"), py::arg("image2_points"));
  m.def("FivePointOnePointGeneralizedRelativePose",
        theia::FivePointOnePointGeneralizedRelativePoseWrapper,
        py::arg("origins1"), py::arg("directions1"), py::arg("origins2"),
        py::arg("directions2"));
  m.def("FourPointUprightGeneralizedRelativePose",
        theia::FourPointUprightGeneralizedRelativePoseWrapper,
        py::arg("gravity_axis"), py::arg("origins1"), py::arg("directions1"),
        py::arg("origins2"), py::arg("directions2"));
  m.def("FourPointPoseAndFocalLength",
        theia::FourPointPoseAndFocalLengthWrapper,
        py::arg("feature_vectors"), py::arg("world_points"));
  m.def("FourPointHomography", theia::FourPointHomographyWrapper,
        py::arg("image_1_points"), py::arg("image_2_points"));
  m.def("FourPointsPoseFocalLengthRadialDistortion",
        theia::FourPointsPoseFocalLengthRadialDistortionWrapper,
        py::arg("feature_vectors"), py::arg("world_points"),
        py::arg("settings"));
  m.def("FourPointRelativePosePartialRotation",
        theia::FourPointRelativePosePartialRotationWrapper,
        py::arg("rotation_axis"), py::arg("image_one_ray_directions_in"),
        py::arg("image_one_ray_origins_in"),
        py::arg("image_two_ray_directions_in"),
        py::arg("image_two_ray_origins_in"));
  m.def("FivePointFocalLengthRadialDistortion",
        theia::FivePointFocalLengthRadialDistortionWrapper,
        py::arg("feature_positions"), py::arg("world_points"),
        py::arg("num_radial_distortion_params"));
  m.def("ThreePointRelativePosePartialRotation",
        theia::ThreePointRelativePosePartialRotationWrapper,
        py::arg("rotation_axis"), py::arg("image_1_rays_in"),
        py::arg("image_2_rays_in"));
  m.def("TwoPointPosePartialRotation",
        theia::TwoPointPosePartialRotationWrapper,
        py::arg("axis"), py::arg("model_point_1"), py::arg("model_point_2"),
        py::arg("image_ray_1"), py::arg("image_ray_2"));
  m.def("DlsPnp", theia::DlsPnpWrapper, py::arg("feature_positions"),
        py::arg("world_point"));
  m.def("SQPnP", theia::SQPnPWrapper, py::arg("feature_positions"),
        py::arg("world_point"));
  m.def("PositionFromTwoRays", theia::PositionFromTwoRaysWrapper,
        py::arg("rotated_feature1"), py::arg("point1"),
        py::arg("rotated_feature2"), py::arg("point2"));
  m.def("RelativePoseFromTwoPointsWithKnownRotation",
        theia::RelativePoseFromTwoPointsWithKnownRotationWrapper,
        py::arg("rotated_features1_in"), py::arg("rotated_features2_in"));
  m.def("SevenPointFundamentalMatrix",
        theia::SevenPointFundamentalMatrixWrapper,
        py::arg("image1_points"), py::arg("image2_points"));
  m.def("SimTransformPartialRotation",
        theia::SimTransformPartialRotationWrapper,
        py::arg("rotation_axis"), py::arg("image_one_ray_directions_in"),
        py::arg("image_one_ray_origins_in"),
        py::arg("image_two_ray_directions_in"),
        py::arg("image_two_ray_origins_in"));
  m.def("DecomposeEssentialMatrix", theia::DecomposeEssentialMatrixWrapper,
        py::arg("essential_matrix"));
  m.def("EssentialMatrixFromTwoProjectionMatrices",
        theia::EssentialMatrixFromTwoProjectionMatricesWrapper,
        py::arg("pose1"), py::arg("pose2"));
  m.def("GetBestPoseFromEssentialMatrix",
        theia::GetBestPoseFromEssentialMatrixWrapper,
        py::arg("essential_matrix"), py::arg("normalized_correspondences"));
  m.def("FocalLengthsFromFundamentalMatrix",
        theia::FocalLengthsFromFundamentalMatrixWrapper, py::arg("fmatrix"));
  m.def("SharedFocalLengthsFromFundamentalMatrix",
        theia::SharedFocalLengthsFromFundamentalMatrixWrapper,
        py::arg("fmatrix"));
  m.def("ProjectionMatricesFromFundamentalMatrix",
        theia::ProjectionMatricesFromFundamentalMatrixWrapper,
        py::arg("fmatrix"));
  m.def("FundamentalMatrixFromProjectionMatrices",
        theia::FundamentalMatrixFromProjectionMatricesWrapper,
        py::arg("pmatrix1"), py::arg("pmatrix2"));
  m.def("EssentialMatrixFromFundamentalMatrix",
        theia::EssentialMatrixFromFundamentalMatrixWrapper,
        py::arg("fmatrix"), py::arg("focal_length1"), py::arg("focal_length2"));
  m.def("ComposeFundamentalMatrix", theia::ComposeFundamentalMatrixWrapper,
        py::arg("focal_length1"), py::arg("focal_length2"),
        py::arg("rotation"), py::arg("translation"));
  m.def("PlanarUncalibratedOrthographicPose",
        theia::PlanarUncalibratedOrthographicPoseWrapper,
        py::arg("correspondences"), py::arg("principal_point"));
}

}  // namespace sfm
}  // namespace pytheia
