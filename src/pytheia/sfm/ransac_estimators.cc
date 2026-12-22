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

#include "theia/sfm/create_and_initialize_ransac_variant.h"
#include "theia/sfm/estimators/estimate_calibrated_absolute_pose.h"
#include "theia/sfm/estimators/estimate_dominant_plane_from_points.h"
#include "theia/sfm/estimators/estimate_radial_distortion_homography.h"
#include "theia/sfm/estimators/estimate_relative_pose.h"
#include "theia/sfm/estimators/estimate_relative_rig_info.h"
#include "theia/sfm/estimators/estimate_uncalibrated_absolute_pose.h"
#include "theia/sfm/estimators/estimate_uncalibrated_relative_pose.h"
#include "theia/sfm/estimators/estimators_wrapper.h"
#include "theia/sfm/pose/generalized_ray_correspondence.h"
#include "theia/sfm/twoview_info.h"

namespace pytheia {
namespace sfm {

void BindRansacEstimators(py::module& m) {
  py::class_<theia::CameraAndFeatureCorrespondence2D3D>(
      m, "CameraAndFeatureCorrespondence2D3D")
      .def(py::init<>())
      .def_readwrite("camera",
                     &theia::CameraAndFeatureCorrespondence2D3D::camera)
      .def_readwrite("observation",
                     &theia::CameraAndFeatureCorrespondence2D3D::observation)
      .def_readwrite("point3d",
                     &theia::CameraAndFeatureCorrespondence2D3D::point3d);

  py::class_<theia::FeatureCorrespondence2D3D>(m, "FeatureCorrespondence2D3D")
      .def(py::init<>())
      .def(py::init<Eigen::Vector2d, Eigen::Vector3d>(), py::arg("feature"),
           py::arg("world_point"))
      .def_readwrite("feature", &theia::FeatureCorrespondence2D3D::feature)
      .def_readwrite("world_point",
                     &theia::FeatureCorrespondence2D3D::world_point);

  py::class_<theia::CalibratedAbsolutePose>(m, "CalibratedAbsolutePose")
      .def(py::init<>())
      .def_readwrite("rotation", &theia::CalibratedAbsolutePose::rotation)
      .def_readwrite("position", &theia::CalibratedAbsolutePose::position);

  py::class_<theia::UncalibratedAbsolutePose>(m, "UncalibratedAbsolutePose")
      .def(py::init<>())
      .def_readwrite("rotation", &theia::UncalibratedAbsolutePose::rotation)
      .def_readwrite("position", &theia::UncalibratedAbsolutePose::position)
      .def_readwrite("focal_length",
                     &theia::UncalibratedAbsolutePose::focal_length);

  py::class_<theia::RadialDistUncalibratedAbsolutePose>(
      m, "RadialDistUncalibratedAbsolutePose")
      .def(py::init<>())
      .def_readwrite("rotation",
                     &theia::RadialDistUncalibratedAbsolutePose::rotation)
      .def_readwrite("translation",
                     &theia::RadialDistUncalibratedAbsolutePose::translation)
      .def_readwrite(
          "focal_length",
          &theia::RadialDistUncalibratedAbsolutePose::focal_length)
      .def_readwrite("radial_distortion",
                     &theia::RadialDistUncalibratedAbsolutePose::
                         radial_distortion);

  py::class_<theia::UncalibratedRelativePose>(m, "UncalibratedRelativePose")
      .def(py::init<>())
      .def_readwrite("fundamental_matrix",
                     &theia::UncalibratedRelativePose::fundamental_matrix)
      .def_readwrite("focal_length1",
                     &theia::UncalibratedRelativePose::focal_length1)
      .def_readwrite("focal_length2",
                     &theia::UncalibratedRelativePose::focal_length2)
      .def_readwrite("rotation", &theia::UncalibratedRelativePose::rotation)
      .def_readwrite("position", &theia::UncalibratedRelativePose::position);

  py::class_<theia::RelativePose>(m, "RelativePose")
      .def(py::init<>())
      .def_readwrite("essential_matrix", &theia::RelativePose::essential_matrix)
      .def_readwrite("rotation", &theia::RelativePose::rotation)
      .def_readwrite("position", &theia::RelativePose::position);

  py::class_<theia::GeneralizedRayCorrespondence>(
      m, "GeneralizedRayCorrespondence")
      .def(py::init<>())
      .def_readwrite("origin1", &theia::GeneralizedRayCorrespondence::origin1)
      .def_readwrite("direction1",
                     &theia::GeneralizedRayCorrespondence::direction1)
      .def_readwrite("origin2", &theia::GeneralizedRayCorrespondence::origin2)
      .def_readwrite("direction2",
                     &theia::GeneralizedRayCorrespondence::direction2);

  py::class_<theia::RelativeRigInfo>(m, "RelativeRigInfo")
      .def(py::init<>())
      .def_readwrite("rotation", &theia::RelativeRigInfo::rotation)
      .def_readwrite("translation", &theia::RelativeRigInfo::translation)
      .def_readwrite("position", &theia::RelativeRigInfo::position)
      .def("ToTwoViewInfo",
           [](const theia::RelativeRigInfo& self) {
             theia::TwoViewInfo info;
             self.ToTwoViewInfo(&info);
             return info;
           });

  py::class_<theia::MonoDepthRelativePoseResult>(
      m, "MonoDepthRelativePoseResult")
      .def(py::init<>())
      .def_readwrite("rotation", &theia::MonoDepthRelativePoseResult::rotation)
      .def_readwrite("position", &theia::MonoDepthRelativePoseResult::position)
      .def_readwrite("scale", &theia::MonoDepthRelativePoseResult::scale)
      .def_readwrite("shift1", &theia::MonoDepthRelativePoseResult::shift1)
      .def_readwrite("shift2", &theia::MonoDepthRelativePoseResult::shift2)
      .def_readwrite("focal_length1",
                     &theia::MonoDepthRelativePoseResult::focal_length1)
      .def_readwrite("focal_length2",
                     &theia::MonoDepthRelativePoseResult::focal_length2);

  py::class_<theia::Plane>(m, "Plane")
      .def(py::init<>())
      .def_readwrite("point", &theia::Plane::point)
      .def_readwrite("unit_normal", &theia::Plane::unit_normal);

  py::class_<theia::RadialDistortionFeatureCorrespondence>(
      m, "RadialDistortionFeatureCorrespondence")
      .def(py::init<>())
      .def_readwrite(
          "feature_left",
          &theia::RadialDistortionFeatureCorrespondence::feature_left)
      .def_readwrite(
          "feature_right",
          &theia::RadialDistortionFeatureCorrespondence::feature_right)
      .def_readwrite("normalized_feature_left",
                     &theia::RadialDistortionFeatureCorrespondence::
                         normalized_feature_left)
      .def_readwrite("normalized_feature_right",
                     &theia::RadialDistortionFeatureCorrespondence::
                         normalized_feature_right)
      .def_readwrite("focal_length_estimate_left",
                     &theia::RadialDistortionFeatureCorrespondence::
                         focal_length_estimate_left)
      .def_readwrite("focal_length_estimate_right",
                     &theia::RadialDistortionFeatureCorrespondence::
                         focal_length_estimate_right)
      .def_readwrite(
          "min_radial_distortion",
          &theia::RadialDistortionFeatureCorrespondence::min_radial_distortion)
      .def_readwrite(
          "max_radial_distortion",
          &theia::RadialDistortionFeatureCorrespondence::max_radial_distortion);

  py::class_<theia::RadialDistUncalibratedAbsolutePoseMetaData>(
      m, "RadialDistUncalibratedAbsolutePoseMetaData")
      .def(py::init<>())
      .def_readwrite(
          "min_focal_length",
          &theia::RadialDistUncalibratedAbsolutePoseMetaData::min_focal_length)
      .def_readwrite(
          "max_focal_length",
          &theia::RadialDistUncalibratedAbsolutePoseMetaData::max_focal_length)
      .def_readwrite("min_radial_distortion",
                     &theia::RadialDistUncalibratedAbsolutePoseMetaData::
                         min_radial_distortion)
      .def_readwrite("max_radial_distortion",
                     &theia::RadialDistUncalibratedAbsolutePoseMetaData::
                         max_radial_distortion);

  // estimator ransac
  py::enum_<theia::RansacType>(m, "RansacType")
      .value("RANSAC", theia::RansacType::RANSAC)
      .value("PROSAC", theia::RansacType::PROSAC)
      .value("LMED", theia::RansacType::LMED)
      .value("EXHAUSTIVE", theia::RansacType::EXHAUSTIVE)
      .export_values();

  py::enum_<theia::PnPType>(m, "PnPType")
      .value("KNEIP", theia::PnPType::KNEIP)
      .value("DLS", theia::PnPType::DLS)
      .value("SQPnP", theia::PnPType::SQPnP)
      .value("MLPnP", theia::PnPType::MLPnP);
  // Do not export MLPnP at module scope: it would shadow the MLPnP() solver.
  m.attr("KNEIP") = theia::PnPType::KNEIP;
  m.attr("DLS") = theia::PnPType::DLS;
  // Do not export SQPnP at module scope either: it would shadow the SQPnP()
  // solver. Use PnPType.SQPnP.

  m.def("EstimateAbsolutePoseWithKnownOrientation",
        theia::EstimateAbsolutePoseWithKnownOrientationWrapper,
        py::arg("ransac_params"), py::arg("ransac_type"),
        py::arg("camera_orientation"), py::arg("normalized_correspondences"));
  m.def("EstimateCalibratedAbsolutePose",
        theia::EstimateCalibratedAbsolutePoseWrapper,
        py::arg("ransac_params"), py::arg("ransac_type"), py::arg("pnp_type"),
        py::arg("normalized_correspondences"));
  m.def("EstimateDominantPlaneFromPoints",
        theia::EstimateDominantPlaneFromPointsWrapper,
        py::arg("ransac_params"), py::arg("ransac_type"), py::arg("points"));

  m.def("EstimateEssentialMatrix", theia::EstimateEssentialMatrixWrapper,
        py::arg("ransac_params"), py::arg("ransac_type"),
        py::arg("normalized_correspondences"));
  m.def("EstimateFundamentalMatrix", theia::EstimateFundamentalMatrixWrapper,
        py::arg("ransac_params"), py::arg("ransac_type"),
        py::arg("correspondences"));
  m.def("EstimateHomography", theia::EstimateHomographyWrapper,
        py::arg("ransac_params"), py::arg("ransac_type"),
        py::arg("correspondences"));
  m.def("EstimateRadialHomographyMatrix",
        theia::EstimateRadialHomographyMatrixWrapper,
        py::arg("ransac_params"), py::arg("ransac_type"),
        py::arg("normalized_correspondences"));
  m.def("EstimateRelativePose", theia::EstimateRelativePoseWrapper,
        py::arg("ransac_params"), py::arg("ransac_type"),
        py::arg("normalized_correspondences"));
  m.def("EstimateRelativeRigInfo", theia::EstimateRelativeRigInfoWrapper,
        py::arg("ransac_params"), py::arg("central_matches"),
        py::arg("generalized_matches"));
  m.def("EstimateRelativeRigInfoUpright",
        theia::EstimateRelativeRigInfoUprightWrapper,
        py::arg("ransac_params"), py::arg("gravity_axis"), py::arg("matches"));
  m.def("EstimateMonoDepthRelativePose",
        theia::EstimateMonoDepthRelativePoseWrapper,
        py::arg("ransac_params"), py::arg("ransac_type"),
        py::arg("normalized_correspondences"),
        py::arg("depth_reprojection_weight") = 0.0);
  m.def("EstimateMonoDepthRelativePoseSharedFocal",
        theia::EstimateMonoDepthRelativePoseSharedFocalWrapper,
        py::arg("ransac_params"), py::arg("ransac_type"),
        py::arg("centered_correspondences"));
  m.def("EstimateMonoDepthRelativePoseVaryingFocal",
        theia::EstimateMonoDepthRelativePoseVaryingFocalWrapper,
        py::arg("ransac_params"), py::arg("ransac_type"),
        py::arg("centered_correspondences"));
  m.def("EstimateRelativePoseWithKnownOrientation",
        theia::EstimateRelativePoseWithKnownOrientationWrapper,
        py::arg("ransac_params"), py::arg("ransac_type"),
        py::arg("rotated_correspondences"));
  m.def("EstimateRigidTransformation2D3D",
        theia::EstimateRigidTransformation2D3DWrapper,
        py::arg("ransac_params"), py::arg("ransac_type"),
        py::arg("correspondences"));
  m.def("EstimateRigidTransformation2D3DNormalized",
        theia::EstimateRigidTransformation2D3DNormalizedWrapper,
        py::arg("ransac_params"), py::arg("ransac_type"),
        py::arg("normalized_correspondences"));
  m.def("EstimateSimilarityTransformation2D3D",
        theia::EstimateSimilarityTransformation2D3DWrapper,
        py::arg("ransac_params"), py::arg("ransac_type"),
        py::arg("correspondences"));
  m.def("EstimateTriangulation", theia::EstimateTriangulationWrapper,
        py::arg("ransac_params"), py::arg("cameras"), py::arg("features"));
  m.def("EstimateUncalibratedAbsolutePose",
        theia::EstimateUncalibratedAbsolutePoseWrapper,
        py::arg("ransac_params"), py::arg("ransac_type"),
        py::arg("normalized_correspondences"));
  m.def("EstimateRadialDistUncalibratedAbsolutePose",
        theia::EstimateRadialDistUncalibratedAbsolutePoseWrapper,
        py::arg("ransac_params"), py::arg("ransac_type"),
        py::arg("normalized_correspondences"), py::arg("meta_data"));
  m.def("EstimateUncalibratedRelativePose",
        theia::EstimateUncalibratedRelativePoseWrapper,
        py::arg("ransac_params"), py::arg("ransac_type"),
        py::arg("centered_correspondences"), py::arg("min_max_focal_length"));
}

}  // namespace sfm
}  // namespace pytheia
