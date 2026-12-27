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
#include "theia/sfm/pose/six_point_radial_distortion_homography.h"
#include "theia/sfm/twoview_info.h"

namespace pytheia {
namespace sfm {

void BindRansacEstimators(nb::module_& m) {
  nb::class_<theia::CameraAndFeatureCorrespondence2D3D>(
      m, "CameraAndFeatureCorrespondence2D3D")
      .def(nb::init<>())
      .def_rw("camera",
                     &theia::CameraAndFeatureCorrespondence2D3D::camera)
      .def_rw("observation",
                     &theia::CameraAndFeatureCorrespondence2D3D::observation)
      .def_rw("point3d",
                     &theia::CameraAndFeatureCorrespondence2D3D::point3d);

  nb::class_<theia::FeatureCorrespondence2D3D>(m, "FeatureCorrespondence2D3D")
      .def(nb::init<>())
      .def(nb::init<Eigen::Vector2d, Eigen::Vector3d>(), nb::arg("feature"),
           nb::arg("world_point"))
      .def_rw("feature", &theia::FeatureCorrespondence2D3D::feature)
      .def_rw("world_point",
                     &theia::FeatureCorrespondence2D3D::world_point);

  nb::class_<theia::CalibratedAbsolutePose>(m, "CalibratedAbsolutePose")
      .def(nb::init<>())
      .def_rw("rotation", &theia::CalibratedAbsolutePose::rotation)
      .def_rw("position", &theia::CalibratedAbsolutePose::position);

  nb::class_<theia::UncalibratedAbsolutePose>(m, "UncalibratedAbsolutePose")
      .def(nb::init<>())
      .def_rw("rotation", &theia::UncalibratedAbsolutePose::rotation)
      .def_rw("position", &theia::UncalibratedAbsolutePose::position)
      .def_rw("focal_length",
                     &theia::UncalibratedAbsolutePose::focal_length);

  nb::class_<theia::RadialDistUncalibratedAbsolutePose>(
      m, "RadialDistUncalibratedAbsolutePose")
      .def(nb::init<>())
      .def_rw("rotation",
                     &theia::RadialDistUncalibratedAbsolutePose::rotation)
      .def_rw("translation",
                     &theia::RadialDistUncalibratedAbsolutePose::translation)
      .def_rw(
          "focal_length",
          &theia::RadialDistUncalibratedAbsolutePose::focal_length)
      .def_rw("radial_distortion",
                     &theia::RadialDistUncalibratedAbsolutePose::
                         radial_distortion);

  nb::class_<theia::UncalibratedRelativePose>(m, "UncalibratedRelativePose")
      .def(nb::init<>())
      .def_rw("fundamental_matrix",
                     &theia::UncalibratedRelativePose::fundamental_matrix)
      .def_rw("focal_length1",
                     &theia::UncalibratedRelativePose::focal_length1)
      .def_rw("focal_length2",
                     &theia::UncalibratedRelativePose::focal_length2)
      .def_rw("rotation", &theia::UncalibratedRelativePose::rotation)
      .def_rw("position", &theia::UncalibratedRelativePose::position);

  nb::class_<theia::RelativePose>(m, "RelativePose")
      .def(nb::init<>())
      .def_rw("essential_matrix", &theia::RelativePose::essential_matrix)
      .def_rw("rotation", &theia::RelativePose::rotation)
      .def_rw("position", &theia::RelativePose::position);

  nb::class_<theia::RadialHomographyResult>(m, "RadialHomographyResult")
      .def(nb::init<>())
      .def_rw("H", &theia::RadialHomographyResult::H)
      .def_rw("l1", &theia::RadialHomographyResult::l1)
      .def_rw("l2", &theia::RadialHomographyResult::l2);

  nb::class_<theia::GeneralizedRayCorrespondence>(
      m, "GeneralizedRayCorrespondence")
      .def(nb::init<>())
      .def_rw("origin1", &theia::GeneralizedRayCorrespondence::origin1)
      .def_rw("direction1",
                     &theia::GeneralizedRayCorrespondence::direction1)
      .def_rw("origin2", &theia::GeneralizedRayCorrespondence::origin2)
      .def_rw("direction2",
                     &theia::GeneralizedRayCorrespondence::direction2);

  nb::class_<theia::RelativeRigInfo>(m, "RelativeRigInfo")
      .def(nb::init<>())
      .def_rw("rotation", &theia::RelativeRigInfo::rotation)
      .def_rw("translation", &theia::RelativeRigInfo::translation)
      .def_rw("position", &theia::RelativeRigInfo::position)
      .def("ToTwoViewInfo",
           [](const theia::RelativeRigInfo& self) {
             theia::TwoViewInfo info;
             self.ToTwoViewInfo(&info);
             return info;
           });

  nb::class_<theia::MonoDepthRelativePoseResult>(
      m, "MonoDepthRelativePoseResult")
      .def(nb::init<>())
      .def_rw("rotation", &theia::MonoDepthRelativePoseResult::rotation)
      .def_rw("position", &theia::MonoDepthRelativePoseResult::position)
      .def_rw("scale", &theia::MonoDepthRelativePoseResult::scale)
      .def_rw("shift1", &theia::MonoDepthRelativePoseResult::shift1)
      .def_rw("shift2", &theia::MonoDepthRelativePoseResult::shift2)
      .def_rw("focal_length1",
                     &theia::MonoDepthRelativePoseResult::focal_length1)
      .def_rw("focal_length2",
                     &theia::MonoDepthRelativePoseResult::focal_length2);

  nb::class_<theia::Plane>(m, "Plane")
      .def(nb::init<>())
      .def_rw("point", &theia::Plane::point)
      .def_rw("unit_normal", &theia::Plane::unit_normal);

  nb::class_<theia::RadialDistortionFeatureCorrespondence>(
      m, "RadialDistortionFeatureCorrespondence")
      .def(nb::init<>())
      .def_rw(
          "feature_left",
          &theia::RadialDistortionFeatureCorrespondence::feature_left)
      .def_rw(
          "feature_right",
          &theia::RadialDistortionFeatureCorrespondence::feature_right)
      .def_rw("normalized_feature_left",
                     &theia::RadialDistortionFeatureCorrespondence::
                         normalized_feature_left)
      .def_rw("normalized_feature_right",
                     &theia::RadialDistortionFeatureCorrespondence::
                         normalized_feature_right)
      .def_rw("focal_length_estimate_left",
                     &theia::RadialDistortionFeatureCorrespondence::
                         focal_length_estimate_left)
      .def_rw("focal_length_estimate_right",
                     &theia::RadialDistortionFeatureCorrespondence::
                         focal_length_estimate_right)
      .def_rw(
          "min_radial_distortion",
          &theia::RadialDistortionFeatureCorrespondence::min_radial_distortion)
      .def_rw(
          "max_radial_distortion",
          &theia::RadialDistortionFeatureCorrespondence::max_radial_distortion);

  nb::class_<theia::RadialDistUncalibratedAbsolutePoseMetaData>(
      m, "RadialDistUncalibratedAbsolutePoseMetaData")
      .def(nb::init<>())
      .def_rw(
          "min_focal_length",
          &theia::RadialDistUncalibratedAbsolutePoseMetaData::min_focal_length)
      .def_rw(
          "max_focal_length",
          &theia::RadialDistUncalibratedAbsolutePoseMetaData::max_focal_length)
      .def_rw("min_radial_distortion",
                     &theia::RadialDistUncalibratedAbsolutePoseMetaData::
                         min_radial_distortion)
      .def_rw("max_radial_distortion",
                     &theia::RadialDistUncalibratedAbsolutePoseMetaData::
                         max_radial_distortion);

  // estimator ransac
  MakeEnum<theia::RansacType>(m, "RansacType")
      .value("RANSAC", theia::RansacType::RANSAC)
      .value("PROSAC", theia::RansacType::PROSAC)
      .value("LMED", theia::RansacType::LMED)
      .value("EXHAUSTIVE", theia::RansacType::EXHAUSTIVE)
      .export_values();

  MakeEnum<theia::PnPType>(m, "PnPType")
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
        nb::arg("ransac_params"), nb::arg("ransac_type"),
        nb::arg("camera_orientation"), nb::arg("normalized_correspondences"), ReleaseGil());
  m.def("EstimateCalibratedAbsolutePose",
        theia::EstimateCalibratedAbsolutePoseWrapper,
        nb::arg("ransac_params"), nb::arg("ransac_type"), nb::arg("pnp_type"),
        nb::arg("normalized_correspondences"), ReleaseGil());
  m.def("EstimateDominantPlaneFromPoints",
        theia::EstimateDominantPlaneFromPointsWrapper,
        nb::arg("ransac_params"), nb::arg("ransac_type"), nb::arg("points"), ReleaseGil());

  m.def("EstimateEssentialMatrix", theia::EstimateEssentialMatrixWrapper,
        nb::arg("ransac_params"), nb::arg("ransac_type"),
        nb::arg("normalized_correspondences"), ReleaseGil());
  m.def("EstimateFundamentalMatrix", theia::EstimateFundamentalMatrixWrapper,
        nb::arg("ransac_params"), nb::arg("ransac_type"),
        nb::arg("correspondences"), ReleaseGil());
  m.def("EstimateHomography", theia::EstimateHomographyWrapper,
        nb::arg("ransac_params"), nb::arg("ransac_type"),
        nb::arg("correspondences"), ReleaseGil());
  nb::class_<theia::RadialHomographyResult>(m, "RadialHomographyResult")
      .def_ro("H", &theia::RadialHomographyResult::H)
      .def_ro("l1", &theia::RadialHomographyResult::l1)
      .def_ro("l2", &theia::RadialHomographyResult::l2);
  m.def("EstimateRadialHomographyMatrix",
        theia::EstimateRadialHomographyMatrixWrapper,
        nb::arg("ransac_params"), nb::arg("ransac_type"),
        nb::arg("normalized_correspondences"), ReleaseGil());
  m.def("EstimateRelativePose", theia::EstimateRelativePoseWrapper,
        nb::arg("ransac_params"), nb::arg("ransac_type"),
        nb::arg("normalized_correspondences"), ReleaseGil());
  m.def("EstimateRelativeRigInfo", theia::EstimateRelativeRigInfoWrapper,
        nb::arg("ransac_params"), nb::arg("central_matches"),
        nb::arg("generalized_matches"), ReleaseGil());
  m.def("EstimateRelativeRigInfoUpright",
        theia::EstimateRelativeRigInfoUprightWrapper,
        nb::arg("ransac_params"), nb::arg("gravity_axis"), nb::arg("matches"), ReleaseGil());
  m.def("EstimateMonoDepthRelativePose",
        theia::EstimateMonoDepthRelativePoseWrapper,
        nb::arg("ransac_params"), nb::arg("ransac_type"),
        nb::arg("normalized_correspondences"),
        nb::arg("depth_reprojection_weight") = 0.0, ReleaseGil());
  m.def("EstimateMonoDepthRelativePoseSharedFocal",
        theia::EstimateMonoDepthRelativePoseSharedFocalWrapper,
        nb::arg("ransac_params"), nb::arg("ransac_type"),
        nb::arg("centered_correspondences"), ReleaseGil());
  m.def("EstimateMonoDepthRelativePoseVaryingFocal",
        theia::EstimateMonoDepthRelativePoseVaryingFocalWrapper,
        nb::arg("ransac_params"), nb::arg("ransac_type"),
        nb::arg("centered_correspondences"), ReleaseGil());
  m.def("EstimateRelativePoseWithKnownOrientation",
        theia::EstimateRelativePoseWithKnownOrientationWrapper,
        nb::arg("ransac_params"), nb::arg("ransac_type"),
        nb::arg("rotated_correspondences"), ReleaseGil());
  m.def("EstimateRigidTransformation2D3D",
        theia::EstimateRigidTransformation2D3DWrapper,
        nb::arg("ransac_params"), nb::arg("ransac_type"),
        nb::arg("correspondences"), ReleaseGil());
  m.def("EstimateRigidTransformation2D3DNormalized",
        theia::EstimateRigidTransformation2D3DNormalizedWrapper,
        nb::arg("ransac_params"), nb::arg("ransac_type"),
        nb::arg("normalized_correspondences"), ReleaseGil());
  m.def("EstimateSimilarityTransformation2D3D",
        theia::EstimateSimilarityTransformation2D3DWrapper,
        nb::arg("ransac_params"), nb::arg("ransac_type"),
        nb::arg("correspondences"), ReleaseGil());
  m.def("EstimateTriangulation", theia::EstimateTriangulationWrapper,
        nb::arg("ransac_params"), nb::arg("cameras"), nb::arg("features"), ReleaseGil());
  m.def("EstimateUncalibratedAbsolutePose",
        theia::EstimateUncalibratedAbsolutePoseWrapper,
        nb::arg("ransac_params"), nb::arg("ransac_type"),
        nb::arg("normalized_correspondences"), ReleaseGil());
  m.def("EstimateRadialDistUncalibratedAbsolutePose",
        theia::EstimateRadialDistUncalibratedAbsolutePoseWrapper,
        nb::arg("ransac_params"), nb::arg("ransac_type"),
        nb::arg("normalized_correspondences"), nb::arg("meta_data"), ReleaseGil());
  m.def("EstimateUncalibratedRelativePose",
        theia::EstimateUncalibratedRelativePoseWrapper,
        nb::arg("ransac_params"), nb::arg("ransac_type"),
        nb::arg("centered_correspondences"), nb::arg("min_max_focal_length"), ReleaseGil());
}

}  // namespace sfm
}  // namespace pytheia
