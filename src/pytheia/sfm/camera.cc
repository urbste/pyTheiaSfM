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

#include <memory>

#include "theia/sfm/camera/camera.h"
#include "theia/sfm/camera/camera_wrapper.h"
#include "theia/sfm/camera_intrinsics_prior.h"

namespace pytheia {
namespace sfm {

void BindCamera(nb::module_& m) {
  m.def("ComposeProjectionMatrix", theia::ComposeProjectionMatrixWrapper,
        nb::arg("calibration_matrix"), nb::arg("rotation"),
        nb::arg("position"));
  m.def("DecomposeProjectionMatrix", theia::DecomposeProjectionMatrixWrapper,
        nb::arg("pmatrix"));
  m.def("CalibrationMatrixToIntrinsics",
        theia::CalibrationMatrixToIntrinsicsWrapper,
        nb::arg("calibration_matrix"));
  m.def("IntrinsicsToCalibrationMatrix",
        theia::IntrinsicsToCalibrationMatrixWrapper,
        nb::arg("focal_length"), nb::arg("skew"), nb::arg("aspect_ratio"),
        nb::arg("principal_point_x"), nb::arg("principal_point_y"));

  nb::class_<theia::Camera>(m, "Camera")
      .def(nb::init<>())
      .def(nb::init<theia::Camera>(), nb::arg("camera"))
      .def(nb::init<theia::CameraIntrinsicsModelType>(),
           nb::arg("camera_type"))
      .def("DeepCopy", &theia::Camera::DeepCopy, nb::arg("camera"))
      .def("CameraIntrinsics",
           &theia::Camera::CameraIntrinsics,
           nb::rv_policy::reference_internal)
      .def("SetFromCameraIntrinsicsPriors",
           &theia::Camera::SetFromCameraIntrinsicsPriors,
           nb::arg("prior"))
      .def("CameraIntrinsicsPriorFromIntrinsics",
           &theia::Camera::CameraIntrinsicsPriorFromIntrinsics)
      .def("GetCameraIntrinsicsModelType",
           &theia::Camera::GetCameraIntrinsicsModelType)
      .def("SetCameraIntrinsicsModelType",
           &theia::Camera::SetCameraIntrinsicsModelType,
           nb::arg("camera_model_type"))
      .def("InitializeFromProjectionMatrix",
           &theia::Camera::InitializeFromProjectionMatrix,
           nb::arg("image_width"), nb::arg("image_height"),
           nb::arg("projection_matrix"))
      .def("GetCalibrationMatrix", &theia::Camera::GetCalibrationMatrixWrapper)
      .def("GetProjectionMatrix", &theia::Camera::GetProjectionMatrixWrapper)
      .def("FocalLength", &theia::Camera::FocalLength)
      .def("SetFocalLength", &theia::Camera::SetFocalLength,
           nb::arg("focal_length"))
      .def("ImageHeight", &theia::Camera::ImageHeight)
      .def("ImageWidth", &theia::Camera::ImageWidth)
      .def("SetImageSize", &theia::Camera::SetImageSize,
           nb::arg("image_width"), nb::arg("image_height"))
      .def("PrincipalPointX", &theia::Camera::PrincipalPointX)
      .def("PrincipalPointY", &theia::Camera::PrincipalPointY)
      .def("SetPrincipalPoint", &theia::Camera::SetPrincipalPoint,
           nb::arg("principal_point_x"), nb::arg("principal_point_y"))
      .def("GetOrientationAsAngleAxis",
           &theia::Camera::GetOrientationAsAngleAxis)
      .def("GetOrientationAsRotationMatrix",
           &theia::Camera::GetOrientationAsRotationMatrix)
      .def("SetOrientationFromAngleAxis",
           &theia::Camera::SetOrientationFromAngleAxis,
           nb::arg("angle_axis"))
      .def("SetOrientationFromRotationMatrix",
           &theia::Camera::SetOrientationFromRotationMatrix,
           nb::arg("rotation"))
      .def("GetPosition", &theia::Camera::GetPosition)
      .def("SetPosition", &theia::Camera::SetPosition, nb::arg("position"))
      .def("PrintCameraIntrinsics", &theia::Camera::PrintCameraIntrinsics)
      .def("PixelToNormalizedCoordinates",
           &theia::Camera::PixelToNormalizedCoordinates, nb::arg("pixel"))
      .def("PixelToUnitDepthRay", &theia::Camera::PixelToUnitDepthRay,
           nb::arg("pixel"))
      .def("ProjectPoint", (std::tuple<double, Eigen::Vector2d> (theia::Camera::*)(const Eigen::Vector4d&)) &theia::Camera::ProjectPointWrapper,
           nb::arg("point"))
      .def("ProjectPoint", (std::tuple<double, Eigen::Vector2d> (theia::Camera::*)(const Eigen::Vector3d&)) &theia::Camera::ProjectPointWrapper,
           nb::arg("point"))
      ;

  MakeEnum<theia::CameraIntrinsicsModelType>(m, "CameraIntrinsicsModelType")
      .value("INVALID", theia::CameraIntrinsicsModelType::INVALID)
      .value("PINHOLE", theia::CameraIntrinsicsModelType::PINHOLE)
      .value("PINHOLE_RADIAL_TANGENTIAL",
             theia::CameraIntrinsicsModelType::PINHOLE_RADIAL_TANGENTIAL)
      .value("FISHEYE", theia::CameraIntrinsicsModelType::FISHEYE)
      .value("FOV", theia::CameraIntrinsicsModelType::FOV)
      .value("DIVISION_UNDISTORTION",
             theia::CameraIntrinsicsModelType::DIVISION_UNDISTORTION)
      .value("DOUBLE_SPHERE", theia::CameraIntrinsicsModelType::DOUBLE_SPHERE)
      .value("EXTENDED_UNIFIED",
             theia::CameraIntrinsicsModelType::EXTENDED_UNIFIED)
      .value("ORTHOGRAPHIC", theia::CameraIntrinsicsModelType::ORTHOGRAPHIC)
      .value("FULL_OPENCV", theia::CameraIntrinsicsModelType::FULL_OPENCV)
      .value("RADIAL_FISHEYE", theia::CameraIntrinsicsModelType::RADIAL_FISHEYE)
      .value("THIN_PRISM_FISHEYE",
             theia::CameraIntrinsicsModelType::THIN_PRISM_FISHEYE)
      .value("RAD_TAN_THIN_PRISM_FISHEYE",
             theia::CameraIntrinsicsModelType::RAD_TAN_THIN_PRISM_FISHEYE)
      .export_values();

  nb::class_<theia::CameraIntrinsicsPrior>(m, "CameraIntrinsicsPrior")
      .def(nb::init<>())
      .def_rw("image_width", &theia::CameraIntrinsicsPrior::image_width)
      .def_rw("image_height",
                     &theia::CameraIntrinsicsPrior::image_height)
      .def_rw(
          "camera_intrinsics_model_type",
          &theia::CameraIntrinsicsPrior::camera_intrinsics_model_type)
      .def_rw("focal_length",
                     &theia::CameraIntrinsicsPrior::focal_length)
      .def_rw("principal_point",
                     &theia::CameraIntrinsicsPrior::principal_point)
      .def_rw("aspect_ratio",
                     &theia::CameraIntrinsicsPrior::aspect_ratio)
      .def_rw("skew", &theia::CameraIntrinsicsPrior::skew)
      .def_rw("radial_distortion",
                     &theia::CameraIntrinsicsPrior::radial_distortion)
      .def_rw("tangential_distortion",
                     &theia::CameraIntrinsicsPrior::tangential_distortion)
      .def_rw("radial_distortion_6",
                     &theia::CameraIntrinsicsPrior::radial_distortion_6)
      .def_rw("thin_prism_distortion",
                     &theia::CameraIntrinsicsPrior::thin_prism_distortion)
      .def_rw("position", &theia::CameraIntrinsicsPrior::position)
      .def_rw("orientation", &theia::CameraIntrinsicsPrior::orientation)
      .def_rw("latitude", &theia::CameraIntrinsicsPrior::latitude)
      .def_rw("longitude", &theia::CameraIntrinsicsPrior::longitude)
      .def_rw("altitude", &theia::CameraIntrinsicsPrior::altitude)

      ;
}

}  // namespace sfm
}  // namespace pytheia
