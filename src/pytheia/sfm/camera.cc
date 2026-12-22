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

void BindCamera(py::module& m) {
  m.def("ComposeProjectionMatrix", theia::ComposeProjectionMatrixWrapper,
        py::arg("calibration_matrix"), py::arg("rotation"),
        py::arg("position"));
  m.def("DecomposeProjectionMatrix", theia::DecomposeProjectionMatrixWrapper,
        py::arg("pmatrix"));
  m.def("CalibrationMatrixToIntrinsics",
        theia::CalibrationMatrixToIntrinsicsWrapper,
        py::arg("calibration_matrix"));
  m.def("IntrinsicsToCalibrationMatrix",
        theia::IntrinsicsToCalibrationMatrixWrapper,
        py::arg("focal_length"), py::arg("skew"), py::arg("aspect_ratio"),
        py::arg("principal_point_x"), py::arg("principal_point_y"));

  py::class_<theia::Camera, std::shared_ptr<theia::Camera>>(m, "Camera")
      .def(py::init())
      .def(py::init<theia::Camera>(), py::arg("camera"))
      .def(py::init<theia::CameraIntrinsicsModelType>(),
           py::arg("camera_type"))
      .def("DeepCopy", &theia::Camera::DeepCopy, py::arg("camera"))
      .def("CameraIntrinsics",
           &theia::Camera::CameraIntrinsics,
           py::return_value_policy::reference_internal)
      .def("SetFromCameraIntrinsicsPriors",
           &theia::Camera::SetFromCameraIntrinsicsPriors,
           py::arg("prior"))
      .def("CameraIntrinsicsPriorFromIntrinsics",
           &theia::Camera::CameraIntrinsicsPriorFromIntrinsics)
      .def("GetCameraIntrinsicsModelType",
           &theia::Camera::GetCameraIntrinsicsModelType)
      .def("SetCameraIntrinsicsModelType",
           &theia::Camera::SetCameraIntrinsicsModelType,
           py::arg("camera_model_type"))
      .def("InitializeFromProjectionMatrix",
           &theia::Camera::InitializeFromProjectionMatrix,
           py::arg("image_width"), py::arg("image_height"),
           py::arg("projection_matrix"))
      .def("GetCalibrationMatrix", &theia::Camera::GetCalibrationMatrixWrapper)
      .def("GetProjectionMatrix", &theia::Camera::GetProjectionMatrixWrapper)
      .def("FocalLength", &theia::Camera::FocalLength)
      .def("SetFocalLength", &theia::Camera::SetFocalLength,
           py::arg("focal_length"))
      .def("ImageHeight", &theia::Camera::ImageHeight)
      .def("ImageWidth", &theia::Camera::ImageWidth)
      .def("SetImageSize", &theia::Camera::SetImageSize,
           py::arg("image_width"), py::arg("image_height"))
      .def("PrincipalPointX", &theia::Camera::PrincipalPointX)
      .def("PrincipalPointY", &theia::Camera::PrincipalPointY)
      .def("SetPrincipalPoint", &theia::Camera::SetPrincipalPoint,
           py::arg("principal_point_x"), py::arg("principal_point_y"))
      .def("GetOrientationAsAngleAxis",
           &theia::Camera::GetOrientationAsAngleAxis)
      .def("GetOrientationAsRotationMatrix",
           &theia::Camera::GetOrientationAsRotationMatrix)
      .def("SetOrientationFromAngleAxis",
           &theia::Camera::SetOrientationFromAngleAxis,
           py::arg("angle_axis"))
      .def("SetOrientationFromRotationMatrix",
           &theia::Camera::SetOrientationFromRotationMatrix,
           py::arg("rotation"))
      .def("GetPosition", &theia::Camera::GetPosition)
      .def("SetPosition", &theia::Camera::SetPosition, py::arg("position"))
      .def("PrintCameraIntrinsics", &theia::Camera::PrintCameraIntrinsics)
      .def("PixelToNormalizedCoordinates",
           &theia::Camera::PixelToNormalizedCoordinates, py::arg("pixel"))
      .def("PixelToUnitDepthRay", &theia::Camera::PixelToUnitDepthRay,
           py::arg("pixel"))
      .def("ProjectPoint", (std::tuple<double, Eigen::Vector2d> (theia::Camera::*)(const Eigen::Vector4d&)) &theia::Camera::ProjectPointWrapper,
           py::arg("point"))
      .def("ProjectPoint", (std::tuple<double, Eigen::Vector2d> (theia::Camera::*)(const Eigen::Vector3d&)) &theia::Camera::ProjectPointWrapper,
           py::arg("point"))
      ;

  py::enum_<theia::CameraIntrinsicsModelType>(m, "CameraIntrinsicsModelType")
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

  py::class_<theia::CameraIntrinsicsPrior>(m, "CameraIntrinsicsPrior")
      .def(py::init())
      .def_readwrite("image_width", &theia::CameraIntrinsicsPrior::image_width)
      .def_readwrite("image_height",
                     &theia::CameraIntrinsicsPrior::image_height)
      .def_readwrite(
          "camera_intrinsics_model_type",
          &theia::CameraIntrinsicsPrior::camera_intrinsics_model_type)
      .def_readwrite("focal_length",
                     &theia::CameraIntrinsicsPrior::focal_length)
      .def_readwrite("principal_point",
                     &theia::CameraIntrinsicsPrior::principal_point)
      .def_readwrite("aspect_ratio",
                     &theia::CameraIntrinsicsPrior::aspect_ratio)
      .def_readwrite("skew", &theia::CameraIntrinsicsPrior::skew)
      .def_readwrite("radial_distortion",
                     &theia::CameraIntrinsicsPrior::radial_distortion)
      .def_readwrite("tangential_distortion",
                     &theia::CameraIntrinsicsPrior::tangential_distortion)
      .def_readwrite("radial_distortion_6",
                     &theia::CameraIntrinsicsPrior::radial_distortion_6)
      .def_readwrite("thin_prism_distortion",
                     &theia::CameraIntrinsicsPrior::thin_prism_distortion)
      .def_readwrite("position", &theia::CameraIntrinsicsPrior::position)
      .def_readwrite("orientation", &theia::CameraIntrinsicsPrior::orientation)
      .def_readwrite("latitude", &theia::CameraIntrinsicsPrior::latitude)
      .def_readwrite("longitude", &theia::CameraIntrinsicsPrior::longitude)
      .def_readwrite("altitude", &theia::CameraIntrinsicsPrior::altitude)

      ;
}

}  // namespace sfm
}  // namespace pytheia
