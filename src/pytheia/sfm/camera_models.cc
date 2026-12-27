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
#include <string>

#include "theia/sfm/camera/camera_intrinsics_model.h"
#include "theia/sfm/camera/division_undistortion_camera_model.h"
#include "theia/sfm/camera/double_sphere_camera_model.h"
#include "theia/sfm/camera/extended_unified_camera_model.h"
#include "theia/sfm/camera/fisheye_camera_model.h"
#include "theia/sfm/camera/fov_camera_model.h"
#include "theia/sfm/camera/full_opencv_camera_model.h"
#include "theia/sfm/camera/orthographic_camera_model.h"
#include "theia/sfm/camera/pinhole_camera_model.h"
#include "theia/sfm/camera/pinhole_radial_tangential_camera_model.h"
#include "theia/sfm/camera/rad_tan_thin_prism_fisheye_camera_model.h"
#include "theia/sfm/camera/radial_fisheye_camera_model.h"
#include "theia/sfm/camera/thin_prism_fisheye_camera_model.h"
#include "theia/sfm/camera_intrinsics_prior.h"

namespace pytheia {
namespace sfm {

namespace {

template <int N>
void AddIntrinsicsPriorType(nb::module_& m, const std::string& name) {
  nb::class_<theia::Prior<N>>(m, ("Prior" + name).c_str())
      .def(nb::init<>())
      .def_prop_rw("is_set",
                   BoolGetter(&theia::Prior<N>::is_set),
                   BoolSetter(&theia::Prior<N>::is_set))
      .def_prop_rw("value",
                    &theia::Prior<N>::GetParametersValues,
                    &theia::Prior<N>::SetParametersValues);
}

using IntrinsicsModelClass =
    nb::class_<theia::CameraIntrinsicsModel>;

// Registers a camera intrinsics model with the members which every model has.
// The distortion parameters are added by the caller.
template <typename Model>
nb::class_<Model> BindCameraModel(
    nb::module_& m, const char* name, const IntrinsicsModelClass& base) {
  nb::class_<Model> model(m, name, base);
  model.def(nb::init<>())
      .def("Type", &Model::Type)
      .def("NumParameters", &Model::NumParameters)
      .def("SetFromCameraIntrinsicsPriors",
           &Model::SetFromCameraIntrinsicsPriors, nb::arg("prior"))
      .def("CameraIntrinsicsPriorFromIntrinsics",
           &Model::CameraIntrinsicsPriorFromIntrinsics)
      .def("GetSubsetFromOptimizeIntrinsicsType",
           &Model::GetSubsetFromOptimizeIntrinsicsType,
           nb::arg("intrinsics_to_optimize"))
      .def("GetCalibrationMatrix", &Model::GetCalibrationMatrix,
           nb::arg("kmatrix"))
      .def("PrintIntrinsics", &Model::PrintIntrinsics)
      .def_prop_ro("kIntrinsicsSize", &Model::NumParameters)
      .def("AspectRatio", &Model::AspectRatio)
      .def("SetAspectRatio", &Model::SetAspectRatio, nb::arg("aspect_ratio"));
  return model;
}

}  // namespace

void BindCameraModels(nb::module_& m) {
  AddIntrinsicsPriorType<1>(m, "Scalar");
  AddIntrinsicsPriorType<2>(m, "Vector2d");
  AddIntrinsicsPriorType<3>(m, "Vector3d");
  AddIntrinsicsPriorType<4>(m, "Vector4d");
  AddIntrinsicsPriorType<6>(m, "Vector6d");

  // The abstract base class has to be registered before the models.
  IntrinsicsModelClass camera_intrinsics_model(m, "CameraIntrinsicsModel");
  camera_intrinsics_model
      .def("SetFocalLength", &theia::CameraIntrinsicsModel::SetFocalLength,
           nb::arg("focal_length"))
      .def("FocalLength", &theia::CameraIntrinsicsModel::FocalLength)
      .def("PrincipalPointX", &theia::CameraIntrinsicsModel::PrincipalPointX)
      .def("PrincipalPointY", &theia::CameraIntrinsicsModel::PrincipalPointY)
      .def("SetPrincipalPoint",
           &theia::CameraIntrinsicsModel::SetPrincipalPoint,
           nb::arg("principal_point_x"), nb::arg("principal_point_y"))
      .def("CameraToImageCoordinates",
           &theia::CameraIntrinsicsModel::CameraToImageCoordinates,
           nb::arg("point"))
      .def("ImageToCameraCoordinates",
           &theia::CameraIntrinsicsModel::ImageToCameraCoordinates,
           nb::arg("pixel"))
      .def("GetParameter", &theia::CameraIntrinsicsModel::GetParameter,
           nb::arg("parameter_index"))
      .def("SetParameter", &theia::CameraIntrinsicsModel::SetParameter,
           nb::arg("parameter_index"), nb::arg("parameter_value"));

  BindCameraModel<theia::FisheyeCameraModel>(
      m, "FisheyeCameraModel", camera_intrinsics_model)
      .def("Skew", &theia::FisheyeCameraModel::Skew)
      .def("SetSkew", &theia::FisheyeCameraModel::SetSkew, nb::arg("skew"))
      .def("RadialDistortion1", &theia::FisheyeCameraModel::RadialDistortion1)
      .def("RadialDistortion2", &theia::FisheyeCameraModel::RadialDistortion2)
      .def("RadialDistortion3", &theia::FisheyeCameraModel::RadialDistortion3)
      .def("RadialDistortion4", &theia::FisheyeCameraModel::RadialDistortion4)
      .def("SetRadialDistortion",
           &theia::FisheyeCameraModel::SetRadialDistortion,
           nb::arg("radial_distortion_1"), nb::arg("radial_distortion_2"),
           nb::arg("radial_distortion_3"), nb::arg("radial_distortion_4"));

  BindCameraModel<theia::PinholeRadialTangentialCameraModel>(
      m, "PinholeRadialTangentialCameraModel", camera_intrinsics_model)
      .def("Skew", &theia::PinholeRadialTangentialCameraModel::Skew)
      .def("SetSkew", &theia::PinholeRadialTangentialCameraModel::SetSkew,
           nb::arg("skew"))
      .def("RadialDistortion1",
           &theia::PinholeRadialTangentialCameraModel::RadialDistortion1)
      .def("RadialDistortion2",
           &theia::PinholeRadialTangentialCameraModel::RadialDistortion2)
      .def("RadialDistortion3",
           &theia::PinholeRadialTangentialCameraModel::RadialDistortion3)
      .def("TangentialDistortion1",
           &theia::PinholeRadialTangentialCameraModel::TangentialDistortion1)
      .def("TangentialDistortion2",
           &theia::PinholeRadialTangentialCameraModel::TangentialDistortion2)
      .def("SetRadialDistortion",
           &theia::PinholeRadialTangentialCameraModel::SetRadialDistortion,
           nb::arg("radial_distortion_1"), nb::arg("radial_distortion_2"),
           nb::arg("radial_distortion_3"))
      .def("SetTangentialDistortion",
           &theia::PinholeRadialTangentialCameraModel::SetTangentialDistortion,
           nb::arg("tangential_distortion_1"),
           nb::arg("tangential_distortion_2"));

  BindCameraModel<theia::DivisionUndistortionCameraModel>(
      m, "DivisionUndistortionCameraModel", camera_intrinsics_model)
      .def("RadialDistortion1",
           &theia::DivisionUndistortionCameraModel::RadialDistortion1)
      .def("SetRadialDistortion",
           &theia::DivisionUndistortionCameraModel::SetRadialDistortion,
           nb::arg("radial_distortion_1"));

  BindCameraModel<theia::DoubleSphereCameraModel>(
      m, "DoubleSphereCameraModel", camera_intrinsics_model)
      .def("Skew", &theia::DoubleSphereCameraModel::Skew)
      .def("SetSkew", &theia::DoubleSphereCameraModel::SetSkew,
           nb::arg("skew"))
      .def("Alpha", &theia::DoubleSphereCameraModel::Alpha)
      .def("Xi", &theia::DoubleSphereCameraModel::Xi)
      .def("SetAlphaXiDistortion",
           &theia::DoubleSphereCameraModel::SetAlphaXiDistortion,
           nb::arg("alpha"), nb::arg("xi"));

  BindCameraModel<theia::ExtendedUnifiedCameraModel>(
      m, "ExtendedUnifiedCameraModel", camera_intrinsics_model)
      .def("Skew", &theia::ExtendedUnifiedCameraModel::Skew)
      .def("SetSkew", &theia::ExtendedUnifiedCameraModel::SetSkew,
           nb::arg("skew"))
      .def("Alpha", &theia::ExtendedUnifiedCameraModel::Alpha)
      .def("Beta", &theia::ExtendedUnifiedCameraModel::Beta)
      .def("SetAlphaBetaDistortion",
           &theia::ExtendedUnifiedCameraModel::SetAlphaBetaDistortion,
           nb::arg("alpha"), nb::arg("beta"));

  BindCameraModel<theia::PinholeCameraModel>(
      m, "PinholeCameraModel", camera_intrinsics_model)
      .def("Skew", &theia::PinholeCameraModel::Skew)
      .def("SetSkew", &theia::PinholeCameraModel::SetSkew, nb::arg("skew"))
      .def("RadialDistortion1", &theia::PinholeCameraModel::RadialDistortion1)
      .def("RadialDistortion2", &theia::PinholeCameraModel::RadialDistortion2)
      .def("SetRadialDistortion",
           &theia::PinholeCameraModel::SetRadialDistortion,
           nb::arg("radial_distortion_1"), nb::arg("radial_distortion_2"));

  BindCameraModel<theia::OrthographicCameraModel>(
      m, "OrthographicCameraModel", camera_intrinsics_model)
      .def("Skew", &theia::OrthographicCameraModel::Skew)
      .def("SetSkew", &theia::OrthographicCameraModel::SetSkew,
           nb::arg("skew"))
      .def("RadialDistortion1",
           &theia::OrthographicCameraModel::RadialDistortion1)
      .def("RadialDistortion2",
           &theia::OrthographicCameraModel::RadialDistortion2)
      .def("SetRadialDistortion",
           &theia::OrthographicCameraModel::SetRadialDistortion,
           nb::arg("radial_distortion_1"), nb::arg("radial_distortion_2"));

  BindCameraModel<theia::FOVCameraModel>(
      m, "FOVCameraModel", camera_intrinsics_model)
      .def("RadialDistortion1", &theia::FOVCameraModel::RadialDistortion1)
      .def("SetRadialDistortion", &theia::FOVCameraModel::SetRadialDistortion,
           nb::arg("radial_distortion_1"));

  BindCameraModel<theia::FullOpenCVCameraModel>(
      m, "FullOpenCVCameraModel", camera_intrinsics_model)
      .def("RadialDistortion1", &theia::FullOpenCVCameraModel::RadialDistortion1)
      .def("RadialDistortion2", &theia::FullOpenCVCameraModel::RadialDistortion2)
      .def("RadialDistortion3", &theia::FullOpenCVCameraModel::RadialDistortion3)
      .def("RadialDistortion4", &theia::FullOpenCVCameraModel::RadialDistortion4)
      .def("RadialDistortion5", &theia::FullOpenCVCameraModel::RadialDistortion5)
      .def("RadialDistortion6", &theia::FullOpenCVCameraModel::RadialDistortion6)
      .def("TangentialDistortion1", &theia::FullOpenCVCameraModel::TangentialDistortion1)
      .def("TangentialDistortion2", &theia::FullOpenCVCameraModel::TangentialDistortion2)
      .def("SetRadialDistortion", &theia::FullOpenCVCameraModel::SetRadialDistortion,
           nb::arg("radial_distortion_1"), nb::arg("radial_distortion_2"), nb::arg("radial_distortion_3"), nb::arg("radial_distortion_4"), nb::arg("radial_distortion_5"), nb::arg("radial_distortion_6"))
      .def("SetTangentialDistortion", &theia::FullOpenCVCameraModel::SetTangentialDistortion,
           nb::arg("tangential_distortion_1"), nb::arg("tangential_distortion_2"));

  BindCameraModel<theia::RadialFisheyeCameraModel>(
      m, "RadialFisheyeCameraModel", camera_intrinsics_model)
      .def("RadialDistortion1", &theia::RadialFisheyeCameraModel::RadialDistortion1)
      .def("RadialDistortion2", &theia::RadialFisheyeCameraModel::RadialDistortion2)
      .def("SetRadialDistortion", &theia::RadialFisheyeCameraModel::SetRadialDistortion,
           nb::arg("radial_distortion_1"), nb::arg("radial_distortion_2"));

  BindCameraModel<theia::ThinPrismFisheyeCameraModel>(
      m, "ThinPrismFisheyeCameraModel", camera_intrinsics_model)
      .def("RadialDistortion1", &theia::ThinPrismFisheyeCameraModel::RadialDistortion1)
      .def("RadialDistortion2", &theia::ThinPrismFisheyeCameraModel::RadialDistortion2)
      .def("RadialDistortion3", &theia::ThinPrismFisheyeCameraModel::RadialDistortion3)
      .def("RadialDistortion4", &theia::ThinPrismFisheyeCameraModel::RadialDistortion4)
      .def("SetRadialDistortion", &theia::ThinPrismFisheyeCameraModel::SetRadialDistortion,
           nb::arg("radial_distortion_1"), nb::arg("radial_distortion_2"), nb::arg("radial_distortion_3"), nb::arg("radial_distortion_4"))
      .def("TangentialDistortion1", &theia::ThinPrismFisheyeCameraModel::TangentialDistortion1)
      .def("TangentialDistortion2", &theia::ThinPrismFisheyeCameraModel::TangentialDistortion2)
      .def("SetTangentialDistortion", &theia::ThinPrismFisheyeCameraModel::SetTangentialDistortion,
           nb::arg("tangential_distortion_1"), nb::arg("tangential_distortion_2"))
      .def("ThinPrismDistortion1", &theia::ThinPrismFisheyeCameraModel::ThinPrismDistortion1)
      .def("ThinPrismDistortion2", &theia::ThinPrismFisheyeCameraModel::ThinPrismDistortion2)
      .def("SetThinPrismDistortion", &theia::ThinPrismFisheyeCameraModel::SetThinPrismDistortion,
           nb::arg("thin_prism_distortion_1"), nb::arg("thin_prism_distortion_2"));

  BindCameraModel<theia::RadTanThinPrismFisheyeCameraModel>(
      m, "RadTanThinPrismFisheyeCameraModel", camera_intrinsics_model)
      .def("RadialDistortion1", &theia::RadTanThinPrismFisheyeCameraModel::RadialDistortion1)
      .def("RadialDistortion2", &theia::RadTanThinPrismFisheyeCameraModel::RadialDistortion2)
      .def("RadialDistortion3", &theia::RadTanThinPrismFisheyeCameraModel::RadialDistortion3)
      .def("RadialDistortion4", &theia::RadTanThinPrismFisheyeCameraModel::RadialDistortion4)
      .def("RadialDistortion5", &theia::RadTanThinPrismFisheyeCameraModel::RadialDistortion5)
      .def("RadialDistortion6", &theia::RadTanThinPrismFisheyeCameraModel::RadialDistortion6)
      .def("SetRadialDistortion", &theia::RadTanThinPrismFisheyeCameraModel::SetRadialDistortion,
           nb::arg("radial_distortion_1"), nb::arg("radial_distortion_2"), nb::arg("radial_distortion_3"), nb::arg("radial_distortion_4"), nb::arg("radial_distortion_5"), nb::arg("radial_distortion_6"))
      .def("TangentialDistortion1", &theia::RadTanThinPrismFisheyeCameraModel::TangentialDistortion1)
      .def("TangentialDistortion2", &theia::RadTanThinPrismFisheyeCameraModel::TangentialDistortion2)
      .def("SetTangentialDistortion", &theia::RadTanThinPrismFisheyeCameraModel::SetTangentialDistortion,
           nb::arg("tangential_distortion_1"), nb::arg("tangential_distortion_2"))
      .def("ThinPrismDistortion1", &theia::RadTanThinPrismFisheyeCameraModel::ThinPrismDistortion1)
      .def("ThinPrismDistortion2", &theia::RadTanThinPrismFisheyeCameraModel::ThinPrismDistortion2)
      .def("ThinPrismDistortion3", &theia::RadTanThinPrismFisheyeCameraModel::ThinPrismDistortion3)
      .def("ThinPrismDistortion4", &theia::RadTanThinPrismFisheyeCameraModel::ThinPrismDistortion4)
      .def("SetThinPrismDistortion", &theia::RadTanThinPrismFisheyeCameraModel::SetThinPrismDistortion,
           nb::arg("thin_prism_distortion_1"), nb::arg("thin_prism_distortion_2"), nb::arg("thin_prism_distortion_3"), nb::arg("thin_prism_distortion_4"));
}

}  // namespace sfm
}  // namespace pytheia
