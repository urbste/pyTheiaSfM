// Copyright (C) 2026 The pyTheiaSfM Authors.
// All rights reserved.

#include "theia/sfm/bundle_adjustment/rig_reprojection_error.h"

#include "theia/math/rotation_utils.h"
#include "theia/opt/cost_function.h"
#include "theia/sfm/camera/camera.h"
#include "theia/sfm/camera/camera_intrinsics_model_type.h"
#include "theia/sfm/camera/division_undistortion_camera_model.h"
#include "theia/sfm/camera/double_sphere_camera_model.h"
#include "theia/sfm/camera/extended_unified_camera_model.h"
#include "theia/sfm/camera/fisheye_camera_model.h"
#include "theia/sfm/camera/fov_camera_model.h"
#include "theia/sfm/camera/full_opencv_camera_model.h"
#include "theia/sfm/camera/pinhole_camera_model.h"
#include "theia/sfm/camera/pinhole_radial_tangential_camera_model.h"
#include "theia/sfm/camera/rad_tan_thin_prism_fisheye_camera_model.h"
#include "theia/sfm/camera/radial_fisheye_camera_model.h"
#include "theia/sfm/camera/thin_prism_fisheye_camera_model.h"

#include <glog/logging.h>
#include <Eigen/Dense>
#include <cmath>
#include <memory>
#include <vector>

namespace theia {

namespace {

// Inverse right Jacobian of SO(3): Jr(aa)^{-1} = I + 0.5 [aa]_x + coeff [aa]_x^2,
// where coeff = (1 - 0.5*theta*cot(0.5*theta)) / theta^2.
inline Eigen::Matrix3d InvRightJacobianSO3(const double* aa) {
  const double th2 = aa[0] * aa[0] + aa[1] * aa[1] + aa[2] * aa[2];
  Eigen::Matrix3d W;
  W << 0.0, -aa[2], aa[1], aa[2], 0.0, -aa[0], -aa[1], aa[0], 0.0;
  double coeff;
  if (th2 < 1e-8) {
    coeff = 1.0 / 12.0 + th2 / 720.0;
  } else {
    const double th = std::sqrt(th2);
    const double half_th = 0.5 * th;
    const double cot_half = std::cos(half_th) / std::sin(half_th);
    coeff = (1.0 - half_th * cot_half) / th2;
  }
  return Eigen::Matrix3d::Identity() + 0.5 * W + coeff * (W * W);
}

class RigPoseCostFunction : public theia::opt::CostFunction {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  RigPoseCostFunction(theia::opt::CostFunction* inner,
                      const Eigen::Matrix3d& R_rig_to_cam,
                      const Eigen::Vector3d& position_in_rig)
      : inner_(inner),
        R_rig_to_cam_(R_rig_to_cam),
        position_in_rig_(position_in_rig) {
    set_num_residuals(inner_->num_residuals());
    *mutable_parameter_block_sizes() = inner_->parameter_block_sizes();
    CHECK_EQ(parameter_block_sizes()[0], 6)
        << "First block must be the camera extrinsics.";
  }

  bool Evaluate(double const* const* parameters,
                double* residuals,
                double** jacobians) const override {
    const int num_blocks = static_cast<int>(parameter_block_sizes().size());
    const double* capture_pose = parameters[0];
    const double* aa_rig = capture_pose + Camera::ORIENTATION;

    Eigen::Matrix3d R_wr;  // column-major, as AngleAxisToRotationMatrix writes.
    theia::AngleAxisToRotationMatrix(aa_rig, R_wr.data());

    const Eigen::Vector3d c_rig(capture_pose[Camera::POSITION],
                                capture_pose[Camera::POSITION + 1],
                                capture_pose[Camera::POSITION + 2]);
    const Eigen::Vector3d offset = R_wr.transpose() * position_in_rig_;
    const Eigen::Vector3d c_cam = c_rig + offset;
    const Eigen::Matrix3d R_wc = R_rig_to_cam_ * R_wr;

    double aa_cam[3];
    theia::RotationMatrixToAngleAxis(
        theia::ColumnMajorAdapter3x3(R_wc.data()), aa_cam);

    double camera_extrinsics[6];
    for (int i = 0; i < 3; ++i) {
      camera_extrinsics[Camera::POSITION + i] = c_cam[i];
      camera_extrinsics[Camera::ORIENTATION + i] = aa_cam[i];
    }

    const bool need_jacobian = jacobians != nullptr && jacobians[0] != nullptr;
    std::vector<const double*> inner_params(parameters, parameters + num_blocks);
    inner_params[0] = camera_extrinsics;

    const int num_res = num_residuals();
    std::vector<double> inner_jacobian0;
    std::vector<double*> inner_jacobians;
    if (jacobians != nullptr) {
      inner_jacobians.assign(jacobians, jacobians + num_blocks);
      if (need_jacobian) {
        inner_jacobian0.resize(num_res * 6);
        inner_jacobians[0] = inner_jacobian0.data();
      } else {
        inner_jacobians[0] = nullptr;
      }
    }
    if (!inner_->Evaluate(inner_params.data(),
                          residuals,
                          jacobians != nullptr ? inner_jacobians.data()
                                               : nullptr)) {
      return false;
    }
    if (need_jacobian) {
      Eigen::Matrix<double, 6, 6, Eigen::RowMajor> compose_jacobian;
      compose_jacobian.setZero();
      const Eigen::Matrix3d Jr_rig = analytic::RightJacobian(aa_rig);
      compose_jacobian.block<3, 3>(Camera::POSITION, Camera::POSITION)
          .setIdentity();
      compose_jacobian.block<3, 3>(Camera::POSITION, Camera::ORIENTATION)
          .noalias() = analytic::Skew(offset) * Jr_rig;
      compose_jacobian.block<3, 3>(Camera::ORIENTATION, Camera::ORIENTATION)
          .noalias() = InvRightJacobianSO3(aa_cam) * Jr_rig;

      Eigen::Map<Eigen::Matrix<double, Eigen::Dynamic, 6, Eigen::RowMajor>>(
          jacobians[0], num_res, 6)
          .noalias() =
          Eigen::Map<const Eigen::Matrix<double, Eigen::Dynamic, 6,
                                          Eigen::RowMajor>>(
              inner_jacobian0.data(), num_res, 6) *
          compose_jacobian;
    }
    return true;
  }

 private:
  std::unique_ptr<theia::opt::CostFunction> inner_;
  const Eigen::Matrix3d R_rig_to_cam_;
  const Eigen::Vector3d position_in_rig_;
};

}  // namespace

theia::opt::CostFunction* WrapCostFunctionWithRigPose(
    theia::opt::CostFunction* inner,
    const Eigen::Matrix3d& rotation_rig_to_cam,
    const Eigen::Vector3d& position_in_rig) {
  return new RigPoseCostFunction(inner, rotation_rig_to_cam, position_in_rig);
}

theia::opt::CostFunction* CreateRigReprojectionErrorCostFunction(
    const CameraIntrinsicsModelType& camera_model_type,
    const Feature& feature,
    const Eigen::Matrix3d& rotation_rig_to_cam,
    const Eigen::Vector3d& position_in_rig) {
#define THEIA_RIG_REPROJECTION_CASE(MODEL)                          \
  return new AnalyticRigReprojectionError<MODEL>(                   \
      feature, rotation_rig_to_cam, position_in_rig)

  switch (camera_model_type) {
    case CameraIntrinsicsModelType::PINHOLE:
      THEIA_RIG_REPROJECTION_CASE(PinholeCameraModel);
    case CameraIntrinsicsModelType::PINHOLE_RADIAL_TANGENTIAL:
      THEIA_RIG_REPROJECTION_CASE(PinholeRadialTangentialCameraModel);
    case CameraIntrinsicsModelType::FISHEYE:
      THEIA_RIG_REPROJECTION_CASE(FisheyeCameraModel);
    case CameraIntrinsicsModelType::FOV:
      THEIA_RIG_REPROJECTION_CASE(FOVCameraModel);
    case CameraIntrinsicsModelType::DIVISION_UNDISTORTION:
      THEIA_RIG_REPROJECTION_CASE(DivisionUndistortionCameraModel);
    case CameraIntrinsicsModelType::DOUBLE_SPHERE:
      THEIA_RIG_REPROJECTION_CASE(DoubleSphereCameraModel);
    case CameraIntrinsicsModelType::EXTENDED_UNIFIED:
      THEIA_RIG_REPROJECTION_CASE(ExtendedUnifiedCameraModel);
    case CameraIntrinsicsModelType::FULL_OPENCV:
      THEIA_RIG_REPROJECTION_CASE(FullOpenCVCameraModel);
    case CameraIntrinsicsModelType::RADIAL_FISHEYE:
      THEIA_RIG_REPROJECTION_CASE(RadialFisheyeCameraModel);
    case CameraIntrinsicsModelType::THIN_PRISM_FISHEYE:
      THEIA_RIG_REPROJECTION_CASE(ThinPrismFisheyeCameraModel);
    case CameraIntrinsicsModelType::RAD_TAN_THIN_PRISM_FISHEYE:
      THEIA_RIG_REPROJECTION_CASE(RadTanThinPrismFisheyeCameraModel);
    case CameraIntrinsicsModelType::ORTHOGRAPHIC:
    default:
      return nullptr;
  }

#undef THEIA_RIG_REPROJECTION_CASE
}

}  // namespace theia
