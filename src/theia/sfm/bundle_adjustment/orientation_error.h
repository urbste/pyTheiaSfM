// Copyright (C) 2025 Steffen Urban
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
// Author: Steffen Urban (urbste@googlemail.com)

#ifndef THEIA_SFM_BUNDLE_ADJUSTMENT_ORIENTATION_PRIOR_ERROR_H_
#define THEIA_SFM_BUNDLE_ADJUSTMENT_ORIENTATION_PRIOR_ERROR_H_

#include <cmath>

#include <Eigen/Core>
#include <Sophus/sophus/se3.hpp>
#include <Sophus/sophus/sim3.hpp>

#include "theia/math/jet.h"
#include "theia/opt/cost_function.h"
#include "theia/sfm/camera/camera.h"

namespace theia {

namespace orientation_detail {

inline Eigen::Matrix3d LeftJacobian(const Eigen::Vector3d& w) {
  const double th2 = w.squaredNorm();
  double A, B;
  if (th2 < 1e-8) {
    A = 0.5 - th2 / 24.0;
    B = 1.0 / 6.0 - th2 / 120.0;
  } else {
    const double th = std::sqrt(th2);
    A = (1.0 - std::cos(th)) / th2;
    B = (th - std::sin(th)) / (th2 * th);
  }
  Eigen::Matrix3d W;
  W << 0.0, -w[2], w[1], w[2], 0.0, -w[0], -w[1], w[0], 0.0;
  return Eigen::Matrix3d::Identity() + A * W + B * (W * W);
}

inline Eigen::Matrix3d LeftJacobianInverse(const Eigen::Vector3d& phi) {
  const double th2 = phi.squaredNorm();
  double C;
  if (th2 < 1e-8) {
    C = 1.0 / 12.0 + th2 / 720.0;
  } else {
    const double th = std::sqrt(th2);
    const double half_th = 0.5 * th;
    // Use cos(th/2) / (2 * th * sin(th/2)) rather than (1+cos)/(2*th*sin)
    // so there is no 0/0 singularity at th = pi.
    C = 1.0 / th2 - std::cos(half_th) / (2.0 * th * std::sin(half_th));
  }
  Eigen::Matrix3d W;
  W << 0.0, -phi[2], phi[1], phi[2], 0.0, -phi[0], -phi[1], phi[0], 0.0;
  return Eigen::Matrix3d::Identity() - 0.5 * W + C * (W * W);
}

}  // namespace orientation_detail

class AnalyticOrientationPriorError
    : public theia::opt::SizedCostFunction<3, 6> {
 public:
  AnalyticOrientationPriorError(const Eigen::Vector3d& prior_orientation,
                                const Eigen::Matrix3d& sqrt_information)
      : sqrt_information_(sqrt_information) {
    constexpr double kMaxAngleAxisSqNorm = 1e12;
    valid_prior_ = std::isfinite(prior_orientation[0]) &&
                   std::isfinite(prior_orientation[1]) &&
                   std::isfinite(prior_orientation[2]) &&
                   prior_orientation.squaredNorm() <= kMaxAngleAxisSqNorm;
    if (valid_prior_) {
      prior_so3_inv_ = Sophus::SO3d::exp(prior_orientation).inverse();
    }
  }
  ~AnalyticOrientationPriorError() override = default;

  bool Evaluate(double const* const* parameters,
                double* residuals,
                double** jacobians) const override {
    if (!valid_prior_) {
      return false;
    }
    const double* aa_ptr = parameters[0] + Camera::ORIENTATION;
    for (int k = 0; k < 3; ++k) {
      if (!std::isfinite(aa_ptr[k])) {
        return false;
      }
    }
    const Eigen::Map<const Eigen::Vector3d> current_orientation(aa_ptr);
    constexpr double kMaxAngleAxisSqNorm = 1e12;
    if (current_orientation.squaredNorm() > kMaxAngleAxisSqNorm) {
      return false;
    }

    const Sophus::SO3d current_so3 = Sophus::SO3d::exp(current_orientation);
    const Sophus::SO3d error = current_so3 * prior_so3_inv_;
    const Eigen::Vector3d phi = error.log();

    Eigen::Map<Eigen::Vector3d> res(residuals);
    res = sqrt_information_ * phi;

    if (jacobians != nullptr && jacobians[0] != nullptr) {
      Eigen::Map<Eigen::Matrix<double, 3, 6, Eigen::RowMajor>> J(jacobians[0]);
      J.block<3, 3>(0, Camera::POSITION).setZero();
      J.block<3, 3>(0, Camera::ORIENTATION) =
          sqrt_information_ *
          orientation_detail::LeftJacobianInverse(phi) *
          orientation_detail::LeftJacobian(current_orientation);
    }
    return true;
  }

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

 private:
  const Eigen::Matrix3d sqrt_information_;
  Sophus::SO3d prior_so3_inv_;
  bool valid_prior_ = false;
};

// Orientation Prior Error Term 
struct OrientationPriorError {
 public:
  explicit OrientationPriorError(
      const Eigen::Vector3d& prior_orientation,
      const Eigen::Matrix3d& sqrt_information)
      : prior_orientation_(prior_orientation), sqrt_information_(sqrt_information) {}

  template <typename T>
  bool operator()(const T* camera_extrinsics, T* residual) const {
    Eigen::Map<const Eigen::Matrix<T, 3, 1>> current_orientation(
      camera_extrinsics + Camera::ORIENTATION);
    // Guard against non-finite trial steps: Sophus::SO3::exp hard-aborts via
    // SOPHUS_ENSURE on NaN/Inf input. Returning false lets the solver reject
    // the step and shrink the trust region instead of crashing the process.
    for (int k = 0; k < 3; ++k) {
      if (!theia::isfinite(current_orientation[k])) {
        return false;
      }
    }
    // A per-element isfinite check is NOT sufficient: a huge-but-finite
    // angle-axis (e.g. a diverging LM step of order 1e258) passes isfinite yet
    // overflows squaredNorm() to +Inf inside Sophus::SO3::exp -> sqrt(Inf)=Inf
    // -> sin/cos(Inf)=NaN -> NaN quaternion -> SOPHUS_ENSURE aborts the whole
    // process. A sane rotation angle-axis has magnitude <= a few * pi, so bound
    // the squared norm well below the overflow threshold and reject otherwise.
    constexpr double kMaxAngleAxisSqNorm = 1e12;  // |omega| ~ 1e6 rad
    if (current_orientation.squaredNorm() > T(kMaxAngleAxisSqNorm)) {
      return false;
    }
    for (int k = 0; k < 3; ++k) {
      if (!std::isfinite(prior_orientation_[k])) {
        return false;
      }
    }
    if (prior_orientation_.squaredNorm() > kMaxAngleAxisSqNorm) {
      return false;
    }
    Sophus::SO3<T> current_orientation_so3 = Sophus::SO3<T>::exp(current_orientation);
    Sophus::SO3<T> prior_orientation_so3 = Sophus::SO3<T>::exp(prior_orientation_.cast<T>());
    Sophus::SO3<T> error = current_orientation_so3 * prior_orientation_so3.inverse();
    Eigen::Map<Eigen::Matrix<T, 3, 1>> residuals(residual);
    residuals = sqrt_information_.cast<T>() *  error.log();

    return true;
  }

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  static theia::opt::CostFunction* Create(
      const Eigen::Vector3d& prior_orientation,
      const Eigen::Matrix3d& sqrt_information) {
    return new AnalyticOrientationPriorError(prior_orientation,
                                             sqrt_information);
  }

 private:
  const Eigen::Vector3d prior_orientation_;
  const Eigen::Matrix3d sqrt_information_;
};
}  // namespace theia

#endif  // THEIA_SFM_BUNDLE_ADJUSTMENT_ORIENTATION_PRIOR_ERROR_H_
