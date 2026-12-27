// Copyright (C) 2023 Steffen Urban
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
// Author: Steffen Urban (urbste@googlemail.com)

#ifndef THEIA_SFM_BUNDLE_ADJUSTMENT_GRAVITY_DIRECTION_ERROR_H_
#define THEIA_SFM_BUNDLE_ADJUSTMENT_GRAVITY_DIRECTION_ERROR_H_

#include <cmath>

#include <Eigen/Core>

#include "theia/math/rotation_utils.h"
#include "theia/opt/cost_function.h"
#include "theia/sfm/camera/camera.h"

namespace theia {

namespace gravity_dir_detail {

inline Eigen::Matrix3d Skew(const Eigen::Vector3d& v) {
  Eigen::Matrix3d S;
  S << 0.0, -v[2], v[1], v[2], 0.0, -v[0], -v[1], v[0], 0.0;
  return S;
}

inline Eigen::Matrix3d RightJacobian(const double* aa) {
  const double th2 = aa[0] * aa[0] + aa[1] * aa[1] + aa[2] * aa[2];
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
  W << 0.0, -aa[2], aa[1], aa[2], 0.0, -aa[0], -aa[1], aa[0], 0.0;
  return Eigen::Matrix3d::Identity() - A * W + B * (W * W);
}

inline Eigen::Vector3d SafeNormalize(const Eigen::Vector3d& v) {
  const double n = v.norm();
  return (n > 1e-12) ? (v / n) : v;
}

}  // namespace gravity_dir_detail

class AnalyticGravityDirectionError
    : public theia::opt::SizedCostFunction<3, 6> {
 public:
  AnalyticGravityDirectionError(
      const Eigen::Vector3d& gravity_world_direction,
      const Eigen::Vector3d& gravity_prior,
      const Eigen::Matrix3d& gravity_prior_sqrt_information)
      : gravity_world_direction_(gravity_world_direction),
        g_prior_unit_(gravity_dir_detail::SafeNormalize(gravity_prior)),
        gravity_prior_sqrt_information_(gravity_prior_sqrt_information),
        s_cross_g_prior_(gravity_prior_sqrt_information *
                         gravity_dir_detail::Skew(g_prior_unit_)),
        skew_g_world_(gravity_dir_detail::Skew(gravity_world_direction)) {}
  ~AnalyticGravityDirectionError() override = default;

  bool Evaluate(double const* const* parameters,
                double* residuals,
                double** jacobians) const override {
    const double* aa = parameters[0] + Camera::ORIENTATION;
    Eigen::Matrix3d R;
    theia::AngleAxisToRotationMatrix(aa, R.data());
    const Eigen::Vector3d v = R * gravity_world_direction_;
    const double norm = v.norm();
    const Eigen::Vector3d g_pred = (norm > 1e-12) ? (v / norm) : v;

    Eigen::Map<Eigen::Vector3d> res(residuals);
    res = gravity_prior_sqrt_information_ * g_prior_unit_.cross(g_pred);

    if (jacobians != nullptr && jacobians[0] != nullptr) {
      Eigen::Map<Eigen::Matrix<double, 3, 6, Eigen::RowMajor>> J(jacobians[0]);
      J.block<3, 3>(0, Camera::POSITION).setZero();
      const Eigen::Matrix3d dv_daa =
          -R * skew_g_world_ * gravity_dir_detail::RightJacobian(aa);
      if (norm > 1e-12) {
        const Eigen::Matrix3d dg_dv =
            (1.0 / norm) *
            (Eigen::Matrix3d::Identity() - g_pred * g_pred.transpose());
        J.block<3, 3>(0, Camera::ORIENTATION) =
            s_cross_g_prior_ * dg_dv * dv_daa;
      } else {
        J.block<3, 3>(0, Camera::ORIENTATION) = s_cross_g_prior_ * dv_daa;
      }
    }
    return true;
  }

 private:
  const Eigen::Vector3d gravity_world_direction_;
  const Eigen::Vector3d g_prior_unit_;
  const Eigen::Matrix3d gravity_prior_sqrt_information_;
  const Eigen::Matrix3d s_cross_g_prior_;
  const Eigen::Matrix3d skew_g_world_;
};

// 2-DOF gravity direction error using the cross product of unit vectors.
// For aligned g_prior and g_pred, g_prior x g_pred = 0. Roll about gravity
// remains unobservable (rank-2 constraint).
struct GravityDirectionError {
 public:
  explicit GravityDirectionError(
      const Eigen::Vector3d& gravity_world_direction,
      const Eigen::Vector3d& gravity_prior,
      const Eigen::Matrix3d& gravity_prior_sqrt_information)
      : gravity_world_direction_(gravity_world_direction),
        gravity_prior_(gravity_prior),
        gravity_prior_sqrt_information_(gravity_prior_sqrt_information) {}

  template <typename T>
  bool operator()(const T* camera_extrinsics, T* residual) const {
    Eigen::Map<Eigen::Matrix<T, 3, 1>> res(residual);

    Eigen::Matrix<T, 3, 1> g_world = gravity_world_direction_.cast<T>();
    Eigen::Matrix<T, 3, 1> g_pred;
    theia::AngleAxisRotatePoint(camera_extrinsics + Camera::ORIENTATION,
                                g_world.data(),
                                g_pred.data());
    NormalizeVector(&g_pred);

    Eigen::Matrix<T, 3, 1> g_prior = gravity_prior_.cast<T>();
    NormalizeVector(&g_prior);

    const Eigen::Matrix<T, 3, 1> direction_error = g_prior.cross(g_pred);
    res = gravity_prior_sqrt_information_.cast<T>() * direction_error;
    return true;
  }

  static theia::opt::CostFunction* Create(
      const Eigen::Vector3d& gravity_world_direction,
      const Eigen::Vector3d& gravity_prior,
      const Eigen::Matrix3d& gravity_prior_sqrt_information) {
    return new AnalyticGravityDirectionError(gravity_world_direction,
                                             gravity_prior,
                                             gravity_prior_sqrt_information);
  }

 private:
  template <typename T>
  static void NormalizeVector(Eigen::Matrix<T, 3, 1>* v) {
    const T norm = v->norm();
    if (norm > T(1e-12)) {
      *v /= norm;
    }
  }

  const Eigen::Vector3d gravity_world_direction_;
  const Eigen::Vector3d gravity_prior_;
  const Eigen::Matrix3d gravity_prior_sqrt_information_;
};

}  // namespace theia

#endif  // THEIA_SFM_BUNDLE_ADJUSTMENT_GRAVITY_DIRECTION_ERROR_H_
