// Copyright (C) 2014 The Regents of the University of California (Regents).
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
// Author: Chris Sweeney (cmsweeney@cs.ucsb.edu)

#include "theia/sfm/global_pose_estimation/pairwise_rotation_error.h"

#include <cmath>

#include <Eigen/Core>

#include "theia/math/rotation_utils.h"
#include "theia/opt/cost_function.h"

namespace theia {

namespace {

inline Eigen::Matrix3d LeftJacobian(const double* w) {
  const double th2 = w[0] * w[0] + w[1] * w[1] + w[2] * w[2];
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
    C = 1.0 / th2 - std::cos(half_th) / (2.0 * th * std::sin(half_th));
  }
  Eigen::Matrix3d W;
  W << 0.0, -phi[2], phi[1], phi[2], 0.0, -phi[0], -phi[1], phi[0], 0.0;
  return Eigen::Matrix3d::Identity() - 0.5 * W + C * (W * W);
}

class AnalyticPairwiseRotationError
    : public theia::opt::SizedCostFunction<3, 3, 3> {
 public:
  AnalyticPairwiseRotationError(const Eigen::Vector3d& relative_rotation,
                                const double weight)
      : weight_(weight) {
    Eigen::Matrix3d relative_rotation_mat;
    theia::AngleAxisToRotationMatrix(
        relative_rotation.data(),
        theia::ColumnMajorAdapter3x3(relative_rotation_mat.data()));
    relative_rotation_mat_transpose_ = relative_rotation_mat.transpose();
  }
  ~AnalyticPairwiseRotationError() override = default;

  bool Evaluate(double const* const* parameters,
                double* residuals,
                double** jacobians) const override {
    const double* aa1 = parameters[0];
    const double* aa2 = parameters[1];

    Eigen::Matrix3d R1, R2;
    theia::AngleAxisToRotationMatrix(aa1,
                                     theia::ColumnMajorAdapter3x3(R1.data()));
    theia::AngleAxisToRotationMatrix(aa2,
                                     theia::ColumnMajorAdapter3x3(R2.data()));

    const Eigen::Matrix3d loop_rotation_mat = R2 * R1.transpose();
    const Eigen::Matrix3d error_rotation_mat =
        loop_rotation_mat * relative_rotation_mat_transpose_;
    Eigen::Vector3d phi;
    theia::RotationMatrixToAngleAxis(
        theia::ColumnMajorAdapter3x3(error_rotation_mat.data()), phi.data());

    residuals[0] = weight_ * phi[0];
    residuals[1] = weight_ * phi[1];
    residuals[2] = weight_ * phi[2];

    if (jacobians == nullptr) {
      return true;
    }
    if (jacobians[0] != nullptr || jacobians[1] != nullptr) {
      const Eigen::Matrix3d Jl_inv_phi = LeftJacobianInverse(phi);
      if (jacobians[0] != nullptr) {
        Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> J1(
            jacobians[0]);
        J1 = -weight_ * (Jl_inv_phi * loop_rotation_mat * LeftJacobian(aa1));
      }
      if (jacobians[1] != nullptr) {
        Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> J2(
            jacobians[1]);
        J2 = weight_ * (Jl_inv_phi * LeftJacobian(aa2));
      }
    }
    return true;
  }

 private:
  Eigen::Matrix3d relative_rotation_mat_transpose_;
  const double weight_;
};

}  // namespace

PairwiseRotationError::PairwiseRotationError(
    const Eigen::Vector3d& relative_rotation, const double weight)
    : relative_rotation_(relative_rotation), weight_(weight) {}

theia::opt::CostFunction* PairwiseRotationError::Create(
    const Eigen::Vector3d& relative_rotation, const double weight) {
  return new AnalyticPairwiseRotationError(relative_rotation, weight);
}

}  // namespace theia
