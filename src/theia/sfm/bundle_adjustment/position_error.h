// Copyright (C) 2022 Steffen Urban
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

#ifndef THEIA_SFM_BUNDLE_ADJUSTMENT_POSITION_ERROR_H_
#define THEIA_SFM_BUNDLE_ADJUSTMENT_POSITION_ERROR_H_

#include <Eigen/Core>

#include "theia/opt/cost_function.h"
#include "theia/sfm/camera/camera.h"

namespace theia {

class AnalyticPositionError : public theia::opt::SizedCostFunction<3, 6> {
 public:
  AnalyticPositionError(const Eigen::Vector3d& position_prior,
                        const Eigen::Matrix3d& position_prior_sqrt_information)
      : position_prior_(position_prior),
        position_prior_sqrt_information_(position_prior_sqrt_information) {}
  ~AnalyticPositionError() override = default;

  bool Evaluate(double const* const* parameters,
                double* residuals,
                double** jacobians) const override {
    Eigen::Map<const Eigen::Vector3d> position(parameters[0] +
                                               Camera::POSITION);
    Eigen::Map<Eigen::Vector3d> res(residuals);
    res = position_prior_sqrt_information_ * (position_prior_ - position);

    if (jacobians != nullptr && jacobians[0] != nullptr) {
      Eigen::Map<Eigen::Matrix<double, 3, 6, Eigen::RowMajor>> J(jacobians[0]);
      J.block<3, 3>(0, Camera::POSITION) = -position_prior_sqrt_information_;
      J.block<3, 3>(0, Camera::ORIENTATION).setZero();
    }
    return true;
  }

 private:
  const Eigen::Vector3d position_prior_;
  const Eigen::Matrix3d position_prior_sqrt_information_;
};

struct PositionError {
 public:
  explicit PositionError(const Eigen::Vector3d& position_prior,
                         const Eigen::Matrix3d& position_prior_sqrt_information)
      : position_prior_(position_prior),
        position_prior_sqrt_information_(position_prior_sqrt_information) {}

  template <typename T>
  bool operator()(const T* camera_extrinsics, T* residual) const {
    Eigen::Map<Eigen::Matrix<T, 3, 1>> res(residual);
    Eigen::Map<const Eigen::Matrix<T, 3, 1>> position(camera_extrinsics +
                                                      Camera::POSITION);

    res = position_prior_sqrt_information_.cast<T>() *
          (position_prior_.cast<T>() - position);
    return true;
  }

  static theia::opt::CostFunction* Create(
      const Eigen::Vector3d& position_prior,
      const Eigen::Matrix3d& position_prior_sqrt_information) {
    return new AnalyticPositionError(position_prior,
                                     position_prior_sqrt_information);
  }

 private:
  const Eigen::Vector3d position_prior_;
  const Eigen::Matrix3d position_prior_sqrt_information_;
};

}  // namespace theia

#endif  // THEIA_SFM_BUNDLE_ADJUSTMENT_POSITION_ERROR_H_
