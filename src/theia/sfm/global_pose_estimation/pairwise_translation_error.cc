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

#include "theia/sfm/global_pose_estimation/pairwise_translation_error.h"

#include <glog/logging.h>

#include "theia/opt/cost_function.h"

namespace theia {

namespace {

class AnalyticPairwiseTranslationError
    : public theia::opt::SizedCostFunction<3, 3, 3> {
 public:
  AnalyticPairwiseTranslationError(const Eigen::Vector3d& translation_direction,
                                   const double weight,
                                   const double scale_estimate)
      : translation_direction_(translation_direction),
        weight_(weight),
        scale_estimate_(scale_estimate) {
    CHECK_GT(weight_, 0);
  }
  ~AnalyticPairwiseTranslationError() override = default;

  bool Evaluate(double const* const* parameters,
                double* residuals,
                double** jacobians) const override {
    const Eigen::Map<const Eigen::Vector3d> p1(parameters[0]);
    const Eigen::Map<const Eigen::Vector3d> p2(parameters[1]);
    const Eigen::Vector3d t = p2 - p1;

    Eigen::Map<Eigen::Vector3d> res(residuals);
    if (scale_estimate_ > 0.0) {
      res = weight_ * (t - scale_estimate_ * translation_direction_);
      if (jacobians != nullptr) {
        if (jacobians[0] != nullptr) {
          Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> J0(
              jacobians[0]);
          J0 = -weight_ * Eigen::Matrix3d::Identity();
        }
        if (jacobians[1] != nullptr) {
          Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> J1(
              jacobians[1]);
          J1 = weight_ * Eigen::Matrix3d::Identity();
        }
      }
      return true;
    }

    const double raw_norm = t.norm();
    const bool tiny = (raw_norm < 1e-12);
    const double norm = tiny ? 1.0 : raw_norm;
    res = weight_ * (t / norm - translation_direction_);

    if (jacobians != nullptr &&
        (jacobians[0] != nullptr || jacobians[1] != nullptr)) {
      Eigen::Matrix3d J_t;
      if (tiny) {
        J_t = weight_ * Eigen::Matrix3d::Identity();
      } else {
        const Eigen::Vector3d t_hat = t / raw_norm;
        J_t = (weight_ / raw_norm) *
              (Eigen::Matrix3d::Identity() - t_hat * t_hat.transpose());
      }
      if (jacobians[0] != nullptr) {
        Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> J0(
            jacobians[0]);
        J0 = -J_t;
      }
      if (jacobians[1] != nullptr) {
        Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> J1(
            jacobians[1]);
        J1 = J_t;
      }
    }
    return true;
  }

 private:
  const Eigen::Vector3d translation_direction_;
  const double weight_;
  const double scale_estimate_;
};

}  // namespace

PairwiseTranslationError::PairwiseTranslationError(
    const Eigen::Vector3d& translation_direction, const double weight, const double scale_estimate)
    : translation_direction_(translation_direction), weight_(weight), scale_estimate_(scale_estimate) {
  CHECK_GT(weight_, 0);
}

theia::opt::CostFunction* PairwiseTranslationError::Create(
    const Eigen::Vector3d& translation_direction, const double weight, const double scale_estimate) {
  return new AnalyticPairwiseTranslationError(
      translation_direction, weight, scale_estimate);
}

}  // namespace theia
