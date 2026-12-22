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
// Author: Chris Sweeney (cmsweeney@cs.ucsb.edu)

#include "theia/sfm/global_pose_estimation/pairwise_translation_and_scale_error.h"

#include <glog/logging.h>

#include "theia/math/rotation_utils.h"
#include "theia/opt/cost_function.h"

namespace theia {

namespace {

class AnalyticPairwiseTranslationAndScaleError
    : public theia::opt::SizedCostFunction<3, 3, 3, 1> {
 public:
  AnalyticPairwiseTranslationAndScaleError(
      const Eigen::Vector3d& orientation1,
      const Eigen::Vector3d& relative_translation) {
    const Eigen::Vector3d orientation1_transpose = -orientation1;
    theia::AngleAxisRotatePoint(orientation1_transpose.data(),
                                relative_translation.data(),
                                relative_translation_.data());
  }
  ~AnalyticPairwiseTranslationAndScaleError() override = default;

  bool Evaluate(double const* const* parameters,
                double* residuals,
                double** jacobians) const override {
    const Eigen::Map<const Eigen::Vector3d> p1(parameters[0]);
    const Eigen::Map<const Eigen::Vector3d> p2(parameters[1]);
    const double s = parameters[2][0];

    Eigen::Map<Eigen::Vector3d> res(residuals);
    res = p2 - p1 - s * relative_translation_;

    if (jacobians != nullptr) {
      if (jacobians[0] != nullptr) {
        Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> J0(
            jacobians[0]);
        J0 = -Eigen::Matrix3d::Identity();
      }
      if (jacobians[1] != nullptr) {
        Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>> J1(
            jacobians[1]);
        J1 = Eigen::Matrix3d::Identity();
      }
      if (jacobians[2] != nullptr) {
        Eigen::Map<Eigen::Vector3d> J2(jacobians[2]);
        J2 = -relative_translation_;
      }
    }
    return true;
  }

 private:
  Eigen::Vector3d relative_translation_;
};

}  // namespace

PairwiseTranslationAndScaleError::PairwiseTranslationAndScaleError(
    const Eigen::Vector3d& orientation1,
    const Eigen::Vector3d& relative_translation) {
  const Eigen::Vector3d orientation1_transpose = -orientation1;
  theia::AngleAxisRotatePoint(orientation1_transpose.data(),
                              relative_translation.data(),
                              relative_translation_.data());
}

theia::opt::CostFunction* PairwiseTranslationAndScaleError::Create(
    const Eigen::Vector3d& orientation1,
    const Eigen::Vector3d& relative_translation) {
  return new AnalyticPairwiseTranslationAndScaleError(orientation1,
                                                      relative_translation);
}

}  // namespace theia
