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

// Author: Steffen urban (urbste@googlemail.com), 2021

#ifndef THEIA_SFM_DEPTH_PRIOR_ERROR_ERROR_H_
#define THEIA_SFM_DEPTH_PRIOR_ERROR_ERROR_H_

#include <cmath>

#include <Eigen/Core>

#include "theia/math/jet.h"
#include "theia/math/rotation_utils.h"
#include "theia/opt/cost_function.h"
#include "theia/sfm/camera/camera.h"
#include "theia/sfm/feature.h"

namespace theia {

namespace depth_prior_detail {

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

}  // namespace depth_prior_detail

class AnalyticDepthPriorError : public theia::opt::SizedCostFunction<1, 6, 4> {
 public:
  explicit AnalyticDepthPriorError(const Feature& feature)
      : depth_prior_(feature.depth_prior()),
        sqrt_information_(1.0 / std::sqrt(feature.depth_prior_variance())) {}
  ~AnalyticDepthPriorError() override = default;

  bool Evaluate(double const* const* parameters,
                double* residuals,
                double** jacobians) const override {
    const double* ext = parameters[0];
    const double* pt = parameters[1];

    const Eigen::Map<const Eigen::Vector3d> center(ext + Camera::POSITION);
    // The depth is that of the Euclidean point X / w; a point at infinity has
    // none.
    const double w = pt[3];
    if (std::abs(w) < 1e-12) {
      return false;
    }
    const Eigen::Vector3d point = Eigen::Map<const Eigen::Vector3d>(pt) / w;
    const Eigen::Vector3d p = point - center;
    if (p.squaredNorm() < 1e-8) {
      return false;
    }

    const double* aa = ext + Camera::ORIENTATION;
    Eigen::Matrix3d R;
    theia::AngleAxisToRotationMatrix(aa, R.data());
    const Eigen::RowVector3d r2 = R.row(2);
    const double z_cam = r2.dot(p);
    residuals[0] = sqrt_information_ * (z_cam - depth_prior_);

    if (jacobians == nullptr) {
      return true;
    }
    if (jacobians[0] != nullptr) {
      Eigen::Map<Eigen::Matrix<double, 1, 6, Eigen::RowMajor>> J(jacobians[0]);
      J.block<1, 3>(0, Camera::POSITION) = -sqrt_information_ * r2;
      const Eigen::Vector3d p_cross_r2 = p.cross(r2.transpose());
      J.block<1, 3>(0, Camera::ORIENTATION) =
          sqrt_information_ *
          (p_cross_r2.transpose() * depth_prior_detail::RightJacobian(aa));
    }
    if (jacobians[1] != nullptr) {
      Eigen::Map<Eigen::Matrix<double, 1, 4, Eigen::RowMajor>> J(jacobians[1]);
      J.block<1, 3>(0, 0) = (sqrt_information_ / w) * r2;
      J(0, 3) = -(sqrt_information_ / w) * r2.dot(point);
    }
    return true;
  }

 private:
  const double depth_prior_;
  const double sqrt_information_;
};

struct DepthPriorError {
public:
  explicit DepthPriorError(const Feature &feature) : feature_(feature) {}

  template <typename T>
  bool operator()(const T *extrinsic_parameters, const T *point, T *depth_error) const {
    typedef Eigen::Matrix<T, 3, 1> Matrix3T;
    typedef Eigen::Map<const Matrix3T> ConstMap3T;

    static const T kVerySmallNumber(1e-8);

    if (point[3] < T(1e-12) && point[3] > T(-1e-12)) {
      return false;
    }
    // The depth is that of the Euclidean point X / w. Remove the translation.
    Eigen::Matrix<T, 3, 1> adjusted_point =
        ConstMap3T(point) / point[3] -
        ConstMap3T(extrinsic_parameters + Camera::POSITION);

    // If the point is too close to the camera center then the point cannot be
    // constrained by triangulation. This is likely to only occur when a 3d
    // point is seen by 2 views and the camera center of 1 view lies on or neare
    // the optical axis of the other view.
    //
    // Since we do not know the camera model we cannot say that the point must
    // be in front of the camera (e.g., wide angle cameras that have > 180
    // degree FOV). Instead we simply force that the point is not near the
    // camera center.
    if (adjusted_point.squaredNorm() < kVerySmallNumber) {
      return false;
    }

    // Rotate the point to obtain the point in the camera coordinate system.
    T rotated_point[3];
    theia::AngleAxisRotatePoint(extrinsic_parameters + Camera::ORIENTATION,
                                adjusted_point.data(), rotated_point);

    const T sqrt_information = T(1. / theia::sqrt(feature_.depth_prior_variance()));

    (*depth_error) = sqrt_information * (rotated_point[2] - T(feature_.depth_prior()));

    return true;
  }

  static theia::opt::CostFunction* Create(const theia::Feature& feature) {
    return new AnalyticDepthPriorError(feature);
  }

private:
  const Feature feature_;
};

} // namespace theia

#endif // THEIA_SFM_DEPTH_PRIOR_ERROR_ERROR_H_
