// Copyright (C) 2026 pyTheia contributors.
// Released under the same BSD-style license as TheiaSfM (see LICENSE).

// Prior on the 3D position of a track (e.g. a ground control point or a known
// LiDAR point). The residual is

//   r = sqrt_information * (X - prior),

// where X = (x, y, z) is the Euclidean point obtained from the homogeneous
// 4-vector parameter (x, y, z, w) as X = (x, y, z) / w. The sqrt information S
// satisfies S^T S = Sigma^-1 for a position covariance Sigma.

#ifndef THEIA_SFM_BUNDLE_ADJUSTMENT_POINT_PRIOR_ERROR_H_
#define THEIA_SFM_BUNDLE_ADJUSTMENT_POINT_PRIOR_ERROR_H_

#include <cmath>

#include <Eigen/Core>

#include "theia/math/jet.h"
#include "theia/opt/cost_function.h"

namespace theia {

class AnalyticPointPriorError : public theia::opt::SizedCostFunction<3, 4> {
 public:
  AnalyticPointPriorError(const Eigen::Vector3d& position,
                          const Eigen::Matrix3d& sqrt_information)
      : position_(position), sqrt_information_(sqrt_information) {}
  ~AnalyticPointPriorError() override = default;

  bool Evaluate(double const* const* parameters,
                double* residuals,
                double** jacobians) const override {
    const double* point = parameters[0];
    const double w = point[3];
    if (std::abs(w) < 1e-12) {
      return false;
    }

    const double inv_w = 1.0 / w;
    const Eigen::Map<const Eigen::Vector3d> xyz(point);
    const Eigen::Vector3d X = xyz * inv_w;

    Eigen::Map<Eigen::Vector3d> res(residuals);
    res = sqrt_information_ * (X - position_);

    if (jacobians != nullptr && jacobians[0] != nullptr) {
      Eigen::Map<Eigen::Matrix<double, 3, 4, Eigen::RowMajor>> J(jacobians[0]);
      J.leftCols<3>() = inv_w * sqrt_information_;
      J.col(3) = -(inv_w * inv_w) * (sqrt_information_ * xyz);
    }
    return true;
  }

 private:
  const Eigen::Vector3d position_;
  const Eigen::Matrix3d sqrt_information_;
};

struct PointPriorError {
 public:
  PointPriorError(const Eigen::Vector3d& position,
                  const Eigen::Matrix3d& sqrt_information)
      : position_(position), sqrt_information_(sqrt_information) {}

  // point is the homogeneous 4-vector (x, y, z, w) of the track.
  template <typename T>
  bool operator()(const T* const point, T* residual) const {
    static const double kVerySmallNumber = 1e-12;
    const T w = point[3];
    // A point at (or very near) infinity has no finite Euclidean position to
    // compare with the prior. Failing the evaluation lets the solver reject
    // the step.
    if (theia::abs(w) < T(kVerySmallNumber)) {
      return false;
    }

    T diff[3];
    for (int i = 0; i < 3; ++i) {
      diff[i] = point[i] / w - T(position_(i));
    }

    for (int i = 0; i < 3; ++i) {
      T weighted = T(0.0);
      for (int j = 0; j < 3; ++j) {
        weighted += T(sqrt_information_(i, j)) * diff[j];
      }
      residual[i] = weighted;
    }
    return true;
  }

  static theia::opt::CostFunction* Create(
      const Eigen::Vector3d& position,
      const Eigen::Matrix3d& sqrt_information) {
    return new AnalyticPointPriorError(position, sqrt_information);
  }

 private:
  const Eigen::Vector3d position_;
  const Eigen::Matrix3d sqrt_information_;
};

}  // namespace theia

#endif  // THEIA_SFM_BUNDLE_ADJUSTMENT_POINT_PRIOR_ERROR_H_
