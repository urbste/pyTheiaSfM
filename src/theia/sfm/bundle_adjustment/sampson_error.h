
// Please contact the author of this library if you have any questions.
// Author: Steffen Urban (urbste@googlemail.com)

#ifndef SAMPSON_ERROR_H
#define SAMPSON_ERROR_H

#include <Eigen/Core>

#include "theia/opt/cost_function.h"

namespace theia {

class AnalyticSampsonError : public theia::opt::SizedCostFunction<1, 9> {
 public:
  AnalyticSampsonError(const Eigen::Vector2d& feature_1,
                       const Eigen::Vector2d& feature_2)
      : x1_(feature_1.homogeneous()), x2_(feature_2.homogeneous()) {}
  ~AnalyticSampsonError() override = default;

  bool Evaluate(double const* const* parameters,
                double* residuals,
                double** jacobians) const override {
    const Eigen::Map<const Eigen::Matrix3d> F(parameters[0]);
    const Eigen::Vector3d epiline_x = F * x1_;
    const double a = x2_.dot(epiline_x);
    const double d0 = x2_.dot(F.col(0));
    const double d1 = x2_.dot(F.col(1));
    const double d2 = epiline_x[0];
    const double d3 = epiline_x[1];
    const double denom_sq = d0 * d0 + d1 * d1 + d2 * d2 + d3 * d3;
    if (denom_sq <= 1e-300) {
      return false;
    }

    const double inv_denom = 1.0 / denom_sq;
    const double r = a * a * inv_denom;
    residuals[0] = r;

    if (jacobians != nullptr && jacobians[0] != nullptr) {
      // F is mapped column-major, so a column-major 3x3 map writes the 1x9
      // row-major Jacobian in exact parameter order.
      Eigen::Map<Eigen::Matrix3d> J_F(jacobians[0]);
      J_F = (2.0 * a * inv_denom) * (x2_ * x1_.transpose());
      Eigen::Matrix3d G_D = Eigen::Matrix3d::Zero();
      G_D.col(0) += (2.0 * d0) * x2_;
      G_D.col(1) += (2.0 * d1) * x2_;
      G_D.row(0) += (2.0 * d2) * x1_.transpose();
      G_D.row(1) += (2.0 * d3) * x1_.transpose();
      J_F -= (r * inv_denom) * G_D;
    }
    return true;
  }

 private:
  const Eigen::Vector3d x1_;
  const Eigen::Vector3d x2_;
};

struct SampsonError {
 public:
  explicit SampsonError(const Eigen::Vector2d& feature_1,
                        const Eigen::Vector2d& feature_2)
      : feature_1_(feature_1),
        feature_2_(feature_2) {}

  template <typename T>
  bool operator()(const T* fundamental_matrix, T* residual) const {
    Eigen::Map<Eigen::Matrix<T, 1, 1>> res(residual);
    const Eigen::Map<Eigen::Matrix<T, 3, 3> const> F(fundamental_matrix);

    const Eigen::Matrix<T, 3, 1> epiline_x = F * feature_1_.homogeneous();
    const T numerator_sqrt = feature_2_.homogeneous().dot(epiline_x);
    const Eigen::Matrix<T, 4, 1> denominator(feature_2_.homogeneous().dot(F.col(0)),
                                             feature_2_.homogeneous().dot(F.col(1)),
                                             epiline_x[0], epiline_x[1]);
    res[0] = numerator_sqrt * numerator_sqrt / denominator.squaredNorm();
    return true;
  }

  static theia::opt::CostFunction* Create(const Eigen::Vector2d& feature1,
                                          const Eigen::Vector2d& feature2) {
    return new AnalyticSampsonError(feature1, feature2);
  }

 private:
  const Eigen::Vector2d feature_1_;
  const Eigen::Vector2d feature_2_;
};

}  // namespace theia

#endif  // SAMPSON_ERROR_H
