// Copyright (C) 2025 Steffen Urban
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

#ifndef THEIA_SFM_TRANSFORMATION_ALIGNMENT_ERROR_H_
#define THEIA_SFM_TRANSFORMATION_ALIGNMENT_ERROR_H_

#include <cmath>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Sophus/sophus/sim3.hpp>
#include <glog/logging.h>

#include "theia/opt/cost_function.h"

namespace theia {

namespace alignment_detail {

inline Eigen::Matrix3d Skew(const Eigen::Vector3d& v) {
  Eigen::Matrix3d S;
  S << 0.0, -v[2], v[1], v[2], 0.0, -v[0], -v[1], v[0], 0.0;
  return S;
}

inline Eigen::Matrix3d RightJacobianSO3(const Eigen::Vector3d& omega) {
  const double th2 = omega.squaredNorm();
  double A, B;
  if (th2 < 1e-8) {
    A = 0.5 - th2 / 24.0;
    B = 1.0 / 6.0 - th2 / 120.0;
  } else {
    const double th = std::sqrt(th2);
    A = (1.0 - std::cos(th)) / th2;
    B = (th - std::sin(th)) / (th2 * th);
  }
  const Eigen::Matrix3d W = Skew(omega);
  return Eigen::Matrix3d::Identity() - A * W + B * (W * W);
}

// Computes W(omega, sigma) and the derivatives of (W * upsilon) with respect to
// omega (3x3) and sigma (3x1) for Sophus::Sim3::exp([upsilon, omega, sigma]).
inline void ComputeSim3WAndDerivatives(const Eigen::Vector3d& omega,
                                       double sigma,
                                       const Eigen::Vector3d& upsilon,
                                       Eigen::Matrix3d* W,
                                       Eigen::Matrix3d* dWu_domega,
                                       Eigen::Vector3d* dWu_dsigma) {
  const double theta2 = omega.squaredNorm();
  const double theta = std::sqrt(theta2);
  const Eigen::Matrix3d Omega = Skew(omega);
  const Eigen::Matrix3d Omega2 = Omega * Omega;

  double A, B, C;
  double A_dtheta_over_theta, B_dtheta_over_theta;
  double A_dsigma, B_dsigma, C_dsigma;

  if (theta < 1e-2) {
    // Compute I_k(sigma) = int_0^1 tau^k exp(tau * sigma) d tau for k = 0..7.
    double I[8];
    if (std::abs(sigma) < 2.0) {
      for (int k = 0; k < 8; ++k) {
        double sum = 0.0;
        double term = 1.0;  // sigma^m / m!
        for (int m = 0; m < 24; ++m) {
          const double add = term / static_cast<double>(k + m + 1);
          sum += add;
          if (std::abs(add) < 1e-17 * std::max(1.0, std::abs(sum))) {
            break;
          }
          term *= sigma / static_cast<double>(m + 1);
        }
        I[k] = sum;
      }
    } else {
      const double s = std::exp(sigma);
      const double inv_sig = 1.0 / sigma;
      I[0] = (s - 1.0) * inv_sig;
      for (int k = 1; k < 8; ++k) {
        I[k] = (s - static_cast<double>(k) * I[k - 1]) * inv_sig;
      }
    }
    const double theta4 = theta2 * theta2;
    C = I[0];
    C_dsigma = I[1];
    A = I[1] - (theta2 / 6.0) * I[3] + (theta4 / 120.0) * I[5];
    A_dsigma = I[2] - (theta2 / 6.0) * I[4] + (theta4 / 120.0) * I[6];
    A_dtheta_over_theta = -I[3] / 3.0 + (theta2 / 30.0) * I[5];
    B = 0.5 * I[2] - (theta2 / 24.0) * I[4] + (theta4 / 720.0) * I[6];
    B_dsigma = 0.5 * I[3] - (theta2 / 24.0) * I[5] + (theta4 / 720.0) * I[7];
    B_dtheta_over_theta = -I[4] / 12.0 + (theta2 / 180.0) * I[6];
  } else {
    const double scale = std::exp(sigma);
    const double sigma2 = sigma * sigma;
    if (std::abs(sigma) < 1e-3) {
      C = 1.0 + sigma * (0.5 + sigma * (1.0 / 6.0 +
                         sigma * (1.0 / 24.0 + sigma / 120.0)));
      C_dsigma = 0.5 + sigma * (1.0 / 3.0 + sigma * (1.0 / 8.0 +
                                sigma * (1.0 / 30.0 + sigma / 144.0)));
    } else {
      C = (scale - 1.0) / sigma;
      C_dsigma = (scale * (sigma - 1.0) + 1.0) / sigma2;
    }

    const double sin_th = std::sin(theta);
    const double cos_th = std::cos(theta);
    const double a = scale * sin_th;
    const double b = scale * cos_th;
    const double b_one = b - 1.0;
    const double c = theta2 + sigma2;
    const double c_sq = c * c;

    const double a_sigma = sigma * a;
    const double b_sigma = sigma * b;
    const double a_theta = theta * a;
    const double b_theta = theta * b;
    const double theta_b_one = theta * b_one;

    const double inv_th = 1.0 / theta;
    const double inv_th2 = 1.0 / theta2;
    const double inv_c = 1.0 / c;
    const double inv_th_c = inv_th * inv_c;

    A = (a_sigma - theta_b_one) * inv_th_c;
    const double A_dtheta =
        2.0 * (theta_b_one - a_sigma) / c_sq +
        (b_sigma - b + a_theta + 1.0) * inv_th_c +
        (theta_b_one - a_sigma) / (theta2 * c);
    A_dtheta_over_theta = A_dtheta * inv_th;
    A_dsigma = (a - b_theta + a_sigma) * inv_th_c -
               2.0 * sigma * (theta - b_theta + a_sigma) / (theta * c_sq);

    const double num_B_term = (sigma * b_one + a_theta) * inv_c;
    B = (C - num_B_term) * inv_th2;
    const double d_num_B_dtheta =
        (b_theta - a_sigma + a) * inv_c -
        2.0 * theta * (sigma * b_one + a_theta) / c_sq;
    const double B_dtheta =
        (-d_num_B_dtheta) * inv_th2 - 2.0 * B * inv_th;
    B_dtheta_over_theta = B_dtheta * inv_th;
    const double d_num_B_dsigma =
        (b_sigma + a_theta + b_one) * inv_c -
        2.0 * sigma * (sigma * b_one + a_theta) / c_sq;
    B_dsigma = (C_dsigma - d_num_B_dsigma) * inv_th2;
  }

  *W = A * Omega + B * Omega2 + C * Eigen::Matrix3d::Identity();
  const Eigen::Vector3d Omega_u = Omega * upsilon;
  const Eigen::Vector3d Omega2_u = Omega * Omega_u;
  *dWu_domega =
      (A_dtheta_over_theta * Omega_u + B_dtheta_over_theta * Omega2_u) *
          omega.transpose() -
      A * Skew(upsilon) - B * (Skew(Omega_u) + Omega * Skew(upsilon));
  *dWu_dsigma =
      C_dsigma * upsilon + A_dsigma * Omega_u + B_dsigma * Omega2_u;
}

struct Sim3JacobianContext {
  Sophus::Sim3d sim3;
  Eigen::Matrix3d sR;
  Eigen::Matrix3d Jr;
  Eigen::Matrix3d W;
  Eigen::Matrix3d dWu_domega;
  Eigen::Vector3d dWu_dsigma;

  void Init(const double* sim3_pose, bool need_jac) {
    const Eigen::Map<const Eigen::Matrix<double, 7, 1>> params(sim3_pose);
    sim3 = Sophus::Sim3d::exp(params);
    if (!need_jac) {
      return;
    }
    const Eigen::Vector3d upsilon = params.segment<3>(0);
    const Eigen::Vector3d omega = params.segment<3>(3);
    const double sigma = params[6];
    sR = sim3.scale() * sim3.rotationMatrix();
    Jr = RightJacobianSO3(omega);
    ComputeSim3WAndDerivatives(omega, sigma, upsilon, &W, &dWu_domega,
                               &dWu_dsigma);
  }

  // Returns 3x7 Jacobian d(sim3 * p) / d(sim3_pose).
  Eigen::Matrix<double, 3, 7> PointJacobian(const Eigen::Vector3d& p) const {
    Eigen::Matrix<double, 3, 7> J;
    J.block<3, 3>(0, 0) = W;
    J.block<3, 3>(0, 3) = -sR * Skew(p) * Jr + dWu_domega;
    J.col(6) = sR * p + dWu_dsigma;
    return J;
  }
};

}  // namespace alignment_detail

class AnalyticSim3PointToPointError
    : public theia::opt::SizedCostFunction<3, 7> {
 public:
  AnalyticSim3PointToPointError(const Eigen::Vector3d& source_point,
                                const Eigen::Vector3d& target_point,
                                double weight)
      : source_point_(source_point),
        target_point_(target_point),
        weight_(weight) {}
  ~AnalyticSim3PointToPointError() override = default;

  bool Evaluate(double const* const* parameters,
                double* residuals,
                double** jacobians) const override {
    const double* sim3_pose = parameters[0];
    for (int k = 0; k < 7; ++k) {
      if (!std::isfinite(sim3_pose[k])) {
        return false;
      }
    }
    const bool need_jac = (jacobians != nullptr && jacobians[0] != nullptr);
    alignment_detail::Sim3JacobianContext ctx;
    ctx.Init(sim3_pose, need_jac);

    const Eigen::Vector3d transformed = ctx.sim3 * source_point_;
    Eigen::Map<Eigen::Vector3d> res(residuals);
    res = weight_ * (target_point_ - transformed);

    if (need_jac) {
      Eigen::Map<Eigen::Matrix<double, 3, 7, Eigen::RowMajor>> J(jacobians[0]);
      J = -weight_ * ctx.PointJacobian(source_point_);
    }
    return true;
  }

 private:
  const Eigen::Vector3d source_point_;
  const Eigen::Vector3d target_point_;
  const double weight_;
};

class AnalyticSim3PointToPlaneError
    : public theia::opt::SizedCostFunction<1, 7> {
 public:
  AnalyticSim3PointToPlaneError(const Eigen::Vector3d& source_point,
                                const Eigen::Vector3d& target_point,
                                const Eigen::Vector3d& target_normal,
                                double weight)
      : source_point_(source_point),
        target_point_(target_point),
        target_normal_(target_normal.normalized()),
        weight_(weight) {}
  ~AnalyticSim3PointToPlaneError() override = default;

  bool Evaluate(double const* const* parameters,
                double* residuals,
                double** jacobians) const override {
    const double* sim3_pose = parameters[0];
    for (int k = 0; k < 7; ++k) {
      if (!std::isfinite(sim3_pose[k])) {
        return false;
      }
    }
    const bool need_jac = (jacobians != nullptr && jacobians[0] != nullptr);
    alignment_detail::Sim3JacobianContext ctx;
    ctx.Init(sim3_pose, need_jac);

    const Eigen::Vector3d transformed = ctx.sim3 * source_point_;
    residuals[0] = weight_ * target_normal_.dot(target_point_ - transformed);

    if (need_jac) {
      Eigen::Map<Eigen::Matrix<double, 1, 7, Eigen::RowMajor>> J(jacobians[0]);
      J = -weight_ *
          (target_normal_.transpose() * ctx.PointJacobian(source_point_));
    }
    return true;
  }

 private:
  const Eigen::Vector3d source_point_;
  const Eigen::Vector3d target_point_;
  const Eigen::Vector3d target_normal_;
  const double weight_;
};

class AnalyticSim3PointCloudAlignmentError : public theia::opt::CostFunction {
 public:
  AnalyticSim3PointCloudAlignmentError(
      const std::vector<Eigen::Vector3d>& source_points,
      const std::vector<Eigen::Vector3d>& target_points,
      double weight)
      : source_points_(source_points),
        target_points_(target_points),
        weight_(weight) {
    CHECK_EQ(source_points_.size(), target_points_.size())
        << "Source and target point clouds must have the same size.";
    set_num_residuals(3 * static_cast<int>(source_points_.size()));
    *mutable_parameter_block_sizes() = {7};
  }
  ~AnalyticSim3PointCloudAlignmentError() override = default;

  bool Evaluate(double const* const* parameters,
                double* residuals,
                double** jacobians) const override {
    const double* sim3_pose = parameters[0];
    for (int k = 0; k < 7; ++k) {
      if (!std::isfinite(sim3_pose[k])) {
        return false;
      }
    }
    const bool need_jac = (jacobians != nullptr && jacobians[0] != nullptr);
    alignment_detail::Sim3JacobianContext ctx;
    ctx.Init(sim3_pose, need_jac);

    for (size_t i = 0; i < source_points_.size(); ++i) {
      const Eigen::Vector3d transformed = ctx.sim3 * source_points_[i];
      Eigen::Map<Eigen::Vector3d> res_i(residuals + 3 * i);
      res_i = weight_ * (target_points_[i] - transformed);
      if (need_jac) {
        Eigen::Map<Eigen::Matrix<double, 3, 7, Eigen::RowMajor>> J_i(
            jacobians[0] + 21 * i);
        J_i = -weight_ * ctx.PointJacobian(source_points_[i]);
      }
    }
    return true;
  }

 private:
  const std::vector<Eigen::Vector3d> source_points_;
  const std::vector<Eigen::Vector3d> target_points_;
  const double weight_;
};

class AnalyticSim3ScaleConstraintError
    : public theia::opt::SizedCostFunction<1, 7> {
 public:
  AnalyticSim3ScaleConstraintError(double target_scale, double scale_weight)
      : target_scale_(target_scale), scale_weight_(scale_weight) {}
  ~AnalyticSim3ScaleConstraintError() override = default;

  bool Evaluate(double const* const* parameters,
                double* residuals,
                double** jacobians) const override {
    residuals[0] = scale_weight_ * (parameters[0][6] - target_scale_);
    if (jacobians != nullptr && jacobians[0] != nullptr) {
      for (int k = 0; k < 6; ++k) {
        jacobians[0][k] = 0.0;
      }
      jacobians[0][6] = scale_weight_;
    }
    return true;
  }

 private:
  const double target_scale_;
  const double scale_weight_;
};

/**
 * @brief SIM3 point-to-point alignment error for Ceres Solver.
 * 
 * This cost function computes the error between a source point and its
 * corresponding target point after applying an SIM3 transformation.
 * 
 * Parameters:
 * - sim3_pose: 7-dimensional SIM3 pose [rx, ry, rz, tx, ty, tz, scale]
 * - source_point: 3D source point coordinates
 * - target_point: 3D target point coordinates
 * 
 * Residual: 3-dimensional error vector (target - transformed_source)
 */
struct Sim3PointToPointError {
  Sim3PointToPointError(const Eigen::Vector3d& source_point,
                        const Eigen::Vector3d& target_point,
                        double weight = 1.0)
      : source_point_(source_point), target_point_(target_point), weight_(weight) {}

  template <typename T>
  bool operator()(const T* sim3_pose, T* residuals) const {
    typedef Eigen::Matrix<T, 3, 1> Vector3T;
    typedef Sophus::Sim3<T> Sim3T;

    // Extract SIM3 pose parameters
    Eigen::Map<const Eigen::Matrix<T, 7, 1>> sim3_params(sim3_pose);
    Sim3T sim3_transformation = Sim3T::exp(sim3_params);

    // Transform source point
    Vector3T source_point_t = source_point_.cast<T>();
    Vector3T transformed_point = sim3_transformation * source_point_t;

    // Compute residual: target - transformed_source
    Vector3T target_point_t = target_point_.cast<T>();
    residuals[0] = weight_ * (target_point_t[0] - transformed_point[0]);
    residuals[1] = weight_ * (target_point_t[1] - transformed_point[1]);
    residuals[2] = weight_ * (target_point_t[2] - transformed_point[2]);

    return true;
  }

  static theia::opt::CostFunction* Create(const Eigen::Vector3d& source_point,
                                          const Eigen::Vector3d& target_point,
                                          double weight = 1.0) {
    return new AnalyticSim3PointToPointError(
        source_point, target_point, weight);
  }

 private:
  const Eigen::Vector3d source_point_;
  const Eigen::Vector3d target_point_;
  const double weight_;
};

/**
 * @brief SIM3 point-to-plane alignment error for Ceres Solver.
 * 
 * This cost function computes the point-to-plane distance between a source point
 * and its corresponding target plane after applying an SIM3 transformation.
 * 
 * Parameters:
 * - sim3_pose: 7-dimensional SIM3 pose [rx, ry, rz, tx, ty, tz, scale]
 * - source_point: 3D source point coordinates
 * - target_point: 3D point on the target plane
 * - target_normal: 3D normal vector of the target plane
 * 
 * Residual: 1-dimensional point-to-plane distance
 */
struct Sim3PointToPlaneError {
  Sim3PointToPlaneError(const Eigen::Vector3d& source_point,
                        const Eigen::Vector3d& target_point,
                        const Eigen::Vector3d& target_normal,
                        double weight = 1.0)
      : source_point_(source_point),
        target_point_(target_point),
        target_normal_(target_normal.normalized()),
        weight_(weight) {}

  template <typename T>
  bool operator()(const T* sim3_pose, T* residuals) const {
    typedef Eigen::Matrix<T, 3, 1> Vector3T;
    typedef Sophus::Sim3<T> Sim3T;

    // Extract SIM3 pose parameters
    Eigen::Map<const Eigen::Matrix<T, 7, 1>> sim3_params(sim3_pose);
    Sim3T sim3_transformation = Sim3T::exp(sim3_params);

    // Transform source point
    Vector3T source_point_t = source_point_.cast<T>();
    Vector3T transformed_point = sim3_transformation * source_point_t;

    // Compute point-to-plane distance: n^T * (p_target - p_transformed)
    Vector3T target_point_t = target_point_.cast<T>();
    Vector3T target_normal_t = target_normal_.cast<T>();
    
    Vector3T diff = target_point_t - transformed_point;
    residuals[0] = weight_ * target_normal_t.dot(diff);

    return true;
  }

  static theia::opt::CostFunction* Create(const Eigen::Vector3d& source_point,
                                          const Eigen::Vector3d& target_point,
                                          const Eigen::Vector3d& target_normal,
                                          double weight = 1.0) {
    return new AnalyticSim3PointToPlaneError(
        source_point, target_point, target_normal, weight);
  }

 private:
  const Eigen::Vector3d source_point_;
  const Eigen::Vector3d target_point_;
  const Eigen::Vector3d target_normal_;
  const double weight_;
};

/**
 * @brief SIM3 point cloud alignment error for Ceres Solver.
 * 
 * This cost function computes the alignment error between two point clouds
 * by summing up individual point-to-point errors.
 * 
 * Parameters:
 * - sim3_pose: 7-dimensional SIM3 pose [rx, ry, rz, tx, ty, tz, scale]
 * - source_points: Vector of 3D source point coordinates
 * - target_points: Vector of 3D target point coordinates
 * 
 * Residual: 3N-dimensional error vector (N point pairs)
 */
struct Sim3PointCloudAlignmentError {
  Sim3PointCloudAlignmentError(const std::vector<Eigen::Vector3d>& source_points,
                               const std::vector<Eigen::Vector3d>& target_points,
                               double weight = 1.0)
      : source_points_(source_points), target_points_(target_points), weight_(weight) {
    CHECK_EQ(source_points_.size(), target_points_.size())
        << "Source and target point clouds must have the same size.";
  }

  template <typename T>
  bool operator()(const T* sim3_pose, T* residuals) const {
    typedef Eigen::Matrix<T, 3, 1> Vector3T;
    typedef Sophus::Sim3<T> Sim3T;

    // Extract SIM3 pose parameters
    Eigen::Map<const Eigen::Matrix<T, 7, 1>> sim3_params(sim3_pose);
    Sim3T sim3_transformation = Sim3T::exp(sim3_params);

    // Compute residuals for each point pair
    for (size_t i = 0; i < source_points_.size(); ++i) {
      Vector3T source_point_t = source_points_[i].cast<T>();
      Vector3T transformed_point = sim3_transformation * source_point_t;
      Vector3T target_point_t = target_points_[i].cast<T>();

      residuals[3 * i + 0] = weight_ * (target_point_t[0] - transformed_point[0]);
      residuals[3 * i + 1] = weight_ * (target_point_t[1] - transformed_point[1]);
      residuals[3 * i + 2] = weight_ * (target_point_t[2] - transformed_point[2]);
    }

    return true;
  }

  static theia::opt::CostFunction* Create(
      const std::vector<Eigen::Vector3d>& source_points,
      const std::vector<Eigen::Vector3d>& target_points,
      double weight = 1.0) {
    return new AnalyticSim3PointCloudAlignmentError(
        source_points, target_points, weight);
  }

 private:
  const std::vector<Eigen::Vector3d> source_points_;
  const std::vector<Eigen::Vector3d> target_points_;
  const double weight_;
};



/**
 * @brief SIM3 scale-constrained alignment error.
 * 
 * This cost function adds a scale constraint to the SIM3 alignment,
 * useful when the scale should be close to a known value.
 * 
 * Parameters:
 * - sim3_pose: 7-dimensional SIM3 pose [rx, ry, rz, tx, ty, tz, scale]
 * - target_scale: Target scale value
 * - scale_weight: Weight for the scale constraint
 * 
 * Residual: 1-dimensional scale difference
 */
struct Sim3ScaleConstraintError {
  Sim3ScaleConstraintError(double target_scale, double scale_weight = 1.0)
      : target_scale_(target_scale), scale_weight_(scale_weight) {}

  template <typename T>
  bool operator()(const T* sim3_pose, T* residuals) const {
    // Extract scale from SIM3 pose (7th parameter)
    T current_scale = sim3_pose[6];
    T target_scale_t = T(target_scale_);
    T scale_weight_t = T(scale_weight_);

    // Compute scale difference
    residuals[0] = scale_weight_t * (current_scale - target_scale_t);

    return true;
  }

  static theia::opt::CostFunction* Create(double target_scale,
                                          double scale_weight = 1.0) {
    return new AnalyticSim3ScaleConstraintError(target_scale, scale_weight);
  }

 private:
  const double target_scale_;
  const double scale_weight_;
};

}  // namespace theia

#endif  // THEIA_SFM_TRANSFORMATION_ALIGNMENT_ERROR_H_