// Copyright (C) 2026, Steffen Urban
// All rights reserved.
//
// BSD-style license (see LICENSE).

#ifndef THEIA_OPT_MANIFOLD_H_
#define THEIA_OPT_MANIFOLD_H_

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <vector>

#include "theia/math/jet.h"

namespace theia {
namespace opt {

// Abstract manifold interface for local tangent updates on parameter blocks.
// PlusJacobian is row-major (AmbientSize x TangentSize).
class Manifold {
 public:
  virtual ~Manifold() = default;
  virtual int AmbientSize() const = 0;
  virtual int TangentSize() const = 0;
  virtual bool Plus(const double* x,
                    const double* delta,
                    double* x_plus_delta) const = 0;
  virtual bool PlusJacobian(const double* x, double* jacobian) const = 0;
  virtual bool Minus(const double* y,
                     const double* x,
                     double* y_minus_x) const {
    return false;
  }
  virtual bool MinusJacobian(const double* x, double* jacobian) const {
    return false;
  }
};

// Subset manifold fixing a set of parameter indices constant.
class SubsetManifold final : public Manifold {
 public:
  SubsetManifold(int size, const std::vector<int>& constant_parameters)
      : ambient_size_(size), constancy_mask_(size, 0) {
    for (int idx : constant_parameters) {
      if (idx >= 0 && idx < size) constancy_mask_[idx] = 1;
    }
    tangent_size_ = 0;
    for (int i = 0; i < size; ++i) {
      if (!constancy_mask_[i]) ++tangent_size_;
    }
  }

  int AmbientSize() const override { return ambient_size_; }
  int TangentSize() const override { return tangent_size_; }

  bool Plus(const double* x,
            const double* delta,
            double* x_plus_delta) const override {
    int t = 0;
    for (int i = 0; i < ambient_size_; ++i) {
      x_plus_delta[i] = constancy_mask_[i] ? x[i] : x[i] + delta[t++];
    }
    return true;
  }

  bool PlusJacobian(const double* /*x*/, double* jacobian) const override {
    std::memset(jacobian, 0,
                sizeof(double) * ambient_size_ * tangent_size_);
    int t = 0;
    for (int i = 0; i < ambient_size_; ++i) {
      if (!constancy_mask_[i]) {
        jacobian[i * tangent_size_ + t] = 1.0;
        ++t;
      }
    }
    return true;
  }

  bool Minus(const double* y,
             const double* x,
             double* y_minus_x) const override {
    int t = 0;
    for (int i = 0; i < ambient_size_; ++i) {
      if (!constancy_mask_[i]) y_minus_x[t++] = y[i] - x[i];
    }
    return true;
  }

  bool MinusJacobian(const double* /*x*/, double* jacobian) const override {
    std::memset(jacobian, 0,
                sizeof(double) * tangent_size_ * ambient_size_);
    int t = 0;
    for (int i = 0; i < ambient_size_; ++i) {
      if (!constancy_mask_[i]) {
        jacobian[t * ambient_size_ + i] = 1.0;
        ++t;
      }
    }
    return true;
  }

 private:
  int ambient_size_;
  int tangent_size_;
  std::vector<uint8_t> constancy_mask_;
};

// Unit sphere manifold S^{D-1} embedded in R^D (Householder tangent basis,
// matching Ceres's SphereManifold<D>).
template <int D>
class SphereManifold final : public Manifold {
 public:
  static_assert(D >= 2, "SphereManifold dimension must be >= 2");
  static constexpr int kAmbient = D;
  static constexpr int kTangent = D - 1;

  int AmbientSize() const override { return kAmbient; }
  int TangentSize() const override { return kTangent; }

  bool Plus(const double* x_ptr,
            const double* delta_ptr,
            double* x_plus_delta_ptr) const override {
    using VecA = Eigen::Matrix<double, kAmbient, 1>;
    using VecT = Eigen::Matrix<double, kTangent, 1>;
    const Eigen::Map<const VecA> x(x_ptr);
    const Eigen::Map<const VecT> delta(delta_ptr);
    Eigen::Map<VecA> x_plus_delta(x_plus_delta_ptr);

    const double norm_x = x.norm();
    if (norm_x < 1e-15) return false;
    const VecA x_unit = x / norm_x;

    const double norm_delta = delta.norm();
    if (norm_delta == 0.0) {
      x_plus_delta = x;
      return true;
    }

    VecA v;
    double beta;
    ComputeHouseholderVector(x_unit, &v, &beta);

    // Map tangent delta in R^{D-1} via Householder reflection H = I - beta v v^T
    // applied to [delta; 0] -> orthogonal to x_unit (since H * e_{D-1} = +/- x_unit).
    VecA d_emb;
    d_emb.template head<kTangent>() = delta;
    d_emb[kAmbient - 1] = 0.0;
    const VecA tangent_vec = d_emb - (beta * v.dot(d_emb)) * v;

    const double sin_d = std::sin(norm_delta) / norm_delta;
    const double cos_d = std::cos(norm_delta);
    x_plus_delta = norm_x * (cos_d * x_unit + sin_d * tangent_vec);
    return true;
  }

  bool PlusJacobian(const double* x_ptr, double* jacobian_ptr) const override {
    using VecA = Eigen::Matrix<double, kAmbient, 1>;
    const Eigen::Map<const VecA> x(x_ptr);
    Eigen::Map<Eigen::Matrix<double, kAmbient, kTangent, Eigen::RowMajor>> J(
        jacobian_ptr);

    const double norm_x = x.norm();
    if (norm_x < 1e-15) return false;
    const VecA x_unit = x / norm_x;

    VecA v;
    double beta;
    ComputeHouseholderVector(x_unit, &v, &beta);

    // Columns 0 .. D-2 of H = I - beta v v^T, scaled by norm_x.
    for (int col = 0; col < kTangent; ++col) {
      VecA e = VecA::Zero();
      e[col] = 1.0;
      J.col(col) = norm_x * (e - (beta * v[col]) * v);
    }
    return true;
  }

 private:
  // Computes Householder vector v and scalar beta so that
  // (I - beta v v^T) * x_unit = +/- e_{D-1}.
  static void ComputeHouseholderVector(
      const Eigen::Matrix<double, kAmbient, 1>& x_unit,
      Eigen::Matrix<double, kAmbient, 1>* v,
      double* beta) {
    const double sigma = x_unit.template head<kTangent>().squaredNorm();
    *v = x_unit;
    if (sigma == 0.0) {
      (*v)[kAmbient - 1] = 1.0;
      *beta = 0.0;
      return;
    }
    const double x_last = x_unit[kAmbient - 1];
    const double mu = std::sqrt(x_last * x_last + sigma);
    const double v_last = (x_last <= 0.0) ? (x_last - mu)
                                          : (-sigma / (x_last + mu));
    (*v)[kAmbient - 1] = v_last;
    *beta = 2.0 * v_last * v_last / (sigma + v_last * v_last);
    *v /= v_last;
  }
};

// Auto-differentiated manifold wrapper for user functors implementing
// template<typename T> bool Plus(const T* x, const T* delta, T* x_plus_delta) const
// and optionally Minus.
template <typename Functor, int kAmbientSize, int kTangentSize>
class AutoDiffManifold final : public Manifold {
 public:
  AutoDiffManifold() : functor_(std::make_unique<Functor>()) {}
  explicit AutoDiffManifold(Functor* functor) : functor_(functor) {}

  int AmbientSize() const override { return kAmbientSize; }
  int TangentSize() const override { return kTangentSize; }

  bool Plus(const double* x,
            const double* delta,
            double* x_plus_delta) const override {
    return functor_->Plus(x, delta, x_plus_delta);
  }

  bool PlusJacobian(const double* x, double* jacobian) const override {
    using JetT = Jet<double, kTangentSize>;
    JetT x_jet[kAmbientSize];
    JetT delta_jet[kTangentSize];
    JetT out_jet[kAmbientSize];
    for (int i = 0; i < kAmbientSize; ++i) x_jet[i] = JetT(x[i]);
    for (int j = 0; j < kTangentSize; ++j) delta_jet[j] = JetT(0.0, j);
    if (!functor_->Plus(x_jet, delta_jet, out_jet)) return false;
    for (int i = 0; i < kAmbientSize; ++i) {
      for (int j = 0; j < kTangentSize; ++j) {
        jacobian[i * kTangentSize + j] = out_jet[i].v[j];
      }
    }
    return true;
  }

  bool Minus(const double* y,
             const double* x,
             double* y_minus_x) const override {
    return functor_->Minus(y, x, y_minus_x);
  }

  bool MinusJacobian(const double* x, double* jacobian) const override {
    using JetT = Jet<double, kAmbientSize>;
    JetT y_jet[kAmbientSize];
    JetT x_jet[kAmbientSize];
    JetT out_jet[kTangentSize];
    for (int i = 0; i < kAmbientSize; ++i) {
      y_jet[i] = JetT(x[i], i);
      x_jet[i] = JetT(x[i]);
    }
    if (!functor_->Minus(y_jet, x_jet, out_jet)) return false;
    for (int i = 0; i < kTangentSize; ++i) {
      for (int j = 0; j < kAmbientSize; ++j) {
        jacobian[i * kAmbientSize + j] = out_jet[i].v[j];
      }
    }
    return true;
  }

 private:
  std::unique_ptr<Functor> functor_;
};

}  // namespace opt
}  // namespace theia

#endif  // THEIA_OPT_MANIFOLD_H_
