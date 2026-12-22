// Copyright (C) 2026, Steffen Urban
// All rights reserved.
//
// BSD-style license (see LICENSE).

#ifndef THEIA_OPT_LOSS_FUNCTION_H_
#define THEIA_OPT_LOSS_FUNCTION_H_

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>

#include "theia/opt/solver_types.h"

namespace theia {
namespace opt {

// Robust loss function interface: given squared residual norm s = ||r||^2,
// writes out[0] = rho(s), out[1] = rho'(s), out[2] = rho''(s).
class LossFunction {
 public:
  virtual ~LossFunction() = default;
  virtual void Evaluate(double s, double out[3]) const = 0;
};

class TrivialLoss final : public LossFunction {
 public:
  void Evaluate(double s, double rho[3]) const override {
    rho[0] = s;
    rho[1] = 1.0;
    rho[2] = 0.0;
  }
};

class HuberLoss final : public LossFunction {
 public:
  explicit HuberLoss(double a) : a_(a), b_(a * a) {}
  void Evaluate(double s, double rho[3]) const override {
    if (s > b_) {
      const double r = std::sqrt(s);
      rho[0] = 2.0 * a_ * r - b_;
      rho[1] = std::max(std::numeric_limits<double>::min(), a_ / r);
      rho[2] = -rho[1] / (2.0 * s);
    } else {
      rho[0] = s;
      rho[1] = 1.0;
      rho[2] = 0.0;
    }
  }

 private:
  const double a_;
  const double b_;
};

class SoftLOneLoss final : public LossFunction {
 public:
  explicit SoftLOneLoss(double a) : b_(a * a), c_(1.0 / (a * a)) {}
  void Evaluate(double s, double rho[3]) const override {
    const double sum = 1.0 + s * c_;
    const double tmp = std::sqrt(sum);
    rho[0] = 2.0 * b_ * (tmp - 1.0);
    rho[1] = std::max(std::numeric_limits<double>::min(), 1.0 / tmp);
    rho[2] = -(c_ * rho[1]) / (2.0 * sum);
  }

 private:
  const double b_;
  const double c_;
};

class CauchyLoss final : public LossFunction {
 public:
  explicit CauchyLoss(double a) : b_(a * a), c_(1.0 / (a * a)) {}
  void Evaluate(double s, double rho[3]) const override {
    const double sum = 1.0 + s * c_;
    const double inv = 1.0 / sum;
    rho[0] = b_ * std::log(sum);
    rho[1] = std::max(std::numeric_limits<double>::min(), inv);
    rho[2] = -c_ * (inv * inv);
  }

 private:
  const double b_;
  const double c_;
};

class ArctanLoss final : public LossFunction {
 public:
  explicit ArctanLoss(double a) : a_(a), b_(1.0 / (a * a)) {}
  void Evaluate(double s, double rho[3]) const override {
    const double sum = 1.0 + s * s * b_;
    const double inv = 1.0 / sum;
    rho[0] = a_ * std::atan(s / a_);
    rho[1] = std::max(std::numeric_limits<double>::min(), inv);
    rho[2] = -2.0 * s * b_ * (inv * inv);
  }

 private:
  const double a_;
  const double b_;
};

class TukeyLoss final : public LossFunction {
 public:
  explicit TukeyLoss(double a) : a_squared_(a * a) {}
  void Evaluate(double s, double rho[3]) const override {
    if (s <= a_squared_) {
      const double value = 1.0 - s / a_squared_;
      const double value_sq = value * value;
      rho[0] = a_squared_ / 3.0 * (1.0 - value_sq * value);
      rho[1] = value_sq;
      rho[2] = -2.0 / a_squared_ * value;
    } else {
      rho[0] = a_squared_ / 3.0;
      rho[1] = 0.0;
      rho[2] = 0.0;
    }
  }

 private:
  const double a_squared_;
};

class ScaledLoss final : public LossFunction {
 public:
  ScaledLoss(const LossFunction* rho, double a, Ownership ownership)
      : rho_(rho), a_(a), ownership_(ownership) {}
  ~ScaledLoss() override {
    if (ownership_ == TAKE_OWNERSHIP) {
      delete rho_;
    }
  }
  void Evaluate(double s, double rho[3]) const override {
    if (rho_ == nullptr) {
      rho[0] = a_ * s;
      rho[1] = a_;
      rho[2] = 0.0;
    } else {
      rho_->Evaluate(s, rho);
      rho[0] *= a_;
      rho[1] *= a_;
      rho[2] *= a_;
    }
  }

 private:
  const LossFunction* rho_;
  const double a_;
  const Ownership ownership_;
};

}  // namespace opt
}  // namespace theia

#endif  // THEIA_OPT_LOSS_FUNCTION_H_
