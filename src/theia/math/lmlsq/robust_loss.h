// Copyright (c) 2020, Viktor Larsson (PoseLib authors). All rights reserved.
// Copyright (C) 2024, The pyTheiaSfM authors. All rights reserved.
//
// Adapted from PoseLib (https://github.com/PoseLib/PoseLib) robust/robust_loss.h,
// commit fa7280fee27f97aff31ae7f98bab7f583fac7d08 (BSD-3-Clause). See
// docs/licenses/POSELIB_LICENSE.txt for the full PoseLib license text.
//
// Lightweight robust losses for the dense LM local-optimization path used by
// RANSAC RefineModel (not Ceres).

#ifndef THEIA_MATH_LMLSQ_ROBUST_LOSS_H_
#define THEIA_MATH_LMLSQ_ROBUST_LOSS_H_

#include <algorithm>
#include <cmath>

namespace theia {

// What the SIMD kernels need to evaluate TruncatedLoss or MarginalizedLoss
// without virtual calls. The tables are null for the truncated loss.
struct LossKernelData {
  double squared_threshold;
  // MarginalizedLoss: values at u = r^2 * scale = 0, 1, ..., table_size, linear
  // in between. The loss is in units of the squared threshold and constant for
  // u >= table_size; the weight is zero there.
  const double* loss_table = nullptr;
  const double* weight_table = nullptr;
  double scale = 0.0;
  int table_size = 0;
};

// ρ(r²) = r², weight = 1.
class TrivialLoss {
 public:
  double Loss(double r2) const { return r2; }
  double Weight(double r2) const {
    (void)r2;
    return 1.0;
  }
};

// Hard truncation on squared residual. `squared_threshold` is already in the
// same units as r² (for Sampson LO this equals RANSAC error_thresh).
class TruncatedLoss {
 public:
  explicit TruncatedLoss(double squared_threshold)
      : squared_threshold_(squared_threshold) {}
  virtual ~TruncatedLoss() {}

  virtual double Loss(double r2) const {
    return std::min(r2, squared_threshold_);
  }
  virtual double Weight(double r2) const {
    return (r2 < squared_threshold_) ? 1.0 : 0.0;
  }
  virtual LossKernelData KernelData() const { return {squared_threshold_}; }

 protected:
  double squared_threshold_;
};

// The loss of MAGSAC++ for two-view point correspondences (4 degrees of
// freedom), from D. Barath, J. Noskova, M. Ivashechkin and J. Matas,
// "MAGSAC++, a fast, reliable and accurate robust estimator", CVPR 2020;
// implemented here from the formulas of the paper.
//
// The noise scale sigma is not known. It is marginalized over (0, sigma_max],
// where sigma_max is such that the inlier threshold is the 0.99 quantile
// (3.64 sigma) of the residuals: a residual gets a weight which decreases
// smoothly from 1 at zero to 0 at the threshold, instead of the constant weight
// of TruncatedLoss. Loss() is normalized such that it equals r^2 for small
// residuals, and Weight() is its derivative with respect to r^2.
class MarginalizedLoss : public TruncatedLoss {
 public:
  explicit MarginalizedLoss(double squared_threshold)
      : TruncatedLoss(squared_threshold),
        table_(Table::Get()),
        scale_(Table::kSize / squared_threshold) {}

  double Loss(double r2) const override {
    const double u = r2 * scale_;
    if (!(u < Table::kSize)) {
      return table_.loss[Table::kSize] * squared_threshold_;
    }
    return Interpolate(table_.loss, u) * squared_threshold_;
  }

  double Weight(double r2) const override {
    const double u = r2 * scale_;
    return u < Table::kSize ? Interpolate(table_.weight, u) : 0.0;
  }

  LossKernelData KernelData() const override {
    return {squared_threshold_, table_.loss, table_.weight, scale_,
            Table::kSize};
  }

  // Loss(r2) >= factor * min(r2, fraction * squared_threshold) for the returned
  // factor, because the loss is concave in r2 up to the threshold and constant
  // beyond it. `fraction` must be in (0, 1].
  static double LowerBoundFactor(const double fraction) {
    return Interpolate(Table::Get().loss,
                       std::min(fraction, 1.0 - 1e-9) * Table::kSize) /
           fraction;
  }

 private:
  struct Table {
    static constexpr int kSize = 1024;
    // Loss in units of the squared threshold, and weight, at r^2 = i / kSize
    // times the squared threshold.
    double loss[kSize + 1];
    double weight[kSize + 1];

    Table() {
      // With x = r^2 / (2 sigma_max^2), the loss and weight of the paper are
      // expressed with the incomplete gamma functions of 3/2 and 5/2, which
      // have closed forms in erfc.
      constexpr double kQuantile = 3.64;
      constexpr double kHalfSqrtPi = 0.886226925452758013649;
      constexpr double kGamma52 = 1.329340388179137020473;
      const double x_max = 0.5 * kQuantile * kQuantile;
      const auto upper_gamma_32 = [&](const double x) {
        return std::sqrt(x) * std::exp(-x) +
               kHalfSqrtPi * std::erfc(std::sqrt(x));
      };
      const double tail = upper_gamma_32(x_max);
      const double weight_at_zero = kHalfSqrtPi - tail;
      for (int i = 0; i <= kSize; ++i) {
        const double x = x_max * i / kSize;
        const double upper_32 = upper_gamma_32(x);
        const double lower_52 = kGamma52 - (x * std::sqrt(x) * std::exp(-x) +
                                            1.5 * upper_32);
        weight[i] = (upper_32 - tail) / weight_at_zero;
        loss[i] = (lower_52 + x * (upper_32 - tail)) / (weight_at_zero * x_max);
      }
    }

    static const Table& Get() {
      static const Table table;
      return table;
    }
  };

  static double Interpolate(const double* values, const double u) {
    const int i = static_cast<int>(u);
    return values[i] + (u - i) * (values[i + 1] - values[i]);
  }

  const Table& table_;
  const double scale_;
};

}  // namespace theia

#endif  // THEIA_MATH_LMLSQ_ROBUST_LOSS_H_
