// Copyright (C) 2026, pyTheia contributors. All rights reserved.
// New BSD license, see the license of pyTheia.

#ifndef THEIA_SOLVERS_MAGSAC_QUALITY_MEASUREMENT_H_
#define THEIA_SOLVERS_MAGSAC_QUALITY_MEASUREMENT_H_

#include <vector>

#include "theia/math/lmlsq/robust_loss.h"
#include "theia/solvers/quality_measurement.h"

namespace theia {

// Scores a model with the MAGSAC++ loss (see MarginalizedLoss) instead of a
// truncated loss, so that the noise scale does not have to be known: the error
// threshold is only an upper bound. The inliers are the residuals below the
// error threshold, as for the other quality measurements.
class MagsacQualityMeasurement : public QualityMeasurement {
 public:
  explicit MagsacQualityMeasurement(const double error_thresh)
      : QualityMeasurement(error_thresh), loss_(error_thresh) {}

  double ComputeCost(const std::vector<double>& residuals,
                     std::vector<int>* inliers) override {
    inliers->reserve(residuals.size());
    for (int i = 0; i < residuals.size(); i++) {
      if (residuals[i] < error_thresh_) {
        inliers->emplace_back(i);
      }
    }
    return ComputeCost(residuals);
  }

  double ComputeCost(const std::vector<double>& residuals) override {
    double cost = 0.0;
    for (const double residual : residuals) {
      cost += loss_.Loss(residual);
    }
    return cost;
  }

  bool SupportsDirectScoring() const override { return true; }
  bool IsMle() const override { return true; }
  // A truncation at 0.3 times the threshold gives the tightest bound for the
  // costs of typical models: the factor is 0.6 for small residuals, and an
  // outlier contributes 0.18 of its cost of 0.22 times the threshold.
  void MleLowerBound(double* threshold, double* factor) const override {
    constexpr double kFraction = 0.3;
    *threshold = kFraction * error_thresh_;
    *factor = MarginalizedLoss::LowerBoundFactor(kFraction);
  }
  bool IsMarginalized() const override { return true; }

 private:
  const MarginalizedLoss loss_;
};

}  // namespace theia

#endif  // THEIA_SOLVERS_MAGSAC_QUALITY_MEASUREMENT_H_
