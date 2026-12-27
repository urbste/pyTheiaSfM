// Copyright (C) 2026, Steffen Urban
// All rights reserved.
//
// BSD-style license (see LICENSE).

#ifndef THEIA_SFM_BUNDLE_ADJUSTMENT_FAST_BAL_SOLVER_H_
#define THEIA_SFM_BUNDLE_ADJUSTMENT_FAST_BAL_SOLVER_H_

#include <string>

#include "theia/sfm/bundle_adjustment/bundle_adjustment.h"

namespace theia {

// Streams a Bundle Adjustment in the Large (BAL) dataset text file directly into
// compact flat SoA arrays (bypassing theia::Reconstruction's per-view and
// per-track hash tables) and runs a native matrix-free Block-(6x6 or 9x9)
// Schur-Jacobi PCG (or Dense LLT for small problems <= 160 cameras)
// Levenberg-Marquardt solver.
//
// Supports both 6-DOF (options.intrinsics_to_optimize == NONE) and 9-DOF
// (options.intrinsics_to_optimize != NONE, optimizing f, k1, k2 per camera)
// using the exact S-rotated Theia PINHOLE camera convention matching
// ReadBALFile().
//
// For large problems (> 8M observations, e.g. final-13682 with ~29M obs),
// per-observation Jacobians are recomputed on-the-fly during PCG and point
// back-substitution instead of cached, keeping peak RAM around ~1.4 GB.
bool BundleAdjustBALFile(const std::string& bal_file,
                         const BundleAdjustmentOptions& options,
                         BundleAdjustmentSummary* summary);

}  // namespace theia

#endif  // THEIA_SFM_BUNDLE_ADJUSTMENT_FAST_BAL_SOLVER_H_
