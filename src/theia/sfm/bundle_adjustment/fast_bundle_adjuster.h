// Copyright (C) 2026, Steffen Urban
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are
// met:
//
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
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

#ifndef THEIA_SFM_BUNDLE_ADJUSTMENT_FAST_BUNDLE_ADJUSTER_H_
#define THEIA_SFM_BUNDLE_ADJUSTMENT_FAST_BUNDLE_ADJUSTER_H_

#include <unordered_set>
#include <vector>

#include "theia/sfm/bundle_adjustment/bundle_adjustment.h"
#include "theia/sfm/types.h"

namespace theia {

class Reconstruction;

// Matrix-free fused Schur + Block-6x6 Skyline SIMD Levenberg-Marquardt bundle
// adjuster. Designed for fast CPU-only bundle adjustment without SuiteSparse
// or GPU dependencies, exploiting the narrow temporal band of sequential /
// video / trail SfM reconstructions (and small-to-medium general SfM graphs).
//
// Returns true if the problem was eligible and solved (updating
// |reconstruction| in place and populating |summary|). Returns false if the
// problem requires features outside the fast native path (e.g., intrinsics
// optimization, inverse-depth parametrization, orthographic cameras, or a large
// non-banded graph whose post-RCM skyline width exceeds
// options.fast_ba_max_avg_bandwidth), in which case callers should fall back to
// the Ceres BundleAdjuster.
bool TryFastBundleAdjust(
    const BundleAdjustmentOptions& options,
    const std::unordered_set<ViewId>& var_view_ids,
    const std::unordered_set<ViewId>& const_view_ids,
    const std::unordered_set<TrackId>& var_track_ids,
    const std::unordered_set<TrackId>& const_track_ids,
    const std::vector<RelativePoseConstraint>& relative_pose_constraints,
    Reconstruction* reconstruction,
    BundleAdjustmentSummary* summary);

}  // namespace theia

#endif  // THEIA_SFM_BUNDLE_ADJUSTMENT_FAST_BUNDLE_ADJUSTER_H_
