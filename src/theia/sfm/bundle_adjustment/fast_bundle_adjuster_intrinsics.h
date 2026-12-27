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

#ifndef THEIA_SFM_BUNDLE_ADJUSTMENT_FAST_BUNDLE_ADJUSTER_INTRINSICS_H_
#define THEIA_SFM_BUNDLE_ADJUSTMENT_FAST_BUNDLE_ADJUSTER_INTRINSICS_H_

#include <unordered_set>
#include <vector>

#include "theia/sfm/bundle_adjustment/bundle_adjustment.h"
#include "theia/sfm/types.h"

namespace theia {

class Reconstruction;

// Native variable-intrinsics Schur bundle adjuster supporting all 11
// non-orthographic Theia camera models (PINHOLE, PINHOLE_RADIAL_TANGENTIAL,
// FISHEYE, FOV, DIVISION_UNDISTORTION, DOUBLE_SPHERE, EXTENDED_UNIFIED,
// FULL_OPENCV, RADIAL_FISHEYE, THIN_PRISM_FISHEYE,
// RAD_TAN_THIN_PRISM_FISHEYE) and arbitrary OptimizeIntrinsicsType bitmasks.
//
// Automatically dispatches between:
//   - Per-camera fused-block Schur (Dense LLT / Block-Sparse AMD Cholesky /
//     Matrix-Free Block-Schur-Jacobi PCG) for unshared intrinsics (e.g. BAL
//     9-DOF, internet photo collections, heterogeneous cameras), and
//   - Shared-intrinsics Arrowhead Schur-Border (Skyline or Block-6x6 AMD
//     Cholesky for S_cc + dense M x M intrinsics Schur complement, or
//     Matrix-Free Joint Block-Schur-Jacobi PCG for large dense hubs) for
//     shared intrinsics groups (e.g. video/trail self-calibration, multi-cam).
bool TryFastBundleAdjustVarIntrinsics(
    const BundleAdjustmentOptions& options,
    const std::unordered_set<ViewId>& var_view_ids,
    const std::unordered_set<ViewId>& const_view_ids,
    const std::unordered_set<TrackId>& var_track_ids,
    const std::unordered_set<TrackId>& const_track_ids,
    const std::vector<RelativePoseConstraint>& relative_pose_constraints,
    Reconstruction* reconstruction,
    BundleAdjustmentSummary* summary);

}  // namespace theia

#endif  // THEIA_SFM_BUNDLE_ADJUSTMENT_FAST_BUNDLE_ADJUSTER_INTRINSICS_H_
