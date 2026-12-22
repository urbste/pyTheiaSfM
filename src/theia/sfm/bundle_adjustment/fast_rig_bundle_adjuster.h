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

#ifndef THEIA_SFM_BUNDLE_ADJUSTMENT_FAST_RIG_BUNDLE_ADJUSTER_H_
#define THEIA_SFM_BUNDLE_ADJUSTMENT_FAST_RIG_BUNDLE_ADJUSTER_H_

#include "theia/sfm/bundle_adjustment/bundle_adjustment.h"

namespace theia {

class Reconstruction;

// Fast native Levenberg-Marquardt bundle adjuster for rig-constrained
// reconstructions (matching BundleAdjustRigReconstruction semantics).
//
// Each estimated RigCapture is parameterized as one shared 6-DoF body pose
// (c_rig, R_wr) and each non-rig estimated View as one 6-DoF camera pose
// (c_view, R_wc) in a unified pose array [0, N). Observations carry
// (pose_idx, sensor_cam_idx) with sensor extrinsics (R_rc, o_s) for rig
// member views and (I, 0) for non-rig views.
//
// Auto-dispatches linear solves across Block-6x6 Skyline (SIMD),
// BlockSparseCholesky<Scalar, 6> (AMD), and matrix-free parallel Block-6x6
// Schur-Jacobi PCG.
//
// Returns true if the problem was eligible and solved (updating
// |reconstruction| RigCaptures, member views via PropagateCameraPosesForCapture,
// non-rig views, and 3D points in place, and populating |summary|). Returns
// false if the problem requires features outside the fast path (intrinsics
// optimization, inverse-depth parametrization, orthographic cameras, or
// points at infinity), in which case callers should fall back to
// BundleAdjuster.
bool TryFastRigBundleAdjust(const BundleAdjustmentOptions& options,
                            Reconstruction* reconstruction,
                            BundleAdjustmentSummary* summary);

}  // namespace theia

#endif  // THEIA_SFM_BUNDLE_ADJUSTMENT_FAST_RIG_BUNDLE_ADJUSTER_H_
