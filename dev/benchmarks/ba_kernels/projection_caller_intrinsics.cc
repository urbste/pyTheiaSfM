// ProjectCameraWithJK of fast_bundle_adjuster_intrinsics.cc.
#include "theia/sfm/bundle_adjustment/fast_bundle_adjuster_intrinsics.cc"

#include "projection_common.h"

namespace ba_kernels {

static_assert(kStride == theia::kMaxIntrinsics, "JK layout");

void CallIntrinsics(const theia::CameraIntrinsicsModelType type,
                    const double* K, const double* q, const bool want_jq,
                    const bool want_jk, ScalarResult* r) {
  r->valid = theia::ProjectCameraWithJK(
      type, K, q[0], q[1], q[2], &r->pix[0], &r->pix[1],
      want_jq ? r->jq : nullptr, want_jk ? r->jk : nullptr);
}

void LoopIntrinsics(const theia::CameraIntrinsicsModelType type,
                    const ProjectionData& d, ScalarResult* ring) {
  const int n = d.num_obs();
  for (int o = 0; o < n; ++o) {
    CallIntrinsics(type, &d.K[kStride * d.cam[o]], &d.q[3 * o], true, true,
                   &ring[o & (kRing - 1)]);
  }
  EscapeMemory(ring);
}

}  // namespace ba_kernels
