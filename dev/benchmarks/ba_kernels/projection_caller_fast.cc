// ProjectGenericCamera of fast_bundle_adjuster.cc, which is in an anonymous
// namespace.
#include "theia/sfm/bundle_adjustment/fast_bundle_adjuster.cc"

#include "projection_common.h"

namespace ba_kernels {

void CallFast(const theia::CameraIntrinsicsModelType type, const double* K,
              const double* q, const bool want_jq, ScalarResult* r) {
  r->valid = theia::ProjectGenericCamera(type, K, q[0], q[1], q[2], &r->pix[0],
                                         &r->pix[1], want_jq ? r->jq : nullptr);
}

void LoopFast(const theia::CameraIntrinsicsModelType type,
              const ProjectionData& d, const bool want_jq,
              ScalarResult* ring) {
  const int n = d.num_obs();
  for (int o = 0; o < n; ++o) {
    CallFast(type, &d.K[kStride * d.cam[o]], &d.q[3 * o], want_jq,
             &ring[o & (kRing - 1)]);
  }
  EscapeMemory(ring);
}

}  // namespace ba_kernels
