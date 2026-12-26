// ProjectGenericCamera of fast_rig_bundle_adjuster.cc.
#include "theia/sfm/bundle_adjustment/fast_rig_bundle_adjuster.cc"

#include "projection_common.h"

namespace ba_kernels {

void CallRig(const theia::CameraIntrinsicsModelType type, const double* K,
             const double* q, const bool want_jq, ScalarResult* r) {
  r->valid = theia::ProjectGenericCamera(type, K, q[0], q[1], q[2], &r->pix[0],
                                         &r->pix[1], want_jq ? r->jq : nullptr);
}

}  // namespace ba_kernels
