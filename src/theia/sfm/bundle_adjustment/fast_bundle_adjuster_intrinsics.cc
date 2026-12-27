// Copyright (C) 2026, Steffen Urban
// All rights reserved.
//
// BSD-style license (see LICENSE).

#include "theia/sfm/bundle_adjustment/fast_bundle_adjuster_intrinsics.h"
#include "theia/sfm/bundle_adjustment/fast_lm_termination.h"

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Sophus/sophus/se3.hpp>
#include <glog/logging.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <queue>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include "theia/opt/block_sparse_cholesky.h"
#include "theia/sfm/bundle_adjustment/analytic_reprojection_error.h"
#include "theia/sfm/bundle_adjustment/camera_projection_avx2.h"
#include "theia/sfm/bundle_adjustment/fast_bundle_adjuster_intrinsics_kernels.h"
#include "theia/sfm/bundle_adjustment/reprojection_batch_avx2.h"
#include "theia/sfm/bundle_adjustment/simd_math_avx2.h"
#include "theia/sfm/camera/camera.h"
#include "theia/sfm/camera/camera_intrinsics_model.h"
#include "theia/sfm/camera/camera_intrinsics_model_type.h"
#include "theia/sfm/feature.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/track.h"
#include "theia/sfm/view.h"
#include "theia/util/parallel_for.h"
#include "theia/util/timer.h"

#if defined(__aarch64__) || defined(_M_ARM64)
#define THEIA_FAST_BA_ARM64_NEON 1
#include <arm_neon.h>
#else
#define THEIA_FAST_BA_ARM64_NEON 0
#endif

namespace theia {
namespace {

constexpr int kMaxIntrinsics = 16;  // RAD_TAN_THIN_PRISM_FISHEYE
constexpr int kMaxCamDof = 6 + kMaxIntrinsics;

// Chunked parallel helper backed by the persistent theia::ParallelFor pool
// (eliminates per-call std::thread creation/destruction inside LM & PCG loops).
inline int NumParallelChunks(const int num_threads,
                             const int num_items,
                             const int min_items_per_chunk) {
  if (num_items <= 0) {
    return 0;
  }
  const int by_size =
      std::max(1, num_items / std::max(1, min_items_per_chunk));
  return std::max(1, std::min(num_threads, by_size));
}

template <typename Function>
void ParallelForChunks(const int num_threads,
                       const int num_items,
                       const int min_items_per_chunk,
                       const Function& fn) {
  const int num_chunks =
      NumParallelChunks(num_threads, num_items, min_items_per_chunk);
  if (num_chunks == 0) {
    return;
  }
  if (num_chunks == 1) {
    fn(0, num_items, 0);
    return;
  }
  theia::ParallelFor(
      num_chunks, static_cast<size_t>(num_chunks), [&](const size_t chunk_u) {
        const int chunk = static_cast<int>(chunk_u);
        const int begin = static_cast<int>(
            static_cast<long long>(num_items) * chunk / num_chunks);
        const int end = static_cast<int>(
            static_cast<long long>(num_items) * (chunk + 1) / num_chunks);
        fn(begin, end, chunk);
      });
}

#if THEIA_FAST_BA_ARM64_NEON
// ============================================================================
// ARM64 NEON FMA microkernels for compact 6x6 Skyline & variable-DOF Schur BA.
// ============================================================================

// C -= A^T * B for compact 6x6 row-major float blocks (zero transpose).
inline void SubMat6x6T_Compact_F32_Neon(float* __restrict__ C,
                                        const float* __restrict__ A,
                                        const float* __restrict__ B) {
  float32x4_t b0[6];
  float32x2_t b4[6];
  for (int p = 0; p < 6; ++p) {
    b0[p] = vld1q_f32(B + 6 * p);
    b4[p] = vld1_f32(B + 6 * p + 4);
  }
  for (int r = 0; r < 6; ++r) {
    float* cr = C + 6 * r;
    float32x4_t c0 = vld1q_f32(cr);
    float32x2_t c4 = vld1_f32(cr + 4);
    for (int p = 0; p < 6; ++p) {
      const float apr = A[6 * p + r];
      c0 = vfmsq_n_f32(c0, b0[p], apr);
      c4 = vfms_n_f32(c4, b4[p], apr);
    }
    vst1q_f32(cr, c0);
    vst1_f32(cr + 4, c4);
  }
}

// C -= A^T * B for compact 6x6 row-major double blocks (zero transpose).
inline void SubMat6x6T_Compact_F64_Neon(double* __restrict__ C,
                                        const double* __restrict__ A,
                                        const double* __restrict__ B) {
  float64x2_t b0[6], b2[6], b4[6];
  for (int p = 0; p < 6; ++p) {
    b0[p] = vld1q_f64(B + 6 * p);
    b2[p] = vld1q_f64(B + 6 * p + 2);
    b4[p] = vld1q_f64(B + 6 * p + 4);
  }
  for (int r = 0; r < 6; ++r) {
    double* cr = C + 6 * r;
    float64x2_t c0 = vld1q_f64(cr);
    float64x2_t c2 = vld1q_f64(cr + 2);
    float64x2_t c4 = vld1q_f64(cr + 4);
    for (int p = 0; p < 6; ++p) {
      const double apr = A[6 * p + r];
      c0 = vfmsq_n_f64(c0, b0[p], apr);
      c2 = vfmsq_n_f64(c2, b2[p], apr);
      c4 = vfmsq_n_f64(c4, b4[p], apr);
    }
    vst1q_f64(cr, c0);
    vst1q_f64(cr + 2, c2);
    vst1q_f64(cr + 4, c4);
  }
}

// Solve U^T * X = X in-place for compact 6x6 row-major upper-triangular U.
inline void TrsmLeftUpperT6x6_Compact_F32_Neon(const float* __restrict__ U,
                                               float* __restrict__ X) {
  float32x4_t x0[6];
  float32x2_t x4[6];
  for (int r = 0; r < 6; ++r) {
    float32x4_t r0 = vld1q_f32(X + 6 * r);
    float32x2_t r4 = vld1_f32(X + 6 * r + 4);
    for (int k = 0; k < r; ++k) {
      const float ukr = U[6 * k + r];
      r0 = vfmsq_n_f32(r0, x0[k], ukr);
      r4 = vfms_n_f32(r4, x4[k], ukr);
    }
    const float inv_d = 1.0f / U[6 * r + r];
    x0[r] = vmulq_n_f32(r0, inv_d);
    x4[r] = vmul_n_f32(r4, inv_d);
    vst1q_f32(X + 6 * r, x0[r]);
    vst1_f32(X + 6 * r + 4, x4[r]);
  }
}

inline void TrsmLeftUpperT6x6_Compact_F64_Neon(const double* __restrict__ U,
                                               double* __restrict__ X) {
  float64x2_t x0[6], x2[6], x4[6];
  for (int r = 0; r < 6; ++r) {
    float64x2_t r0 = vld1q_f64(X + 6 * r);
    float64x2_t r2 = vld1q_f64(X + 6 * r + 2);
    float64x2_t r4 = vld1q_f64(X + 6 * r + 4);
    for (int k = 0; k < r; ++k) {
      const double ukr = U[6 * k + r];
      r0 = vfmsq_n_f64(r0, x0[k], ukr);
      r2 = vfmsq_n_f64(r2, x2[k], ukr);
      r4 = vfmsq_n_f64(r4, x4[k], ukr);
    }
    const double inv_d = 1.0 / U[6 * r + r];
    x0[r] = vmulq_n_f64(r0, inv_d);
    x2[r] = vmulq_n_f64(r2, inv_d);
    x4[r] = vmulq_n_f64(r4, inv_d);
    vst1q_f64(X + 6 * r, x0[r]);
    vst1q_f64(X + 6 * r + 2, x2[r]);
    vst1q_f64(X + 6 * r + 4, x4[r]);
  }
}

// xj -= Uij^T * xi (Uij compact 6x6 row-major Scalar, xi/xj double[6]).
template <typename Scalar>
inline void SubMatTransVec6_Compact_Neon(double* __restrict__ xj,
                                         const Scalar* __restrict__ Uij,
                                         const double* __restrict__ xi) {
  float64x2_t y0 = vld1q_f64(xj);
  float64x2_t y2 = vld1q_f64(xj + 2);
  float64x2_t y4 = vld1q_f64(xj + 4);
  for (int r = 0; r < 6; ++r) {
    const Scalar* ur = Uij + 6 * r;
    const double xir = xi[r];
    if constexpr (std::is_same_v<Scalar, double>) {
      y0 = vfmsq_n_f64(y0, vld1q_f64(ur), xir);
      y2 = vfmsq_n_f64(y2, vld1q_f64(ur + 2), xir);
      y4 = vfmsq_n_f64(y4, vld1q_f64(ur + 4), xir);
    } else {
      y0 = vfmsq_n_f64(y0, vcvt_f64_f32(vld1_f32(ur)), xir);
      y2 = vfmsq_n_f64(y2, vcvt_f64_f32(vld1_f32(ur + 2)), xir);
      y4 = vfmsq_n_f64(y4, vcvt_f64_f32(vld1_f32(ur + 4)), xir);
    }
  }
  vst1q_f64(xj, y0);
  vst1q_f64(xj + 2, y2);
  vst1q_f64(xj + 4, y4);
}

// xk -= Uki * xi (Uki compact 6x6 row-major Scalar, xi/xk double[6]).
template <typename Scalar>
inline void SubMatVec6_Compact_Neon(double* __restrict__ xk,
                                    const Scalar* __restrict__ Uki,
                                    const double* __restrict__ xi) {
  const float64x2_t x0 = vld1q_f64(xi);
  const float64x2_t x2 = vld1q_f64(xi + 2);
  const float64x2_t x4 = vld1q_f64(xi + 4);
  for (int r = 0; r < 6; ++r) {
    const Scalar* ur = Uki + 6 * r;
    float64x2_t acc;
    if constexpr (std::is_same_v<Scalar, double>) {
      acc = vmulq_f64(vld1q_f64(ur), x0);
      acc = vfmaq_f64(acc, vld1q_f64(ur + 2), x2);
      acc = vfmaq_f64(acc, vld1q_f64(ur + 4), x4);
    } else {
      acc = vmulq_f64(vcvt_f64_f32(vld1_f32(ur)), x0);
      acc = vfmaq_f64(acc, vcvt_f64_f32(vld1_f32(ur + 2)), x2);
      acc = vfmaq_f64(acc, vcvt_f64_f32(vld1_f32(ur + 4)), x4);
    }
    xk[r] -= vaddvq_f64(acc);
  }
}

// Bcc += jc0 * jc0^T + jc1 * jc1^T for compact 6x6 row-major SchurScalar.
template <typename SchurScalar>
inline void AddOuter2x6_Compact_Neon(SchurScalar* __restrict__ Bcc,
                                     const double jc0[6],
                                     const double jc1[6]) {
  const float64x2_t v00 = vld1q_f64(jc0 + 0);
  const float64x2_t v02 = vld1q_f64(jc0 + 2);
  const float64x2_t v04 = vld1q_f64(jc0 + 4);
  const float64x2_t v10 = vld1q_f64(jc1 + 0);
  const float64x2_t v12 = vld1q_f64(jc1 + 2);
  const float64x2_t v14 = vld1q_f64(jc1 + 4);
  for (int r = 0; r < 6; ++r) {
    const double a0 = jc0[r], a1 = jc1[r];
    if constexpr (std::is_same_v<SchurScalar, double>) {
      double* dst = Bcc + 6 * r;
      float64x2_t c0 = vfmaq_n_f64(vld1q_f64(dst + 0), v00, a0);
      float64x2_t c2 = vfmaq_n_f64(vld1q_f64(dst + 2), v02, a0);
      float64x2_t c4 = vfmaq_n_f64(vld1q_f64(dst + 4), v04, a0);
      c0 = vfmaq_n_f64(c0, v10, a1);
      c2 = vfmaq_n_f64(c2, v12, a1);
      c4 = vfmaq_n_f64(c4, v14, a1);
      vst1q_f64(dst + 0, c0);
      vst1q_f64(dst + 2, c2);
      vst1q_f64(dst + 4, c4);
    } else {
      float64x2_t s0 = vfmaq_n_f64(vmulq_n_f64(v00, a0), v10, a1);
      float64x2_t s2 = vfmaq_n_f64(vmulq_n_f64(v02, a0), v12, a1);
      float64x2_t s4 = vfmaq_n_f64(vmulq_n_f64(v04, a0), v14, a1);
      float* dst = Bcc + 6 * r;
      const float32x4_t s03 = vcombine_f32(vcvt_f32_f64(s0), vcvt_f32_f64(s2));
      const float32x2_t s45 = vcvt_f32_f64(s4);
      vst1q_f32(dst + 0, vaddq_f32(vld1q_f32(dst + 0), s03));
      vst1_f32(dst + 4, vadd_f32(vld1_f32(dst + 4), s45));
    }
  }
}

// Sab -= Wa (6x3 double) * Etb (3x6 double) into compact 6x6 row-major block.
template <typename SchurScalar>
inline void SubMat6x3_Compact_Neon(SchurScalar* __restrict__ Sab,
                                   const double* __restrict__ Wa,
                                   const double* __restrict__ Etb) {
  const float64x2_t e00 = vld1q_f64(Etb + 0);
  const float64x2_t e02 = vld1q_f64(Etb + 2);
  const float64x2_t e04 = vld1q_f64(Etb + 4);
  const float64x2_t e10 = vld1q_f64(Etb + 6);
  const float64x2_t e12 = vld1q_f64(Etb + 8);
  const float64x2_t e14 = vld1q_f64(Etb + 10);
  const float64x2_t e20 = vld1q_f64(Etb + 12);
  const float64x2_t e22 = vld1q_f64(Etb + 14);
  const float64x2_t e24 = vld1q_f64(Etb + 16);
  for (int r = 0; r < 6; ++r) {
    const double w0 = Wa[3 * r + 0];
    const double w1 = Wa[3 * r + 1];
    const double w2 = Wa[3 * r + 2];
    if constexpr (std::is_same_v<SchurScalar, double>) {
      double* dst = Sab + 6 * r;
      float64x2_t c0 = vfmsq_n_f64(vld1q_f64(dst + 0), e00, w0);
      float64x2_t c2 = vfmsq_n_f64(vld1q_f64(dst + 2), e02, w0);
      float64x2_t c4 = vfmsq_n_f64(vld1q_f64(dst + 4), e04, w0);
      c0 = vfmsq_n_f64(c0, e10, w1);
      c2 = vfmsq_n_f64(c2, e12, w1);
      c4 = vfmsq_n_f64(c4, e14, w1);
      c0 = vfmsq_n_f64(c0, e20, w2);
      c2 = vfmsq_n_f64(c2, e22, w2);
      c4 = vfmsq_n_f64(c4, e24, w2);
      vst1q_f64(dst + 0, c0);
      vst1q_f64(dst + 2, c2);
      vst1q_f64(dst + 4, c4);
    } else {
      float64x2_t s0 = vmulq_n_f64(e00, w0);
      float64x2_t s2 = vmulq_n_f64(e02, w0);
      float64x2_t s4 = vmulq_n_f64(e04, w0);
      s0 = vfmaq_n_f64(s0, e10, w1);
      s2 = vfmaq_n_f64(s2, e12, w1);
      s4 = vfmaq_n_f64(s4, e14, w1);
      s0 = vfmaq_n_f64(s0, e20, w2);
      s2 = vfmaq_n_f64(s2, e22, w2);
      s4 = vfmaq_n_f64(s4, e24, w2);
      float* dst = Sab + 6 * r;
      const float32x4_t s03 = vcombine_f32(vcvt_f32_f64(s0), vcvt_f32_f64(s2));
      const float32x2_t s45 = vcvt_f32_f64(s4);
      vst1q_f32(dst + 0, vsubq_f32(vld1q_f32(dst + 0), s03));
      vst1_f32(dst + 4, vsub_f32(vld1_f32(dst + 4), s45));
    }
  }
}

// Bii += jc0 * jc0^T + jc1 * jc1^T for variable D x D row-major block.
template <typename SchurScalar>
inline void AddOuter2xD_Full_Neon(SchurScalar* __restrict__ Bii,
                                  const double* __restrict__ jc0,
                                  const double* __restrict__ jc1,
                                  const int D) {
  for (int r = 0; r < D; ++r) {
    const double a0 = jc0[r], a1 = jc1[r];
    SchurScalar* row = Bii + r * D;
    int c = 0;
    for (; c + 1 < D; c += 2) {
      if constexpr (std::is_same_v<SchurScalar, double>) {
        float64x2_t acc = vfmaq_n_f64(vld1q_f64(row + c), vld1q_f64(jc0 + c), a0);
        acc = vfmaq_n_f64(acc, vld1q_f64(jc1 + c), a1);
        vst1q_f64(row + c, acc);
      } else {
        float64x2_t s = vfmaq_n_f64(vmulq_n_f64(vld1q_f64(jc0 + c), a0),
                                    vld1q_f64(jc1 + c), a1);
        vst1_f32(row + c, vadd_f32(vld1_f32(row + c), vcvt_f32_f64(s)));
      }
    }
    if (c < D) {
      row[c] += static_cast<SchurScalar>(a0 * jc0[c] + a1 * jc1[c]);
    }
  }
}

// Sab -= Wa (Da x 3 double) * Etb (3 x Db double) into Da x Db row-major block.
template <typename SchurScalar>
inline void SubMatDx3_Full_Neon(SchurScalar* __restrict__ Sab,
                                const double* __restrict__ Wa,
                                const double* __restrict__ Etb,
                                const int Da,
                                const int Db) {
  const double* e0 = Etb;
  const double* e1 = Etb + Db;
  const double* e2 = Etb + 2 * Db;
  for (int r = 0; r < Da; ++r) {
    const double w0 = Wa[3 * r + 0];
    const double w1 = Wa[3 * r + 1];
    const double w2 = Wa[3 * r + 2];
    SchurScalar* row = Sab + r * Db;
    int c = 0;
    for (; c + 1 < Db; c += 2) {
      if constexpr (std::is_same_v<SchurScalar, double>) {
        float64x2_t acc = vfmsq_n_f64(vld1q_f64(row + c), vld1q_f64(e0 + c), w0);
        acc = vfmsq_n_f64(acc, vld1q_f64(e1 + c), w1);
        acc = vfmsq_n_f64(acc, vld1q_f64(e2 + c), w2);
        vst1q_f64(row + c, acc);
      } else {
        float64x2_t s = vmulq_n_f64(vld1q_f64(e0 + c), w0);
        s = vfmaq_n_f64(s, vld1q_f64(e1 + c), w1);
        s = vfmaq_n_f64(s, vld1q_f64(e2 + c), w2);
        vst1_f32(row + c, vsub_f32(vld1_f32(row + c), vcvt_f32_f64(s)));
      }
    }
    if (c < Db) {
      row[c] -= static_cast<SchurScalar>(w0 * e0[c] + w1 * e1[c] + w2 * e2[c]);
    }
  }
}

// Upper-triangular dense Schur update for Mode A kDense.
template <typename SchurScalar>
inline void SubMatDx3_Upper_Neon(SchurScalar* __restrict__ S_mat,
                                 const int P_dim,
                                 const int oa_g,
                                 const int ob_g,
                                 const double* __restrict__ Wa,
                                 const double* __restrict__ Etb,
                                 const int Da,
                                 const int Db,
                                 const bool same_cam) {
  const double* e0 = Etb;
  const double* e1 = Etb + Db;
  const double* e2 = Etb + 2 * Db;
  for (int r = 0; r < Da; ++r) {
    const double w0 = Wa[3 * r + 0];
    const double w1 = Wa[3 * r + 1];
    const double w2 = Wa[3 * r + 2];
    SchurScalar* row = S_mat + static_cast<size_t>(oa_g + r) * P_dim + ob_g;
    int c = same_cam ? r : 0;
    for (; c + 1 < Db; c += 2) {
      if constexpr (std::is_same_v<SchurScalar, double>) {
        float64x2_t acc = vfmsq_n_f64(vld1q_f64(row + c), vld1q_f64(e0 + c), w0);
        acc = vfmsq_n_f64(acc, vld1q_f64(e1 + c), w1);
        acc = vfmsq_n_f64(acc, vld1q_f64(e2 + c), w2);
        vst1q_f64(row + c, acc);
      } else {
        float64x2_t s = vmulq_n_f64(vld1q_f64(e0 + c), w0);
        s = vfmaq_n_f64(s, vld1q_f64(e1 + c), w1);
        s = vfmaq_n_f64(s, vld1q_f64(e2 + c), w2);
        vst1_f32(row + c, vsub_f32(vld1_f32(row + c), vcvt_f32_f64(s)));
      }
    }
    if (c < Db) {
      row[c] -= static_cast<SchurScalar>(w0 * e0[c] + w1 * e1[c] + w2 * e2[c]);
    }
  }
}
#endif  // THEIA_FAST_BA_ARM64_NEON

// ============================================================================
// SO(3) and small linear algebra helpers
// ============================================================================
inline void AngleAxisToRotRowMajor(const double aa[3], double R[9]) {
  const double th2 = aa[0] * aa[0] + aa[1] * aa[1] + aa[2] * aa[2];
  if (th2 < 1e-16) {
    R[0] = 1.0; R[1] = -aa[2]; R[2] = aa[1];
    R[3] = aa[2]; R[4] = 1.0; R[5] = -aa[0];
    R[6] = -aa[1]; R[7] = aa[0]; R[8] = 1.0;
    return;
  }
  const double th = std::sqrt(th2);
  const double inv_th = 1.0 / th;
  const double wx = aa[0] * inv_th, wy = aa[1] * inv_th, wz = aa[2] * inv_th;
  const double c = std::cos(th), s = std::sin(th), omc = 1.0 - c;
  R[0] = c + wx * wx * omc;      R[1] = wx * wy * omc - wz * s; R[2] = wx * wz * omc + wy * s;
  R[3] = wy * wx * omc + wz * s; R[4] = c + wy * wy * omc;      R[5] = wy * wz * omc - wx * s;
  R[6] = wz * wx * omc - wy * s; R[7] = wz * wy * omc + wx * s; R[8] = c + wz * wz * omc;
}

inline void RotRowMajorToAngleAxis(const double R[9], double aa[3]) {
  Eigen::Matrix3d Rm;
  Rm << R[0], R[1], R[2], R[3], R[4], R[5], R[6], R[7], R[8];
  const Eigen::AngleAxisd ax(Rm);
  const Eigen::Vector3d v = ax.angle() * ax.axis();
  if (v.allFinite()) {
    aa[0] = v[0]; aa[1] = v[1]; aa[2] = v[2];
  } else {
    aa[0] = aa[1] = aa[2] = 0.0;
  }
}

inline void LeftExpMulRot(const double dth[3], const double R[9], double Rout[9]) {
  double dR[9];
  AngleAxisToRotRowMajor(dth, dR);
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      Rout[3 * i + j] = dR[3 * i + 0] * R[0 + j] + dR[3 * i + 1] * R[3 + j] +
                        dR[3 * i + 2] * R[6 + j];
    }
  }
}

inline Eigen::Matrix3d InvLeftJacobianSO3(const Eigen::Vector3d& phi) {
  const double th2 = phi.squaredNorm();
  Eigen::Matrix3d W;
  W << 0.0, -phi[2], phi[1], phi[2], 0.0, -phi[0], -phi[1], phi[0], 0.0;
  if (th2 < 1e-8) {
    return Eigen::Matrix3d::Identity() - 0.5 * W + (1.0 / 12.0) * (W * W);
  }
  const double th = std::sqrt(th2);
  const double half_th = 0.5 * th;
  const double coeff = (1.0 - half_th * (std::cos(half_th) / std::sin(half_th))) / th2;
  return Eigen::Matrix3d::Identity() - 0.5 * W + coeff * (W * W);
}

inline bool InvSym3x3(const double H[6], double inv[6]) {
  const double a00 = H[0], a01 = H[1], a02 = H[2];
  const double a11 = H[3], a12 = H[4], a22 = H[5];
  const double c00 = a11 * a22 - a12 * a12;
  const double c01 = a02 * a12 - a01 * a22;
  const double c02 = a01 * a12 - a02 * a11;
  const double det = a00 * c00 + a01 * c01 + a02 * c02;
  if (!(det > std::numeric_limits<double>::min()) || !std::isfinite(det)) {
    return false;
  }
  const double id = 1.0 / det;
  inv[0] = c00 * id;
  inv[1] = c01 * id;
  inv[2] = c02 * id;
  inv[3] = (a00 * a22 - a02 * a02) * id;
  inv[4] = (a01 * a02 - a00 * a12) * id;
  inv[5] = (a00 * a11 - a01 * a01) * id;
  // With det > 0: positive leading minors, a test independent of the scale of
  // the block. Tested on the result, so that the rounding of the inverse does
  // not change with FMA.
  return a00 > 0.0 && inv[5] > 0.0;
}

struct LossEval {
  double rho;
  double sqrt_weight;
};

inline LossEval EvaluateLoss(const LossFunctionType type, const double a, const double s) {
  if (type == LossFunctionType::TRIVIAL || a <= 0.0) return {s, 1.0};
  const double a2 = a * a;
  switch (type) {
    case LossFunctionType::HUBER: {
      if (s <= a2) return {s, 1.0};
      const double r = std::sqrt(s);
      return {2.0 * a * r - a2, std::sqrt(a / r)};
    }
    case LossFunctionType::SOFTLONE: {
      const double sq = std::sqrt(1.0 + s / a2);
      return {2.0 * a2 * (sq - 1.0), 1.0 / std::sqrt(sq)};
    }
    case LossFunctionType::CAUCHY: {
      const double sum = 1.0 + s / a2;
      return {a2 * std::log(sum), 1.0 / std::sqrt(sum)};
    }
    case LossFunctionType::ARCTAN:
      return {a * std::atan(s / a), 1.0 / std::sqrt(1.0 + s * s / a2)};
    case LossFunctionType::TUKEY: {
      if (s <= a2) {
        const double w = 1.0 - s / a2;
        return {(a2 / 3.0) * (1.0 - w * w * w), w};
      }
      return {a2 / 3.0, 0.0};
    }
    case LossFunctionType::TRUNCATED:
      return (s < a2) ? LossEval{s, 1.0} : LossEval{a2, 0.0};
    default:
      return {s, 1.0};
  }
}

inline bool IsIdentityCov2x2(const Eigen::Matrix2d& cov) {
  return cov(0, 0) == 1.0 && cov(1, 1) == 1.0 && cov(0, 1) == 0.0 && cov(1, 0) == 0.0;
}

// ============================================================================
// Analytic projection + d pix / d q (2x3) + d pix / d K (2xN) for all 11 models
// ============================================================================
inline bool ProjectCameraWithJK(const CameraIntrinsicsModelType model_type,
                                const double* K,
                                const double qx,
                                const double qy,
                                const double qz,
                                double* px,
                                double* py,
                                double Jq_out[6],
                                double JK_out[2 * kMaxIntrinsics]) {
  const bool is_ray_model =
      (model_type == CameraIntrinsicsModelType::FISHEYE ||
       model_type == CameraIntrinsicsModelType::DOUBLE_SPHERE ||
       model_type == CameraIntrinsicsModelType::EXTENDED_UNIFIED);
  if (is_ray_model) {
    if (qx * qx + qy * qy + qz * qz < 1e-24) return false;
  } else {
    if (std::abs(qz) < 1e-12) return false;
  }

  const double q[3] = {qx, qy, qz};
  double pix[2] = {0.0, 0.0};
  analytic::Mat23 Jq;
  bool ok = false;
  const bool want_jac = (Jq_out != nullptr);

  auto dispatch = [&](auto tag) {
    using Model = decltype(tag);
    constexpr int Nk = Model::kIntrinsicsSize;
    analytic::Mat2N<Nk> JK;
    ok = analytic::AnalyticModel<Model>::Project(
        K, q, pix, want_jac ? &Jq : nullptr, want_jac ? &JK : nullptr);
    if (ok && want_jac && JK_out != nullptr) {
      for (int c = 0; c < Nk; ++c) {
        JK_out[c] = JK(0, c);
        JK_out[kMaxIntrinsics + c] = JK(1, c);
      }
    }
  };

  switch (model_type) {
    case CameraIntrinsicsModelType::PINHOLE:
      dispatch(PinholeCameraModel{});
      break;
    case CameraIntrinsicsModelType::PINHOLE_RADIAL_TANGENTIAL:
      dispatch(PinholeRadialTangentialCameraModel{});
      break;
    case CameraIntrinsicsModelType::FISHEYE:
      dispatch(FisheyeCameraModel{});
      break;
    case CameraIntrinsicsModelType::FOV:
      dispatch(FOVCameraModel{});
      break;
    case CameraIntrinsicsModelType::DIVISION_UNDISTORTION:
      dispatch(DivisionUndistortionCameraModel{});
      break;
    case CameraIntrinsicsModelType::DOUBLE_SPHERE:
      dispatch(DoubleSphereCameraModel{});
      break;
    case CameraIntrinsicsModelType::EXTENDED_UNIFIED:
      dispatch(ExtendedUnifiedCameraModel{});
      break;
    case CameraIntrinsicsModelType::FULL_OPENCV:
      dispatch(FullOpenCVCameraModel{});
      break;
    case CameraIntrinsicsModelType::RADIAL_FISHEYE:
      dispatch(RadialFisheyeCameraModel{});
      break;
    case CameraIntrinsicsModelType::THIN_PRISM_FISHEYE:
      dispatch(ThinPrismFisheyeCameraModel{});
      break;
    case CameraIntrinsicsModelType::RAD_TAN_THIN_PRISM_FISHEYE:
      dispatch(RadTanThinPrismFisheyeCameraModel{});
      break;
    default:
      return false;
  }
  if (!ok || !std::isfinite(pix[0]) || !std::isfinite(pix[1])) return false;
  *px = pix[0];
  *py = pix[1];
  if (want_jac) {
    Jq_out[0] = Jq(0, 0); Jq_out[1] = Jq(0, 1); Jq_out[2] = Jq(0, 2);
    Jq_out[3] = Jq(1, 0); Jq_out[4] = Jq(1, 1); Jq_out[5] = Jq(1, 2);
  }
  return true;
}

// ============================================================================
// Data structures for variable-intrinsics FastProblem
// ============================================================================
struct IntGroupData {
  CameraIntrinsicsGroupId group_id = kInvalidCameraIntrinsicsGroupId;
  CameraIntrinsicsModelType model_type = CameraIntrinsicsModelType::PINHOLE;
  int num_params = 0;       // full model intrinsics size (<= 16)
  int num_active = 0;       // number of optimized parameters (0 if fixed)
  int active_offset = -1;   // offset inside shared intrinsics vector (Mode B)
  int active_idx[kMaxIntrinsics] = {0};
  double lb[kMaxIntrinsics] = {0};
  double ub[kMaxIntrinsics] = {0};
  double K[kMaxIntrinsics] = {0};
  std::shared_ptr<CameraIntrinsicsModel> model_ptr;
};

struct VarCamData {
  ViewId view_id = kInvalidViewId;
  double c[3] = {0, 0, 0};
  double R[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  bool fixed = false;
  int group_idx = -1;       // index into VarProblem::groups

  bool has_grav = false;
  double g_prior[3] = {0, 0, 0};
  double g_si[9] = {0};

  bool has_pos_prior = false;
  double pos_prior[3] = {0, 0, 0};
  double pos_si[9] = {0};

  bool has_ori_prior = false;
  Eigen::Matrix3d R_prior = Eigen::Matrix3d::Identity();
  double ori_si[9] = {0};
};

struct VarRelEdge {
  int cam_i = -1;
  int cam_j = -1;
  Sophus::SE3d measured_i_to_j;
  Eigen::Matrix<double, 6, 6> sqrt_info;
  bool scale_invariant = false;
  double rot_w = 1.0;
  double dir_w = 1.0;
  double mag_w = 0.0;
};

inline Eigen::Matrix<double, 7, 1> EvalScaledVarRelResidual(
    const VarRelEdge& edge,
    const Eigen::Matrix3d& Ri,
    const Eigen::Vector3d& pi,
    const Eigen::Matrix3d& Rj,
    const Eigen::Vector3d& pj) {
  const Sophus::SE3d gi(Sophus::SO3d(Ri), -(Ri * pi));
  const Sophus::SE3d gj(Sophus::SO3d(Rj), -(Rj * pj));
  const Sophus::SE3d pred = gj * gi.inverse();
  const Eigen::Matrix<double, 6, 1> log_err =
      (pred * edge.measured_i_to_j.inverse()).log();
  Eigen::Matrix<double, 7, 1> r = Eigen::Matrix<double, 7, 1>::Zero();
  r.head<3>() = edge.rot_w * log_err.tail<3>();
  const Eigen::Vector3d t_pred = pred.translation();
  const Eigen::Vector3d t_meas = edge.measured_i_to_j.translation();
  const double pn = t_pred.norm(), mn = t_meas.norm();
  if (pn > 1e-8 && mn > 1e-8) {
    r.segment<3>(3) = edge.dir_w * (t_pred / pn).cross(t_meas / mn);
    r(6) = edge.mag_w * std::log(pn / mn);
  }
  return r;
}

struct VarConstObs {
  int32_t cam_idx = -1;
  double X = 0, Y = 0, Z = 0;
  double u = 0, v = 0;
  double si00 = 1, si01 = 0, si10 = 0, si11 = 1;
  double depth_prior = 0, depth_sqrt_info = 0;
};

struct VarProblem {
  int num_cams = 0;
  int num_free_cams = 0;
  int num_groups = 0;
  int total_active_k = 0;
  int num_var_tracks = 0;
  int num_obs = 0;
  bool all_identity_cov = true;
  bool has_any_depth_prior = false;
  bool has_any_point_prior = false;

  // Mode A (per_camera_fused == true): every free camera i owns its own
  // intrinsics group exclusively (or has 0 active intrinsics), no fixed view
  // shares an active group.
  bool per_camera_fused = false;

  std::vector<IntGroupData> groups;
  std::vector<VarCamData> cams;

  std::vector<TrackId> var_track_ids;
  std::vector<double> pt_x, pt_y, pt_z;
  std::vector<uint8_t> pt_has_prior;
  std::vector<double> pt_prior_xyz;
  std::vector<double> pt_prior_si;
  std::vector<int32_t> track_obs_off;

  std::vector<int32_t> obs_cam;
  std::vector<double> obs_u, obs_v;
  std::vector<double> obs_si;
  std::vector<double> obs_depth;
  std::vector<double> obs_depth_sqrt_info;

  std::vector<VarConstObs> const_obs;
  std::vector<VarRelEdge> rel_edges;
};

// Cached per-observation derivatives for back-substitution & matrix-free PCG.
struct CachedVarObsJ {
  float j00, j01, j02;
  float j10, j11, j12;
  float qx, qy, qz;
  float depth_w;
};

// ============================================================================
// AVX2 linearization and cost evaluation. Observations are processed four at a
// time, across track boundaries, with the accumulation order per track of the
// scalar loops below, which stay the reference.
// ============================================================================
#ifdef THEIA_SIMD_MATH

// Observations per block, rounded up to whole tracks.
constexpr int kBlockObs = 64;

inline int NextBlockEnd(const std::vector<int32_t>& track_obs_off,
                        int t,
                        const int t1) {
  const int o0 = track_obs_off[t];
  while (t < t1 && track_obs_off[t] - o0 < kBlockObs) ++t;
  return t;
}

// The point of every observation of a block.
struct VarBlockPoints {
  std::vector<double> x, y, z;

  void Gather(const VarProblem& P,
              const std::vector<double>& px,
              const std::vector<double>& py,
              const std::vector<double>& pz,
              const int t0,
              const int t1) {
    const int o0 = P.track_obs_off[t0];
    const int count = P.track_obs_off[t1] - o0;
    x.resize(count);
    y.resize(count);
    z.resize(count);
    for (int t = t0; t < t1; ++t) {
      for (int o = P.track_obs_off[t]; o < P.track_obs_off[t + 1]; ++o) {
        x[o - o0] = px[t];
        y[o - o0] = py[t];
        z[o - o0] = pz[t];
      }
    }
  }
};

THEIA_AVX2_INLINE __m256d LoadLanes(const double* v, const int index[4]) {
  return _mm256_setr_pd(v[index[0]], v[index[1]], v[index[2]], v[index[3]]);
}

// Projection of four observations.
struct alignas(32) VarProjGroup {
  __m256d ex, ey;
  __m256d jq[2][3];
  __m256d jk[2][kMaxIntrinsics];
  __m256d q[3];
  __m256d R[9];
  int valid;
};

struct VarProjector;
using ProjectVarFn = void (*)(const VarProjector& projector,
                              const VarBlockPoints& points,
                              int first_obs,
                              int offset,
                              int count,
                              VarProjGroup* out);

// Projects the observations [first_obs + offset, first_obs + count) of a block,
// whose cameras all have the model. Lanes past the end repeat the last one.
struct VarProjector {
  VarProjector(const VarProblem& problem,
               const std::vector<VarCamData>& camera_data,
               const std::vector<IntGroupData>& group_data);

  const VarProblem& P;
  const std::vector<VarCamData>& cams;
  const std::vector<IntGroupData>& groups;
  // FOV only; the intrinsics change between linearizations and trial steps.
  std::vector<double> tan_half_omega;
  // Kernels of the model if all groups share one, else chosen per four.
  ProjectVarFn jacobians;
  ProjectVarFn residuals;
};

template <class Model, bool kJacobian>
THEIA_AVX2 __attribute__((flatten)) void ProjectVarModel(
    const VarProjector& projector,
    const VarBlockPoints& points,
    const int first_obs,
    const int offset,
    const int count,
    VarProjGroup* out) {
  constexpr int kN = Model::kIntrinsicsSize;
  constexpr avx2::ProjectionOutput kOutput =
      kJacobian ? avx2::ProjectionOutput::kPixelJqJk
                : avx2::ProjectionOutput::kPixel;
  const VarProblem& P = projector.P;
  const bool shared = projector.groups.size() == 1;
  avx2::IntrinsicsAvx2<Model> K{};
  avx2::ProjectionAvx2<kN> proj;
  if (shared) avx2::BroadcastIntrinsics(projector.groups[0].K, &K);

  for (int i = offset; i < count; i += 4, ++out) {
    int lane_obs[4];
    const double* R[4];
    const double* c[4];
    const double* intrinsics[4];
    double tan_half_omega[4];
    for (int l = 0; l < 4; ++l) {
      lane_obs[l] = std::min(i + l, count - 1);
      const VarCamData& cam =
          projector.cams[P.obs_cam[first_obs + lane_obs[l]]];
      R[l] = cam.R;
      c[l] = cam.c;
      intrinsics[l] = projector.groups[cam.group_idx].K;
      tan_half_omega[l] = projector.tan_half_omega[cam.group_idx];
    }
    if (!shared) avx2::LoadIntrinsics(intrinsics, &K, tan_half_omega);

    avx2::Poses4 poses;
    avx2::LoadPoses(R, c, &poses);
    __m256d q[3];
    avx2::WorldToCamera(
        poses,
        LoadLanes(points.x.data(), lane_obs),
        LoadLanes(points.y.data(), lane_obs),
        LoadLanes(points.z.data(), lane_obs),
        q);
    out->valid = avx2::ProjectAvx2<
        kOutput,
        avx2::ProjectionGuard::kFastIntrinsicsBundleAdjuster>(
        K, q[0], q[1], q[2], &proj);

    out->ex = proj.px - LoadLanes(P.obs_u.data() + first_obs, lane_obs);
    out->ey = proj.py - LoadLanes(P.obs_v.data() + first_obs, lane_obs);
    for (int k = 0; k < 3; ++k) out->q[k] = q[k];
    if constexpr (kJacobian) {
      for (int r = 0; r < 2; ++r) {
        for (int k = 0; k < 3; ++k) out->jq[r][k] = proj.jq[r][k];
        for (int k = 0; k < kN; ++k) out->jk[r][k] = proj.jk[r][k];
      }
      for (int k = 0; k < 9; ++k) out->R[k] = poses.R[k];
    }
  }
}

template <bool kJacobian>
ProjectVarFn VarModelKernel(const CameraIntrinsicsModelType type) {
  ProjectVarFn fn = nullptr;
  avx2::DispatchCameraModel(type, [&fn](auto tag) {
    fn = &ProjectVarModel<typename decltype(tag)::type, kJacobian>;
  });
  return fn;
}

// Fours with one model use its kernel, others the scalar projection per lane.
template <bool kJacobian>
THEIA_AVX2 void ProjectVarMixed(const VarProjector& projector,
                                const VarBlockPoints& points,
                                const int first_obs,
                                const int offset,
                                const int count,
                                VarProjGroup* out) {
  const VarProblem& P = projector.P;
  for (int i = offset; i < count; i += 4, ++out) {
    const int end = std::min(i + 4, count);
    const auto group_of = [&](const int j) -> const IntGroupData& {
      return projector
          .groups[projector.cams[P.obs_cam[first_obs + j]].group_idx];
    };
    const CameraIntrinsicsModelType model = group_of(i).model_type;
    bool one_model = true;
    for (int j = i + 1; j < end; ++j) {
      one_model = one_model && group_of(j).model_type == model;
    }
    if (one_model) {
      VarModelKernel<kJacobian>(model)(
          projector, points, first_obs, i, end, out);
      continue;
    }

    alignas(32) double ex[4] = {0}, ey[4] = {0}, q[3][4] = {{0}};
    alignas(32) double jq[6][4] = {{0}}, jk[2][kMaxIntrinsics][4] = {{{0}}};
    alignas(32) double R[9][4] = {{0}};
    int valid = 0;
    for (int l = 0; l < end - i; ++l) {
      const int j = i + l;
      const int o = first_obs + j;
      const VarCamData& cam = projector.cams[P.obs_cam[o]];
      const IntGroupData& grp = group_of(j);
      const double dx = points.x[j] - cam.c[0];
      const double dy = points.y[j] - cam.c[1];
      const double dz = points.z[j] - cam.c[2];
      for (int k = 0; k < 3; ++k) {
        q[k][l] = cam.R[3 * k] * dx + cam.R[3 * k + 1] * dy +
                  cam.R[3 * k + 2] * dz;
      }
      double u = 0.0, v = 0.0;
      double Jq[6], JK[2 * kMaxIntrinsics] = {0};
      if (!ProjectCameraWithJK(grp.model_type,
                               grp.K,
                               q[0][l],
                               q[1][l],
                               q[2][l],
                               &u,
                               &v,
                               kJacobian ? Jq : nullptr,
                               kJacobian ? JK : nullptr)) {
        continue;
      }
      valid |= 1 << l;
      ex[l] = u - P.obs_u[o];
      ey[l] = v - P.obs_v[o];
      if (kJacobian) {
        for (int k = 0; k < 6; ++k) jq[k][l] = Jq[k];
        for (int k = 0; k < kMaxIntrinsics; ++k) {
          jk[0][k][l] = JK[k];
          jk[1][k][l] = JK[kMaxIntrinsics + k];
        }
        for (int k = 0; k < 9; ++k) R[k][l] = cam.R[k];
      }
    }
    out->valid = valid;
    out->ex = _mm256_load_pd(ex);
    out->ey = _mm256_load_pd(ey);
    for (int k = 0; k < 3; ++k) out->q[k] = _mm256_load_pd(q[k]);
    if (kJacobian) {
      for (int r = 0; r < 2; ++r) {
        for (int k = 0; k < 3; ++k) {
          out->jq[r][k] = _mm256_load_pd(jq[3 * r + k]);
        }
        for (int k = 0; k < kMaxIntrinsics; ++k) {
          out->jk[r][k] = _mm256_load_pd(jk[r][k]);
        }
      }
      for (int k = 0; k < 9; ++k) out->R[k] = _mm256_load_pd(R[k]);
    }
  }
}

VarProjector::VarProjector(const VarProblem& problem,
                           const std::vector<VarCamData>& camera_data,
                           const std::vector<IntGroupData>& group_data)
    : P(problem),
      cams(camera_data),
      groups(group_data),
      tan_half_omega(group_data.size(), 0.0),
      jacobians(&ProjectVarMixed<true>),
      residuals(&ProjectVarMixed<false>) {
  bool uniform = true;
  for (size_t g = 0; g < groups.size(); ++g) {
    uniform = uniform && groups[g].model_type == groups[0].model_type;
    if (groups[g].model_type == CameraIntrinsicsModelType::FOV) {
      tan_half_omega[g] =
          std::tan(groups[g].K[analytic::FovPolicy::kExtra] / 2.0);
    }
  }
  if (uniform && !groups.empty()) {
    jacobians = VarModelKernel<true>(groups[0].model_type);
    residuals = VarModelKernel<false>(groups[0].model_type);
  }
}

// Weighted Jacobians and residual of one observation.
struct alignas(32) VarObsLin {
  // Columns 0 to 5 are the pose, from 6 on the active intrinsics.
  double jc[2][avx2::kKernelRowWidth];
  double jp[2][4];
  double r[2];
  double q[3];
  double rd;
  float depth_w;
  bool valid;
};

struct VarBlock {
  VarBlockPoints points;
  std::vector<VarProjGroup> groups;
  std::vector<VarObsLin> obs;
};

// Fills block->obs for the tracks [t0, t1) and writes obs_j and obs_jk.
THEIA_AVX2 __attribute__((flatten)) void LinearizeVarBlock(
    const VarProjector& projector,
    const BundleAdjustmentOptions& opts,
    const int t0,
    const int t1,
    const std::vector<int32_t>& obs_jk_off,
    VarBlock* block,
    std::vector<CachedVarObsJ>* obs_j,
    std::vector<float>* obs_jk) {
  const VarProblem& P = projector.P;
  const bool fix_pos = opts.constant_camera_position;
  const bool fix_ori = opts.constant_camera_orientation;
  const LossFunctionType loss_type = opts.loss_function_type;
  const int o0 = P.track_obs_off[t0];
  const int count = P.track_obs_off[t1] - o0;
  block->points.Gather(P, P.pt_x, P.pt_y, P.pt_z, t0, t1);
  block->groups.resize((count + 3) / 4);
  block->obs.resize(count);
  projector.jacobians(
      projector, block->points, o0, 0, count, block->groups.data());

  constexpr int kStride = sizeof(VarObsLin) / sizeof(double);
  for (int i = 0; i < count; i += 4) {
    const VarProjGroup& proj = block->groups[i / 4];
    const int n = std::min(4, count - i);
    int lane_obs[4];
    const IntGroupData* grp[4];
    for (int l = 0; l < 4; ++l) {
      lane_obs[l] = o0 + i + std::min(l, n - 1);
      grp[l] = &projector.groups[projector.cams[P.obs_cam[lane_obs[l]]]
                                     .group_idx];
    }

    __m256d r0 = proj.ex, r1 = proj.ey;
    __m256d jq[2][3];
    for (int r = 0; r < 2; ++r) {
      for (int k = 0; k < 3; ++k) jq[r][k] = proj.jq[r][k];
    }
    __m256d si[4] = {
        avx2::Set1(1.0), avx2::Zero(), avx2::Zero(), avx2::Set1(1.0)};
    if (!P.all_identity_cov) {
      const double* ptr[4];
      for (int l = 0; l < 4; ++l) ptr[l] = P.obs_si.data() + 4 * lane_obs[l];
      avx2::LoadTransposed<4>(ptr, si);
      avx2::ApplySqrtInformation(si, &r0, &r1, jq);
    }
    const __m256d w = avx2::SqrtLossWeight4(
        loss_type, opts.robust_loss_width, avx2::SquaredNorm2(r0, r1));
    r0 = r0 * w;
    r1 = r1 * w;
    for (int r = 0; r < 2; ++r) {
      for (int k = 0; k < 3; ++k) jq[r][k] = jq[r][k] * w;
    }
    __m256d jp[2][3], jc[2][6];
    avx2::PointJacobian(jq, proj.R, jp);
    avx2::PoseJacobian(jq, jp, proj.q, jc);
    for (int r = 0; r < 2; ++r) {
      for (int k = 0; k < 3; ++k) {
        if (fix_pos) jc[r][k] = avx2::Zero();
        if (fix_ori) jc[r][3 + k] = avx2::Zero();
      }
    }

    VarObsLin* lin = block->obs.data() + i;
    if (n == 4) {
      for (int r = 0; r < 2; ++r) {
        avx2::StoreTransposed6<double>(lin[0].jc[r], kStride, jc[r]);
      }
    } else {
      for (int r = 0; r < 2; ++r) {
        alignas(32) double tmp[4][8];
        avx2::StoreTransposed6<double>(tmp[0], 8, jc[r]);
        for (int l = 0; l < n; ++l) {
          std::memcpy(lin[l].jc[r], tmp[l], sizeof(tmp[l]));
        }
      }
    }

    // Active intrinsics columns. The list of active parameters depends on the
    // model and on whether the group is optimized at all.
    bool same_active = true;
    for (int l = 1; l < n; ++l) {
      same_active = same_active && grp[l]->model_type == grp[0]->model_type &&
                    grp[l]->num_active == grp[0]->num_active;
    }
    if (same_active) {
      const int mk = grp[0]->num_active;
      for (int b = 0; b < mk; b += 4) {
        __m256d v[2][4];
        for (int k = 0; k < 4; ++k) {
          if (b + k < mk) {
            const int ki = grp[0]->active_idx[b + k];
            const __m256d j0 = proj.jk[0][ki], j1 = proj.jk[1][ki];
            v[0][k] = (si[0] * j0 + si[1] * j1) * w;
            v[1][k] = (si[2] * j0 + si[3] * j1) * w;
          } else {
            v[0][k] = v[1][k] = avx2::Zero();
          }
        }
        for (int r = 0; r < 2; ++r) {
          __m256d t[4];
          avx2::Transpose4(v[r][0], v[r][1], v[r][2], v[r][3], t);
          for (int l = 0; l < n; ++l) {
            _mm256_storeu_pd(lin[l].jc[r] + 6 + b, t[l]);
          }
        }
      }
    } else {
      alignas(32) double s[4][4], weight[4];
      for (int k = 0; k < 4; ++k) _mm256_store_pd(s[k], si[k]);
      _mm256_store_pd(weight, w);
      for (int l = 0; l < n; ++l) {
        for (int k = 0; k < grp[l]->num_active; ++k) {
          const int ki = grp[l]->active_idx[k];
          alignas(32) double j0[4], j1[4];
          _mm256_store_pd(j0, proj.jk[0][ki]);
          _mm256_store_pd(j1, proj.jk[1][ki]);
          lin[l].jc[0][6 + k] =
              (s[0][l] * j0[l] + s[1][l] * j1[l]) * weight[l];
          lin[l].jc[1][6 + k] =
              (s[2][l] * j0[l] + s[3][l] * j1[l]) * weight[l];
        }
      }
    }

    for (int r = 0; r < 2; ++r) {
      for (int k = 0; k < 4; ++k) {
        alignas(32) double v[4];
        _mm256_store_pd(v, k < 3 ? jp[r][k] : avx2::Zero());
        for (int l = 0; l < n; ++l) lin[l].jp[r][k] = v[l];
      }
    }
    alignas(32) double res[2][4], q[3][4], j[6][4];
    _mm256_store_pd(res[0], r0);
    _mm256_store_pd(res[1], r1);
    for (int k = 0; k < 3; ++k) {
      _mm256_store_pd(q[k], proj.q[k]);
      _mm256_store_pd(j[k], jq[0][k]);
      _mm256_store_pd(j[3 + k], jq[1][k]);
    }

    for (int l = 0; l < n; ++l) {
      const int o = o0 + i + l;
      VarObsLin& out = lin[l];
      out.valid = (proj.valid >> l) & 1;
      if (!out.valid) {
        (*obs_j)[o] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
        continue;
      }
      out.r[0] = res[0][l];
      out.r[1] = res[1][l];
      for (int k = 0; k < 3; ++k) out.q[k] = q[k][l];
      out.depth_w = 0.0f;
      out.rd = 0.0;
      if (P.has_any_depth_prior && P.obs_depth_sqrt_info[o] > 0.0) {
        const double dsi = P.obs_depth_sqrt_info[o];
        const double raw_rd = dsi * (q[2][l] - P.obs_depth[o]);
        const double wd = EvaluateLoss(loss_type,
                                       opts.robust_loss_width_depth_prior,
                                       raw_rd * raw_rd)
                              .sqrt_weight;
        out.depth_w = static_cast<float>(wd * dsi);
        out.rd = wd * raw_rd;
      }
      (*obs_j)[o] = {
          static_cast<float>(j[0][l]), static_cast<float>(j[1][l]),
          static_cast<float>(j[2][l]), static_cast<float>(j[3][l]),
          static_cast<float>(j[4][l]), static_cast<float>(j[5][l]),
          static_cast<float>(q[0][l]), static_cast<float>(q[1][l]),
          static_cast<float>(q[2][l]), out.depth_w};
      const int mk = (obs_jk_off[o + 1] - obs_jk_off[o]) / 2;
      float* jk_dst = obs_jk->data() + obs_jk_off[o];
      for (int k = 0; k < mk; ++k) {
        jk_dst[k] = static_cast<float>(out.jc[0][6 + k]);
        jk_dst[mk + k] = static_cast<float>(out.jc[1][6 + k]);
      }
    }
  }
}

// Point block of one observation: Hpp += Jp^T Jp and gp -= Jp^T r, including
// the depth prior.
THEIA_AVX2_INLINE void AddPointBlock(const VarObsLin& lin,
                                     const double* R,
                                     double Hpp[6],
                                     double gp[3]) {
  const double* a = lin.jp[0];
  const double* b = lin.jp[1];
  Hpp[0] += a[0] * a[0] + b[0] * b[0];
  Hpp[1] += a[0] * a[1] + b[0] * b[1];
  Hpp[2] += a[0] * a[2] + b[0] * b[2];
  Hpp[3] += a[1] * a[1] + b[1] * b[1];
  Hpp[4] += a[1] * a[2] + b[1] * b[2];
  Hpp[5] += a[2] * a[2] + b[2] * b[2];
  for (int k = 0; k < 3; ++k) gp[k] -= a[k] * lin.r[0] + b[k] * lin.r[1];
  if (lin.depth_w != 0.0f) {
    const double jdp0 = lin.depth_w * R[6];
    const double jdp1 = lin.depth_w * R[7];
    const double jdp2 = lin.depth_w * R[8];
    Hpp[0] += jdp0 * jdp0;
    Hpp[1] += jdp0 * jdp1;
    Hpp[2] += jdp0 * jdp2;
    Hpp[3] += jdp1 * jdp1;
    Hpp[4] += jdp1 * jdp2;
    Hpp[5] += jdp2 * jdp2;
    gp[0] -= jdp0 * lin.rd;
    gp[1] -= jdp1 * lin.rd;
    gp[2] -= jdp2 * lin.rd;
  }
}

// Depth prior row of the pose Jacobian.
inline void DepthPoseJacobian(const VarObsLin& lin,
                              const double* R,
                              const bool fix_pos,
                              const bool fix_ori,
                              double jdc[6]) {
  for (int a = 0; a < 6; ++a) jdc[a] = 0.0;
  if (!fix_pos) {
    jdc[0] = -lin.depth_w * R[6];
    jdc[1] = -lin.depth_w * R[7];
    jdc[2] = -lin.depth_w * R[8];
  }
  if (!fix_ori) {
    jdc[3] = lin.depth_w * lin.q[1];
    jdc[4] = -lin.depth_w * lin.q[0];
  }
}

// e += (depth Jacobian of the point) jdc^T.
inline void AddDepthPointCamera(const VarObsLin& lin,
                                const double* R,
                                const double jdc[6],
                                double* e) {
  for (int k = 0; k < 3; ++k) {
    const double jdp = lin.depth_w * R[6 + k];
    for (int a = 0; a < 6; ++a) e[k * avx2::kKernelRowWidth + a] += jdp * jdc[a];
  }
}

// Point prior and damping of track t, then stores the inverted point block and
// gradient. Returns false if the block is singular.
inline bool FinishVarPoint(const VarProblem& P,
                           const BundleAdjustmentOptions& opts,
                           const double lambda,
                           const int t,
                           double Hpp[6],
                           double gp[3],
                           double Hinv[6],
                           std::vector<double>* Hpp_inv_all,
                           std::vector<double>* gp_all,
                           std::vector<double>* pt_diag) {
  if (P.has_any_point_prior && P.pt_has_prior[t]) {
    const double* pr = P.pt_prior_xyz.data() + 3 * t;
    const double* si = P.pt_prior_si.data() + 9 * t;
    const double d0 = P.pt_x[t] - pr[0], d1 = P.pt_y[t] - pr[1],
                 d2 = P.pt_z[t] - pr[2];
    const double r0 = si[0] * d0 + si[3] * d1 + si[6] * d2;
    const double r1 = si[1] * d0 + si[4] * d1 + si[7] * d2;
    const double r2 = si[2] * d0 + si[5] * d1 + si[8] * d2;
    const double pt_loss_w = opts.robust_loss_width_point_prior;
    const double w = pt_loss_w > 0.0
                         ? EvaluateLoss(opts.loss_function_type,
                                        pt_loss_w,
                                        r0 * r0 + r1 * r1 + r2 * r2)
                               .sqrt_weight
                         : 1.0;
    const double w2 = w * w;
    Hpp[0] += w2 * (si[0] * si[0] + si[1] * si[1] + si[2] * si[2]);
    Hpp[1] += w2 * (si[0] * si[3] + si[1] * si[4] + si[2] * si[5]);
    Hpp[2] += w2 * (si[0] * si[6] + si[1] * si[7] + si[2] * si[8]);
    Hpp[3] += w2 * (si[3] * si[3] + si[4] * si[4] + si[5] * si[5]);
    Hpp[4] += w2 * (si[3] * si[6] + si[4] * si[7] + si[5] * si[8]);
    Hpp[5] += w2 * (si[6] * si[6] + si[7] * si[7] + si[8] * si[8]);
    gp[0] -= w2 * (si[0] * r0 + si[1] * r1 + si[2] * r2);
    gp[1] -= w2 * (si[3] * r0 + si[4] * r1 + si[5] * r2);
    gp[2] -= w2 * (si[6] * r0 + si[7] * r1 + si[8] * r2);
  }

  const double dp0 = std::max(Hpp[0], 1e-6);
  const double dp1 = std::max(Hpp[3], 1e-6);
  const double dp2 = std::max(Hpp[5], 1e-6);
  (*pt_diag)[3 * t + 0] = dp0;
  (*pt_diag)[3 * t + 1] = dp1;
  (*pt_diag)[3 * t + 2] = dp2;
  Hpp[0] += lambda * dp0 + 1e-9;
  Hpp[3] += lambda * dp1 + 1e-9;
  Hpp[5] += lambda * dp2 + 1e-9;

  if (!InvSym3x3(Hpp, Hinv)) {
    std::memset(Hpp_inv_all->data() + 6 * t, 0, sizeof(double) * 6);
    (*gp_all)[3 * t + 0] = (*gp_all)[3 * t + 1] = (*gp_all)[3 * t + 2] = 0.0;
    return false;
  }
  std::memcpy(Hpp_inv_all->data() + 6 * t, Hinv, sizeof(double) * 6);
  for (int k = 0; k < 3; ++k) (*gp_all)[3 * t + k] = gp[k];
  return true;
}

// Cost of the observations and point priors of the tracks [begin, end). Like
// the scalar loop, skips and counts the observations which cannot be projected.
THEIA_AVX2 __attribute__((flatten)) void VarCostChunk_Avx2(
    const VarProjector& projector,
    const BundleAdjustmentOptions& opts,
    const std::vector<double>& px,
    const std::vector<double>& py,
    const std::vector<double>& pz,
    const int begin,
    const int end,
    double* cost,
    int* invalid_obs_count) {
  const VarProblem& P = projector.P;
  const LossFunctionType loss_type = opts.loss_function_type;
  const double pt_loss_w = opts.robust_loss_width_point_prior;
  VarBlock block;
  double local = 0.0;
  int local_invalid = 0;
  for (int t0 = begin; t0 < end;) {
    const int t1 = NextBlockEnd(P.track_obs_off, t0, end);
    const int o0 = P.track_obs_off[t0];
    const int count = P.track_obs_off[t1] - o0;
    block.points.Gather(P, px, py, pz, t0, t1);
    block.groups.resize((count + 3) / 4);
    projector.residuals(
        projector, block.points, o0, 0, count, block.groups.data());
    for (int i = 0; i < count; i += 4) {
      const VarProjGroup& proj = block.groups[i / 4];
      const int n = std::min(4, count - i);
      __m256d r0 = proj.ex, r1 = proj.ey;
      if (!P.all_identity_cov) {
        const double* ptr[4];
        for (int l = 0; l < 4; ++l) {
          ptr[l] = P.obs_si.data() + 4 * (o0 + i + std::min(l, n - 1));
        }
        __m256d si[4];
        avx2::LoadTransposed<4>(ptr, si);
        __m256d jq[2][3] = {{avx2::Zero(), avx2::Zero(), avx2::Zero()},
                            {avx2::Zero(), avx2::Zero(), avx2::Zero()}};
        avx2::ApplySqrtInformation(si, &r0, &r1, jq);
      }
      alignas(32) double rho[4], qz[4];
      _mm256_store_pd(rho,
                      avx2::LossRho4(loss_type,
                                     opts.robust_loss_width,
                                     avx2::SquaredNorm2(r0, r1)));
      _mm256_store_pd(qz, proj.q[2]);
      for (int l = 0; l < n; ++l) {
        if (!(proj.valid & (1 << l))) {
          ++local_invalid;
          continue;
        }
        local += 0.5 * rho[l];
        const int o = o0 + i + l;
        if (P.has_any_depth_prior && P.obs_depth_sqrt_info[o] > 0.0) {
          const double rd =
              P.obs_depth_sqrt_info[o] * (qz[l] - P.obs_depth[o]);
          local += 0.5 * EvaluateLoss(loss_type,
                                      opts.robust_loss_width_depth_prior,
                                      rd * rd)
                             .rho;
        }
      }
    }
    if (P.has_any_point_prior) {
      for (int t = t0; t < t1; ++t) {
        if (!P.pt_has_prior[t]) continue;
        const double* pr = P.pt_prior_xyz.data() + 3 * t;
        const double* si = P.pt_prior_si.data() + 9 * t;
        const double d0 = px[t] - pr[0], d1 = py[t] - pr[1],
                     d2 = pz[t] - pr[2];
        const double r0 = si[0] * d0 + si[3] * d1 + si[6] * d2;
        const double r1 = si[1] * d0 + si[4] * d1 + si[7] * d2;
        const double r2 = si[2] * d0 + si[5] * d1 + si[8] * d2;
        const double s = r0 * r0 + r1 * r1 + r2 * r2;
        local += 0.5 * (pt_loss_w > 0.0
                            ? EvaluateLoss(loss_type, pt_loss_w, s).rho
                            : s);
      }
    }
    t0 = t1;
  }
  *cost = local;
  *invalid_obs_count = local_invalid;
}

// Destination of a camera block of the Schur complement.
template <typename Scalar>
struct VarBlockRef {
  Scalar* data;
  int stride;
};

// Schur elimination of the tracks [t0, t1) with one block per camera.
// camera_block(cid) receives Jc^T Jc, schur_block(ca, cb) has -W Et subtracted;
// with diagonal_only only the blocks of each observation itself.
template <typename SchurScalar, class CameraBlockFn, class SchurBlockFn>
THEIA_AVX2 void AccumulatePerCamChunk_Avx2(
    const VarProjector& projector,
    const BundleAdjustmentOptions& opts,
    const double lambda,
    const int t0,
    const int t1,
    const std::vector<int>& cam_dim,
    const std::vector<int>& cam_off,
    const std::vector<int32_t>& obs_jk_off,
    const bool diagonal_only,
    const CameraBlockFn& camera_block,
    const SchurBlockFn& schur_block,
    double* g,
    double* diag,
    std::vector<CachedVarObsJ>* obs_j,
    std::vector<float>* obs_jk,
    std::vector<double>* Hpp_inv_all,
    std::vector<double>* gp_all,
    std::vector<double>* pt_diag) {
  const VarProblem& P = projector.P;
  const int N = P.num_free_cams;
  const bool fix_pos = opts.constant_camera_position;
  const bool fix_ori = opts.constant_camera_orientation;
  const avx2::VarKernels<SchurScalar>* kernels =
      avx2::VarKernelTable<SchurScalar>();
  constexpr int kWidth = avx2::kKernelRowWidth;
  constexpr int kBlockSize = 3 * kWidth;

  VarBlock block;
  std::vector<int> cams_t;
  std::vector<double> Et_buf, W_buf;  // 3 x kWidth per observation
  for (int b0 = t0; b0 < t1;) {
    const int b1 = NextBlockEnd(P.track_obs_off, b0, t1);
    LinearizeVarBlock(
        projector, opts, b0, b1, obs_jk_off, &block, obs_j, obs_jk);
    const int first_obs = P.track_obs_off[b0];

    for (int t = b0; t < b1; ++t) {
      const int oa = P.track_obs_off[t];
      const int ob = P.track_obs_off[t + 1];
      double Hpp[6] = {0, 0, 0, 0, 0, 0};
      double gp[3] = {0, 0, 0};
      cams_t.clear();
      if (Et_buf.size() < static_cast<size_t>(ob - oa) * kBlockSize) {
        Et_buf.resize(static_cast<size_t>(ob - oa) * kBlockSize);
        W_buf.resize(Et_buf.size());
      }

      for (int o = oa; o < ob; ++o) {
        const VarObsLin& lin = block.obs[o - first_obs];
        if (!lin.valid) continue;
        const int cid = P.obs_cam[o];
        const double* R = P.cams[cid].R;
        AddPointBlock(lin, R, Hpp, gp);
        if (cid >= N) continue;

        const int D = cam_dim[cid];
        const avx2::VarKernels<SchurScalar>& k = kernels[D - 1];
        const double* jc = lin.jc[0];
        double* gc = g + cam_off[cid];
        double* bd = diag + cam_off[cid];
        k.dsub2(gc, 0, 1, lin.r, 1, jc);
        k.add_squared_norms(bd, jc);
        const VarBlockRef<SchurScalar> B = camera_block(cid);
        k.add2(B.data, B.stride, D, jc, kWidth, jc);

        double* Et = Et_buf.data() + cams_t.size() * kBlockSize;
        k.point_camera(lin.jp[0], jc, Et);
        if (lin.depth_w != 0.0f) {
          double jdc[6];
          DepthPoseJacobian(lin, R, fix_pos, fix_ori, jdc);
          for (int a = 0; a < 6; ++a) {
            gc[a] -= jdc[a] * lin.rd;
            bd[a] += jdc[a] * jdc[a];
            for (int b = 0; b < 6; ++b) {
              B.data[a * B.stride + b] +=
                  static_cast<SchurScalar>(jdc[a] * jdc[b]);
            }
          }
          AddDepthPointCamera(lin, R, jdc, Et);
        }
        cams_t.push_back(cid);
      }

      double Hinv[6];
      if (!FinishVarPoint(P, opts, lambda, t, Hpp, gp, Hinv, Hpp_inv_all,
                          gp_all, pt_diag)) {
        continue;
      }

      const int nf = static_cast<int>(cams_t.size());
      // W_a = E_a Hpp_inv and g_cam -= W_a gp
      for (int a = 0; a < nf; ++a) {
        const avx2::VarKernels<SchurScalar>& k = kernels[cam_dim[cams_t[a]] - 1];
        double* Wa = W_buf.data() + a * kBlockSize;
        k.multiply_inverse(Et_buf.data() + a * kBlockSize, Hinv, Wa);
        k.dsub3(g + cam_off[cams_t[a]], 0, 1, gp, 1, Wa);
      }
      // S(ca, cb) -= W_a Et_b
      for (int a = 0; a < nf; ++a) {
        const int ca = cams_t[a];
        const int Da = cam_dim[ca];
        const double* Wa = W_buf.data() + a * kBlockSize;
        const int last = diagonal_only ? a + 1 : nf;
        for (int b = a; b < last; ++b) {
          const int cb = cams_t[b];
          const VarBlockRef<SchurScalar> S = schur_block(ca, cb);
          kernels[cam_dim[cb] - 1].sub3(S.data,
                                        S.stride,
                                        Da,
                                        Wa,
                                        kWidth,
                                        Et_buf.data() + b * kBlockSize);
        }
      }
    }
    b0 = b1;
  }
}

// Schur elimination of the tracks [t0, t1) into the pose blocks, the intrinsics
// border and its dense block of a SharedChunk.
template <typename SchurScalar, class Chunk>
THEIA_AVX2 void AccumulateSharedChunk_Avx2(
    const VarProjector& projector,
    const BundleAdjustmentOptions& opts,
    const double lambda,
    const int t0,
    const int t1,
    const std::vector<int32_t>& obs_jk_off,
    const bool pcg,
    Chunk* ck,
    double* cam_diag,
    std::vector<CachedVarObsJ>* obs_j,
    std::vector<float>* obs_jk,
    std::vector<double>* Hpp_inv_all,
    std::vector<double>* gp_all,
    std::vector<double>* pt_diag) {
  const VarProblem& P = projector.P;
  const int N = P.num_free_cams;
  const int M = P.total_active_k;
  const bool fix_pos = opts.constant_camera_position;
  const bool fix_ori = opts.constant_camera_orientation;
  const avx2::VarKernels<SchurScalar>* kernels =
      avx2::VarKernelTable<SchurScalar>();
  const avx2::VarKernels<SchurScalar>& pose = kernels[6 - 1];
  constexpr int kWidth = avx2::kKernelRowWidth;
  constexpr int kBlockSize = 3 * kWidth;

  VarBlock block;
  std::vector<int> cams_t, grps_t;
  std::vector<int> grp_slot(P.num_groups, -1);
  // 3 x kWidth per free camera observation and per group of a track.
  std::vector<double> Et_c, W_c, Et_k, W_k;
  for (int b0 = t0; b0 < t1;) {
    const int b1 = NextBlockEnd(P.track_obs_off, b0, t1);
    LinearizeVarBlock(
        projector, opts, b0, b1, obs_jk_off, &block, obs_j, obs_jk);
    const int first_obs = P.track_obs_off[b0];

    for (int t = b0; t < b1; ++t) {
      const int oa = P.track_obs_off[t];
      const int ob = P.track_obs_off[t + 1];
      double Hpp[6] = {0, 0, 0, 0, 0, 0};
      double gp[3] = {0, 0, 0};
      cams_t.clear();
      for (const int g : grps_t) grp_slot[g] = -1;
      grps_t.clear();
      Et_k.clear();
      if (Et_c.size() < static_cast<size_t>(ob - oa) * kBlockSize) {
        Et_c.resize(static_cast<size_t>(ob - oa) * kBlockSize);
        W_c.resize(Et_c.size());
      }

      for (int o = oa; o < ob; ++o) {
        const VarObsLin& lin = block.obs[o - first_obs];
        if (!lin.valid) continue;
        const int cid = P.obs_cam[o];
        const VarCamData& cam = P.cams[cid];
        const int gid = cam.group_idx;
        const IntGroupData& grp = P.groups[gid];
        const double* R = cam.R;
        AddPointBlock(lin, R, Hpp, gp);
        const double* jc = lin.jc[0];

        if (cid < N) {
          auto& diag_cc = ck->diag_cc[cid];
          pose.dsub2(ck->gc.data() + 6 * cid, 0, 1, lin.r, 1, jc);
          pose.add_squared_norms(cam_diag + 6 * cid, jc);
          pose.add2(diag_cc.data(), 6, 6, jc, kWidth, jc);
          double* Et = Et_c.data() + cams_t.size() * kBlockSize;
          pose.point_camera(lin.jp[0], jc, Et);
          if (lin.depth_w != 0.0f) {
            double jdc[6];
            DepthPoseJacobian(lin, R, fix_pos, fix_ori, jdc);
            for (int a = 0; a < 6; ++a) {
              ck->gc[6 * cid + a] -= jdc[a] * lin.rd;
              cam_diag[6 * cid + a] += jdc[a] * jdc[a];
              for (int b = 0; b < 6; ++b) {
                diag_cc(a, b) += static_cast<SchurScalar>(jdc[a] * jdc[b]);
              }
            }
            AddDepthPointCamera(lin, R, jdc, Et);
          }
          cams_t.push_back(cid);
        }

        const int mk = grp.num_active;
        if (mk == 0) continue;
        const int koff = grp.active_offset;
        const avx2::VarKernels<SchurScalar>& k = kernels[mk - 1];
        const double* jk = jc + 6;
        k.dsub2(ck->gk.data() + koff, 0, 1, lin.r, 1, jk);
        k.dadd2(ck->S_kk.data() + static_cast<size_t>(koff) * M + koff,
                M, mk, jk, kWidth, jk);
        k.dadd2(ck->B_kk.data() + static_cast<size_t>(koff) * M + koff,
                M, mk, jk, kWidth, jk);
        if (cid < N && !pcg) {
          // S_ck is column major: one row of the kernel per intrinsic.
          pose.dadd2(ck->S_ck.data() + static_cast<size_t>(koff) * 6 * N +
                         6 * cid,
                     6 * N, mk, jk, kWidth, jc);
        }
        // E_k^T (3 x mk) per group seen by this track
        int slot = grp_slot[gid];
        if (slot < 0) {
          slot = static_cast<int>(grps_t.size());
          grp_slot[gid] = slot;
          grps_t.push_back(gid);
          Et_k.resize((slot + 1) * kBlockSize, 0.0);
        }
        k.dadd2(Et_k.data() + slot * kBlockSize, kWidth, 3, lin.jp[0], 4, jk);
      }

      double Hinv[6];
      if (!FinishVarPoint(P, opts, lambda, t, Hpp, gp, Hinv, Hpp_inv_all,
                          gp_all, pt_diag)) {
        continue;
      }

      const int nf = static_cast<int>(cams_t.size());
      const int ng = static_cast<int>(grps_t.size());
      for (int a = 0; a < nf; ++a) {
        double* Wa = W_c.data() + a * kBlockSize;
        pose.multiply_inverse(Et_c.data() + a * kBlockSize, Hinv, Wa);
        pose.dsub3(ck->gc.data() + 6 * cams_t[a], 0, 1, gp, 1, Wa);
      }
      W_k.resize(Et_k.size());
      for (int s = 0; s < ng; ++s) {
        const IntGroupData& grp = P.groups[grps_t[s]];
        const avx2::VarKernels<SchurScalar>& k = kernels[grp.num_active - 1];
        double* Wk = W_k.data() + s * kBlockSize;
        k.multiply_inverse(Et_k.data() + s * kBlockSize, Hinv, Wk);
        k.dsub3(ck->gk.data() + grp.active_offset, 0, 1, gp, 1, Wk);
      }

      for (int a = 0; a < nf; ++a) {
        const int ca = cams_t[a];
        const double* Wa = W_c.data() + a * kBlockSize;
        // S_cc -= W_c Et_c
        if (pcg) {
          pose.sub3(ck->s_diag_cc[ca].data(), 6, 6, Wa, kWidth,
                    Et_c.data() + a * kBlockSize);
          continue;
        }
        for (int b = a; b < nf; ++b) {
          const int cb = cams_t[b];
          auto& Sab = (ca == cb) ? ck->diag_cc[ca] : ck->GetOff(ca, cb);
          pose.sub3(Sab.data(), 6, 6, Wa, kWidth,
                    Et_c.data() + b * kBlockSize);
        }
        // S_ck -= W_c Et_k, column major
        for (int s = 0; s < ng; ++s) {
          const IntGroupData& grp = P.groups[grps_t[s]];
          pose.dsub3(ck->S_ck.data() +
                         static_cast<size_t>(grp.active_offset) * 6 * N + 6 * ca,
                     6 * N, grp.num_active, Et_k.data() + s * kBlockSize,
                     kWidth, Wa);
        }
      }
      // S_kk -= W_k Et_k, column major
      for (int s1 = 0; s1 < ng; ++s1) {
        const IntGroupData& g1 = P.groups[grps_t[s1]];
        const int s2_beg = pcg ? s1 : 0;
        const int s2_end = pcg ? s1 + 1 : ng;
        for (int s2 = s2_beg; s2 < s2_end; ++s2) {
          const IntGroupData& g2 = P.groups[grps_t[s2]];
          kernels[g1.num_active - 1].dsub3(
              ck->S_kk.data() + static_cast<size_t>(g2.active_offset) * M +
                  g1.active_offset,
              M, g2.num_active, Et_k.data() + s2 * kBlockSize, kWidth,
              W_k.data() + s1 * kBlockSize);
        }
      }
    }
    b0 = b1;
  }
}

#endif  // THEIA_SIMD_MATH

// Whether the batched SIMD loops are used: AVX2 on x86, NEON on aarch64.
inline bool UseKernels() {
#ifdef THEIA_SIMD_MATH
  return avx2::KernelsEnabled();
#else
  return false;
#endif
}
#ifdef THEIA_SIMD_MATH_ARM64_NEON
constexpr const char* kKernelName = "NEON";
#else
constexpr const char* kKernelName = "AVX2+FMA";
#endif

// ============================================================================
// Cost evaluation (exact match to BundleAdjuster / FastBundleAdjuster).
// Observations which cannot be projected add nothing and are counted in
// invalid_obs_count, as the linearization skips them too.
// ============================================================================
double EvaluateVarCost(const VarProblem& P,
                       const BundleAdjustmentOptions& opts,
                       const std::vector<VarCamData>& cams,
                       const std::vector<IntGroupData>& groups,
                       const std::vector<double>& px,
                       const std::vector<double>& py,
                       const std::vector<double>& pz,
                       const int num_threads,
                       int* invalid_obs_count) {
  const int T = P.num_var_tracks;
  const int N = P.num_free_cams;
  const LossFunctionType loss_type = opts.loss_function_type;
  const double loss_w = opts.robust_loss_width;
  const double depth_loss_w = opts.robust_loss_width_depth_prior;
  const double pt_loss_w = opts.robust_loss_width_point_prior;

  const int n_chunks = (T > 0) ? NumParallelChunks(num_threads, T, 512) : 1;
  std::vector<double> chunk_cost(n_chunks, 0.0);
  std::vector<int> chunk_invalid(n_chunks, 0);

  if (T > 0) {
#ifdef THEIA_SIMD_MATH
    std::unique_ptr<VarProjector> projector;
    if (UseKernels()) {
      projector = std::make_unique<VarProjector>(P, cams, groups);
    }
#endif
    ParallelForChunks(
        num_threads, T, 512,
        [&](const int begin, const int end, const int chunk) {
#ifdef THEIA_SIMD_MATH
          if (projector) {
            VarCostChunk_Avx2(*projector, opts, px, py, pz, begin, end,
                              &chunk_cost[chunk], &chunk_invalid[chunk]);
            return;
          }
#endif
          double local = 0.0;
          int local_invalid = 0;
          for (int t = begin; t < end; ++t) {
            const double X = px[t], Y = py[t], Z = pz[t];
            const int oa = P.track_obs_off[t];
            const int ob = P.track_obs_off[t + 1];
            for (int o = oa; o < ob; ++o) {
              const VarCamData& cam = cams[P.obs_cam[o]];
              const IntGroupData& grp = groups[cam.group_idx];
              const double dx = X - cam.c[0];
              const double dy = Y - cam.c[1];
              const double dz = Z - cam.c[2];
              const double qx = cam.R[0] * dx + cam.R[1] * dy + cam.R[2] * dz;
              const double qy = cam.R[3] * dx + cam.R[4] * dy + cam.R[5] * dz;
              const double qz = cam.R[6] * dx + cam.R[7] * dy + cam.R[8] * dz;
              double u_pred = 0.0, v_pred = 0.0;
              if (!ProjectCameraWithJK(grp.model_type, grp.K, qx, qy, qz,
                                       &u_pred, &v_pred, nullptr, nullptr)) {
                ++local_invalid;
                continue;
              }
              const double ex = u_pred - P.obs_u[o];
              const double ey = v_pred - P.obs_v[o];
              double r0 = ex, r1 = ey;
              if (!P.all_identity_cov) {
                const double* si = P.obs_si.data() + 4 * o;
                r0 = si[0] * ex + si[1] * ey;
                r1 = si[2] * ex + si[3] * ey;
              }
              local += 0.5 * EvaluateLoss(loss_type, loss_w, r0 * r0 + r1 * r1).rho;
              if (P.has_any_depth_prior && P.obs_depth_sqrt_info[o] > 0.0) {
                const double rd = P.obs_depth_sqrt_info[o] * (qz - P.obs_depth[o]);
                local += 0.5 * EvaluateLoss(loss_type, depth_loss_w, rd * rd).rho;
              }
            }
            if (P.has_any_point_prior && P.pt_has_prior[t]) {
              const double* pr = P.pt_prior_xyz.data() + 3 * t;
              const double* si = P.pt_prior_si.data() + 9 * t;
              const double d0 = X - pr[0], d1 = Y - pr[1], d2 = Z - pr[2];
              const double r0 = si[0] * d0 + si[3] * d1 + si[6] * d2;
              const double r1 = si[1] * d0 + si[4] * d1 + si[7] * d2;
              const double r2 = si[2] * d0 + si[5] * d1 + si[8] * d2;
              const double s = r0 * r0 + r1 * r1 + r2 * r2;
              local += 0.5 * (pt_loss_w > 0.0
                                  ? EvaluateLoss(loss_type, pt_loss_w, s).rho
                                  : s);
            }
          }
          chunk_cost[chunk] = local;
          chunk_invalid[chunk] = local_invalid;
        });
  }

  double total = 0.0;
  int total_invalid = 0;
  for (double c : chunk_cost) total += c;
  for (int inv : chunk_invalid) total_invalid += inv;

  // Constant-track observations
  for (const auto& co : P.const_obs) {
    const VarCamData& cam = cams[co.cam_idx];
    const IntGroupData& grp = groups[cam.group_idx];
    const double dx = co.X - cam.c[0], dy = co.Y - cam.c[1], dz = co.Z - cam.c[2];
    const double qx = cam.R[0] * dx + cam.R[1] * dy + cam.R[2] * dz;
    const double qy = cam.R[3] * dx + cam.R[4] * dy + cam.R[5] * dz;
    const double qz = cam.R[6] * dx + cam.R[7] * dy + cam.R[8] * dz;
    double u_pred = 0.0, v_pred = 0.0;
    if (!ProjectCameraWithJK(grp.model_type, grp.K, qx, qy, qz,
                             &u_pred, &v_pred, nullptr, nullptr)) {
      ++total_invalid;
      continue;
    }
    const double ex = u_pred - co.u, ey = v_pred - co.v;
    const double r0 = co.si00 * ex + co.si01 * ey;
    const double r1 = co.si10 * ex + co.si11 * ey;
    total += 0.5 * EvaluateLoss(loss_type, loss_w, r0 * r0 + r1 * r1).rho;
    if (co.depth_sqrt_info > 0.0) {
      const double rd = co.depth_sqrt_info * (qz - co.depth_prior);
      total += 0.5 * EvaluateLoss(loss_type, depth_loss_w, rd * rd).rho;
    }
  }

  // Unary camera priors
  const Eigen::Vector3d g_w = opts.gravity_world_direction;
  const Eigen::Vector3d g_w_unit =
      (g_w.norm() > 1e-12) ? g_w.normalized() : Eigen::Vector3d(0, 0, -1);
  for (int i = 0; i < N; ++i) {
    const VarCamData& cam = cams[i];
    if (opts.use_gravity_priors && cam.has_grav) {
      const double* R = cam.R;
      const double* si = cam.g_si;
      double c0, c1, c2;
      if (opts.gravity_prior_error_type == GravityPriorErrorType::DIRECTION_CROSS) {
        const double gx = R[0] * g_w_unit[0] + R[1] * g_w_unit[1] + R[2] * g_w_unit[2];
        const double gy = R[3] * g_w_unit[0] + R[4] * g_w_unit[1] + R[5] * g_w_unit[2];
        const double gz = R[6] * g_w_unit[0] + R[7] * g_w_unit[1] + R[8] * g_w_unit[2];
        c0 = cam.g_prior[1] * gz - cam.g_prior[2] * gy;
        c1 = cam.g_prior[2] * gx - cam.g_prior[0] * gz;
        c2 = cam.g_prior[0] * gy - cam.g_prior[1] * gx;
      } else {
        c0 = (R[0] * g_w[0] + R[1] * g_w[1] + R[2] * g_w[2]) - cam.g_prior[0];
        c1 = (R[3] * g_w[0] + R[4] * g_w[1] + R[5] * g_w[2]) - cam.g_prior[1];
        c2 = (R[6] * g_w[0] + R[7] * g_w[1] + R[8] * g_w[2]) - cam.g_prior[2];
      }
      const double r0 = si[0] * c0 + si[3] * c1 + si[6] * c2;
      const double r1 = si[1] * c0 + si[4] * c1 + si[7] * c2;
      const double r2 = si[2] * c0 + si[5] * c1 + si[8] * c2;
      total += 0.5 * (r0 * r0 + r1 * r1 + r2 * r2);
    }
    if (opts.use_position_priors && cam.has_pos_prior) {
      const double* si = cam.pos_si;
      const double d0 = cam.pos_prior[0] - cam.c[0];
      const double d1 = cam.pos_prior[1] - cam.c[1];
      const double d2 = cam.pos_prior[2] - cam.c[2];
      const double r0 = si[0] * d0 + si[3] * d1 + si[6] * d2;
      const double r1 = si[1] * d0 + si[4] * d1 + si[7] * d2;
      const double r2 = si[2] * d0 + si[5] * d1 + si[8] * d2;
      total += 0.5 * (r0 * r0 + r1 * r1 + r2 * r2);
    }
    if (opts.use_orientation_priors && cam.has_ori_prior) {
      Eigen::Matrix3d Rm;
      Rm << cam.R[0], cam.R[1], cam.R[2], cam.R[3], cam.R[4], cam.R[5],
          cam.R[6], cam.R[7], cam.R[8];
      const Eigen::Vector3d phi = Sophus::SO3d(Rm * cam.R_prior.transpose()).log();
      const Eigen::Map<const Eigen::Matrix3d> si(cam.ori_si);
      const Eigen::Vector3d r = si * phi;
      total += 0.5 * r.squaredNorm();
    }
  }

  // Relative SE3 pose edges
  for (const auto& edge : P.rel_edges) {
    const VarCamData& ci = cams[edge.cam_i];
    const VarCamData& cj = cams[edge.cam_j];
    Eigen::Matrix3d Ri, Rj;
    Ri << ci.R[0], ci.R[1], ci.R[2], ci.R[3], ci.R[4], ci.R[5], ci.R[6], ci.R[7], ci.R[8];
    Rj << cj.R[0], cj.R[1], cj.R[2], cj.R[3], cj.R[4], cj.R[5], cj.R[6], cj.R[7], cj.R[8];
    const Eigen::Vector3d pi(ci.c[0], ci.c[1], ci.c[2]);
    const Eigen::Vector3d pj(cj.c[0], cj.c[1], cj.c[2]);
    if (edge.scale_invariant) {
      const Eigen::Matrix<double, 7, 1> r =
          EvalScaledVarRelResidual(edge, Ri, pi, Rj, pj);
      total += 0.5 * r.squaredNorm();
    } else {
      const Sophus::SE3d gi(Sophus::SO3d(Ri), -(Ri * pi));
      const Sophus::SE3d gj(Sophus::SO3d(Rj), -(Rj * pj));
      const Eigen::Matrix<double, 6, 1> r =
          edge.sqrt_info * (gj * gi.inverse() * edge.measured_i_to_j.inverse()).log();
      total += 0.5 * r.squaredNorm();
    }
  }

  *invalid_obs_count = total_invalid;
  return total;
}

// Pose Jacobian jdc and residual rdw of the depth prior of a constant track,
// both weighted by the loss.
inline void ConstDepthPoseRow(const VarConstObs& co,
                              const BundleAdjustmentOptions& opts,
                              const double* R,
                              const double qx,
                              const double qy,
                              const double qz,
                              const bool fix_pos,
                              const bool fix_ori,
                              double jdc[6],
                              double* rdw) {
  const double rd = co.depth_sqrt_info * (qz - co.depth_prior);
  const double lw = EvaluateLoss(opts.loss_function_type,
                                 opts.robust_loss_width_depth_prior,
                                 rd * rd)
                        .sqrt_weight;
  const double d_w = co.depth_sqrt_info * lw;
  for (int i = 0; i < 3; ++i) jdc[i] = fix_pos ? 0.0 : -d_w * R[6 + i];
  jdc[3] = fix_ori ? 0.0 : d_w * qy;
  jdc[4] = fix_ori ? 0.0 : -d_w * qx;
  jdc[5] = 0.0;
  *rdw = rd * lw;
}

// Helper: add unary camera priors + relative SE3 edges into per-camera diagonal
// and off-diagonal Schur blocks (6x6 pose sub-block at offset 0 of each camera).
template <typename AddDiagFn, typename AddOffFn>
void AccumulatePriorsAndRelEdges(const VarProblem& P,
                                 const BundleAdjustmentOptions& opts,
                                 const bool fix_pos,
                                 const bool fix_ori,
                                 std::vector<double>& g_vec,
                                 const std::vector<int>& cam_off,
                                 AddDiagFn&& add_diag_6x6,
                                 AddOffFn&& add_off_6x6) {
  const int N = P.num_free_cams;
  const Eigen::Vector3d g_w = opts.gravity_world_direction;
  const Eigen::Vector3d g_w_unit =
      (g_w.norm() > 1e-12) ? g_w.normalized() : Eigen::Vector3d(0, 0, -1);

  for (int i = 0; i < N; ++i) {
    const VarCamData& cam = P.cams[i];
    const int off = cam_off[i];
    Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
    bool touched = false;

    if (opts.use_gravity_priors && cam.has_grav && !fix_ori) {
      touched = true;
      const double* R = cam.R;
      const double* si = cam.g_si;
      double r[3], Jg[9];
      if (opts.gravity_prior_error_type == GravityPriorErrorType::DIRECTION_CROSS) {
        const double gx = R[0] * g_w_unit[0] + R[1] * g_w_unit[1] + R[2] * g_w_unit[2];
        const double gy = R[3] * g_w_unit[0] + R[4] * g_w_unit[1] + R[5] * g_w_unit[2];
        const double gz = R[6] * g_w_unit[0] + R[7] * g_w_unit[1] + R[8] * g_w_unit[2];
        const double* gp = cam.g_prior;
        const double c0 = gp[1] * gz - gp[2] * gy;
        const double c1 = gp[2] * gx - gp[0] * gz;
        const double c2 = gp[0] * gy - gp[1] * gx;
        r[0] = si[0] * c0 + si[3] * c1 + si[6] * c2;
        r[1] = si[1] * c0 + si[4] * c1 + si[7] * c2;
        r[2] = si[2] * c0 + si[5] * c1 + si[8] * c2;
        const double dot = gp[0] * gx + gp[1] * gy + gp[2] * gz;
        const double M[9] = {dot - gx * gp[0], -gx * gp[1], -gx * gp[2],
                             -gy * gp[0], dot - gy * gp[1], -gy * gp[2],
                             -gz * gp[0], -gz * gp[1], dot - gz * gp[2]};
        for (int row = 0; row < 3; ++row)
          for (int col = 0; col < 3; ++col)
            Jg[3 * row + col] = si[row] * M[col] + si[row + 3] * M[3 + col] + si[row + 6] * M[6 + col];
      } else {
        const double gx = R[0] * g_w[0] + R[1] * g_w[1] + R[2] * g_w[2];
        const double gy = R[3] * g_w[0] + R[4] * g_w[1] + R[5] * g_w[2];
        const double gz = R[6] * g_w[0] + R[7] * g_w[1] + R[8] * g_w[2];
        const double e0 = gx - cam.g_prior[0], e1 = gy - cam.g_prior[1], e2 = gz - cam.g_prior[2];
        r[0] = si[0] * e0 + si[3] * e1 + si[6] * e2;
        r[1] = si[1] * e0 + si[4] * e1 + si[7] * e2;
        r[2] = si[2] * e0 + si[5] * e1 + si[8] * e2;
        const double M[9] = {0.0, gz, -gy, -gz, 0.0, gx, gy, -gx, 0.0};
        for (int row = 0; row < 3; ++row)
          for (int col = 0; col < 3; ++col)
            Jg[3 * row + col] = si[row] * M[col] + si[row + 3] * M[3 + col] + si[row + 6] * M[6 + col];
      }
      for (int a = 0; a < 3; ++a) {
        g_vec[off + 3 + a] -= Jg[a] * r[0] + Jg[3 + a] * r[1] + Jg[6 + a] * r[2];
        for (int b = 0; b < 3; ++b)
          H(3 + a, 3 + b) += Jg[a] * Jg[b] + Jg[3 + a] * Jg[3 + b] + Jg[6 + a] * Jg[6 + b];
      }
    }

    if (opts.use_position_priors && cam.has_pos_prior && !fix_pos) {
      touched = true;
      const double* si = cam.pos_si;
      const double d0 = cam.pos_prior[0] - cam.c[0];
      const double d1 = cam.pos_prior[1] - cam.c[1];
      const double d2 = cam.pos_prior[2] - cam.c[2];
      const double r[3] = {si[0] * d0 + si[3] * d1 + si[6] * d2,
                           si[1] * d0 + si[4] * d1 + si[7] * d2,
                           si[2] * d0 + si[5] * d1 + si[8] * d2};
      for (int a = 0; a < 3; ++a) {
        g_vec[off + a] += si[3 * a] * r[0] + si[3 * a + 1] * r[1] + si[3 * a + 2] * r[2];
        for (int b = 0; b < 3; ++b)
          H(a, b) += si[3 * a] * si[3 * b] + si[3 * a + 1] * si[3 * b + 1] + si[3 * a + 2] * si[3 * b + 2];
      }
    }

    if (opts.use_orientation_priors && cam.has_ori_prior && !fix_ori) {
      touched = true;
      Eigen::Matrix3d Rm;
      Rm << cam.R[0], cam.R[1], cam.R[2], cam.R[3], cam.R[4], cam.R[5],
          cam.R[6], cam.R[7], cam.R[8];
      const Eigen::Vector3d phi = Sophus::SO3d(Rm * cam.R_prior.transpose()).log();
      const Eigen::Map<const Eigen::Matrix3d> si(cam.ori_si);
      const Eigen::Matrix3d J = si * InvLeftJacobianSO3(phi);
      const Eigen::Vector3d grad = -(J.transpose() * (si * phi));
      const Eigen::Matrix3d Ho = J.transpose() * J;
      for (int a = 0; a < 3; ++a) {
        g_vec[off + 3 + a] += grad[a];
        for (int b = 0; b < 3; ++b) H(3 + a, 3 + b) += Ho(a, b);
      }
    }

    if (touched) add_diag_6x6(i, H);
  }

  for (const auto& edge : P.rel_edges) {
    const int ci_idx = edge.cam_i, cj_idx = edge.cam_j;
    const bool i_free = (ci_idx < N), j_free = (cj_idx < N);
    if (!i_free && !j_free) continue;
    const VarCamData& ci = P.cams[ci_idx];
    const VarCamData& cj = P.cams[cj_idx];
    Eigen::Matrix3d Ri, Rj;
    Ri << ci.R[0], ci.R[1], ci.R[2], ci.R[3], ci.R[4], ci.R[5], ci.R[6], ci.R[7], ci.R[8];
    Rj << cj.R[0], cj.R[1], cj.R[2], cj.R[3], cj.R[4], cj.R[5], cj.R[6], cj.R[7], cj.R[8];
    const Eigen::Vector3d pi(ci.c[0], ci.c[1], ci.c[2]);
    const Eigen::Vector3d pj(cj.c[0], cj.c[1], cj.c[2]);
    constexpr double eps = 1e-7;
    if (edge.scale_invariant) {
      const Eigen::Matrix<double, 7, 1> r =
          EvalScaledVarRelResidual(edge, Ri, pi, Rj, pj);
      Eigen::Matrix<double, 7, 6> Ji = Eigen::Matrix<double, 7, 6>::Zero();
      Eigen::Matrix<double, 7, 6> Jj = Eigen::Matrix<double, 7, 6>::Zero();
      if (i_free) {
        for (int k = 0; k < 3; ++k) {
          if (!fix_pos) {
            Eigen::Vector3d dp = Eigen::Vector3d::Zero(); dp[k] = eps;
            Ji.col(k) = (EvalScaledVarRelResidual(edge, Ri, pi + dp, Rj, pj) - r) / eps;
          }
          if (!fix_ori) {
            Eigen::Vector3d dth = Eigen::Vector3d::Zero(); dth[k] = eps;
            Ji.col(3 + k) =
                (EvalScaledVarRelResidual(edge, Sophus::SO3d::exp(dth).matrix() * Ri, pi, Rj, pj) - r) / eps;
          }
        }
      }
      if (j_free) {
        for (int k = 0; k < 3; ++k) {
          if (!fix_pos) {
            Eigen::Vector3d dp = Eigen::Vector3d::Zero(); dp[k] = eps;
            Jj.col(k) = (EvalScaledVarRelResidual(edge, Ri, pi, Rj, pj + dp) - r) / eps;
          }
          if (!fix_ori) {
            Eigen::Vector3d dth = Eigen::Vector3d::Zero(); dth[k] = eps;
            Jj.col(3 + k) =
                (EvalScaledVarRelResidual(edge, Ri, pi, Sophus::SO3d::exp(dth).matrix() * Rj, pj) - r) / eps;
          }
        }
      }
      if (i_free) {
        add_diag_6x6(ci_idx, Ji.transpose() * Ji);
        const Eigen::Matrix<double, 6, 1> gv = -(Ji.transpose() * r);
        for (int a = 0; a < 6; ++a) g_vec[cam_off[ci_idx] + a] += gv[a];
      }
      if (j_free) {
        add_diag_6x6(cj_idx, Jj.transpose() * Jj);
        const Eigen::Matrix<double, 6, 1> gv = -(Jj.transpose() * r);
        for (int a = 0; a < 6; ++a) g_vec[cam_off[cj_idx] + a] += gv[a];
      }
      if (i_free && j_free) {
        const int a = std::min(ci_idx, cj_idx), b = std::max(ci_idx, cj_idx);
        const Eigen::Matrix<double, 6, 6> Hab =
            (ci_idx < cj_idx) ? (Ji.transpose() * Jj) : (Jj.transpose() * Ji);
        add_off_6x6(a, b, Hab);
      }
      continue;
    }
    auto eval_log = [&](const Eigen::Matrix3d& R_i, const Eigen::Vector3d& p_i,
                        const Eigen::Matrix3d& R_j, const Eigen::Vector3d& p_j) {
      const Sophus::SE3d g1(Sophus::SO3d(R_i), -(R_i * p_i));
      const Sophus::SE3d g2(Sophus::SO3d(R_j), -(R_j * p_j));
      return (g2 * g1.inverse() * edge.measured_i_to_j.inverse()).log();
    };
    const Eigen::Matrix<double, 6, 1> log_err = eval_log(Ri, pi, Rj, pj);
    const Eigen::Matrix<double, 6, 1> r = edge.sqrt_info * log_err;
    Eigen::Matrix<double, 6, 6> Ji = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 6> Jj = Eigen::Matrix<double, 6, 6>::Zero();
    if (i_free) {
      for (int k = 0; k < 3; ++k) {
        if (!fix_pos) {
          Eigen::Vector3d dp = Eigen::Vector3d::Zero(); dp[k] = eps;
          Ji.col(k) = edge.sqrt_info * ((eval_log(Ri, pi + dp, Rj, pj) - log_err) / eps);
        }
        if (!fix_ori) {
          Eigen::Vector3d dth = Eigen::Vector3d::Zero(); dth[k] = eps;
          Ji.col(3 + k) = edge.sqrt_info *
                          ((eval_log(Sophus::SO3d::exp(dth).matrix() * Ri, pi, Rj, pj) - log_err) / eps);
        }
      }
    }
    if (j_free) {
      for (int k = 0; k < 3; ++k) {
        if (!fix_pos) {
          Eigen::Vector3d dp = Eigen::Vector3d::Zero(); dp[k] = eps;
          Jj.col(k) = edge.sqrt_info * ((eval_log(Ri, pi, Rj, pj + dp) - log_err) / eps);
        }
        if (!fix_ori) {
          Eigen::Vector3d dth = Eigen::Vector3d::Zero(); dth[k] = eps;
          Jj.col(3 + k) = edge.sqrt_info *
                          ((eval_log(Ri, pi, Sophus::SO3d::exp(dth).matrix() * Rj, pj) - log_err) / eps);
        }
      }
    }
    if (i_free) {
      add_diag_6x6(ci_idx, Ji.transpose() * Ji);
      const Eigen::Matrix<double, 6, 1> gv = -(Ji.transpose() * r);
      for (int a = 0; a < 6; ++a) g_vec[cam_off[ci_idx] + a] += gv[a];
    }
    if (j_free) {
      add_diag_6x6(cj_idx, Jj.transpose() * Jj);
      const Eigen::Matrix<double, 6, 1> gv = -(Jj.transpose() * r);
      for (int a = 0; a < 6; ++a) g_vec[cam_off[cj_idx] + a] += gv[a];
    }
    if (i_free && j_free) {
      const int a = std::min(ci_idx, cj_idx), b = std::max(ci_idx, cj_idx);
      const Eigen::Matrix<double, 6, 6> Hab =
          (ci_idx < cj_idx) ? (Ji.transpose() * Jj) : (Jj.transpose() * Ji);
      add_off_6x6(a, b, Hab);
    }
  }
}

// ============================================================================
// Compact Block-6x6 Skyline Cholesky for Shared-Intrinsics S_cc
// ============================================================================
template <typename Scalar>
struct CompactSkyline6 {
  using Mat6 = Eigen::Matrix<Scalar, 6, 6, Eigen::RowMajor>;
  int N = 0;
  std::vector<int> col_top;
  std::vector<int> col_off;
  std::vector<Mat6> blocks;

  void Init(const int num_cams, const std::vector<int>& top) {
    N = num_cams;
    col_top = top;
    col_off.resize(N + 1);
    int off = 0;
    for (int j = 0; j < N; ++j) {
      col_off[j] = off;
      off += (j - col_top[j] + 1);
    }
    col_off[N] = off;
    blocks.assign(off, Mat6::Zero());
  }

  void Zero() {
    for (auto& b : blocks) b.setZero();
  }

  inline Mat6& Block(const int i, const int j) {
    return blocks[col_off[j] + (i - col_top[j])];
  }
  inline const Mat6& Block(const int i, const int j) const {
    return blocks[col_off[j] + (i - col_top[j])];
  }

  bool Factorize() {
#if THEIA_FAST_BA_ARM64_NEON
    auto sub_at_b = [&](Mat6& C, const Mat6& A, const Mat6& B) {
      if constexpr (std::is_same_v<Scalar, float>) {
        SubMat6x6T_Compact_F32_Neon(C.data(), A.data(), B.data());
      } else {
        SubMat6x6T_Compact_F64_Neon(C.data(), A.data(), B.data());
      }
    };
#else
    const bool use_avx512 = theia::opt::detail::HasAvx512FBsc();
    const bool use_avx2 = theia::opt::detail::HasAvx2FmaBsc();
    auto sub_at_b = [&](Mat6& C, const Mat6& A, const Mat6& B) {
      // C -= A^T * B  <=>  C -= (A^T) * (B^T)^T
      const Mat6 At = A.transpose();
      const Mat6 Bt = B.transpose();
      theia::opt::detail::SubMulTransDispatch<Scalar, 6>(
          C.data(), At.data(), Bt.data(), use_avx512, use_avx2);
    };
#endif
    for (int j = 0; j < N; ++j) {
      const int top_j = col_top[j];
      for (int i = top_j; i < j; ++i) {
        Mat6& Uij = Block(i, j);
        const int k0 = std::max(col_top[i], top_j);
        for (int k = k0; k < i; ++k) {
          sub_at_b(Uij, Block(k, i), Block(k, j));
        }
        const Mat6& Uii = Block(i, i);
        // Solve Uii^T * X = Uij
#if THEIA_FAST_BA_ARM64_NEON
        if constexpr (std::is_same_v<Scalar, float>) {
          TrsmLeftUpperT6x6_Compact_F32_Neon(Uii.data(), Uij.data());
        } else {
          TrsmLeftUpperT6x6_Compact_F64_Neon(Uii.data(), Uij.data());
        }
#else
        for (int r = 0; r < 6; ++r) {
          const Scalar inv_d = Scalar(1) / Uii(r, r);
          for (int k = 0; k < r; ++k) Uij.row(r) -= Uii(k, r) * Uij.row(k);
          Uij.row(r) *= inv_d;
        }
#endif
      }
      Mat6& Ujj = Block(j, j);
      for (int k = top_j; k < j; ++k) {
        const Mat6& Ukj = Block(k, j);
        sub_at_b(Ujj, Ukj, Ukj);
      }
      // Upper Cholesky U^T U = Ujj
      for (int r = 0; r < 6; ++r) {
        double s = static_cast<double>(Ujj(r, r));
        for (int k = 0; k < r; ++k) {
          const double ukr = static_cast<double>(Ujj(k, r));
          s -= ukr * ukr;
        }
        if (!(s > 1e-18) || !std::isfinite(s)) return false;
        const double d = std::sqrt(s);
        Ujj(r, r) = static_cast<Scalar>(d);
        const double id = 1.0 / d;
        for (int c = r + 1; c < 6; ++c) {
          double t = static_cast<double>(Ujj(r, c));
          for (int k = 0; k < r; ++k) {
            t -= static_cast<double>(Ujj(k, r)) * static_cast<double>(Ujj(k, c));
          }
          Ujj(r, c) = static_cast<Scalar>(t * id);
        }
        for (int c = 0; c < r; ++c) Ujj(r, c) = Scalar(0);
      }
    }
    return true;
  }

  void Solve(const double* rhs, double* x) const {
    std::memcpy(x, rhs, sizeof(double) * 6 * N);
    // Forward: U^T y = rhs
    for (int j = 0; j < N; ++j) {
      double* xj = x + 6 * j;
      for (int i = col_top[j]; i < j; ++i) {
        const Mat6& Uij = Block(i, j);
        const double* xi = x + 6 * i;
#if THEIA_FAST_BA_ARM64_NEON
        SubMatTransVec6_Compact_Neon<Scalar>(xj, Uij.data(), xi);
#else
        for (int c = 0; c < 6; ++c) {
          double acc = 0.0;
          for (int r = 0; r < 6; ++r) acc += static_cast<double>(Uij(r, c)) * xi[r];
          xj[c] -= acc;
        }
#endif
      }
      const Mat6& Ujj = Block(j, j);
      for (int r = 0; r < 6; ++r) {
        double s = xj[r];
        for (int k = 0; k < r; ++k) s -= static_cast<double>(Ujj(k, r)) * xj[k];
        xj[r] = s / static_cast<double>(Ujj(r, r));
      }
    }
    // Backward: U x = y
    for (int i = N - 1; i >= 0; --i) {
      double* xi = x + 6 * i;
      const Mat6& Uii = Block(i, i);
      for (int r = 5; r >= 0; --r) {
        double s = xi[r];
        for (int c = r + 1; c < 6; ++c) s -= static_cast<double>(Uii(r, c)) * xi[c];
        xi[r] = s / static_cast<double>(Uii(r, r));
      }
      for (int k = col_top[i]; k < i; ++k) {
        const Mat6& Uki = Block(k, i);
        double* xk = x + 6 * k;
#if THEIA_FAST_BA_ARM64_NEON
        SubMatVec6_Compact_Neon<Scalar>(xk, Uki.data(), xi);
#else
        for (int r = 0; r < 6; ++r) {
          double acc = 0.0;
          for (int c = 0; c < 6; ++c) acc += static_cast<double>(Uki(r, c)) * xi[c];
          xk[r] -= acc;
        }
#endif
      }
    }
  }
};

// ============================================================================
// Mode A: Per-Camera Fused Variable-Intrinsics Schur (BAL 9-DOF, internet SfM,
// mixed camera models). Each free camera i has block size D_i = 6 + m_i.
// Tiers:
//   1. kDense (P_dim <= 1024): parallel track Schur -> Eigen::LLT
//   2. kBlockSparse (N <= 1000, uniform D in [7..12]): BlockSparseCholesky<S,D>
//   3. kIterativePcg (N > 1000 / dense hub / mixed D): Matrix-Free Parallel
//      Block-(D_i x D_i) Schur-Jacobi PCG.
// ============================================================================
enum class PerCamTier { kDense = 0, kBlockSparse = 1, kIterativePcg = 2 };

// Type-erased wrapper around BlockSparseCholesky<Scalar, B> for B in [7..12].
template <typename Scalar>
class FixedBscDispatch {
 public:
  void Analyze(const int B, const int N,
               const std::vector<std::pair<int, int>>& edges) {
    B_ = B;
    switch (B) {
      case 7: b7_.AnalyzePattern(N, edges); break;
      case 8: b8_.AnalyzePattern(N, edges); break;
      case 9: b9_.AnalyzePattern(N, edges); break;
      case 10: b10_.AnalyzePattern(N, edges); break;
      case 11: b11_.AnalyzePattern(N, edges); break;
      case 12: b12_.AnalyzePattern(N, edges); break;
      default: B_ = 0; break;
    }
  }
  int NumNonZeroBlocks() const {
    switch (B_) {
      case 7: return b7_.NumNonZeroBlocks();
      case 8: return b8_.NumNonZeroBlocks();
      case 9: return b9_.NumNonZeroBlocks();
      case 10: return b10_.NumNonZeroBlocks();
      case 11: return b11_.NumNonZeroBlocks();
      case 12: return b12_.NumNonZeroBlocks();
      default: return 0;
    }
  }
  void ZeroValues() {
    switch (B_) {
      case 7: b7_.ZeroValues(); break;
      case 8: b8_.ZeroValues(); break;
      case 9: b9_.ZeroValues(); break;
      case 10: b10_.ZeroValues(); break;
      case 11: b11_.ZeroValues(); break;
      case 12: b12_.ZeroValues(); break;
      default: break;
    }
  }
  void AddBlockRaw(const int r, const int c, const Scalar* row_major_blk) {
    switch (B_) {
      case 7: b7_.AddBlock(r, c, Eigen::Map<const Eigen::Matrix<Scalar, 7, 7, Eigen::RowMajor>>(row_major_blk)); break;
      case 8: b8_.AddBlock(r, c, Eigen::Map<const Eigen::Matrix<Scalar, 8, 8, Eigen::RowMajor>>(row_major_blk)); break;
      case 9: b9_.AddBlock(r, c, Eigen::Map<const Eigen::Matrix<Scalar, 9, 9, Eigen::RowMajor>>(row_major_blk)); break;
      case 10: b10_.AddBlock(r, c, Eigen::Map<const Eigen::Matrix<Scalar, 10, 10, Eigen::RowMajor>>(row_major_blk)); break;
      case 11: b11_.AddBlock(r, c, Eigen::Map<const Eigen::Matrix<Scalar, 11, 11, Eigen::RowMajor>>(row_major_blk)); break;
      case 12: b12_.AddBlock(r, c, Eigen::Map<const Eigen::Matrix<Scalar, 12, 12, Eigen::RowMajor>>(row_major_blk)); break;
      default: break;
    }
  }
  void AddDiagRaw(const int i, const Scalar* row_major_blk) {
    switch (B_) {
      case 7: b7_.AddDiagonalBlock(i, Eigen::Map<const Eigen::Matrix<Scalar, 7, 7, Eigen::RowMajor>>(row_major_blk)); break;
      case 8: b8_.AddDiagonalBlock(i, Eigen::Map<const Eigen::Matrix<Scalar, 8, 8, Eigen::RowMajor>>(row_major_blk)); break;
      case 9: b9_.AddDiagonalBlock(i, Eigen::Map<const Eigen::Matrix<Scalar, 9, 9, Eigen::RowMajor>>(row_major_blk)); break;
      case 10: b10_.AddDiagonalBlock(i, Eigen::Map<const Eigen::Matrix<Scalar, 10, 10, Eigen::RowMajor>>(row_major_blk)); break;
      case 11: b11_.AddDiagonalBlock(i, Eigen::Map<const Eigen::Matrix<Scalar, 11, 11, Eigen::RowMajor>>(row_major_blk)); break;
      case 12: b12_.AddDiagonalBlock(i, Eigen::Map<const Eigen::Matrix<Scalar, 12, 12, Eigen::RowMajor>>(row_major_blk)); break;
      default: break;
    }
  }
  bool Factorize(const int num_threads = 1) {
    switch (B_) {
      case 7: return b7_.Factorize(num_threads);
      case 8: return b8_.Factorize(num_threads);
      case 9: return b9_.Factorize(num_threads);
      case 10: return b10_.Factorize(num_threads);
      case 11: return b11_.Factorize(num_threads);
      case 12: return b12_.Factorize(num_threads);
      default: return false;
    }
  }
  void Solve(const double* b, double* x) const {
    switch (B_) {
      case 7: b7_.Solve(b, x); break;
      case 8: b8_.Solve(b, x); break;
      case 9: b9_.Solve(b, x); break;
      case 10: b10_.Solve(b, x); break;
      case 11: b11_.Solve(b, x); break;
      case 12: b12_.Solve(b, x); break;
      default: break;
    }
  }

 private:
  int B_ = 0;
  theia::opt::BlockSparseCholesky<Scalar, 7> b7_;
  theia::opt::BlockSparseCholesky<Scalar, 8> b8_;
  theia::opt::BlockSparseCholesky<Scalar, 9> b9_;
  theia::opt::BlockSparseCholesky<Scalar, 10> b10_;
  theia::opt::BlockSparseCholesky<Scalar, 11> b11_;
  theia::opt::BlockSparseCholesky<Scalar, 12> b12_;
};

template <typename SchurScalar>
void RunPerCameraFusedLM(VarProblem& P,
                         const BundleAdjustmentOptions& opts,
                         const double setup_time_s,
                         BundleAdjustmentSummary* summary) {
  Timer solve_timer;
  const int N = P.num_free_cams;
  const int T = P.num_var_tracks;
  const int num_threads = std::max(1, opts.num_threads);
  const bool fix_pos = opts.constant_camera_position;
  const bool fix_ori = opts.constant_camera_orientation;
  const LossFunctionType loss_type = opts.loss_function_type;
  const double loss_w = opts.robust_loss_width;
  const double depth_loss_w = opts.robust_loss_width_depth_prior;
  const double pt_loss_w = opts.robust_loss_width_point_prior;

  // Per-camera block sizes D_i = 6 + num_active_k(i) and offsets.
  std::vector<int> cam_dim(N, 6);
  std::vector<int> cam_off(N + 1, 0);
  int uniform_D = (N > 0) ? (6 + P.groups[P.cams[0].group_idx].num_active) : 0;
  bool all_same_D = (N > 0);
  for (int i = 0; i < N; ++i) {
    const int d = 6 + P.groups[P.cams[i].group_idx].num_active;
    cam_dim[i] = d;
    cam_off[i + 1] = cam_off[i] + d;
    if (d != uniform_D) all_same_D = false;
  }
  const int P_dim = cam_off[N];

  // Compact per-observation active JK storage offsets.
  std::vector<int32_t> obs_jk_off(P.num_obs + 1, 0);
  for (int o = 0; o < P.num_obs; ++o) {
    const int cid = P.obs_cam[o];
    const int mk = (cid < N) ? P.groups[P.cams[cid].group_idx].num_active : 0;
    obs_jk_off[o + 1] = obs_jk_off[o] + 2 * mk;
  }
  std::vector<float> obs_jk(obs_jk_off[P.num_obs], 0.0f);
  std::vector<CachedVarObsJ> obs_j(P.num_obs);

  // Select tier.
  const bool explicit_iter =
      (opts.linear_solver_type == theia::opt::ITERATIVE_SCHUR);
  PerCamTier tier = PerCamTier::kIterativePcg;
  if (!explicit_iter && P_dim <= 1024) {
    tier = PerCamTier::kDense;
  } else if (!explicit_iter && N <= 1000 && all_same_D && uniform_D >= 7 &&
             uniform_D <= 12) {
    tier = PerCamTier::kBlockSparse;
  }

  FixedBscDispatch<SchurScalar> bsc;
  if (tier == PerCamTier::kBlockSparse) {
    std::vector<std::pair<int, int>> edges;
    for (int t = 0; t < T; ++t) {
      const int oa = P.track_obs_off[t], ob = P.track_obs_off[t + 1];
      for (int i = oa; i < ob && P.obs_cam[i] < N; ++i) {
        const int ci = P.obs_cam[i];
        for (int j = i + 1; j < ob && P.obs_cam[j] < N; ++j) {
          edges.emplace_back(ci, P.obs_cam[j]);
        }
      }
    }
    for (const auto& e : P.rel_edges) {
      if (e.cam_i < N && e.cam_j < N && e.cam_i != e.cam_j) {
        edges.emplace_back(std::min(e.cam_i, e.cam_j),
                           std::max(e.cam_i, e.cam_j));
      }
    }
    std::sort(edges.begin(), edges.end());
    edges.erase(std::unique(edges.begin(), edges.end()), edges.end());
    bsc.Analyze(uniform_D, N, edges);
    if (bsc.NumNonZeroBlocks() > 45000) {
      tier = PerCamTier::kIterativePcg;
    }
  }

  // Diagonal block offsets (each camera i has D_i * D_i scalars).
  std::vector<int> diag_off(N + 1, 0);
  for (int i = 0; i < N; ++i) diag_off[i + 1] = diag_off[i] + cam_dim[i] * cam_dim[i];
  const int diag_total = diag_off[N];

  const int n_chunks = (T > 0) ? NumParallelChunks(num_threads, T, 512) : 1;
  std::vector<int> t_beg(n_chunks + 1, 0);
  for (int ch = 0; ch <= n_chunks; ++ch) {
    t_beg[ch] = static_cast<int>(static_cast<int64_t>(T) * ch / n_chunks);
  }

  // Per-chunk accumulators depending on tier.
  struct DenseChunk {
    std::vector<double> g;
    std::vector<SchurScalar> S;  // P_dim * P_dim row-major
  };
  struct SparseChunk {
    std::vector<double> g;
    std::vector<SchurScalar> diag;
    std::unordered_map<uint64_t, int> off_map;
    std::vector<uint64_t> off_keys;
    std::vector<SchurScalar> off_vals;
    int B = 0;
    void Reset(const int p_dim, const int d_tot, const int blk_d) {
      B = blk_d;
      g.assign(p_dim, 0.0);
      diag.assign(d_tot, SchurScalar(0));
      off_map.clear();
      off_keys.clear();
      off_vals.clear();
    }
    SchurScalar* GetOff(const int ca, const int cb) {
      const uint64_t key =
          (static_cast<uint64_t>(ca) << 32) | static_cast<uint32_t>(cb);
      auto it = off_map.find(key);
      if (it != off_map.end()) {
        return off_vals.data() + static_cast<size_t>(it->second) * B * B;
      }
      const int idx = static_cast<int>(off_keys.size());
      off_map.emplace(key, idx);
      off_keys.push_back(key);
      off_vals.resize(static_cast<size_t>(idx + 1) * B * B, SchurScalar(0));
      return off_vals.data() + static_cast<size_t>(idx) * B * B;
    }
  };
  struct DiagChunk {
    std::vector<double> g;
    std::vector<SchurScalar> bcc_diag;
    std::vector<SchurScalar> s_diag;
  };

  std::vector<DenseChunk> dense_chunks;
  std::vector<SparseChunk> sparse_chunks;
  std::vector<DiagChunk> diag_chunks;
  if (tier == PerCamTier::kDense) {
    dense_chunks.resize(n_chunks);
    for (int ch = 0; ch < n_chunks; ++ch) {
      dense_chunks[ch].g.resize(P_dim);
      dense_chunks[ch].S.resize(static_cast<size_t>(P_dim) * P_dim);
    }
  } else if (tier == PerCamTier::kBlockSparse) {
    sparse_chunks.resize(n_chunks);
  } else {
    diag_chunks.resize(n_chunks);
    for (int ch = 0; ch < n_chunks; ++ch) {
      diag_chunks[ch].g.resize(P_dim);
      diag_chunks[ch].bcc_diag.resize(diag_total);
      diag_chunks[ch].s_diag.resize(diag_total);
    }
  }

  Eigen::Matrix<SchurScalar, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>
      S_dense;
  if (tier == PerCamTier::kDense) S_dense.resize(P_dim, P_dim);
  std::vector<SchurScalar> global_bcc_diag(diag_total, SchurScalar(0));
  std::vector<SchurScalar> global_s_diag(diag_total, SchurScalar(0));
  std::vector<std::tuple<int, int, Eigen::Matrix<double, 6, 6>>> pcg_rel_off;

  std::vector<double> Hpp_inv_all(static_cast<size_t>(T) * 6, 0.0);
  std::vector<double> gp_all(static_cast<size_t>(T) * 3, 0.0);
  std::vector<double> pt_diag(static_cast<size_t>(T) * 3, 0.0);
  std::vector<double> g_vec(P_dim, 0.0);
  std::vector<double> dx_vec(P_dim, 0.0);
  std::vector<double> cam_diag(P_dim, 0.0);
  std::vector<double> raw_b_diag(P_dim, 0.0);
  std::vector<std::vector<double>> chunk_b_diag(n_chunks, std::vector<double>(P_dim, 0.0));
  std::vector<std::vector<double>> pcg_ty;
  if (tier == PerCamTier::kIterativePcg) {
    pcg_ty.assign(n_chunks, std::vector<double>(P_dim, 0.0));
  }

  std::vector<VarCamData> trial_cams(P.num_cams);
  std::vector<IntGroupData> trial_groups(P.num_groups);
  std::vector<double> trial_px(T), trial_py(T), trial_pz(T);

  int cur_invalid = 0;
  double cur_cost = EvaluateVarCost(P, opts, P.cams, P.groups, P.pt_x, P.pt_y,
                                    P.pt_z, num_threads, &cur_invalid);
  summary->initial_cost = cur_cost;

  double lambda = 1e-4;
  double nu = 2.0;

  for (int iter = 0; iter < opts.max_num_iterations; ++iter) {
    if (solve_timer.ElapsedTimeInSeconds() > opts.max_solver_time_in_seconds) {
      break;
    }
    summary->num_iterations = iter + 1;

    std::fill(g_vec.begin(), g_vec.end(), 0.0);
    std::fill(raw_b_diag.begin(), raw_b_diag.end(), 0.0);
    if (tier == PerCamTier::kDense) {
      S_dense.setZero();
    } else if (tier == PerCamTier::kBlockSparse) {
      bsc.ZeroValues();
      std::fill(global_bcc_diag.begin(), global_bcc_diag.end(), SchurScalar(0));
    } else {
      std::fill(global_bcc_diag.begin(), global_bcc_diag.end(), SchurScalar(0));
      std::fill(global_s_diag.begin(), global_s_diag.end(), SchurScalar(0));
      pcg_rel_off.clear();
    }

    // 1. Unary priors & relative SE3 edges
    auto add_diag_6x6 = [&](const int i, const Eigen::Matrix<double, 6, 6>& H) {
      for (int a = 0; a < 6; ++a) raw_b_diag[cam_off[i] + a] += H(a, a);
      if (tier == PerCamTier::kDense) {
        const int off = cam_off[i];
        for (int a = 0; a < 6; ++a)
          for (int b = 0; b < 6; ++b)
            S_dense(off + a, off + b) += static_cast<SchurScalar>(H(a, b));
      } else {
        const int D = cam_dim[i];
        SchurScalar* dst = global_bcc_diag.data() + diag_off[i];
        for (int a = 0; a < 6; ++a)
          for (int b = 0; b < 6; ++b)
            dst[a * D + b] += static_cast<SchurScalar>(H(a, b));
      }
    };
    auto add_off_6x6 = [&](const int a, const int b,
                           const Eigen::Matrix<double, 6, 6>& Hab) {
      if (tier == PerCamTier::kDense) {
        const int oa = cam_off[a], ob = cam_off[b];
        for (int r = 0; r < 6; ++r)
          for (int c = 0; c < 6; ++c)
            S_dense(oa + r, ob + c) += static_cast<SchurScalar>(Hab(r, c));
      } else if (tier == PerCamTier::kBlockSparse) {
        std::vector<SchurScalar> blk(uniform_D * uniform_D, SchurScalar(0));
        for (int r = 0; r < 6; ++r)
          for (int c = 0; c < 6; ++c)
            blk[r * uniform_D + c] = static_cast<SchurScalar>(Hab(r, c));
        bsc.AddBlockRaw(a, b, blk.data());
      } else {
        pcg_rel_off.emplace_back(a, b, Hab);
      }
    };
    AccumulatePriorsAndRelEdges(P, opts, fix_pos, fix_ori, g_vec, cam_off,
                                add_diag_6x6, add_off_6x6);

    // 2. Constant-track observations
    for (const auto& co : P.const_obs) {
      if (co.cam_idx >= N) continue;
      const VarCamData& cam = P.cams[co.cam_idx];
      const IntGroupData& grp = P.groups[cam.group_idx];
      const int D = cam_dim[co.cam_idx];
      const int mk = grp.num_active;
      const double dx = co.X - cam.c[0], dy = co.Y - cam.c[1], dz = co.Z - cam.c[2];
      const double qx = cam.R[0] * dx + cam.R[1] * dy + cam.R[2] * dz;
      const double qy = cam.R[3] * dx + cam.R[4] * dy + cam.R[5] * dz;
      const double qz = cam.R[6] * dx + cam.R[7] * dy + cam.R[8] * dz;
      double u_pred = 0.0, v_pred = 0.0;
      double Jq[6], JK[2 * kMaxIntrinsics];
      if (!ProjectCameraWithJK(grp.model_type, grp.K, qx, qy, qz,
                               &u_pred, &v_pred, Jq, JK)) {
        continue;
      }
      const double ex = u_pred - co.u, ey = v_pred - co.v;
      double r0 = co.si00 * ex + co.si01 * ey;
      double r1 = co.si10 * ex + co.si11 * ey;
      const double w = EvaluateLoss(loss_type, loss_w, r0 * r0 + r1 * r1).sqrt_weight;
      r0 *= w; r1 *= w;
      const double j00 = (co.si00 * Jq[0] + co.si01 * Jq[3]) * w;
      const double j01 = (co.si00 * Jq[1] + co.si01 * Jq[4]) * w;
      const double j02 = (co.si00 * Jq[2] + co.si01 * Jq[5]) * w;
      const double j10 = (co.si10 * Jq[0] + co.si11 * Jq[3]) * w;
      const double j11 = (co.si10 * Jq[1] + co.si11 * Jq[4]) * w;
      const double j12 = (co.si10 * Jq[2] + co.si11 * Jq[5]) * w;
      const double* R = cam.R;
      double jc0[kMaxCamDof] = {0}, jc1[kMaxCamDof] = {0};
      if (!fix_pos) {
        jc0[0] = -(j00 * R[0] + j01 * R[3] + j02 * R[6]);
        jc0[1] = -(j00 * R[1] + j01 * R[4] + j02 * R[7]);
        jc0[2] = -(j00 * R[2] + j01 * R[5] + j02 * R[8]);
        jc1[0] = -(j10 * R[0] + j11 * R[3] + j12 * R[6]);
        jc1[1] = -(j10 * R[1] + j11 * R[4] + j12 * R[7]);
        jc1[2] = -(j10 * R[2] + j11 * R[5] + j12 * R[8]);
      }
      if (!fix_ori) {
        jc0[3] = -j01 * qz + j02 * qy;
        jc0[4] =  j00 * qz - j02 * qx;
        jc0[5] = -j00 * qy + j01 * qx;
        jc1[3] = -j11 * qz + j12 * qy;
        jc1[4] =  j10 * qz - j12 * qx;
        jc1[5] = -j10 * qy + j11 * qx;
      }
      for (int l = 0; l < mk; ++l) {
        const int ki = grp.active_idx[l];
        jc0[6 + l] = (co.si00 * JK[ki] + co.si01 * JK[kMaxIntrinsics + ki]) * w;
        jc1[6 + l] = (co.si10 * JK[ki] + co.si11 * JK[kMaxIntrinsics + ki]) * w;
      }
      double* gc = g_vec.data() + cam_off[co.cam_idx];
      for (int a = 0; a < D; ++a) {
        gc[a] -= jc0[a] * r0 + jc1[a] * r1;
        raw_b_diag[cam_off[co.cam_idx] + a] += jc0[a] * jc0[a] + jc1[a] * jc1[a];
      }
      if (tier == PerCamTier::kDense) {
        const int off = cam_off[co.cam_idx];
        for (int a = 0; a < D; ++a)
          for (int b = a; b < D; ++b)
            S_dense(off + a, off + b) +=
                static_cast<SchurScalar>(jc0[a] * jc0[b] + jc1[a] * jc1[b]);
      } else {
        SchurScalar* dst = global_bcc_diag.data() + diag_off[co.cam_idx];
        for (int a = 0; a < D; ++a)
          for (int b = 0; b < D; ++b)
            dst[a * D + b] +=
                static_cast<SchurScalar>(jc0[a] * jc0[b] + jc1[a] * jc1[b]);
      }
      if (co.depth_sqrt_info > 0.0) {
        double jdc[6], rdw;
        ConstDepthPoseRow(co, opts, R, qx, qy, qz, fix_pos, fix_ori, jdc, &rdw);
        for (int a = 0; a < 6; ++a) {
          gc[a] -= jdc[a] * rdw;
          raw_b_diag[cam_off[co.cam_idx] + a] += jdc[a] * jdc[a];
        }
        if (tier == PerCamTier::kDense) {
          const int off = cam_off[co.cam_idx];
          for (int a = 0; a < 6; ++a)
            for (int b = a; b < 6; ++b)
              S_dense(off + a, off + b) +=
                  static_cast<SchurScalar>(jdc[a] * jdc[b]);
        } else {
          SchurScalar* dst = global_bcc_diag.data() + diag_off[co.cam_idx];
          for (int a = 0; a < 6; ++a)
            for (int b = 0; b < 6; ++b)
              dst[a * D + b] += static_cast<SchurScalar>(jdc[a] * jdc[b]);
        }
      }
    }

    // 3. Parallel Fused Projection + Analytic Jacobians + Point Schur
    if (T > 0) {
#ifdef THEIA_SIMD_MATH
      // The intrinsics have changed since the last accepted step.
      std::unique_ptr<VarProjector> projector;
      if (UseKernels()) {
        projector = std::make_unique<VarProjector>(P, P.cams, P.groups);
      }
#endif
      ParallelForChunks(
          n_chunks, n_chunks, 1,
          [&](const int ch_begin, const int ch_end, const int) {
            std::vector<int> cams_t;
            std::vector<int> dims_t;
            std::vector<double> Et_buf;  // 3 * D per obs (row-major 3 x D)
            std::vector<double> W_buf;   // D * 3 per obs (row-major D x 3)
            cams_t.reserve(64);
            dims_t.reserve(64);
            Et_buf.reserve(64 * 3 * kMaxCamDof);
            W_buf.reserve(64 * 3 * kMaxCamDof);

            for (int ch = ch_begin; ch < ch_end; ++ch) {
              std::fill(chunk_b_diag[ch].begin(), chunk_b_diag[ch].end(), 0.0);
              if (tier == PerCamTier::kDense) {
                std::fill(dense_chunks[ch].g.begin(), dense_chunks[ch].g.end(), 0.0);
                std::fill(dense_chunks[ch].S.begin(), dense_chunks[ch].S.end(), SchurScalar(0));
              } else if (tier == PerCamTier::kBlockSparse) {
                sparse_chunks[ch].Reset(P_dim, diag_total, uniform_D);
              } else {
                std::fill(diag_chunks[ch].g.begin(), diag_chunks[ch].g.end(), 0.0);
                std::fill(diag_chunks[ch].bcc_diag.begin(), diag_chunks[ch].bcc_diag.end(), SchurScalar(0));
                std::fill(diag_chunks[ch].s_diag.begin(), diag_chunks[ch].s_diag.end(), SchurScalar(0));
              }

              double* chunk_g = (tier == PerCamTier::kDense)
                                    ? dense_chunks[ch].g.data()
                                    : (tier == PerCamTier::kBlockSparse
                                           ? sparse_chunks[ch].g.data()
                                           : diag_chunks[ch].g.data());

#ifdef THEIA_SIMD_MATH
              if (projector) {
                using Block = VarBlockRef<SchurScalar>;
                const auto camera_block = [&](const int cid) -> Block {
                  if (tier == PerCamTier::kDense) {
                    const size_t off = cam_off[cid];
                    return {dense_chunks[ch].S.data() + off * P_dim + off,
                            P_dim};
                  }
                  return {(tier == PerCamTier::kBlockSparse
                               ? sparse_chunks[ch].diag.data()
                               : diag_chunks[ch].bcc_diag.data()) +
                              diag_off[cid],
                          cam_dim[cid]};
                };
                const auto schur_block = [&](const int ca,
                                             const int cb) -> Block {
                  if (tier == PerCamTier::kDense) {
                    return {dense_chunks[ch].S.data() +
                                static_cast<size_t>(cam_off[ca]) * P_dim +
                                cam_off[cb],
                            P_dim};
                  }
                  if (tier == PerCamTier::kIterativePcg) {
                    return {diag_chunks[ch].s_diag.data() + diag_off[ca],
                            cam_dim[ca]};
                  }
                  return {ca == cb
                              ? sparse_chunks[ch].diag.data() + diag_off[ca]
                              : sparse_chunks[ch].GetOff(ca, cb),
                          cam_dim[cb]};
                };
                AccumulatePerCamChunk_Avx2<SchurScalar>(
                    *projector, opts, lambda, t_beg[ch], t_beg[ch + 1],
                    cam_dim, cam_off, obs_jk_off,
                    tier == PerCamTier::kIterativePcg, camera_block,
                    schur_block, chunk_g, chunk_b_diag[ch].data(), &obs_j,
                    &obs_jk, &Hpp_inv_all, &gp_all, &pt_diag);
                continue;
              }
#endif

              for (int t = t_beg[ch]; t < t_beg[ch + 1]; ++t) {
                const double X = P.pt_x[t], Y = P.pt_y[t], Z = P.pt_z[t];
                const int oa = P.track_obs_off[t];
                const int ob = P.track_obs_off[t + 1];
                double Hpp[6] = {0, 0, 0, 0, 0, 0};
                double gp[3] = {0, 0, 0};

                cams_t.clear();
                dims_t.clear();
                Et_buf.clear();

                for (int o = oa; o < ob; ++o) {
                  const int cid = P.obs_cam[o];
                  const VarCamData& cam = P.cams[cid];
                  const IntGroupData& grp = P.groups[cam.group_idx];
                  const double dx = X - cam.c[0], dy = Y - cam.c[1], dz = Z - cam.c[2];
                  const double qx = cam.R[0] * dx + cam.R[1] * dy + cam.R[2] * dz;
                  const double qy = cam.R[3] * dx + cam.R[4] * dy + cam.R[5] * dz;
                  const double qz = cam.R[6] * dx + cam.R[7] * dy + cam.R[8] * dz;

                  double u_pred = 0.0, v_pred = 0.0;
                  double Jq[6], JK[2 * kMaxIntrinsics];
                  if (!ProjectCameraWithJK(grp.model_type, grp.K, qx, qy, qz,
                                           &u_pred, &v_pred, Jq, JK)) {
                    obs_j[o] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
                    continue;
                  }

                  const double ex = u_pred - P.obs_u[o];
                  const double ey = v_pred - P.obs_v[o];
                  double si00 = 1.0, si01 = 0.0, si10 = 0.0, si11 = 1.0;
                  if (!P.all_identity_cov) {
                    const double* si = P.obs_si.data() + 4 * o;
                    si00 = si[0]; si01 = si[1]; si10 = si[2]; si11 = si[3];
                  }
                  double r0 = si00 * ex + si01 * ey;
                  double r1 = si10 * ex + si11 * ey;
                  const double w =
                      EvaluateLoss(loss_type, loss_w, r0 * r0 + r1 * r1).sqrt_weight;
                  r0 *= w; r1 *= w;

                  const double j00 = (si00 * Jq[0] + si01 * Jq[3]) * w;
                  const double j01 = (si00 * Jq[1] + si01 * Jq[4]) * w;
                  const double j02 = (si00 * Jq[2] + si01 * Jq[5]) * w;
                  const double j10 = (si10 * Jq[0] + si11 * Jq[3]) * w;
                  const double j11 = (si10 * Jq[1] + si11 * Jq[4]) * w;
                  const double j12 = (si10 * Jq[2] + si11 * Jq[5]) * w;

                  float depth_w = 0.0f;
                  double rd = 0.0;
                  if (P.has_any_depth_prior && P.obs_depth_sqrt_info[o] > 0.0) {
                    const double dsi = P.obs_depth_sqrt_info[o];
                    const double raw_rd = dsi * (qz - P.obs_depth[o]);
                    const double wd =
                        EvaluateLoss(loss_type, depth_loss_w, raw_rd * raw_rd)
                            .sqrt_weight;
                    depth_w = static_cast<float>(wd * dsi);
                    rd = wd * raw_rd;
                  }

                  obs_j[o] = {static_cast<float>(j00), static_cast<float>(j01),
                              static_cast<float>(j02), static_cast<float>(j10),
                              static_cast<float>(j11), static_cast<float>(j12),
                              static_cast<float>(qx),  static_cast<float>(qy),
                              static_cast<float>(qz),  depth_w};

                  const double* R = cam.R;
                  const double jp00 = j00 * R[0] + j01 * R[3] + j02 * R[6];
                  const double jp01 = j00 * R[1] + j01 * R[4] + j02 * R[7];
                  const double jp02 = j00 * R[2] + j01 * R[5] + j02 * R[8];
                  const double jp10 = j10 * R[0] + j11 * R[3] + j12 * R[6];
                  const double jp11 = j10 * R[1] + j11 * R[4] + j12 * R[7];
                  const double jp12 = j10 * R[2] + j11 * R[5] + j12 * R[8];

                  Hpp[0] += jp00 * jp00 + jp10 * jp10;
                  Hpp[1] += jp00 * jp01 + jp10 * jp11;
                  Hpp[2] += jp00 * jp02 + jp10 * jp12;
                  Hpp[3] += jp01 * jp01 + jp11 * jp11;
                  Hpp[4] += jp01 * jp02 + jp11 * jp12;
                  Hpp[5] += jp02 * jp02 + jp12 * jp12;
                  gp[0] -= jp00 * r0 + jp10 * r1;
                  gp[1] -= jp01 * r0 + jp11 * r1;
                  gp[2] -= jp02 * r0 + jp12 * r1;

                  if (depth_w != 0.0f) {
                    const double jdp0 = depth_w * R[6];
                    const double jdp1 = depth_w * R[7];
                    const double jdp2 = depth_w * R[8];
                    Hpp[0] += jdp0 * jdp0;
                    Hpp[1] += jdp0 * jdp1;
                    Hpp[2] += jdp0 * jdp2;
                    Hpp[3] += jdp1 * jdp1;
                    Hpp[4] += jdp1 * jdp2;
                    Hpp[5] += jdp2 * jdp2;
                    gp[0] -= jdp0 * rd;
                    gp[1] -= jdp1 * rd;
                    gp[2] -= jdp2 * rd;
                  }

                  if (cid >= N) continue;

                  const int D = cam_dim[cid];
                  const int mk = grp.num_active;
                  double jc0[kMaxCamDof] = {0}, jc1[kMaxCamDof] = {0};
                  if (!fix_pos) {
                    jc0[0] = -jp00; jc0[1] = -jp01; jc0[2] = -jp02;
                    jc1[0] = -jp10; jc1[1] = -jp11; jc1[2] = -jp12;
                  }
                  if (!fix_ori) {
                    jc0[3] = -j01 * qz + j02 * qy;
                    jc0[4] =  j00 * qz - j02 * qx;
                    jc0[5] = -j00 * qy + j01 * qx;
                    jc1[3] = -j11 * qz + j12 * qy;
                    jc1[4] =  j10 * qz - j12 * qx;
                    jc1[5] = -j10 * qy + j11 * qx;
                  }
                  float* jk_dst = obs_jk.data() + obs_jk_off[o];
                  for (int l = 0; l < mk; ++l) {
                    const int ki = grp.active_idx[l];
                    const double v0 = (si00 * JK[ki] + si01 * JK[kMaxIntrinsics + ki]) * w;
                    const double v1 = (si10 * JK[ki] + si11 * JK[kMaxIntrinsics + ki]) * w;
                    jc0[6 + l] = v0;
                    jc1[6 + l] = v1;
                    jk_dst[l] = static_cast<float>(v0);
                    jk_dst[mk + l] = static_cast<float>(v1);
                  }

                  // Accumulate g_cam and B_cc diagonal block
                  double* gc = chunk_g + cam_off[cid];
                  double* bd = chunk_b_diag[ch].data() + cam_off[cid];
                  for (int a = 0; a < D; ++a) {
                    gc[a] -= jc0[a] * r0 + jc1[a] * r1;
                    bd[a] += jc0[a] * jc0[a] + jc1[a] * jc1[a];
                  }

                  double jdc[6] = {0};
                  if (depth_w != 0.0f) {
                    if (!fix_pos) {
                      jdc[0] = -depth_w * R[6];
                      jdc[1] = -depth_w * R[7];
                      jdc[2] = -depth_w * R[8];
                    }
                    if (!fix_ori) {
                      jdc[3] = depth_w * qy;
                      jdc[4] = -depth_w * qx;
                      jdc[5] = 0.0;
                    }
                    for (int a = 0; a < 6; ++a) {
                      gc[a] -= jdc[a] * rd;
                      bd[a] += jdc[a] * jdc[a];
                    }
                  }

                  if (tier == PerCamTier::kDense) {
                    const int off = cam_off[cid];
                    SchurScalar* S_mat = dense_chunks[ch].S.data();
                    for (int a = 0; a < D; ++a) {
                      SchurScalar* row = S_mat + static_cast<size_t>(off + a) * P_dim + off;
                      for (int b = a; b < D; ++b) {
                        row[b] += static_cast<SchurScalar>(jc0[a] * jc0[b] + jc1[a] * jc1[b]);
                      }
                    }
                    if (depth_w != 0.0f) {
                      for (int a = 0; a < 6; ++a) {
                        SchurScalar* row = S_mat + static_cast<size_t>(off + a) * P_dim + off;
                        for (int b = a; b < 6; ++b)
                          row[b] += static_cast<SchurScalar>(jdc[a] * jdc[b]);
                      }
                    }
                  } else {
                    SchurScalar* Bii = (tier == PerCamTier::kBlockSparse)
                                           ? (sparse_chunks[ch].diag.data() + diag_off[cid])
                                           : (diag_chunks[ch].bcc_diag.data() + diag_off[cid]);
#if THEIA_FAST_BA_ARM64_NEON
                    AddOuter2xD_Full_Neon<SchurScalar>(Bii, jc0, jc1, D);
#else
                    for (int a = 0; a < D; ++a) {
                      SchurScalar* row = Bii + a * D;
                      for (int b = 0; b < D; ++b) {
                        row[b] += static_cast<SchurScalar>(jc0[a] * jc0[b] + jc1[a] * jc1[b]);
                      }
                    }
#endif
                    if (depth_w != 0.0f) {
                      for (int a = 0; a < 6; ++a) {
                        SchurScalar* row = Bii + a * D;
                        for (int b = 0; b < 6; ++b)
                          row[b] += static_cast<SchurScalar>(jdc[a] * jdc[b]);
                      }
                    }
                  }

                  // Append Et = Jp^T * Jc (3 x D)
                  cams_t.push_back(cid);
                  dims_t.push_back(D);
                  const size_t et_base = Et_buf.size();
                  Et_buf.resize(et_base + 3 * D);
                  double* Et = Et_buf.data() + et_base;
                  for (int a = 0; a < D; ++a) {
                    Et[0 * D + a] = jp00 * jc0[a] + jp10 * jc1[a];
                    Et[1 * D + a] = jp01 * jc0[a] + jp11 * jc1[a];
                    Et[2 * D + a] = jp02 * jc0[a] + jp12 * jc1[a];
                  }
                  if (depth_w != 0.0f) {
                    const double jdp0 = depth_w * R[6];
                    const double jdp1 = depth_w * R[7];
                    const double jdp2 = depth_w * R[8];
                    for (int a = 0; a < 6; ++a) {
                      Et[0 * D + a] += jdp0 * jdc[a];
                      Et[1 * D + a] += jdp1 * jdc[a];
                      Et[2 * D + a] += jdp2 * jdc[a];
                    }
                  }
                }

                // Optional 3D point prior
                if (P.has_any_point_prior && P.pt_has_prior[t]) {
                  const double* pr = P.pt_prior_xyz.data() + 3 * t;
                  const double* si = P.pt_prior_si.data() + 9 * t;
                  const double d0 = X - pr[0], d1 = Y - pr[1], d2 = Z - pr[2];
                  const double r0 = si[0] * d0 + si[3] * d1 + si[6] * d2;
                  const double r1 = si[1] * d0 + si[4] * d1 + si[7] * d2;
                  const double r2 = si[2] * d0 + si[5] * d1 + si[8] * d2;
                  const double w =
                      pt_loss_w > 0.0
                          ? EvaluateLoss(loss_type, pt_loss_w, r0 * r0 + r1 * r1 + r2 * r2).sqrt_weight
                          : 1.0;
                  const double w2 = w * w;
                  Hpp[0] += w2 * (si[0] * si[0] + si[1] * si[1] + si[2] * si[2]);
                  Hpp[1] += w2 * (si[0] * si[3] + si[1] * si[4] + si[2] * si[5]);
                  Hpp[2] += w2 * (si[0] * si[6] + si[1] * si[7] + si[2] * si[8]);
                  Hpp[3] += w2 * (si[3] * si[3] + si[4] * si[4] + si[5] * si[5]);
                  Hpp[4] += w2 * (si[3] * si[6] + si[4] * si[7] + si[5] * si[8]);
                  Hpp[5] += w2 * (si[6] * si[6] + si[7] * si[7] + si[8] * si[8]);
                  gp[0] -= w2 * (si[0] * r0 + si[1] * r1 + si[2] * r2);
                  gp[1] -= w2 * (si[3] * r0 + si[4] * r1 + si[5] * r2);
                  gp[2] -= w2 * (si[6] * r0 + si[7] * r1 + si[8] * r2);
                }

                const double dp0 = std::max(Hpp[0], 1e-6);
                const double dp1 = std::max(Hpp[3], 1e-6);
                const double dp2 = std::max(Hpp[5], 1e-6);
                pt_diag[3 * t + 0] = dp0;
                pt_diag[3 * t + 1] = dp1;
                pt_diag[3 * t + 2] = dp2;
                Hpp[0] += lambda * dp0 + 1e-9;
                Hpp[3] += lambda * dp1 + 1e-9;
                Hpp[5] += lambda * dp2 + 1e-9;

                double Hinv[6];
                if (!InvSym3x3(Hpp, Hinv)) {
                  std::memset(Hpp_inv_all.data() + 6 * t, 0, sizeof(double) * 6);
                  gp_all[3 * t + 0] = gp_all[3 * t + 1] = gp_all[3 * t + 2] = 0.0;
                  continue;
                }
                std::memcpy(Hpp_inv_all.data() + 6 * t, Hinv, sizeof(double) * 6);
                gp_all[3 * t + 0] = gp[0];
                gp_all[3 * t + 1] = gp[1];
                gp_all[3 * t + 2] = gp[2];

                const int nf = static_cast<int>(cams_t.size());
                // Compute W_a = E_a * Hpp_inv (D_a x 3) and g_cam -= W_a * gp
                W_buf.resize(Et_buf.size());
                std::vector<size_t> et_offs(nf, 0);
                size_t cur_off = 0;
                for (int a = 0; a < nf; ++a) {
                  et_offs[a] = cur_off;
                  const int Da = dims_t[a];
                  const double* Eta = Et_buf.data() + cur_off;
                  double* Wa = W_buf.data() + cur_off;
                  double* gc = chunk_g + cam_off[cams_t[a]];
                  for (int r = 0; r < Da; ++r) {
                    const double e0 = Eta[0 * Da + r];
                    const double e1 = Eta[1 * Da + r];
                    const double e2 = Eta[2 * Da + r];
                    const double w0 = e0 * Hinv[0] + e1 * Hinv[1] + e2 * Hinv[2];
                    const double w1 = e0 * Hinv[1] + e1 * Hinv[3] + e2 * Hinv[4];
                    const double w2 = e0 * Hinv[2] + e1 * Hinv[4] + e2 * Hinv[5];
                    Wa[3 * r + 0] = w0;
                    Wa[3 * r + 1] = w1;
                    Wa[3 * r + 2] = w2;
                    gc[r] -= w0 * gp[0] + w1 * gp[1] + w2 * gp[2];
                  }
                  cur_off += 3 * Da;
                }

                // Subtract Schur outer product S(ca, cb) -= W_a * Et_b
                for (int a = 0; a < nf; ++a) {
                  const int ca = cams_t[a];
                  const int Da = dims_t[a];
                  const double* Wa = W_buf.data() + et_offs[a];
                  if (tier == PerCamTier::kIterativePcg) {
                    const double* Eta = Et_buf.data() + et_offs[a];
                    SchurScalar* Sii = diag_chunks[ch].s_diag.data() + diag_off[ca];
#if THEIA_FAST_BA_ARM64_NEON
                    SubMatDx3_Full_Neon<SchurScalar>(Sii, Wa, Eta, Da, Da);
#else
                    for (int r = 0; r < Da; ++r) {
                      const double w0 = Wa[3 * r], w1 = Wa[3 * r + 1], w2 = Wa[3 * r + 2];
                      SchurScalar* row = Sii + r * Da;
                      for (int c = 0; c < Da; ++c) {
                        row[c] -= static_cast<SchurScalar>(
                            w0 * Eta[c] + w1 * Eta[Da + c] + w2 * Eta[2 * Da + c]);
                      }
                    }
#endif
                    continue;
                  }
                  for (int b = a; b < nf; ++b) {
                    const int cb = cams_t[b];
                    const int Db = dims_t[b];
                    const double* Etb = Et_buf.data() + et_offs[b];
                    if (tier == PerCamTier::kDense) {
                      const int oa_g = cam_off[ca], ob_g = cam_off[cb];
                      SchurScalar* S_mat = dense_chunks[ch].S.data();
#if THEIA_FAST_BA_ARM64_NEON
                      SubMatDx3_Upper_Neon<SchurScalar>(S_mat, P_dim, oa_g, ob_g,
                                                        Wa, Etb, Da, Db,
                                                        ca == cb);
#else
                      for (int r = 0; r < Da; ++r) {
                        const double w0 = Wa[3 * r], w1 = Wa[3 * r + 1], w2 = Wa[3 * r + 2];
                        SchurScalar* row =
                            S_mat + static_cast<size_t>(oa_g + r) * P_dim + ob_g;
                        const int c0 = (ca == cb) ? r : 0;
                        for (int c = c0; c < Db; ++c) {
                          row[c] -= static_cast<SchurScalar>(
                              w0 * Etb[c] + w1 * Etb[Db + c] + w2 * Etb[2 * Db + c]);
                        }
                      }
#endif
                    } else {
                      SchurScalar* Sab = (ca == cb)
                                             ? (sparse_chunks[ch].diag.data() + diag_off[ca])
                                             : sparse_chunks[ch].GetOff(ca, cb);
#if THEIA_FAST_BA_ARM64_NEON
                      SubMatDx3_Full_Neon<SchurScalar>(Sab, Wa, Etb, Da, Db);
#else
                      for (int r = 0; r < Da; ++r) {
                        const double w0 = Wa[3 * r], w1 = Wa[3 * r + 1], w2 = Wa[3 * r + 2];
                        SchurScalar* row = Sab + r * Db;
                        for (int c = 0; c < Db; ++c) {
                          row[c] -= static_cast<SchurScalar>(
                              w0 * Etb[c] + w1 * Etb[Db + c] + w2 * Etb[2 * Db + c]);
                        }
                      }
#endif
                    }
                  }
                }
              }
            }
          });

      // Reduce chunks
      for (int ch = 0; ch < n_chunks; ++ch) {
        for (int i = 0; i < P_dim; ++i) raw_b_diag[i] += chunk_b_diag[ch][i];
      }
      if (tier == PerCamTier::kDense) {
        for (int ch = 0; ch < n_chunks; ++ch) {
          for (int i = 0; i < P_dim; ++i) g_vec[i] += dense_chunks[ch].g[i];
          const SchurScalar* src = dense_chunks[ch].S.data();
          SchurScalar* dst = S_dense.data();
          const size_t total = static_cast<size_t>(P_dim) * P_dim;
          for (size_t e = 0; e < total; ++e) dst[e] += src[e];
        }
      } else if (tier == PerCamTier::kBlockSparse) {
        for (int ch = 0; ch < n_chunks; ++ch) {
          const auto& sc = sparse_chunks[ch];
          for (int i = 0; i < P_dim; ++i) g_vec[i] += sc.g[i];
          for (int i = 0; i < diag_total; ++i) global_bcc_diag[i] += sc.diag[i];
          const int n_off = static_cast<int>(sc.off_keys.size());
          for (int k = 0; k < n_off; ++k) {
            const uint64_t key = sc.off_keys[k];
            const int ca = static_cast<int>(key >> 32);
            const int cb = static_cast<int>(key & 0xffffffffu);
            bsc.AddBlockRaw(ca, cb,
                            sc.off_vals.data() +
                                static_cast<size_t>(k) * uniform_D * uniform_D);
          }
        }
      } else {
        for (int ch = 0; ch < n_chunks; ++ch) {
          const auto& dc = diag_chunks[ch];
          for (int i = 0; i < P_dim; ++i) g_vec[i] += dc.g[i];
          for (int i = 0; i < diag_total; ++i) {
            global_bcc_diag[i] += dc.bcc_diag[i];
            global_s_diag[i] += dc.s_diag[i];
          }
        }
      }
    }

    // 4. LM diagonal damping + fixed DOF rows
    for (int i = 0; i < N; ++i) {
      const int D = cam_dim[i];
      const int off = cam_off[i];
      for (int d = 0; d < D; ++d) {
        const bool dof_fixed = (d < 3 && fix_pos) || (d >= 3 && d < 6 && fix_ori);
        if (dof_fixed) {
          if (tier == PerCamTier::kDense) {
            for (int c = 0; c < P_dim; ++c) {
              S_dense(off + d, c) = SchurScalar(0);
              S_dense(c, off + d) = SchurScalar(0);
            }
            S_dense(off + d, off + d) = SchurScalar(1);
          } else {
            SchurScalar* Bii = global_bcc_diag.data() + diag_off[i];
            for (int c = 0; c < D; ++c) {
              Bii[d * D + c] = SchurScalar(0);
              Bii[c * D + d] = SchurScalar(0);
            }
            Bii[d * D + d] = SchurScalar(1);
          }
          g_vec[off + d] = 0.0;
          cam_diag[off + d] = 0.0;
        } else {
          const double diag_val = std::max(raw_b_diag[off + d], 1e-6);
          if (tier == PerCamTier::kDense) {
            S_dense(off + d, off + d) += static_cast<SchurScalar>(lambda * diag_val + 1e-9);
          } else {
            SchurScalar* Bii = global_bcc_diag.data() + diag_off[i];
            Bii[d * D + d] += static_cast<SchurScalar>(lambda * diag_val + 1e-9);
          }
          cam_diag[off + d] = diag_val;
        }
      }
      if (tier == PerCamTier::kBlockSparse) {
        bsc.AddDiagRaw(i, global_bcc_diag.data() + diag_off[i]);
      } else if (tier == PerCamTier::kIterativePcg) {
        SchurScalar* Mii = global_s_diag.data() + diag_off[i];
        const SchurScalar* Bii = global_bcc_diag.data() + diag_off[i];
        for (int e = 0; e < D * D; ++e) Mii[e] += Bii[e];
      }
    }

    // 5. Linear Solve
    bool spd = true;
    if (P_dim > 0) {
      if (tier == PerCamTier::kDense) {
        // Mirror upper triangle to lower for Eigen::LLT
        for (int r = 0; r < P_dim; ++r)
          for (int c = r + 1; c < P_dim; ++c)
            S_dense(c, r) = S_dense(r, c);
        Eigen::LLT<Eigen::Matrix<SchurScalar, Eigen::Dynamic, Eigen::Dynamic>> llt(S_dense);
        if (llt.info() != Eigen::Success) {
          spd = false;
        } else {
          Eigen::Matrix<SchurScalar, Eigen::Dynamic, 1> rhs_s(P_dim);
          for (int i = 0; i < P_dim; ++i) rhs_s[i] = static_cast<SchurScalar>(g_vec[i]);
          Eigen::Matrix<SchurScalar, Eigen::Dynamic, 1> sol_s = llt.solve(rhs_s);
          for (int i = 0; i < P_dim; ++i) {
            dx_vec[i] = static_cast<double>(sol_s[i]);
            if (!std::isfinite(dx_vec[i])) spd = false;
          }
        }
      } else if (tier == PerCamTier::kBlockSparse) {
        spd = bsc.Factorize(num_threads);
        if (spd) {
          bsc.Solve(g_vec.data(), dx_vec.data());
          for (int i = 0; i < P_dim; ++i)
            if (!std::isfinite(dx_vec[i])) spd = false;
        }
      } else {
        // Matrix-Free Parallel Block-(D_i x D_i) Schur-Jacobi PCG
        std::fill(dx_vec.begin(), dx_vec.end(), 0.0);
        std::vector<Eigen::MatrixXd> M_inv(N);
        for (int i = 0; i < N; ++i) {
          const int D = cam_dim[i];
          Eigen::MatrixXd M(D, D);
          const SchurScalar* p = global_s_diag.data() + diag_off[i];
          for (int r = 0; r < D; ++r)
            for (int c = 0; c < D; ++c) M(r, c) = static_cast<double>(p[r * D + c]);
          M = 0.5 * (M + M.transpose());
          Eigen::LDLT<Eigen::MatrixXd> ldlt(M);
          if (ldlt.info() == Eigen::Success && ldlt.isPositive()) {
            M_inv[i] = ldlt.solve(Eigen::MatrixXd::Identity(D, D));
          } else {
            M_inv[i] = Eigen::MatrixXd::Zero(D, D);
            for (int d = 0; d < D; ++d)
              M_inv[i](d, d) = (M(d, d) > 1e-12) ? (1.0 / M(d, d)) : 1.0;
          }
        }

        auto apply_precond = [&](const std::vector<double>& r, std::vector<double>& z) {
          for (int i = 0; i < N; ++i) {
            const int D = cam_dim[i], off = cam_off[i];
            Eigen::Map<const Eigen::VectorXd> ri(r.data() + off, D);
            Eigen::Map<Eigen::VectorXd> zi(z.data() + off, D);
            zi.noalias() = M_inv[i] * ri;
            if (fix_pos) zi[0] = zi[1] = zi[2] = 0.0;
            if (fix_ori) zi[3] = zi[4] = zi[5] = 0.0;
          }
        };

        auto apply_S = [&](const std::vector<double>& v, std::vector<double>& y) {
          for (int i = 0; i < N; ++i) {
            const int D = cam_dim[i], off = cam_off[i];
            const SchurScalar* B = global_bcc_diag.data() + diag_off[i];
            const double* vi = v.data() + off;
            double* yi = y.data() + off;
            for (int r = 0; r < D; ++r) {
              double s = 0.0;
              const SchurScalar* row = B + r * D;
              for (int c = 0; c < D; ++c) s += static_cast<double>(row[c]) * vi[c];
              yi[r] = s;
            }
          }
          for (const auto& [a, b, Hab] : pcg_rel_off) {
            Eigen::Map<const Eigen::Matrix<double, 6, 1>> va(v.data() + cam_off[a]);
            Eigen::Map<const Eigen::Matrix<double, 6, 1>> vb(v.data() + cam_off[b]);
            Eigen::Map<Eigen::Matrix<double, 6, 1>> ya(y.data() + cam_off[a]);
            Eigen::Map<Eigen::Matrix<double, 6, 1>> yb(y.data() + cam_off[b]);
            ya.noalias() += Hab * vb;
            yb.noalias() += Hab.transpose() * va;
          }
          if (T > 0) {
            ParallelForChunks(
                num_threads, T, 512,
                [&](const int begin, const int end, const int chunk) {
                  auto& ly = pcg_ty[chunk];
                  std::fill(ly.begin(), ly.end(), 0.0);
                  for (int t = begin; t < end; ++t) {
                    const double* Hinv = Hpp_inv_all.data() + 6 * t;
                    const int oa = P.track_obs_off[t], ob = P.track_obs_off[t + 1];
                    double u0 = 0.0, u1 = 0.0, u2 = 0.0;
                    for (int o = oa; o < ob; ++o) {
                      const int cid = P.obs_cam[o];
                      if (cid >= N) continue;
                      const double* R = P.cams[cid].R;
                      const double* vc = v.data() + cam_off[cid];
                      const int mk = cam_dim[cid] - 6;
                      const CachedVarObsJ& J = obs_j[o];
                      const double dqx =
                          (fix_pos ? 0.0 : -(R[0] * vc[0] + R[1] * vc[1] + R[2] * vc[2])) +
                          (fix_ori ? 0.0 : (vc[4] * J.qz - vc[5] * J.qy));
                      const double dqy =
                          (fix_pos ? 0.0 : -(R[3] * vc[0] + R[4] * vc[1] + R[5] * vc[2])) +
                          (fix_ori ? 0.0 : (vc[5] * J.qx - vc[3] * J.qz));
                      const double dqz =
                          (fix_pos ? 0.0 : -(R[6] * vc[0] + R[7] * vc[1] + R[8] * vc[2])) +
                          (fix_ori ? 0.0 : (vc[3] * J.qy - vc[4] * J.qx));
                      double dr0 = J.j00 * dqx + J.j01 * dqy + J.j02 * dqz;
                      double dr1 = J.j10 * dqx + J.j11 * dqy + J.j12 * dqz;
                      if (mk > 0) {
                        const float* jk = obs_jk.data() + obs_jk_off[o];
                        for (int l = 0; l < mk; ++l) {
                          dr0 += static_cast<double>(jk[l]) * vc[6 + l];
                          dr1 += static_cast<double>(jk[mk + l]) * vc[6 + l];
                        }
                      }
                      const double v0 = J.j00 * dr0 + J.j10 * dr1;
                      const double v1 = J.j01 * dr0 + J.j11 * dr1;
                      const double v2 = J.j02 * dr0 + J.j12 * dr1;
                      u0 += R[0] * v0 + R[3] * v1 + R[6] * v2;
                      u1 += R[1] * v0 + R[4] * v1 + R[7] * v2;
                      u2 += R[2] * v0 + R[5] * v1 + R[8] * v2;
                      if (J.depth_w != 0.0f) {
                        const double vd = static_cast<double>(J.depth_w) *
                                          static_cast<double>(J.depth_w) * dqz;
                        u0 += R[6] * vd; u1 += R[7] * vd; u2 += R[8] * vd;
                      }
                    }
                    const double w0 = Hinv[0] * u0 + Hinv[1] * u1 + Hinv[2] * u2;
                    const double w1 = Hinv[1] * u0 + Hinv[3] * u1 + Hinv[4] * u2;
                    const double w2 = Hinv[2] * u0 + Hinv[4] * u1 + Hinv[5] * u2;
                    for (int o = oa; o < ob; ++o) {
                      const int cid = P.obs_cam[o];
                      if (cid >= N) continue;
                      const double* R = P.cams[cid].R;
                      const int mk = cam_dim[cid] - 6;
                      const CachedVarObsJ& J = obs_j[o];
                      const double dqw_x = R[0] * w0 + R[1] * w1 + R[2] * w2;
                      const double dqw_y = R[3] * w0 + R[4] * w1 + R[5] * w2;
                      const double dqw_z = R[6] * w0 + R[7] * w1 + R[8] * w2;
                      const double dr0 = J.j00 * dqw_x + J.j01 * dqw_y + J.j02 * dqw_z;
                      const double dr1 = J.j10 * dqw_x + J.j11 * dqw_y + J.j12 * dqw_z;
                      const double q0 = J.j00 * dr0 + J.j10 * dr1;
                      const double q1 = J.j01 * dr0 + J.j11 * dr1;
                      const double q2 = J.j02 * dr0 + J.j12 * dr1;
                      double* yc = ly.data() + cam_off[cid];
                      if (!fix_pos) {
                        yc[0] += -(R[0] * q0 + R[3] * q1 + R[6] * q2);
                        yc[1] += -(R[1] * q0 + R[4] * q1 + R[7] * q2);
                        yc[2] += -(R[2] * q0 + R[5] * q1 + R[8] * q2);
                      }
                      if (!fix_ori) {
                        yc[3] += -q1 * J.qz + q2 * J.qy;
                        yc[4] +=  q0 * J.qz - q2 * J.qx;
                        yc[5] += -q0 * J.qy + q1 * J.qx;
                      }
                      if (mk > 0) {
                        const float* jk = obs_jk.data() + obs_jk_off[o];
                        for (int l = 0; l < mk; ++l) {
                          yc[6 + l] += static_cast<double>(jk[l]) * dr0 +
                                       static_cast<double>(jk[mk + l]) * dr1;
                        }
                      }
                      if (J.depth_w != 0.0f) {
                        const double vd = static_cast<double>(J.depth_w) *
                                          static_cast<double>(J.depth_w) * dqw_z;
                        if (!fix_pos) {
                          yc[0] += -R[6] * vd; yc[1] += -R[7] * vd; yc[2] += -R[8] * vd;
                        }
                        if (!fix_ori) {
                          yc[3] += vd * J.qy; yc[4] += -vd * J.qx;
                        }
                      }
                    }
                  }
                });
            for (int ch = 0; ch < n_chunks; ++ch) {
              const auto& ly = pcg_ty[ch];
              for (int i = 0; i < P_dim; ++i) y[i] -= ly[i];
            }
          }
          if (fix_pos || fix_ori) {
            for (int i = 0; i < N; ++i) {
              const int off = cam_off[i];
              if (fix_pos) {
                y[off + 0] = v[off + 0]; y[off + 1] = v[off + 1]; y[off + 2] = v[off + 2];
              }
              if (fix_ori) {
                y[off + 3] = v[off + 3]; y[off + 4] = v[off + 4]; y[off + 5] = v[off + 5];
              }
            }
          }
        };

        std::vector<double> r = g_vec, z(P_dim, 0.0), p(P_dim, 0.0), Ap(P_dim, 0.0);
        double rhs_n2 = 0.0;
        for (int i = 0; i < P_dim; ++i) rhs_n2 += r[i] * r[i];
        const double rhs_norm = std::sqrt(rhs_n2);
        if (rhs_norm > 0.0) {
          const double stop_norm = std::max(1e-12, 1e-1 * rhs_norm);
          apply_precond(r, z);
          p = z;
          double rz = 0.0;
          for (int i = 0; i < P_dim; ++i) rz += r[i] * z[i];
          if (!(rz > 0.0) || !std::isfinite(rz)) {
            spd = false;
          } else {
            for (int cg = 0; cg < 100; ++cg) {
              apply_S(p, Ap);
              double pAp = 0.0;
              for (int i = 0; i < P_dim; ++i) pAp += p[i] * Ap[i];
              if (!(pAp > 0.0) || !std::isfinite(pAp)) break;
              const double alpha = rz / pAp;
              double r_n2 = 0.0;
              for (int i = 0; i < P_dim; ++i) {
                dx_vec[i] += alpha * p[i];
                r[i] -= alpha * Ap[i];
                r_n2 += r[i] * r[i];
              }
              if (std::sqrt(r_n2) <= stop_norm) break;
              apply_precond(r, z);
              double rz_new = 0.0;
              for (int i = 0; i < P_dim; ++i) rz_new += r[i] * z[i];
              if (!(rz_new > 0.0) || !std::isfinite(rz_new)) break;
              const double beta = rz_new / rz;
              for (int i = 0; i < P_dim; ++i) p[i] = z[i] + beta * p[i];
              rz = rz_new;
            }
          }
          for (int i = 0; i < P_dim; ++i)
            if (!std::isfinite(dx_vec[i])) spd = false;
        }
      }
    }
    if (!spd) {
      lambda = std::min(1e10, lambda * nu);
      nu *= 2.0;
      continue;
    }

    // 6. Trial cameras + intrinsics + predicted reduction + point back-sub
    trial_groups = P.groups;
    double pred_red_cam = 0.0;
    for (int i = 0; i < P.num_cams; ++i) {
      trial_cams[i] = P.cams[i];
      if (i < N) {
        const int off = cam_off[i];
        const int D = cam_dim[i];
        const double* dx = dx_vec.data() + off;
        for (int d = 0; d < D; ++d) {
          pred_red_cam +=
              0.5 * dx[d] * (lambda * cam_diag[off + d] * dx[d] + g_vec[off + d]);
        }
        if (!fix_pos) {
          trial_cams[i].c[0] += dx[0];
          trial_cams[i].c[1] += dx[1];
          trial_cams[i].c[2] += dx[2];
        }
        if (!fix_ori) {
          LeftExpMulRot(dx + 3, P.cams[i].R, trial_cams[i].R);
        }
        IntGroupData& grp = trial_groups[P.cams[i].group_idx];
        for (int l = 0; l < grp.num_active; ++l) {
          const int ki = grp.active_idx[l];
          grp.K[ki] = std::clamp(grp.K[ki] + dx[6 + l], grp.lb[l], grp.ub[l]);
        }
      }
    }

    const int bsub_chunks = (T > 0) ? NumParallelChunks(num_threads, T, 512) : 1;
    std::vector<double> pred_pt_chunks(bsub_chunks, 0.0);
    if (T > 0) {
      ParallelForChunks(
          num_threads, T, 512,
          [&](const int begin, const int end, const int chunk) {
            double local_pred = 0.0;
            for (int t = begin; t < end; ++t) {
              const double* Hinv = Hpp_inv_all.data() + 6 * t;
              double rhs[3] = {gp_all[3 * t], gp_all[3 * t + 1], gp_all[3 * t + 2]};
              const int oa = P.track_obs_off[t], ob = P.track_obs_off[t + 1];
              for (int o = oa; o < ob; ++o) {
                const int cid = P.obs_cam[o];
                if (cid >= N) continue;
                const double* R = P.cams[cid].R;
                const double* dxc = dx_vec.data() + cam_off[cid];
                const int mk = cam_dim[cid] - 6;
                const CachedVarObsJ& J = obs_j[o];
                const double dqx =
                    (fix_pos ? 0.0 : -(R[0] * dxc[0] + R[1] * dxc[1] + R[2] * dxc[2])) +
                    (fix_ori ? 0.0 : (dxc[4] * J.qz - dxc[5] * J.qy));
                const double dqy =
                    (fix_pos ? 0.0 : -(R[3] * dxc[0] + R[4] * dxc[1] + R[5] * dxc[2])) +
                    (fix_ori ? 0.0 : (dxc[5] * J.qx - dxc[3] * J.qz));
                const double dqz =
                    (fix_pos ? 0.0 : -(R[6] * dxc[0] + R[7] * dxc[1] + R[8] * dxc[2])) +
                    (fix_ori ? 0.0 : (dxc[3] * J.qy - dxc[4] * J.qx));
                double dr0 = J.j00 * dqx + J.j01 * dqy + J.j02 * dqz;
                double dr1 = J.j10 * dqx + J.j11 * dqy + J.j12 * dqz;
                if (mk > 0) {
                  const float* jk = obs_jk.data() + obs_jk_off[o];
                  for (int l = 0; l < mk; ++l) {
                    dr0 += static_cast<double>(jk[l]) * dxc[6 + l];
                    dr1 += static_cast<double>(jk[mk + l]) * dxc[6 + l];
                  }
                }
                const double v0 = J.j00 * dr0 + J.j10 * dr1;
                const double v1 = J.j01 * dr0 + J.j11 * dr1;
                const double v2 = J.j02 * dr0 + J.j12 * dr1;
                rhs[0] -= R[0] * v0 + R[3] * v1 + R[6] * v2;
                rhs[1] -= R[1] * v0 + R[4] * v1 + R[7] * v2;
                rhs[2] -= R[2] * v0 + R[5] * v1 + R[8] * v2;
                if (J.depth_w != 0.0f) {
                  const double vd = static_cast<double>(J.depth_w) *
                                    static_cast<double>(J.depth_w) * dqz;
                  rhs[0] -= R[6] * vd; rhs[1] -= R[7] * vd; rhs[2] -= R[8] * vd;
                }
              }
              const double dx0 = Hinv[0] * rhs[0] + Hinv[1] * rhs[1] + Hinv[2] * rhs[2];
              const double dx1 = Hinv[1] * rhs[0] + Hinv[3] * rhs[1] + Hinv[4] * rhs[2];
              const double dx2 = Hinv[2] * rhs[0] + Hinv[4] * rhs[1] + Hinv[5] * rhs[2];
              local_pred +=
                  0.5 * (dx0 * (lambda * pt_diag[3 * t + 0] * dx0 + gp_all[3 * t + 0]) +
                         dx1 * (lambda * pt_diag[3 * t + 1] * dx1 + gp_all[3 * t + 1]) +
                         dx2 * (lambda * pt_diag[3 * t + 2] * dx2 + gp_all[3 * t + 2]));
              trial_px[t] = P.pt_x[t] + dx0;
              trial_py[t] = P.pt_y[t] + dx1;
              trial_pz[t] = P.pt_z[t] + dx2;
            }
            pred_pt_chunks[chunk] = local_pred;
          });
    }
    double pred_red_pt = 0.0;
    for (double v : pred_pt_chunks) pred_red_pt += v;

    int trial_invalid = 0;
    const double trial_cost = EvaluateVarCost(
        P, opts, trial_cams, trial_groups, trial_px, trial_py, trial_pz, num_threads,
        &trial_invalid);
    const double pred_red = std::max(pred_red_cam + pred_red_pt, 1e-12);
    const double rho = (cur_cost - trial_cost) / pred_red;

    if (trial_invalid <= cur_invalid && std::isfinite(trial_cost) &&
        trial_cost < cur_cost) {
      const double rel_dec = (cur_cost - trial_cost) / std::max(cur_cost, 1e-12);
      P.cams.swap(trial_cams);
      P.groups.swap(trial_groups);
      P.pt_x.swap(trial_px);
      P.pt_y.swap(trial_py);
      P.pt_z.swap(trial_pz);
      cur_cost = trial_cost;
      cur_invalid = trial_invalid;
      const double tmp = 2.0 * rho - 1.0;
      lambda = std::max(1e-9, lambda * std::max(1.0 / 3.0, 1.0 - tmp * tmp * tmp));
      nu = 2.0;
      if (rel_dec < opts.function_tolerance) break;
    } else {
      if (RejectedLmStepHasConverged(cur_cost, trial_cost, pred_red,
                                     opts.function_tolerance)) {
        break;
      }
      lambda = std::min(1e10, lambda * nu);
      nu *= 2.0;
    }
  }

  summary->final_cost = cur_cost;
  summary->setup_time_in_seconds = setup_time_s;
  summary->solve_time_in_seconds = solve_timer.ElapsedTimeInSeconds();
  summary->success = std::isfinite(cur_cost);

  const char* tname = (tier == PerCamTier::kDense)
                          ? "PerCam-DenseLLT"
                          : (tier == PerCamTier::kBlockSparse
                                 ? "PerCam-BlockSparseAMD"
                                 : "PerCam-SchurJacobiPCG");
  LOG_IF(INFO, opts.verbose)
      << "FastBundleAdjusterVarIntrinsics (" << tname << ", "
      << (std::is_same_v<SchurScalar, float> ? "fp32-mixed" : "fp64") << ", "
      << (UseKernels() ? kKernelName : "scalar") << ", "
      << num_threads << " thr): cams=" << N << " P_dim=" << P_dim
      << " tracks=" << T << " obs=" << P.num_obs
      << " setup=" << setup_time_s << "s solve=" << summary->solve_time_in_seconds
      << "s cost=" << summary->initial_cost << " -> " << summary->final_cost;
}

// ============================================================================
// Mode B: Shared-Intrinsics Arrowhead Schur-Border + Matrix-Free Joint PCG.
// Solves:
//   [ S_cc   S_ck ] [ dc ] = [ g_c ]
//   [ S_ck^T S_kk ] [ dk ]   [ g_k ]
// where S_cc (6N x 6N) uses Skyline (banded trails) or Block-6x6 AMD Cholesky
// with ZERO fill-in from shared intrinsics, plus an M x M dense Schur border!
// For huge dense hubs (N > 1000 & wide) or M > 128, uses Matrix-Free Joint PCG.
// ============================================================================
enum class SharedTier { kSkyline = 0, kBlockSparse = 1, kIterativePcg = 2 };

template <typename SchurScalar>
void RunSharedBorderLM(VarProblem& P,
                       const BundleAdjustmentOptions& opts,
                       const std::vector<int>& col_top,
                       SharedTier tier,
                       const std::vector<std::pair<int, int>>& sparse_edges,
                       const double setup_time_s,
                       BundleAdjustmentSummary* summary) {
  Timer solve_timer;
  const int N = P.num_free_cams;
  const int T = P.num_var_tracks;
  const int M = P.total_active_k;
  const int num_threads = std::max(1, opts.num_threads);
  const bool fix_pos = opts.constant_camera_position;
  const bool fix_ori = opts.constant_camera_orientation;
  const LossFunctionType loss_type = opts.loss_function_type;
  const double loss_w = opts.robust_loss_width;
  const double depth_loss_w = opts.robust_loss_width_depth_prior;
  const double pt_loss_w = opts.robust_loss_width_point_prior;

  std::vector<int> cam_off(N + 1, 0);
  for (int i = 0; i <= N; ++i) cam_off[i] = 6 * i;

  std::vector<int32_t> obs_jk_off(P.num_obs + 1, 0);
  for (int o = 0; o < P.num_obs; ++o) {
    const int mk = P.groups[P.cams[P.obs_cam[o]].group_idx].num_active;
    obs_jk_off[o + 1] = obs_jk_off[o] + 2 * mk;
  }
  std::vector<float> obs_jk(obs_jk_off[P.num_obs], 0.0f);
  std::vector<CachedVarObsJ> obs_j(P.num_obs);

  CompactSkyline6<SchurScalar> S_sky;
  theia::opt::BlockSparseCholesky<SchurScalar, 6> bsc;
  if (tier == SharedTier::kSkyline && N > 0) {
    S_sky.Init(N, col_top);
  } else if (tier == SharedTier::kBlockSparse && N > 0) {
    bsc.AnalyzePattern(N, sparse_edges);
    if (bsc.NumNonZeroBlocks() > 60000) tier = SharedTier::kIterativePcg;
  }

  using Mat6 = Eigen::Matrix<SchurScalar, 6, 6, Eigen::RowMajor>;
  std::vector<Mat6> bcc_diag(N, Mat6::Zero());
  std::vector<Mat6> pcg_s_diag(N, Mat6::Zero());
  std::vector<std::tuple<int, int, Eigen::Matrix<double, 6, 6>>> pcg_rel_off;

  Eigen::MatrixXd S_ck(6 * N, M);
  Eigen::MatrixXd S_kk(M, M);
  Eigen::MatrixXd B_kk(M, M);  // for PCG
  std::vector<double> g_c(6 * N, 0.0);
  std::vector<double> g_k(M, 0.0);
  std::vector<double> dx_c(6 * N, 0.0);
  std::vector<double> dx_k(M, 0.0);
  std::vector<double> cam_diag(6 * N, 0.0);
  std::vector<double> k_diag(M, 0.0);
  std::vector<double> raw_cam_diag(6 * N, 0.0);

  std::vector<double> Hpp_inv_all(static_cast<size_t>(T) * 6, 0.0);
  std::vector<double> gp_all(static_cast<size_t>(T) * 3, 0.0);
  std::vector<double> pt_diag(static_cast<size_t>(T) * 3, 0.0);

  const int n_chunks = (T > 0) ? NumParallelChunks(num_threads, T, 512) : 1;
  std::vector<int> t_beg(n_chunks + 1, 0);
  for (int ch = 0; ch <= n_chunks; ++ch) {
    t_beg[ch] = static_cast<int>(static_cast<int64_t>(T) * ch / n_chunks);
  }

  // Cameras up to which a chunk finds its pair blocks in a table.
  constexpr int kMaxSlotTableCams = 1024;  // 4 MB per chunk
  struct SharedChunk {
    std::vector<double> gc;
    std::vector<double> gk;
    std::vector<Mat6> diag_cc;
    std::vector<Mat6> s_diag_cc;
    Eigen::MatrixXd S_ck;
    Eigen::MatrixXd S_kk;
    Eigen::MatrixXd B_kk;
    // The camera pairs of a chunk do not change over the LM iterations, so
    // their slots are kept. They are found in an n x n table, or in a hash map
    // for more cameras than kMaxSlotTableCams.
    int num_cams = 0;
    std::vector<int32_t> off_slot;  // n x n, -1 = no slot yet
    std::unordered_map<uint64_t, int> off_map;
    std::vector<uint64_t> off_keys;
    std::vector<Mat6> off_vals;
    // The slots of this iteration in the order of their first use, which is
    // the order in which they are added to S.
    std::vector<int32_t> used;
    std::vector<uint8_t> is_used;
    // Destination of each slot in the BlockSparseCholesky: (block, transpose).
    std::vector<std::pair<int, bool>> off_dst;
    void Reset(const int n, const int m) {
      gc.assign(6 * n, 0.0);
      gk.assign(m, 0.0);
      diag_cc.assign(n, Mat6::Zero());
      s_diag_cc.assign(n, Mat6::Zero());
      S_ck.setZero(6 * n, m);
      S_kk.setZero(m, m);
      B_kk.setZero(m, m);
      num_cams = n;
      if (n <= kMaxSlotTableCams && off_slot.empty()) {
        off_slot.assign(static_cast<size_t>(n) * n, -1);
      }
      used.clear();
      std::fill(is_used.begin(), is_used.end(), 0);
    }
    int32_t AddSlot(const uint64_t key) {
      off_keys.push_back(key);
      off_vals.emplace_back();
      is_used.push_back(0);
      return static_cast<int32_t>(off_keys.size()) - 1;
    }
    Mat6& Use(const int32_t slot) {
      if (!is_used[slot]) {
        is_used[slot] = 1;
        used.push_back(slot);
        off_vals[slot].setZero();
      }
      return off_vals[slot];
    }
    Mat6& GetOff(const int ca, const int cb) {
      const uint64_t key =
          (static_cast<uint64_t>(ca) << 32) | static_cast<uint32_t>(cb);
      if (!off_slot.empty()) {
        int32_t& slot = off_slot[static_cast<size_t>(ca) * num_cams + cb];
        if (slot < 0) slot = AddSlot(key);
        return Use(slot);
      }
      auto it = off_map.find(key);
      if (it != off_map.end()) return Use(it->second);
      const int32_t slot = AddSlot(key);
      off_map.emplace(key, slot);
      return Use(slot);
    }
  };
  std::vector<SharedChunk> chunks(n_chunks);
  std::vector<std::vector<double>> chunk_raw_cam_diag(n_chunks, std::vector<double>(6 * N, 0.0));
  std::vector<std::vector<double>> pcg_ty;
  if (tier == SharedTier::kIterativePcg) {
    pcg_ty.assign(n_chunks, std::vector<double>(6 * N + M, 0.0));
  }

  std::vector<VarCamData> trial_cams(P.num_cams);
  std::vector<IntGroupData> trial_groups(P.num_groups);
  std::vector<double> trial_px(T), trial_py(T), trial_pz(T);

  int cur_invalid = 0;
  double cur_cost = EvaluateVarCost(P, opts, P.cams, P.groups, P.pt_x, P.pt_y,
                                    P.pt_z, num_threads, &cur_invalid);
  summary->initial_cost = cur_cost;
  double lambda = 1e-4, nu = 2.0;

  for (int iter = 0; iter < opts.max_num_iterations; ++iter) {
    if (solve_timer.ElapsedTimeInSeconds() > opts.max_solver_time_in_seconds) {
      break;
    }
    summary->num_iterations = iter + 1;

    std::fill(g_c.begin(), g_c.end(), 0.0);
    std::fill(g_k.begin(), g_k.end(), 0.0);
    std::fill(raw_cam_diag.begin(), raw_cam_diag.end(), 0.0);
    S_ck.setZero();
    S_kk.setZero();
    B_kk.setZero();
    for (int i = 0; i < N; ++i) {
      bcc_diag[i].setZero();
      pcg_s_diag[i].setZero();
    }
    if (tier == SharedTier::kSkyline && N > 0) S_sky.Zero();
    if (tier == SharedTier::kBlockSparse && N > 0) bsc.ZeroValues();
    pcg_rel_off.clear();

    // 1. Unary priors & relative edges
    auto add_diag_6x6 = [&](const int i, const Eigen::Matrix<double, 6, 6>& H) {
      for (int a = 0; a < 6; ++a) raw_cam_diag[6 * i + a] += H(a, a);
      bcc_diag[i] += H.template cast<SchurScalar>();
    };
    auto add_off_6x6 = [&](const int a, const int b,
                           const Eigen::Matrix<double, 6, 6>& Hab) {
      if (tier == SharedTier::kSkyline) {
        S_sky.Block(a, b) += Hab.template cast<SchurScalar>();
      } else if (tier == SharedTier::kBlockSparse) {
        bsc.AddBlock(a, b, Hab.template cast<SchurScalar>());
      } else {
        pcg_rel_off.emplace_back(a, b, Hab);
      }
    };
    AccumulatePriorsAndRelEdges(P, opts, fix_pos, fix_ori, g_c, cam_off,
                                add_diag_6x6, add_off_6x6);

    // 2. Constant-track observations
    for (const auto& co : P.const_obs) {
      const VarCamData& cam = P.cams[co.cam_idx];
      const IntGroupData& grp = P.groups[cam.group_idx];
      const bool cam_free = (co.cam_idx < N);
      const bool k_free = (grp.num_active > 0);
      if (!cam_free && !k_free) continue;
      const double dx = co.X - cam.c[0], dy = co.Y - cam.c[1], dz = co.Z - cam.c[2];
      const double qx = cam.R[0] * dx + cam.R[1] * dy + cam.R[2] * dz;
      const double qy = cam.R[3] * dx + cam.R[4] * dy + cam.R[5] * dz;
      const double qz = cam.R[6] * dx + cam.R[7] * dy + cam.R[8] * dz;
      double u_pred = 0.0, v_pred = 0.0;
      double Jq[6], JK[2 * kMaxIntrinsics];
      if (!ProjectCameraWithJK(grp.model_type, grp.K, qx, qy, qz,
                               &u_pred, &v_pred, Jq, JK)) {
        continue;
      }
      const double ex = u_pred - co.u, ey = v_pred - co.v;
      double r0 = co.si00 * ex + co.si01 * ey;
      double r1 = co.si10 * ex + co.si11 * ey;
      const double w = EvaluateLoss(loss_type, loss_w, r0 * r0 + r1 * r1).sqrt_weight;
      r0 *= w; r1 *= w;
      const double j00 = (co.si00 * Jq[0] + co.si01 * Jq[3]) * w;
      const double j01 = (co.si00 * Jq[1] + co.si01 * Jq[4]) * w;
      const double j02 = (co.si00 * Jq[2] + co.si01 * Jq[5]) * w;
      const double j10 = (co.si10 * Jq[0] + co.si11 * Jq[3]) * w;
      const double j11 = (co.si10 * Jq[1] + co.si11 * Jq[4]) * w;
      const double j12 = (co.si10 * Jq[2] + co.si11 * Jq[5]) * w;
      const double* R = cam.R;
      double jc0[6] = {0}, jc1[6] = {0};
      if (cam_free) {
        if (!fix_pos) {
          jc0[0] = -(j00 * R[0] + j01 * R[3] + j02 * R[6]);
          jc0[1] = -(j00 * R[1] + j01 * R[4] + j02 * R[7]);
          jc0[2] = -(j00 * R[2] + j01 * R[5] + j02 * R[8]);
          jc1[0] = -(j10 * R[0] + j11 * R[3] + j12 * R[6]);
          jc1[1] = -(j10 * R[1] + j11 * R[4] + j12 * R[7]);
          jc1[2] = -(j10 * R[2] + j11 * R[5] + j12 * R[8]);
        }
        if (!fix_ori) {
          jc0[3] = -j01 * qz + j02 * qy;
          jc0[4] =  j00 * qz - j02 * qx;
          jc0[5] = -j00 * qy + j01 * qx;
          jc1[3] = -j11 * qz + j12 * qy;
          jc1[4] =  j10 * qz - j12 * qx;
          jc1[5] = -j10 * qy + j11 * qx;
        }
        for (int a = 0; a < 6; ++a) {
          g_c[6 * co.cam_idx + a] -= jc0[a] * r0 + jc1[a] * r1;
          raw_cam_diag[6 * co.cam_idx + a] += jc0[a] * jc0[a] + jc1[a] * jc1[a];
          for (int b = 0; b < 6; ++b)
            bcc_diag[co.cam_idx](a, b) +=
                static_cast<SchurScalar>(jc0[a] * jc0[b] + jc1[a] * jc1[b]);
        }
        if (co.depth_sqrt_info > 0.0) {
          double jdc[6], rdw;
          ConstDepthPoseRow(co, opts, R, qx, qy, qz, fix_pos, fix_ori, jdc,
                            &rdw);
          for (int a = 0; a < 6; ++a) {
            g_c[6 * co.cam_idx + a] -= jdc[a] * rdw;
            raw_cam_diag[6 * co.cam_idx + a] += jdc[a] * jdc[a];
            for (int b = 0; b < 6; ++b)
              bcc_diag[co.cam_idx](a, b) +=
                  static_cast<SchurScalar>(jdc[a] * jdc[b]);
          }
        }
      }
      if (k_free) {
        const int mk = grp.num_active, koff = grp.active_offset;
        double jk0[kMaxIntrinsics], jk1[kMaxIntrinsics];
        for (int l = 0; l < mk; ++l) {
          const int ki = grp.active_idx[l];
          jk0[l] = (co.si00 * JK[ki] + co.si01 * JK[kMaxIntrinsics + ki]) * w;
          jk1[l] = (co.si10 * JK[ki] + co.si11 * JK[kMaxIntrinsics + ki]) * w;
          g_k[koff + l] -= jk0[l] * r0 + jk1[l] * r1;
        }
        for (int l1 = 0; l1 < mk; ++l1)
          for (int l2 = 0; l2 < mk; ++l2) {
            const double v = jk0[l1] * jk0[l2] + jk1[l1] * jk1[l2];
            S_kk(koff + l1, koff + l2) += v;
            B_kk(koff + l1, koff + l2) += v;
          }
        if (cam_free) {
          for (int a = 0; a < 6; ++a)
            for (int l = 0; l < mk; ++l)
              S_ck(6 * co.cam_idx + a, koff + l) += jc0[a] * jk0[l] + jc1[a] * jk1[l];
        }
      }
    }

    // 3. Parallel Track Schur Elimination into S_cc, S_ck, S_kk
    if (T > 0) {
#ifdef THEIA_SIMD_MATH
      // The intrinsics have changed since the last accepted step.
      std::unique_ptr<VarProjector> projector;
      if (UseKernels()) {
        projector = std::make_unique<VarProjector>(P, P.cams, P.groups);
      }
#endif
      ParallelForChunks(
          n_chunks, n_chunks, 1,
          [&](const int ch_begin, const int ch_end, const int) {
            std::vector<int> cams_t;
            std::vector<double> Et_c;   // 18 per free cam obs (3 x 6)
            std::vector<double> W_c;    // 18 per free cam obs (6 x 3)
            std::vector<int> grps_t;
            std::vector<double> Et_k;   // 3 * M (sparse via grps_t)
            std::vector<double> W_k;
            std::vector<int> grp_slot(P.num_groups, -1);
            cams_t.reserve(64);
            Et_c.reserve(64 * 18);
            W_c.reserve(64 * 18);
            grps_t.reserve(8);

            for (int ch = ch_begin; ch < ch_end; ++ch) {
              auto& ck = chunks[ch];
              ck.Reset(N, M);
              std::fill(chunk_raw_cam_diag[ch].begin(), chunk_raw_cam_diag[ch].end(), 0.0);

#ifdef THEIA_SIMD_MATH
              if (projector) {
                AccumulateSharedChunk_Avx2<SchurScalar>(
                    *projector, opts, lambda, t_beg[ch], t_beg[ch + 1],
                    obs_jk_off, tier == SharedTier::kIterativePcg, &ck,
                    chunk_raw_cam_diag[ch].data(), &obs_j, &obs_jk,
                    &Hpp_inv_all, &gp_all, &pt_diag);
                continue;
              }
#endif

              for (int t = t_beg[ch]; t < t_beg[ch + 1]; ++t) {
                const double X = P.pt_x[t], Y = P.pt_y[t], Z = P.pt_z[t];
                const int oa = P.track_obs_off[t], ob = P.track_obs_off[t + 1];
                double Hpp[6] = {0, 0, 0, 0, 0, 0};
                double gp[3] = {0, 0, 0};

                cams_t.clear();
                Et_c.clear();
                for (int g : grps_t) grp_slot[g] = -1;
                grps_t.clear();
                Et_k.clear();

                for (int o = oa; o < ob; ++o) {
                  const int cid = P.obs_cam[o];
                  const VarCamData& cam = P.cams[cid];
                  const int gid = cam.group_idx;
                  const IntGroupData& grp = P.groups[gid];
                  const double dx = X - cam.c[0], dy = Y - cam.c[1], dz = Z - cam.c[2];
                  const double qx = cam.R[0] * dx + cam.R[1] * dy + cam.R[2] * dz;
                  const double qy = cam.R[3] * dx + cam.R[4] * dy + cam.R[5] * dz;
                  const double qz = cam.R[6] * dx + cam.R[7] * dy + cam.R[8] * dz;

                  double u_pred = 0.0, v_pred = 0.0;
                  double Jq[6], JK[2 * kMaxIntrinsics];
                  if (!ProjectCameraWithJK(grp.model_type, grp.K, qx, qy, qz,
                                           &u_pred, &v_pred, Jq, JK)) {
                    obs_j[o] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
                    continue;
                  }

                  const double ex = u_pred - P.obs_u[o], ey = v_pred - P.obs_v[o];
                  double si00 = 1.0, si01 = 0.0, si10 = 0.0, si11 = 1.0;
                  if (!P.all_identity_cov) {
                    const double* si = P.obs_si.data() + 4 * o;
                    si00 = si[0]; si01 = si[1]; si10 = si[2]; si11 = si[3];
                  }
                  double r0 = si00 * ex + si01 * ey;
                  double r1 = si10 * ex + si11 * ey;
                  const double w =
                      EvaluateLoss(loss_type, loss_w, r0 * r0 + r1 * r1).sqrt_weight;
                  r0 *= w; r1 *= w;

                  const double j00 = (si00 * Jq[0] + si01 * Jq[3]) * w;
                  const double j01 = (si00 * Jq[1] + si01 * Jq[4]) * w;
                  const double j02 = (si00 * Jq[2] + si01 * Jq[5]) * w;
                  const double j10 = (si10 * Jq[0] + si11 * Jq[3]) * w;
                  const double j11 = (si10 * Jq[1] + si11 * Jq[4]) * w;
                  const double j12 = (si10 * Jq[2] + si11 * Jq[5]) * w;

                  float depth_w = 0.0f;
                  double rd = 0.0;
                  if (P.has_any_depth_prior && P.obs_depth_sqrt_info[o] > 0.0) {
                    const double dsi = P.obs_depth_sqrt_info[o];
                    const double raw_rd = dsi * (qz - P.obs_depth[o]);
                    const double wd =
                        EvaluateLoss(loss_type, depth_loss_w, raw_rd * raw_rd)
                            .sqrt_weight;
                    depth_w = static_cast<float>(wd * dsi);
                    rd = wd * raw_rd;
                  }

                  obs_j[o] = {static_cast<float>(j00), static_cast<float>(j01),
                              static_cast<float>(j02), static_cast<float>(j10),
                              static_cast<float>(j11), static_cast<float>(j12),
                              static_cast<float>(qx),  static_cast<float>(qy),
                              static_cast<float>(qz),  depth_w};

                  const double* R = cam.R;
                  const double jp00 = j00 * R[0] + j01 * R[3] + j02 * R[6];
                  const double jp01 = j00 * R[1] + j01 * R[4] + j02 * R[7];
                  const double jp02 = j00 * R[2] + j01 * R[5] + j02 * R[8];
                  const double jp10 = j10 * R[0] + j11 * R[3] + j12 * R[6];
                  const double jp11 = j10 * R[1] + j11 * R[4] + j12 * R[7];
                  const double jp12 = j10 * R[2] + j11 * R[5] + j12 * R[8];

                  Hpp[0] += jp00 * jp00 + jp10 * jp10;
                  Hpp[1] += jp00 * jp01 + jp10 * jp11;
                  Hpp[2] += jp00 * jp02 + jp10 * jp12;
                  Hpp[3] += jp01 * jp01 + jp11 * jp11;
                  Hpp[4] += jp01 * jp02 + jp11 * jp12;
                  Hpp[5] += jp02 * jp02 + jp12 * jp12;
                  gp[0] -= jp00 * r0 + jp10 * r1;
                  gp[1] -= jp01 * r0 + jp11 * r1;
                  gp[2] -= jp02 * r0 + jp12 * r1;

                  if (depth_w != 0.0f) {
                    const double jdp0 = depth_w * R[6], jdp1 = depth_w * R[7], jdp2 = depth_w * R[8];
                    Hpp[0] += jdp0 * jdp0; Hpp[1] += jdp0 * jdp1; Hpp[2] += jdp0 * jdp2;
                    Hpp[3] += jdp1 * jdp1; Hpp[4] += jdp1 * jdp2; Hpp[5] += jdp2 * jdp2;
                    gp[0] -= jdp0 * rd; gp[1] -= jdp1 * rd; gp[2] -= jdp2 * rd;
                  }

                  double jc0[6] = {0}, jc1[6] = {0};
                  if (cid < N) {
                    if (!fix_pos) {
                      jc0[0] = -jp00; jc0[1] = -jp01; jc0[2] = -jp02;
                      jc1[0] = -jp10; jc1[1] = -jp11; jc1[2] = -jp12;
                    }
                    if (!fix_ori) {
                      jc0[3] = -j01 * qz + j02 * qy;
                      jc0[4] =  j00 * qz - j02 * qx;
                      jc0[5] = -j00 * qy + j01 * qx;
                      jc1[3] = -j11 * qz + j12 * qy;
                      jc1[4] =  j10 * qz - j12 * qx;
                      jc1[5] = -j10 * qy + j11 * qx;
                    }
                    for (int a = 0; a < 6; ++a) {
                      ck.gc[6 * cid + a] -= jc0[a] * r0 + jc1[a] * r1;
                      chunk_raw_cam_diag[ch][6 * cid + a] += jc0[a] * jc0[a] + jc1[a] * jc1[a];
                    }
#if THEIA_FAST_BA_ARM64_NEON
                    AddOuter2x6_Compact_Neon<SchurScalar>(ck.diag_cc[cid].data(),
                                                          jc0, jc1);
#else
                    for (int a = 0; a < 6; ++a) {
                      for (int b = 0; b < 6; ++b)
                        ck.diag_cc[cid](a, b) +=
                            static_cast<SchurScalar>(jc0[a] * jc0[b] + jc1[a] * jc1[b]);
                    }
#endif
                    double jdc[6] = {0};
                    if (depth_w != 0.0f) {
                      if (!fix_pos) {
                        jdc[0] = -depth_w * R[6]; jdc[1] = -depth_w * R[7]; jdc[2] = -depth_w * R[8];
                      }
                      if (!fix_ori) {
                        jdc[3] = depth_w * qy; jdc[4] = -depth_w * qx;
                      }
                      for (int a = 0; a < 6; ++a) {
                        ck.gc[6 * cid + a] -= jdc[a] * rd;
                        chunk_raw_cam_diag[ch][6 * cid + a] += jdc[a] * jdc[a];
                        for (int b = 0; b < 6; ++b)
                          ck.diag_cc[cid](a, b) += static_cast<SchurScalar>(jdc[a] * jdc[b]);
                      }
                    }
                    cams_t.push_back(cid);
                    const size_t base = Et_c.size();
                    Et_c.resize(base + 18);
                    double* Et = Et_c.data() + base;
                    for (int a = 0; a < 6; ++a) {
                      Et[0 + a]  = jp00 * jc0[a] + jp10 * jc1[a];
                      Et[6 + a]  = jp01 * jc0[a] + jp11 * jc1[a];
                      Et[12 + a] = jp02 * jc0[a] + jp12 * jc1[a];
                    }
                    if (depth_w != 0.0f) {
                      const double jdp0 = depth_w * R[6], jdp1 = depth_w * R[7], jdp2 = depth_w * R[8];
                      for (int a = 0; a < 6; ++a) {
                        Et[0 + a]  += jdp0 * jdc[a];
                        Et[6 + a]  += jdp1 * jdc[a];
                        Et[12 + a] += jdp2 * jdc[a];
                      }
                    }
                  }

                  const int mk = grp.num_active;
                  if (mk > 0) {
                    const int koff = grp.active_offset;
                    double jk0[kMaxIntrinsics], jk1[kMaxIntrinsics];
                    float* jk_dst = obs_jk.data() + obs_jk_off[o];
                    for (int l = 0; l < mk; ++l) {
                      const int ki = grp.active_idx[l];
                      jk0[l] = (si00 * JK[ki] + si01 * JK[kMaxIntrinsics + ki]) * w;
                      jk1[l] = (si10 * JK[ki] + si11 * JK[kMaxIntrinsics + ki]) * w;
                      jk_dst[l] = static_cast<float>(jk0[l]);
                      jk_dst[mk + l] = static_cast<float>(jk1[l]);
                      ck.gk[koff + l] -= jk0[l] * r0 + jk1[l] * r1;
                    }
                    for (int l1 = 0; l1 < mk; ++l1)
                      for (int l2 = 0; l2 < mk; ++l2) {
                        const double v = jk0[l1] * jk0[l2] + jk1[l1] * jk1[l2];
                        ck.S_kk(koff + l1, koff + l2) += v;
                        ck.B_kk(koff + l1, koff + l2) += v;
                      }
                    if (cid < N && tier != SharedTier::kIterativePcg) {
                      for (int a = 0; a < 6; ++a)
                        for (int l = 0; l < mk; ++l)
                          ck.S_ck(6 * cid + a, koff + l) += jc0[a] * jk0[l] + jc1[a] * jk1[l];
                    }
                    // Accumulate E_k^T (3 x mk) per group seen by this track
                    int slot = grp_slot[gid];
                    if (slot < 0) {
                      slot = static_cast<int>(grps_t.size());
                      grp_slot[gid] = slot;
                      grps_t.push_back(gid);
                      Et_k.resize((slot + 1) * 3 * kMaxIntrinsics, 0.0);
                    }
                    double* Etk = Et_k.data() + slot * 3 * kMaxIntrinsics;
                    for (int l = 0; l < mk; ++l) {
                      Etk[0 * kMaxIntrinsics + l] += jp00 * jk0[l] + jp10 * jk1[l];
                      Etk[1 * kMaxIntrinsics + l] += jp01 * jk0[l] + jp11 * jk1[l];
                      Etk[2 * kMaxIntrinsics + l] += jp02 * jk0[l] + jp12 * jk1[l];
                    }
                  }
                }

                if (P.has_any_point_prior && P.pt_has_prior[t]) {
                  const double* pr = P.pt_prior_xyz.data() + 3 * t;
                  const double* si = P.pt_prior_si.data() + 9 * t;
                  const double d0 = X - pr[0], d1 = Y - pr[1], d2 = Z - pr[2];
                  const double r0 = si[0] * d0 + si[3] * d1 + si[6] * d2;
                  const double r1 = si[1] * d0 + si[4] * d1 + si[7] * d2;
                  const double r2 = si[2] * d0 + si[5] * d1 + si[8] * d2;
                  const double w =
                      pt_loss_w > 0.0
                          ? EvaluateLoss(loss_type, pt_loss_w, r0 * r0 + r1 * r1 + r2 * r2).sqrt_weight
                          : 1.0;
                  const double w2 = w * w;
                  Hpp[0] += w2 * (si[0] * si[0] + si[1] * si[1] + si[2] * si[2]);
                  Hpp[1] += w2 * (si[0] * si[3] + si[1] * si[4] + si[2] * si[5]);
                  Hpp[2] += w2 * (si[0] * si[6] + si[1] * si[7] + si[2] * si[8]);
                  Hpp[3] += w2 * (si[3] * si[3] + si[4] * si[4] + si[5] * si[5]);
                  Hpp[4] += w2 * (si[3] * si[6] + si[4] * si[7] + si[5] * si[8]);
                  Hpp[5] += w2 * (si[6] * si[6] + si[7] * si[7] + si[8] * si[8]);
                  gp[0] -= w2 * (si[0] * r0 + si[1] * r1 + si[2] * r2);
                  gp[1] -= w2 * (si[3] * r0 + si[4] * r1 + si[5] * r2);
                  gp[2] -= w2 * (si[6] * r0 + si[7] * r1 + si[8] * r2);
                }

                const double dp0 = std::max(Hpp[0], 1e-6);
                const double dp1 = std::max(Hpp[3], 1e-6);
                const double dp2 = std::max(Hpp[5], 1e-6);
                pt_diag[3 * t + 0] = dp0;
                pt_diag[3 * t + 1] = dp1;
                pt_diag[3 * t + 2] = dp2;
                Hpp[0] += lambda * dp0 + 1e-9;
                Hpp[3] += lambda * dp1 + 1e-9;
                Hpp[5] += lambda * dp2 + 1e-9;

                double Hinv[6];
                if (!InvSym3x3(Hpp, Hinv)) {
                  std::memset(Hpp_inv_all.data() + 6 * t, 0, sizeof(double) * 6);
                  gp_all[3 * t + 0] = gp_all[3 * t + 1] = gp_all[3 * t + 2] = 0.0;
                  continue;
                }
                std::memcpy(Hpp_inv_all.data() + 6 * t, Hinv, sizeof(double) * 6);
                gp_all[3 * t + 0] = gp[0]; gp_all[3 * t + 1] = gp[1]; gp_all[3 * t + 2] = gp[2];

                const int nf = static_cast<int>(cams_t.size());
                const int ng = static_cast<int>(grps_t.size());
                W_c.resize(nf * 18);
                for (int a = 0; a < nf; ++a) {
                  const double* Eta = Et_c.data() + 18 * a;
                  double* Wa = W_c.data() + 18 * a;
                  double* gc = ck.gc.data() + 6 * cams_t[a];
                  for (int r = 0; r < 6; ++r) {
                    const double e0 = Eta[r], e1 = Eta[6 + r], e2 = Eta[12 + r];
                    const double w0 = e0 * Hinv[0] + e1 * Hinv[1] + e2 * Hinv[2];
                    const double w1 = e0 * Hinv[1] + e1 * Hinv[3] + e2 * Hinv[4];
                    const double w2 = e0 * Hinv[2] + e1 * Hinv[4] + e2 * Hinv[5];
                    Wa[3 * r + 0] = w0; Wa[3 * r + 1] = w1; Wa[3 * r + 2] = w2;
                    gc[r] -= w0 * gp[0] + w1 * gp[1] + w2 * gp[2];
                  }
                }
                W_k.resize(ng * 3 * kMaxIntrinsics);
                for (int s = 0; s < ng; ++s) {
                  const IntGroupData& grp = P.groups[grps_t[s]];
                  const int mk = grp.num_active, koff = grp.active_offset;
                  const double* Etk = Et_k.data() + s * 3 * kMaxIntrinsics;
                  double* Wk = W_k.data() + s * 3 * kMaxIntrinsics;
                  for (int l = 0; l < mk; ++l) {
                    const double e0 = Etk[l];
                    const double e1 = Etk[kMaxIntrinsics + l];
                    const double e2 = Etk[2 * kMaxIntrinsics + l];
                    const double w0 = e0 * Hinv[0] + e1 * Hinv[1] + e2 * Hinv[2];
                    const double w1 = e0 * Hinv[1] + e1 * Hinv[3] + e2 * Hinv[4];
                    const double w2 = e0 * Hinv[2] + e1 * Hinv[4] + e2 * Hinv[5];
                    Wk[3 * l + 0] = w0; Wk[3 * l + 1] = w1; Wk[3 * l + 2] = w2;
                    ck.gk[koff + l] -= w0 * gp[0] + w1 * gp[1] + w2 * gp[2];
                  }
                }

                // Subtract S_cc -= W_c * Et_c
                for (int a = 0; a < nf; ++a) {
                  const int ca = cams_t[a];
                  const double* Wa = W_c.data() + 18 * a;
                  if (tier == SharedTier::kIterativePcg) {
                    const double* Eta = Et_c.data() + 18 * a;
                    Mat6& Sii = ck.s_diag_cc[ca];
#if THEIA_FAST_BA_ARM64_NEON
                    SubMat6x3_Compact_Neon<SchurScalar>(Sii.data(), Wa, Eta);
#else
                    for (int r = 0; r < 6; ++r)
                      for (int c = 0; c < 6; ++c)
                        Sii(r, c) -= static_cast<SchurScalar>(
                            Wa[3 * r] * Eta[c] + Wa[3 * r + 1] * Eta[6 + c] +
                            Wa[3 * r + 2] * Eta[12 + c]);
#endif
                  } else {
                    for (int b = a; b < nf; ++b) {
                      const int cb = cams_t[b];
                      const double* Etb = Et_c.data() + 18 * b;
                      Mat6& Sab = (ca == cb) ? ck.diag_cc[ca] : ck.GetOff(ca, cb);
#if THEIA_FAST_BA_ARM64_NEON
                      SubMat6x3_Compact_Neon<SchurScalar>(Sab.data(), Wa, Etb);
#else
                      for (int r = 0; r < 6; ++r)
                        for (int c = 0; c < 6; ++c)
                          Sab(r, c) -= static_cast<SchurScalar>(
                              Wa[3 * r] * Etb[c] + Wa[3 * r + 1] * Etb[6 + c] +
                              Wa[3 * r + 2] * Etb[12 + c]);
#endif
                    }
                  }
                  // Subtract S_ck -= W_c * Et_k (not needed for PCG)
                  if (tier != SharedTier::kIterativePcg) {
                    for (int s = 0; s < ng; ++s) {
                      const IntGroupData& grp = P.groups[grps_t[s]];
                      const int mk = grp.num_active, koff = grp.active_offset;
                      const double* Etk = Et_k.data() + s * 3 * kMaxIntrinsics;
                      for (int r = 0; r < 6; ++r)
                        for (int l = 0; l < mk; ++l)
                          ck.S_ck(6 * ca + r, koff + l) -=
                              Wa[3 * r] * Etk[l] +
                              Wa[3 * r + 1] * Etk[kMaxIntrinsics + l] +
                              Wa[3 * r + 2] * Etk[2 * kMaxIntrinsics + l];
                    }
                  }
                }
                // Subtract S_kk -= W_k * Et_k
                for (int s1 = 0; s1 < ng; ++s1) {
                  const IntGroupData& g1 = P.groups[grps_t[s1]];
                  const int mk1 = g1.num_active, off1 = g1.active_offset;
                  const double* W1 = W_k.data() + s1 * 3 * kMaxIntrinsics;
                  const int s2_beg = (tier == SharedTier::kIterativePcg) ? s1 : 0;
                  const int s2_end = (tier == SharedTier::kIterativePcg) ? (s1 + 1) : ng;
                  for (int s2 = s2_beg; s2 < s2_end; ++s2) {
                    const IntGroupData& g2 = P.groups[grps_t[s2]];
                    const int mk2 = g2.num_active, off2 = g2.active_offset;
                    const double* E2 = Et_k.data() + s2 * 3 * kMaxIntrinsics;
                    for (int l1 = 0; l1 < mk1; ++l1)
                      for (int l2 = 0; l2 < mk2; ++l2)
                        ck.S_kk(off1 + l1, off2 + l2) -=
                            W1[3 * l1] * E2[l2] +
                            W1[3 * l1 + 1] * E2[kMaxIntrinsics + l2] +
                            W1[3 * l1 + 2] * E2[2 * kMaxIntrinsics + l2];
                  }
                }
              }
            }
          });

      // Reduce chunks
      for (int ch = 0; ch < n_chunks; ++ch) {
        const auto& ck = chunks[ch];
        for (int i = 0; i < 6 * N; ++i) {
          g_c[i] += ck.gc[i];
          raw_cam_diag[i] += chunk_raw_cam_diag[ch][i];
        }
        for (int i = 0; i < M; ++i) g_k[i] += ck.gk[i];
        S_kk += ck.S_kk;
        B_kk += ck.B_kk;
        if (tier != SharedTier::kIterativePcg) S_ck += ck.S_ck;
        for (int i = 0; i < N; ++i) {
          bcc_diag[i] += ck.diag_cc[i];
          if (tier == SharedTier::kIterativePcg) pcg_s_diag[i] += ck.s_diag_cc[i];
        }
        auto& off_dst = chunks[ch].off_dst;
        if (tier == SharedTier::kBlockSparse) {
          for (size_t idx = off_dst.size(); idx < ck.off_keys.size(); ++idx) {
            bool transpose = false;
            const int block = bsc.FindBlock(
                static_cast<int>(ck.off_keys[idx] >> 32),
                static_cast<int>(ck.off_keys[idx] & 0xffffffffu), &transpose);
            off_dst.emplace_back(block, transpose);
          }
        }
        for (const int32_t idx : ck.used) {
          const uint64_t key = ck.off_keys[idx];
          const int ca = static_cast<int>(key >> 32);
          const int cb = static_cast<int>(key & 0xffffffffu);
          if (tier == SharedTier::kSkyline) {
            S_sky.Block(ca, cb) += ck.off_vals[idx];
          } else if (tier == SharedTier::kBlockSparse) {
            const auto& [block, transpose] = off_dst[idx];
            bsc.AddToBlock(block, transpose, ck.off_vals[idx]);
          }
        }
      }
    }

    // 4. LM diagonal damping on cameras & shared intrinsics
    for (int i = 0; i < N; ++i) {
      Mat6& Bii = bcc_diag[i];
      for (int d = 0; d < 6; ++d) {
        const bool dof_fixed = (d < 3 && fix_pos) || (d >= 3 && fix_ori);
        if (dof_fixed) {
          Bii.row(d).setZero();
          Bii.col(d).setZero();
          Bii(d, d) = SchurScalar(1);
          g_c[6 * i + d] = 0.0;
          cam_diag[6 * i + d] = 0.0;
        } else {
          const double dv = std::max(raw_cam_diag[6 * i + d], 1e-6);
          cam_diag[6 * i + d] = dv;
          Bii(d, d) += static_cast<SchurScalar>(lambda * dv + 1e-9);
        }
      }
      if (tier == SharedTier::kSkyline) {
        S_sky.Block(i, i) += Bii;
      } else if (tier == SharedTier::kBlockSparse) {
        bsc.AddDiagonalBlock(i, Bii);
      } else {
        pcg_s_diag[i] += Bii;
      }
    }
    for (int m = 0; m < M; ++m) {
      const double dv = std::max(B_kk(m, m), 1e-6);
      k_diag[m] = dv;
      const double damp = lambda * dv + 1e-9;
      S_kk(m, m) += damp;
      B_kk(m, m) += damp;
    }

    // 5. Solve Arrowhead System or Matrix-Free Joint PCG
    bool spd = true;
    if (tier != SharedTier::kIterativePcg) {
      if (N == 0) {
        Eigen::MatrixXd A = 0.5 * (S_kk + S_kk.transpose());
        Eigen::LLT<Eigen::MatrixXd> llt(A);
        if (llt.info() != Eigen::Success) {
          spd = false;
        } else {
          Eigen::Map<const Eigen::VectorXd> rk(g_k.data(), M);
          Eigen::Map<Eigen::VectorXd> dk(dx_k.data(), M);
          dk = llt.solve(rk);
        }
      } else {
        spd = (tier == SharedTier::kSkyline) ? S_sky.Factorize()
                                             : bsc.Factorize(num_threads);
        if (spd) {
          auto solve_scc = [&](const double* rhs, double* out) {
            if (tier == SharedTier::kSkyline) {
              S_sky.Solve(rhs, out);
            } else {
              bsc.Solve(rhs, out);
            }
          };
          std::vector<double> z0(6 * N, 0.0);
          solve_scc(g_c.data(), z0.data());

          Eigen::MatrixXd Z(6 * N, M);
          std::vector<double> col_rhs(6 * N), col_sol(6 * N);
          for (int m = 0; m < M; ++m) {
            for (int r = 0; r < 6 * N; ++r) col_rhs[r] = S_ck(r, m);
            solve_scc(col_rhs.data(), col_sol.data());
            for (int r = 0; r < 6 * N; ++r) Z(r, m) = col_sol[r];
          }

          Eigen::MatrixXd A_kk = S_kk - S_ck.transpose() * Z;
          A_kk = 0.5 * (A_kk + A_kk.transpose());
          Eigen::Map<const Eigen::VectorXd> z0_v(z0.data(), 6 * N);
          Eigen::Map<const Eigen::VectorXd> gk_v(g_k.data(), M);
          const Eigen::VectorXd rk = gk_v - S_ck.transpose() * z0_v;

          Eigen::LLT<Eigen::MatrixXd> llt(A_kk);
          if (llt.info() != Eigen::Success) {
            spd = false;
          } else {
            Eigen::Map<Eigen::VectorXd> dk(dx_k.data(), M);
            dk = llt.solve(rk);
            Eigen::Map<Eigen::VectorXd> dc(dx_c.data(), 6 * N);
            dc = z0_v - Z * dk;
            if (!dk.allFinite() || !dc.allFinite()) spd = false;
          }
        }
      }
    } else {
      // Joint Matrix-Free Block-Schur-Jacobi PCG over [dc (6N), dk (M)]
      const int Jdim = 6 * N + M;
      std::vector<double> rhs(Jdim, 0.0), sol(Jdim, 0.0);
      for (int i = 0; i < 6 * N; ++i) rhs[i] = g_c[i];
      for (int m = 0; m < M; ++m) rhs[6 * N + m] = g_k[m];

      std::vector<Eigen::Matrix<double, 6, 6>> Mc_inv(N);
      for (int i = 0; i < N; ++i) {
        Eigen::Matrix<double, 6, 6> Mi = pcg_s_diag[i].template cast<double>();
        Mi = 0.5 * (Mi + Mi.transpose());
        Eigen::LDLT<Eigen::Matrix<double, 6, 6>> ldlt(Mi);
        if (ldlt.info() == Eigen::Success && ldlt.isPositive()) {
          Mc_inv[i] = ldlt.solve(Eigen::Matrix<double, 6, 6>::Identity());
        } else {
          Mc_inv[i].setZero();
          for (int d = 0; d < 6; ++d)
            Mc_inv[i](d, d) = (Mi(d, d) > 1e-12) ? (1.0 / Mi(d, d)) : 1.0;
        }
      }
      Eigen::MatrixXd Mk = 0.5 * (S_kk + S_kk.transpose());
      Eigen::LDLT<Eigen::MatrixXd> ldlt_k(Mk);
      Eigen::MatrixXd Mk_inv = Eigen::MatrixXd::Identity(M, M);
      if (ldlt_k.info() == Eigen::Success && ldlt_k.isPositive()) {
        Mk_inv = ldlt_k.solve(Eigen::MatrixXd::Identity(M, M));
      }

      auto apply_precond = [&](const std::vector<double>& r, std::vector<double>& z) {
        for (int i = 0; i < N; ++i) {
          Eigen::Map<const Eigen::Matrix<double, 6, 1>> ri(r.data() + 6 * i);
          Eigen::Map<Eigen::Matrix<double, 6, 1>> zi(z.data() + 6 * i);
          zi.noalias() = Mc_inv[i] * ri;
          if (fix_pos) zi[0] = zi[1] = zi[2] = 0.0;
          if (fix_ori) zi[3] = zi[4] = zi[5] = 0.0;
        }
        Eigen::Map<const Eigen::VectorXd> rk(r.data() + 6 * N, M);
        Eigen::Map<Eigen::VectorXd> zk(z.data() + 6 * N, M);
        zk.noalias() = Mk_inv * rk;
      };

      auto apply_S = [&](const std::vector<double>& v, std::vector<double>& y) {
        for (int i = 0; i < N; ++i) {
          Eigen::Map<const Eigen::Matrix<double, 6, 1>> vi(v.data() + 6 * i);
          Eigen::Map<Eigen::Matrix<double, 6, 1>> yi(y.data() + 6 * i);
          yi.noalias() = bcc_diag[i].template cast<double>() * vi;
        }
        Eigen::Map<const Eigen::VectorXd> vk(v.data() + 6 * N, M);
        Eigen::Map<Eigen::VectorXd> yk(y.data() + 6 * N, M);
        yk.noalias() = B_kk * vk;
        for (const auto& [a, b, Hab] : pcg_rel_off) {
          Eigen::Map<const Eigen::Matrix<double, 6, 1>> va(v.data() + 6 * a);
          Eigen::Map<const Eigen::Matrix<double, 6, 1>> vb(v.data() + 6 * b);
          Eigen::Map<Eigen::Matrix<double, 6, 1>> ya(y.data() + 6 * a);
          Eigen::Map<Eigen::Matrix<double, 6, 1>> yb(y.data() + 6 * b);
          ya.noalias() += Hab * vb;
          yb.noalias() += Hab.transpose() * va;
        }
        if (T > 0) {
          ParallelForChunks(
              num_threads, T, 512,
              [&](const int begin, const int end, const int chunk) {
                auto& ly = pcg_ty[chunk];
                std::fill(ly.begin(), ly.end(), 0.0);
                for (int t = begin; t < end; ++t) {
                  const double* Hinv = Hpp_inv_all.data() + 6 * t;
                  const int oa = P.track_obs_off[t], ob = P.track_obs_off[t + 1];
                  double u0 = 0.0, u1 = 0.0, u2 = 0.0;
                  for (int o = oa; o < ob; ++o) {
                    const int cid = P.obs_cam[o];
                    const IntGroupData& grp = P.groups[P.cams[cid].group_idx];
                    const int mk = grp.num_active, koff = grp.active_offset;
                    const double* R = P.cams[cid].R;
                    const CachedVarObsJ& J = obs_j[o];
                    double dqx = 0.0, dqy = 0.0, dqz = 0.0;
                    if (cid < N) {
                      const double* vc = v.data() + 6 * cid;
                      dqx = (fix_pos ? 0.0 : -(R[0] * vc[0] + R[1] * vc[1] + R[2] * vc[2])) +
                            (fix_ori ? 0.0 : (vc[4] * J.qz - vc[5] * J.qy));
                      dqy = (fix_pos ? 0.0 : -(R[3] * vc[0] + R[4] * vc[1] + R[5] * vc[2])) +
                            (fix_ori ? 0.0 : (vc[5] * J.qx - vc[3] * J.qz));
                      dqz = (fix_pos ? 0.0 : -(R[6] * vc[0] + R[7] * vc[1] + R[8] * vc[2])) +
                            (fix_ori ? 0.0 : (vc[3] * J.qy - vc[4] * J.qx));
                    }
                    double dr0 = J.j00 * dqx + J.j01 * dqy + J.j02 * dqz;
                    double dr1 = J.j10 * dqx + J.j11 * dqy + J.j12 * dqz;
                    if (mk > 0) {
                      const float* jk = obs_jk.data() + obs_jk_off[o];
                      const double* vkg = v.data() + 6 * N + koff;
                      for (int l = 0; l < mk; ++l) {
                        dr0 += static_cast<double>(jk[l]) * vkg[l];
                        dr1 += static_cast<double>(jk[mk + l]) * vkg[l];
                      }
                      // Also add B_ck coupling (cam <-> k) directly into ly with negative sign!
                      if (cid < N) {
                        double drk0 = 0.0, drk1 = 0.0;
                        for (int l = 0; l < mk; ++l) {
                          drk0 += static_cast<double>(jk[l]) * vkg[l];
                          drk1 += static_cast<double>(jk[mk + l]) * vkg[l];
                        }
                        const double qk0 = J.j00 * drk0 + J.j10 * drk1;
                        const double qk1 = J.j01 * drk0 + J.j11 * drk1;
                        const double qk2 = J.j02 * drk0 + J.j12 * drk1;
                        double* yc = ly.data() + 6 * cid;
                        if (!fix_pos) {
                          yc[0] -= -(R[0] * qk0 + R[3] * qk1 + R[6] * qk2);
                          yc[1] -= -(R[1] * qk0 + R[4] * qk1 + R[7] * qk2);
                          yc[2] -= -(R[2] * qk0 + R[5] * qk1 + R[8] * qk2);
                        }
                        if (!fix_ori) {
                          yc[3] -= -qk1 * J.qz + qk2 * J.qy;
                          yc[4] -=  qk0 * J.qz - qk2 * J.qx;
                          yc[5] -= -qk0 * J.qy + qk1 * J.qx;
                        }
                        const double drc0 = J.j00 * dqx + J.j01 * dqy + J.j02 * dqz;
                        const double drc1 = J.j10 * dqx + J.j11 * dqy + J.j12 * dqz;
                        double* ykg = ly.data() + 6 * N + koff;
                        for (int l = 0; l < mk; ++l) {
                          ykg[l] -= static_cast<double>(jk[l]) * drc0 +
                                    static_cast<double>(jk[mk + l]) * drc1;
                        }
                      }
                    }
                    const double v0 = J.j00 * dr0 + J.j10 * dr1;
                    const double v1 = J.j01 * dr0 + J.j11 * dr1;
                    const double v2 = J.j02 * dr0 + J.j12 * dr1;
                    u0 += R[0] * v0 + R[3] * v1 + R[6] * v2;
                    u1 += R[1] * v0 + R[4] * v1 + R[7] * v2;
                    u2 += R[2] * v0 + R[5] * v1 + R[8] * v2;
                    if (J.depth_w != 0.0f && cid < N) {
                      const double vd = static_cast<double>(J.depth_w) *
                                        static_cast<double>(J.depth_w) * dqz;
                      u0 += R[6] * vd; u1 += R[7] * vd; u2 += R[8] * vd;
                    }
                  }
                  const double w0 = Hinv[0] * u0 + Hinv[1] * u1 + Hinv[2] * u2;
                  const double w1 = Hinv[1] * u0 + Hinv[3] * u1 + Hinv[4] * u2;
                  const double w2 = Hinv[2] * u0 + Hinv[4] * u1 + Hinv[5] * u2;
                  for (int o = oa; o < ob; ++o) {
                    const int cid = P.obs_cam[o];
                    const IntGroupData& grp = P.groups[P.cams[cid].group_idx];
                    const int mk = grp.num_active, koff = grp.active_offset;
                    const double* R = P.cams[cid].R;
                    const CachedVarObsJ& J = obs_j[o];
                    const double dqw_x = R[0] * w0 + R[1] * w1 + R[2] * w2;
                    const double dqw_y = R[3] * w0 + R[4] * w1 + R[5] * w2;
                    const double dqw_z = R[6] * w0 + R[7] * w1 + R[8] * w2;
                    const double dr0 = J.j00 * dqw_x + J.j01 * dqw_y + J.j02 * dqw_z;
                    const double dr1 = J.j10 * dqw_x + J.j11 * dqw_y + J.j12 * dqw_z;
                    if (cid < N) {
                      const double q0 = J.j00 * dr0 + J.j10 * dr1;
                      const double q1 = J.j01 * dr0 + J.j11 * dr1;
                      const double q2 = J.j02 * dr0 + J.j12 * dr1;
                      double* yc = ly.data() + 6 * cid;
                      if (!fix_pos) {
                        yc[0] += -(R[0] * q0 + R[3] * q1 + R[6] * q2);
                        yc[1] += -(R[1] * q0 + R[4] * q1 + R[7] * q2);
                        yc[2] += -(R[2] * q0 + R[5] * q1 + R[8] * q2);
                      }
                      if (!fix_ori) {
                        yc[3] += -q1 * J.qz + q2 * J.qy;
                        yc[4] +=  q0 * J.qz - q2 * J.qx;
                        yc[5] += -q0 * J.qy + q1 * J.qx;
                      }
                      if (J.depth_w != 0.0f) {
                        const double vd = static_cast<double>(J.depth_w) *
                                          static_cast<double>(J.depth_w) * dqw_z;
                        if (!fix_pos) {
                          yc[0] += -R[6] * vd; yc[1] += -R[7] * vd; yc[2] += -R[8] * vd;
                        }
                        if (!fix_ori) {
                          yc[3] += vd * J.qy; yc[4] += -vd * J.qx;
                        }
                      }
                    }
                    if (mk > 0) {
                      const float* jk = obs_jk.data() + obs_jk_off[o];
                      double* ykg = ly.data() + 6 * N + koff;
                      for (int l = 0; l < mk; ++l) {
                        ykg[l] += static_cast<double>(jk[l]) * dr0 +
                                  static_cast<double>(jk[mk + l]) * dr1;
                      }
                    }
                  }
                }
              });
          for (int ch = 0; ch < n_chunks; ++ch) {
            const auto& ly = pcg_ty[ch];
            for (int i = 0; i < Jdim; ++i) y[i] -= ly[i];
          }
        }
        if (fix_pos || fix_ori) {
          for (int i = 0; i < N; ++i) {
            if (fix_pos) { y[6 * i] = v[6 * i]; y[6 * i + 1] = v[6 * i + 1]; y[6 * i + 2] = v[6 * i + 2]; }
            if (fix_ori) { y[6 * i + 3] = v[6 * i + 3]; y[6 * i + 4] = v[6 * i + 4]; y[6 * i + 5] = v[6 * i + 5]; }
          }
        }
      };

      std::vector<double> r = rhs, z(Jdim, 0.0), p(Jdim, 0.0), Ap(Jdim, 0.0);
      double rhs_n2 = 0.0;
      for (int i = 0; i < Jdim; ++i) rhs_n2 += r[i] * r[i];
      const double rhs_norm = std::sqrt(rhs_n2);
      if (rhs_norm > 0.0) {
        const double stop_norm = std::max(1e-12, 1e-1 * rhs_norm);
        apply_precond(r, z);
        p = z;
        double rz = 0.0;
        for (int i = 0; i < Jdim; ++i) rz += r[i] * z[i];
        if (!(rz > 0.0) || !std::isfinite(rz)) {
          spd = false;
        } else {
          for (int cg = 0; cg < 100; ++cg) {
            apply_S(p, Ap);
            double pAp = 0.0;
            for (int i = 0; i < Jdim; ++i) pAp += p[i] * Ap[i];
            if (!(pAp > 0.0) || !std::isfinite(pAp)) break;
            const double alpha = rz / pAp;
            double r_n2 = 0.0;
            for (int i = 0; i < Jdim; ++i) {
              sol[i] += alpha * p[i];
              r[i] -= alpha * Ap[i];
              r_n2 += r[i] * r[i];
            }
            if (std::sqrt(r_n2) <= stop_norm) break;
            apply_precond(r, z);
            double rz_new = 0.0;
            for (int i = 0; i < Jdim; ++i) rz_new += r[i] * z[i];
            if (!(rz_new > 0.0) || !std::isfinite(rz_new)) break;
            const double beta = rz_new / rz;
            for (int i = 0; i < Jdim; ++i) p[i] = z[i] + beta * p[i];
            rz = rz_new;
          }
        }
        for (int i = 0; i < 6 * N; ++i) {
          dx_c[i] = sol[i];
          if (!std::isfinite(dx_c[i])) spd = false;
        }
        for (int m = 0; m < M; ++m) {
          dx_k[m] = sol[6 * N + m];
          if (!std::isfinite(dx_k[m])) spd = false;
        }
      }
    }

    if (!spd) {
      lambda = std::min(1e10, lambda * nu);
      nu *= 2.0;
      continue;
    }

    // 6. Trial state + back-substitution
    double pred_red_cam = 0.0;
    for (int i = 0; i < P.num_cams; ++i) {
      trial_cams[i] = P.cams[i];
      if (i < N) {
        const double* dx = dx_c.data() + 6 * i;
        for (int d = 0; d < 6; ++d)
          pred_red_cam += 0.5 * dx[d] * (lambda * cam_diag[6 * i + d] * dx[d] + g_c[6 * i + d]);
        if (!fix_pos) {
          trial_cams[i].c[0] += dx[0];
          trial_cams[i].c[1] += dx[1];
          trial_cams[i].c[2] += dx[2];
        }
        if (!fix_ori) LeftExpMulRot(dx + 3, P.cams[i].R, trial_cams[i].R);
      }
    }
    trial_groups = P.groups;
    for (int g = 0; g < P.num_groups; ++g) {
      auto& grp = trial_groups[g];
      if (grp.num_active == 0) continue;
      for (int l = 0; l < grp.num_active; ++l) {
        const int m = grp.active_offset + l;
        pred_red_cam += 0.5 * dx_k[m] * (lambda * k_diag[m] * dx_k[m] + g_k[m]);
        const int ki = grp.active_idx[l];
        grp.K[ki] = std::clamp(grp.K[ki] + dx_k[m], grp.lb[l], grp.ub[l]);
      }
    }

    const int bsub_chunks = (T > 0) ? NumParallelChunks(num_threads, T, 512) : 1;
    std::vector<double> pred_pt_chunks(bsub_chunks, 0.0);
    if (T > 0) {
      ParallelForChunks(
          num_threads, T, 512,
          [&](const int begin, const int end, const int chunk) {
            double local_pred = 0.0;
            for (int t = begin; t < end; ++t) {
              const double* Hinv = Hpp_inv_all.data() + 6 * t;
              double rhs[3] = {gp_all[3 * t], gp_all[3 * t + 1], gp_all[3 * t + 2]};
              const int oa = P.track_obs_off[t], ob = P.track_obs_off[t + 1];
              for (int o = oa; o < ob; ++o) {
                const int cid = P.obs_cam[o];
                const IntGroupData& grp = P.groups[P.cams[cid].group_idx];
                const int mk = grp.num_active, koff = grp.active_offset;
                if (cid >= N && mk == 0) continue;
                const double* R = P.cams[cid].R;
                const CachedVarObsJ& J = obs_j[o];
                double dqx = 0.0, dqy = 0.0, dqz = 0.0;
                if (cid < N) {
                  const double* dxc = dx_c.data() + 6 * cid;
                  dqx = (fix_pos ? 0.0 : -(R[0] * dxc[0] + R[1] * dxc[1] + R[2] * dxc[2])) +
                        (fix_ori ? 0.0 : (dxc[4] * J.qz - dxc[5] * J.qy));
                  dqy = (fix_pos ? 0.0 : -(R[3] * dxc[0] + R[4] * dxc[1] + R[5] * dxc[2])) +
                        (fix_ori ? 0.0 : (dxc[5] * J.qx - dxc[3] * J.qz));
                  dqz = (fix_pos ? 0.0 : -(R[6] * dxc[0] + R[7] * dxc[1] + R[8] * dxc[2])) +
                        (fix_ori ? 0.0 : (dxc[3] * J.qy - dxc[4] * J.qx));
                }
                double dr0 = J.j00 * dqx + J.j01 * dqy + J.j02 * dqz;
                double dr1 = J.j10 * dqx + J.j11 * dqy + J.j12 * dqz;
                if (mk > 0) {
                  const float* jk = obs_jk.data() + obs_jk_off[o];
                  for (int l = 0; l < mk; ++l) {
                    dr0 += static_cast<double>(jk[l]) * dx_k[koff + l];
                    dr1 += static_cast<double>(jk[mk + l]) * dx_k[koff + l];
                  }
                }
                const double v0 = J.j00 * dr0 + J.j10 * dr1;
                const double v1 = J.j01 * dr0 + J.j11 * dr1;
                const double v2 = J.j02 * dr0 + J.j12 * dr1;
                rhs[0] -= R[0] * v0 + R[3] * v1 + R[6] * v2;
                rhs[1] -= R[1] * v0 + R[4] * v1 + R[7] * v2;
                rhs[2] -= R[2] * v0 + R[5] * v1 + R[8] * v2;
                if (J.depth_w != 0.0f && cid < N) {
                  const double vd = static_cast<double>(J.depth_w) *
                                    static_cast<double>(J.depth_w) * dqz;
                  rhs[0] -= R[6] * vd; rhs[1] -= R[7] * vd; rhs[2] -= R[8] * vd;
                }
              }
              const double dx0 = Hinv[0] * rhs[0] + Hinv[1] * rhs[1] + Hinv[2] * rhs[2];
              const double dx1 = Hinv[1] * rhs[0] + Hinv[3] * rhs[1] + Hinv[4] * rhs[2];
              const double dx2 = Hinv[2] * rhs[0] + Hinv[4] * rhs[1] + Hinv[5] * rhs[2];
              local_pred +=
                  0.5 * (dx0 * (lambda * pt_diag[3 * t + 0] * dx0 + gp_all[3 * t + 0]) +
                         dx1 * (lambda * pt_diag[3 * t + 1] * dx1 + gp_all[3 * t + 1]) +
                         dx2 * (lambda * pt_diag[3 * t + 2] * dx2 + gp_all[3 * t + 2]));
              trial_px[t] = P.pt_x[t] + dx0;
              trial_py[t] = P.pt_y[t] + dx1;
              trial_pz[t] = P.pt_z[t] + dx2;
            }
            pred_pt_chunks[chunk] = local_pred;
          });
    }
    double pred_red_pt = 0.0;
    for (double v : pred_pt_chunks) pred_red_pt += v;

    int trial_invalid = 0;
    const double trial_cost = EvaluateVarCost(
        P, opts, trial_cams, trial_groups, trial_px, trial_py, trial_pz, num_threads,
        &trial_invalid);
    const double pred_red = std::max(pred_red_cam + pred_red_pt, 1e-12);
    const double rho = (cur_cost - trial_cost) / pred_red;

    if (trial_invalid <= cur_invalid && std::isfinite(trial_cost) &&
        trial_cost < cur_cost) {
      const double rel_dec = (cur_cost - trial_cost) / std::max(cur_cost, 1e-12);
      P.cams.swap(trial_cams);
      P.groups.swap(trial_groups);
      P.pt_x.swap(trial_px);
      P.pt_y.swap(trial_py);
      P.pt_z.swap(trial_pz);
      cur_cost = trial_cost;
      cur_invalid = trial_invalid;
      const double tmp = 2.0 * rho - 1.0;
      lambda = std::max(1e-9, lambda * std::max(1.0 / 3.0, 1.0 - tmp * tmp * tmp));
      nu = 2.0;
      if (rel_dec < opts.function_tolerance) break;
    } else {
      if (RejectedLmStepHasConverged(cur_cost, trial_cost, pred_red,
                                     opts.function_tolerance)) {
        break;
      }
      lambda = std::min(1e10, lambda * nu);
      nu *= 2.0;
    }
  }

  summary->final_cost = cur_cost;
  summary->setup_time_in_seconds = setup_time_s;
  summary->solve_time_in_seconds = solve_timer.ElapsedTimeInSeconds();
  summary->success = std::isfinite(cur_cost);

  const char* tname = (tier == SharedTier::kSkyline)
                          ? "SharedBorder-Skyline"
                          : (tier == SharedTier::kBlockSparse
                                 ? "SharedBorder-BlockSparseAMD"
                                 : "SharedBorder-SchurJacobiPCG");
  LOG_IF(INFO, opts.verbose)
      << "FastBundleAdjusterVarIntrinsics (" << tname << ", "
      << (std::is_same_v<SchurScalar, float> ? "fp32-mixed" : "fp64") << ", "
      << (UseKernels() ? kKernelName : "scalar") << ", "
      << num_threads << " thr): cams=" << N << " shared_k=" << M
      << " tracks=" << T << " obs=" << P.num_obs
      << " setup=" << setup_time_s << "s solve=" << summary->solve_time_in_seconds
      << "s cost=" << summary->initial_cost << " -> " << summary->final_cost;
}

std::vector<int> ComputeRcmOrderVar(const int n,
                                    const std::vector<std::vector<int>>& adj) {
  std::vector<int> order;
  order.reserve(n);
  std::vector<uint8_t> visited(n, 0);
  for (int start = 0; start < n; ++start) {
    if (visited[start]) continue;
    int best = start;
    for (int i = start + 1; i < n; ++i) {
      if (!visited[i] && adj[i].size() < adj[best].size()) best = i;
    }
    std::queue<int> q;
    q.push(best);
    visited[best] = 1;
    while (!q.empty()) {
      const int u = q.front();
      q.pop();
      order.push_back(u);
      std::vector<int> nbrs;
      for (int v : adj[u]) {
        if (!visited[v]) {
          visited[v] = 1;
          nbrs.push_back(v);
        }
      }
      std::sort(nbrs.begin(), nbrs.end(), [&](int a, int b) {
        return adj[a].size() < adj[b].size();
      });
      for (int v : nbrs) q.push(v);
    }
  }
  std::reverse(order.begin(), order.end());
  return order;
}

}  // namespace

bool TryFastBundleAdjustVarIntrinsics(
    const BundleAdjustmentOptions& options,
    const std::unordered_set<ViewId>& var_view_ids,
    const std::unordered_set<ViewId>& const_view_ids,
    const std::unordered_set<TrackId>& var_track_ids,
    const std::unordered_set<TrackId>& const_track_ids,
    const std::vector<RelativePoseConstraint>& relative_pose_constraints,
    Reconstruction* reconstruction,
    BundleAdjustmentSummary* summary) {
  CHECK_NOTNULL(reconstruction);
  CHECK_NOTNULL(summary);

  if (options.use_inverse_depth_parametrization ||
      options.orthographic_camera) {
    return false;
  }

  Timer setup_timer;

  // 1. Collect free views & fixed views
  std::vector<ViewId> free_vids;
  free_vids.reserve(var_view_ids.size());
  for (const ViewId vid : var_view_ids) {
    if (const_view_ids.count(vid) != 0) continue;
    const View* v = reconstruction->View(vid);
    if (v == nullptr || !v->IsEstimated()) continue;
    if (v->Camera().GetCameraIntrinsicsModelType() ==
        CameraIntrinsicsModelType::ORTHOGRAPHIC) {
      return false;
    }
    free_vids.push_back(vid);
  }
  std::sort(free_vids.begin(), free_vids.end());
  const int num_free = static_cast<int>(free_vids.size());

  std::unordered_map<ViewId, int> vid_to_idx;
  vid_to_idx.reserve(free_vids.size() + const_view_ids.size() + 16);
  std::vector<ViewId> all_vids = free_vids;
  std::vector<const View*> all_view_ptrs;
  all_view_ptrs.reserve(free_vids.size() + const_view_ids.size() + 16);
  for (int i = 0; i < num_free; ++i) {
    vid_to_idx[free_vids[i]] = i;
    all_view_ptrs.push_back(reconstruction->View(free_vids[i]));
  }
  auto ensure_fixed_view = [&](const ViewId vid) -> int {
    auto it = vid_to_idx.find(vid);
    if (it != vid_to_idx.end()) return it->second;
    const View* v = reconstruction->View(vid);
    if (v == nullptr || !v->IsEstimated()) return -1;
    if (v->Camera().GetCameraIntrinsicsModelType() ==
        CameraIntrinsicsModelType::ORTHOGRAPHIC) {
      return -2;
    }
    const int idx = static_cast<int>(all_vids.size());
    vid_to_idx[vid] = idx;
    all_vids.push_back(vid);
    all_view_ptrs.push_back(v);
    return idx;
  };
  for (const ViewId vid : const_view_ids) {
    if (ensure_fixed_view(vid) == -2) return false;
  }

  // 2. Gather variable tracks, raw observations, and constant-track obs
  struct RawObs {
    int cam_idx;
    int track_idx;
    double u, v;
    double si00, si01, si10, si11;
    double depth_prior, depth_sqrt_info;
  };
  std::vector<TrackId> active_var_tids;
  active_var_tids.reserve(var_track_ids.size());
  std::vector<Eigen::Vector3d> raw_pts;
  raw_pts.reserve(var_track_ids.size());
  std::vector<RawObs> raw_obs;
  raw_obs.reserve(var_track_ids.size() * 8);

  bool all_identity_cov = true;
  bool has_any_depth_prior = false;
  bool has_any_point_prior = false;
  std::vector<VarConstObs> const_obs;

  for (const TrackId tid : var_track_ids) {
    if (const_track_ids.count(tid) != 0) continue;
    const Track* tr = reconstruction->Track(tid);
    if (tr == nullptr || !tr->IsEstimated()) continue;
    const Eigen::Vector4d& hpt = tr->Point();
    if (!hpt.allFinite() || std::abs(hpt[3]) < 1e-12) return false;
    const Eigen::Vector3d pt3 = hpt.head<3>() / hpt[3];
    const int t_idx = static_cast<int>(active_var_tids.size());
    const size_t obs_start = raw_obs.size();
    for (const ViewId vid : tr->ViewIds()) {
      const int c_idx = ensure_fixed_view(vid);
      if (c_idx == -2) return false;
      if (c_idx < 0) continue;
      const Feature* feat = all_view_ptrs[c_idx]->GetFeature(tid);
      if (feat == nullptr) continue;
      double si00 = 1.0, si01 = 0.0, si10 = 0.0, si11 = 1.0;
      if (!IsIdentityCov2x2(feat->covariance_)) {
        const Eigen::Matrix2d si = feat->SqrtInformation();
        si00 = si(0, 0); si01 = si(0, 1); si10 = si(1, 0); si11 = si(1, 1);
        all_identity_cov = false;
      }
      double dp = 0.0, dsi = 0.0;
      if (options.use_depth_priors && feat->depth_prior() != 0.0 &&
          feat->depth_prior_variance() > 0.0) {
        dp = feat->depth_prior();
        dsi = 1.0 / std::sqrt(feat->depth_prior_variance());
        has_any_depth_prior = true;
      }
      raw_obs.push_back({c_idx, t_idx, feat->point_.x(), feat->point_.y(),
                         si00, si01, si10, si11, dp, dsi});
    }
    if (raw_obs.size() == obs_start) continue;
    active_var_tids.push_back(tid);
    raw_pts.push_back(pt3);
    if (options.use_point_priors && tr->HasPositionPrior()) {
      if (options.use_homogeneous_point_parametrization) {
        has_any_point_prior = true;
      } else {
        LOG_FIRST_N(WARNING, 1)
            << "Point priors (use_point_priors) require "
               "use_homogeneous_point_parametrization and are ignored.";
      }
    }
  }

  for (const TrackId tid : const_track_ids) {
    const Track* tr = reconstruction->Track(tid);
    if (tr == nullptr || !tr->IsEstimated()) continue;
    const Eigen::Vector4d& hpt = tr->Point();
    if (!hpt.allFinite()) continue;
    const bool at_infinity = std::abs(hpt[3]) < 1e-12;
    const Eigen::Vector3d pt3 = hpt.head<3>() / hpt[3];
    for (const ViewId vid : tr->ViewIds()) {
      auto it = vid_to_idx.find(vid);
      if (it == vid_to_idx.end()) continue;
      // As for variable tracks at infinity, which fall back.
      if (at_infinity) return false;
      const Feature* feat = reconstruction->View(vid)->GetFeature(tid);
      if (feat == nullptr) continue;
      const Eigen::Matrix2d si = feat->SqrtInformation();
      double dp = 0.0, dsi = 0.0;
      if (options.use_depth_priors && feat->depth_prior() != 0.0 &&
          feat->depth_prior_variance() > 0.0) {
        dp = feat->depth_prior();
        dsi = 1.0 / std::sqrt(feat->depth_prior_variance());
      }
      const_obs.push_back({it->second, pt3[0], pt3[1], pt3[2], feat->point_.x(),
                           feat->point_.y(), si(0, 0), si(0, 1), si(1, 0),
                           si(1, 1), dp, dsi});
    }
  }

  if (var_track_ids.size() + const_track_ids.size() <
      static_cast<size_t>(reconstruction->NumTracks())) {
    for (int i = 0; i < num_free; ++i) {
      const View* v = all_view_ptrs[i];
      for (const TrackId tid : v->TrackIds()) {
        if (var_track_ids.count(tid) != 0 || const_track_ids.count(tid) != 0) continue;
        const Track* tr = reconstruction->Track(tid);
        if (tr == nullptr || !tr->IsEstimated()) continue;
        const Eigen::Vector4d& hpt = tr->Point();
        if (!hpt.allFinite()) continue;
        if (std::abs(hpt[3]) < 1e-12) return false;
        const Eigen::Vector3d pt3 = hpt.head<3>() / hpt[3];
        const Feature* feat = v->GetFeature(tid);
        if (feat == nullptr) continue;
        double si00 = 1.0, si01 = 0.0, si10 = 0.0, si11 = 1.0;
        if (!IsIdentityCov2x2(feat->covariance_)) {
          const Eigen::Matrix2d si = feat->SqrtInformation();
          si00 = si(0, 0); si01 = si(0, 1); si10 = si(1, 0); si11 = si(1, 1);
        }
        double dp = 0.0, dsi = 0.0;
        if (options.use_depth_priors && feat->depth_prior() != 0.0 &&
            feat->depth_prior_variance() > 0.0) {
          dp = feat->depth_prior();
          dsi = 1.0 / std::sqrt(feat->depth_prior_variance());
        }
        const_obs.push_back({i, pt3[0], pt3[1], pt3[2], feat->point_.x(),
                             feat->point_.y(), si00, si01, si10, si11, dp, dsi});
      }
    }
  }

  std::vector<VarRelEdge> rel_edges;
  for (const auto& rc : relative_pose_constraints) {
    auto iti = vid_to_idx.find(rc.view_id_i);
    auto itj = vid_to_idx.find(rc.view_id_j);
    if (iti == vid_to_idx.end() || itj == vid_to_idx.end()) continue;
    const Camera& cam_i = reconstruction->View(rc.view_id_i)->Camera();
    const Camera& cam_j = reconstruction->View(rc.view_id_j)->Camera();
    const Eigen::Matrix3d Ri = cam_i.GetOrientationAsRotationMatrix();
    const Eigen::Matrix3d Rj = cam_j.GetOrientationAsRotationMatrix();
    const Sophus::SE3d gi(Sophus::SO3d(Ri), -(Ri * cam_i.GetPosition()));
    const Sophus::SE3d gj(Sophus::SO3d(Rj), -(Rj * cam_j.GetPosition()));
    Eigen::Matrix<double, 6, 6> si = Eigen::Matrix<double, 6, 6>::Zero();
    si.diagonal().head<3>().setConstant(rc.translation_sqrt_weight);
    si.diagonal().tail<3>().setConstant(rc.rotation_sqrt_weight);
    rel_edges.push_back({iti->second, itj->second, gj * gi.inverse(), si,
                         rc.scale_invariant_translation,
                         rc.rotation_sqrt_weight,
                         rc.translation_direction_sqrt_weight,
                         rc.translation_magnitude_sqrt_weight});
  }

  // 3. Build intrinsics groups keyed by actual mutable_intrinsics() pointer
  //    (exact match to BundleAdjuster / theia::opt::Problem: views sharing a
  //    CameraIntrinsicsModel share the same pointer, while views that called
  //    SetCameraIntrinsicsModelType/DeepCopy separately get distinct blocks).
  std::unordered_map<const double*, int> ptr_to_idx;
  std::vector<IntGroupData> groups;
  std::vector<int> group_free_count;
  std::vector<int> group_fixed_count;

  const int num_cams_total = static_cast<int>(all_vids.size());
  std::vector<int> cam_group(num_cams_total, -1);

  for (int i = 0; i < num_cams_total; ++i) {
    const ViewId vid = all_vids[i];
    auto model_ptr =
        reconstruction->MutableView(vid)->MutableCamera()->MutableCameraIntrinsics();
    const double* k_ptr = model_ptr->parameters();
    auto it = ptr_to_idx.find(k_ptr);
    int gidx = -1;
    if (it == ptr_to_idx.end()) {
      gidx = static_cast<int>(groups.size());
      ptr_to_idx[k_ptr] = gidx;
      IntGroupData gd;
      gd.group_id = reconstruction->CameraIntrinsicsGroupIdFromViewId(vid);
      gd.model_ptr = model_ptr;
      gd.model_type = gd.model_ptr->Type();
      gd.num_params = gd.model_ptr->NumParameters();
      if (gd.num_params > kMaxIntrinsics) return false;
      std::memcpy(gd.K, gd.model_ptr->parameters(), sizeof(double) * gd.num_params);
      groups.push_back(gd);
      group_free_count.push_back(0);
      group_fixed_count.push_back(0);
    } else {
      gidx = it->second;
    }
    cam_group[i] = gidx;
    if (i < num_free) {
      group_free_count[gidx]++;
    } else {
      group_fixed_count[gidx]++;
    }
  }

  // Populate active intrinsic indices and bounds for groups owned by free views.
  int total_active_k = 0;
  bool per_camera_fused = true;
  for (int g = 0; g < static_cast<int>(groups.size()); ++g) {
    auto& gd = groups[g];
    if (group_free_count[g] == 0) {
      gd.num_active = 0;
      continue;
    }
    const std::vector<int> const_idx =
        gd.model_ptr->GetSubsetFromOptimizeIntrinsicsType(
            options.intrinsics_to_optimize);
    std::vector<uint8_t> is_const(gd.num_params, 0);
    for (int ci : const_idx) {
      if (ci >= 0 && ci < gd.num_params) is_const[ci] = 1;
    }
    gd.num_active = 0;
    for (int p = 0; p < gd.num_params; ++p) {
      if (is_const[p]) continue;
      const int l = gd.num_active++;
      gd.active_idx[l] = p;
      gd.lb[l] = -std::numeric_limits<double>::infinity();
      gd.ub[l] = std::numeric_limits<double>::infinity();
      // Match BundleAdjuster bounds (only enforce f >= 1.0 if initial f >= 1.0
      // so noisy BAL datasets with negative outlier initial f do not jump).
      if (p == 0 && gd.K[0] >= 1.0) {
        gd.lb[l] = 1.0;
      }
      if (gd.model_type == CameraIntrinsicsModelType::DOUBLE_SPHERE) {
        if (p == 5) { gd.lb[l] = -1.0; gd.ub[l] = 1.0; }
        if (p == 6) { gd.lb[l] = 0.0; gd.ub[l] = 1.0; }
      } else if (gd.model_type == CameraIntrinsicsModelType::EXTENDED_UNIFIED) {
        if (p == 5) { gd.lb[l] = 0.0; gd.ub[l] = 1.0; }
        if (p == 6) { gd.lb[l] = 0.1; }
      }
    }
    if (gd.num_active > 0) {
      gd.active_offset = total_active_k;
      total_active_k += gd.num_active;
      if (group_free_count[g] > 1 || group_fixed_count[g] > 0) {
        per_camera_fused = false;
      }
    }
  }

  // If no intrinsic parameters are actually active, fall back cleanly.
  if (total_active_k == 0) return false;

  // 4. For Shared-Intrinsics Mode B, analyze Skyline bandwidth / RCM on free cams.
  const int num_tracks = static_cast<int>(active_var_tids.size());
  std::vector<int> perm(num_free);
  for (int i = 0; i < num_free; ++i) perm[i] = i;
  std::vector<int> col_top;
  SharedTier shared_tier = SharedTier::kSkyline;

  if (!per_camera_fused) {
    auto compute_skyline = [&](const std::vector<int>& old_to_new,
                               std::vector<int>* col_top_out) -> double {
      col_top_out->resize(num_free);
      for (int j = 0; j < num_free; ++j) (*col_top_out)[j] = j;
      std::vector<int> t_min(num_tracks, num_free);
      for (const auto& o : raw_obs) {
        if (o.cam_idx < num_free) {
          const int nc = old_to_new[o.cam_idx];
          if (nc < t_min[o.track_idx]) t_min[o.track_idx] = nc;
        }
      }
      for (const auto& o : raw_obs) {
        if (o.cam_idx < num_free) {
          const int nc = old_to_new[o.cam_idx];
          const int mn = t_min[o.track_idx];
          if (mn < (*col_top_out)[nc]) (*col_top_out)[nc] = mn;
        }
      }
      for (const auto& e : rel_edges) {
        if (e.cam_i < num_free && e.cam_j < num_free) {
          const int a = old_to_new[e.cam_i], b = old_to_new[e.cam_j];
          const int lo = std::min(a, b), hi = std::max(a, b);
          if (lo < (*col_top_out)[hi]) (*col_top_out)[hi] = lo;
        }
      }
      long long tot = 0;
      for (int j = 0; j < num_free; ++j) tot += (j - (*col_top_out)[j] + 1);
      return num_free > 0 ? static_cast<double>(tot) / num_free : 0.0;
    };

    double avg_h = compute_skyline(perm, &col_top);
    const bool explicit_iter =
        (options.linear_solver_type == theia::opt::ITERATIVE_SCHUR);
    const bool force_pcg = explicit_iter || (total_active_k > 128) ||
                           (num_free > 1000 &&
                            avg_h > static_cast<double>(options.fast_ba_max_avg_bandwidth));

    if (!force_pcg && num_free > 128 &&
        avg_h > static_cast<double>(options.fast_ba_max_avg_bandwidth)) {
      std::vector<std::vector<int>> t_cams(num_tracks);
      for (const auto& o : raw_obs) {
        if (o.cam_idx < num_free) t_cams[o.track_idx].push_back(o.cam_idx);
      }
      std::vector<std::vector<int>> adj(num_free);
      for (int t = 0; t < num_tracks; ++t) {
        const auto& vc = t_cams[t];
        for (size_t a = 0; a < vc.size(); ++a)
          for (size_t b = a + 1; b < vc.size(); ++b) {
            adj[vc[a]].push_back(vc[b]);
            adj[vc[b]].push_back(vc[a]);
          }
      }
      for (const auto& e : rel_edges) {
        if (e.cam_i < num_free && e.cam_j < num_free) {
          adj[e.cam_i].push_back(e.cam_j);
          adj[e.cam_j].push_back(e.cam_i);
        }
      }
      for (int i = 0; i < num_free; ++i) {
        std::sort(adj[i].begin(), adj[i].end());
        adj[i].erase(std::unique(adj[i].begin(), adj[i].end()), adj[i].end());
      }
      const std::vector<int> rcm_new_to_old = ComputeRcmOrderVar(num_free, adj);
      std::vector<int> rcm_old_to_new(num_free);
      for (int i = 0; i < num_free; ++i) rcm_old_to_new[rcm_new_to_old[i]] = i;
      std::vector<int> rcm_top;
      const double rcm_avg = compute_skyline(rcm_old_to_new, &rcm_top);
      if (rcm_avg < avg_h) {
        perm = std::move(rcm_old_to_new);
        col_top = std::move(rcm_top);
        avg_h = rcm_avg;
      }
    }
    if (force_pcg) {
      shared_tier = SharedTier::kIterativePcg;
    } else if (num_free > 128 &&
               avg_h > static_cast<double>(options.fast_ba_max_avg_bandwidth)) {
      shared_tier = (num_free > 1000) ? SharedTier::kIterativePcg
                                      : SharedTier::kBlockSparse;
    } else {
      shared_tier = SharedTier::kSkyline;
    }
  }

  // 5. Pack final VarProblem
  VarProblem P;
  P.num_cams = num_cams_total;
  P.num_free_cams = num_free;
  P.num_groups = static_cast<int>(groups.size());
  P.total_active_k = total_active_k;
  P.num_var_tracks = num_tracks;
  P.num_obs = static_cast<int>(raw_obs.size());
  P.all_identity_cov = all_identity_cov;
  P.has_any_depth_prior = has_any_depth_prior;
  P.has_any_point_prior = has_any_point_prior;
  P.per_camera_fused = per_camera_fused;
  P.groups = std::move(groups);

  auto map_cam = [&](const int old_idx) -> int {
    return (old_idx < num_free) ? perm[old_idx] : old_idx;
  };

  P.cams.resize(P.num_cams);
  for (int old_i = 0; old_i < P.num_cams; ++old_i) {
    const int ni = map_cam(old_i);
    const ViewId vid = all_vids[old_i];
    const View* v = reconstruction->View(vid);
    const Camera& cam = v->Camera();
    VarCamData& cd = P.cams[ni];
    cd.view_id = vid;
    const Eigen::Vector3d pos = cam.GetPosition();
    cd.c[0] = pos[0]; cd.c[1] = pos[1]; cd.c[2] = pos[2];
    const Eigen::Matrix3d Rm = cam.GetOrientationAsRotationMatrix();
    cd.R[0] = Rm(0, 0); cd.R[1] = Rm(0, 1); cd.R[2] = Rm(0, 2);
    cd.R[3] = Rm(1, 0); cd.R[4] = Rm(1, 1); cd.R[5] = Rm(1, 2);
    cd.R[6] = Rm(2, 0); cd.R[7] = Rm(2, 1); cd.R[8] = Rm(2, 2);
    cd.fixed = (ni >= num_free);
    cd.group_idx = cam_group[old_i];

    if (v->HasGravityPrior()) {
      cd.has_grav = true;
      Eigen::Vector3d gp = v->GetGravityPrior();
      if (options.gravity_prior_error_type == GravityPriorErrorType::DIRECTION_CROSS &&
          gp.norm() > 1e-12) {
        gp.normalize();
      }
      cd.g_prior[0] = gp[0]; cd.g_prior[1] = gp[1]; cd.g_prior[2] = gp[2];
      const Eigen::Matrix3d gsi = v->GetGravityPriorSqrtInformation();
      std::memcpy(cd.g_si, gsi.data(), sizeof(double) * 9);
    }
    if (v->HasPositionPrior()) {
      cd.has_pos_prior = true;
      const Eigen::Vector3d pp = v->GetPositionPrior();
      cd.pos_prior[0] = pp[0]; cd.pos_prior[1] = pp[1]; cd.pos_prior[2] = pp[2];
      const Eigen::Matrix3d psi = v->GetPositionPriorSqrtInformation();
      std::memcpy(cd.pos_si, psi.data(), sizeof(double) * 9);
    }
    if (v->HasOrientationPrior()) {
      cd.has_ori_prior = true;
      cd.R_prior = Sophus::SO3d::exp(v->GetOrientationPrior()).matrix();
      const Eigen::Matrix3d osi = v->GetOrientationPriorSqrtInformation();
      std::memcpy(cd.ori_si, osi.data(), sizeof(double) * 9);
    }
  }

  for (auto& e : rel_edges) {
    e.cam_i = map_cam(e.cam_i);
    e.cam_j = map_cam(e.cam_j);
  }
  P.rel_edges = std::move(rel_edges);
  for (auto& co : const_obs) co.cam_idx = map_cam(co.cam_idx);
  P.const_obs = std::move(const_obs);

  // Pack track-sorted observations
  std::vector<int32_t> counts(num_tracks, 0);
  for (auto& o : raw_obs) {
    o.cam_idx = map_cam(o.cam_idx);
    counts[o.track_idx]++;
  }
  P.var_track_ids = std::move(active_var_tids);
  P.pt_x.resize(num_tracks);
  P.pt_y.resize(num_tracks);
  P.pt_z.resize(num_tracks);
  if (has_any_point_prior) {
    P.pt_has_prior.assign(num_tracks, 0);
    P.pt_prior_xyz.resize(static_cast<size_t>(num_tracks) * 3, 0.0);
    P.pt_prior_si.resize(static_cast<size_t>(num_tracks) * 9, 0.0);
  }
  P.track_obs_off.resize(num_tracks + 1);
  int off = 0;
  for (int t = 0; t < num_tracks; ++t) {
    P.pt_x[t] = raw_pts[t][0];
    P.pt_y[t] = raw_pts[t][1];
    P.pt_z[t] = raw_pts[t][2];
    if (has_any_point_prior) {
      const Track* tr = reconstruction->Track(P.var_track_ids[t]);
      if (tr->HasPositionPrior()) {
        P.pt_has_prior[t] = 1;
        const Eigen::Vector3d pr = tr->PositionPrior();
        P.pt_prior_xyz[3 * t + 0] = pr[0];
        P.pt_prior_xyz[3 * t + 1] = pr[1];
        P.pt_prior_xyz[3 * t + 2] = pr[2];
        const Eigen::Matrix3d psi = tr->PositionPriorSqrtInformation();
        std::memcpy(P.pt_prior_si.data() + 9 * t, psi.data(), sizeof(double) * 9);
      }
    }
    P.track_obs_off[t] = off;
    off += counts[t];
  }
  P.track_obs_off[num_tracks] = off;

  std::vector<int32_t> cursor(P.track_obs_off.begin(),
                              P.track_obs_off.begin() + num_tracks);
  P.obs_cam.resize(P.num_obs);
  P.obs_u.resize(P.num_obs);
  P.obs_v.resize(P.num_obs);
  if (!all_identity_cov) P.obs_si.resize(static_cast<size_t>(P.num_obs) * 4);
  if (has_any_depth_prior) {
    P.obs_depth.resize(P.num_obs);
    P.obs_depth_sqrt_info.resize(P.num_obs);
  }
  for (const auto& o : raw_obs) {
    const int dst = cursor[o.track_idx]++;
    P.obs_cam[dst] = o.cam_idx;
    P.obs_u[dst] = o.u;
    P.obs_v[dst] = o.v;
    if (!all_identity_cov) {
      P.obs_si[4 * dst + 0] = o.si00; P.obs_si[4 * dst + 1] = o.si01;
      P.obs_si[4 * dst + 2] = o.si10; P.obs_si[4 * dst + 3] = o.si11;
    }
    if (has_any_depth_prior) {
      P.obs_depth[dst] = o.depth_prior;
      P.obs_depth_sqrt_info[dst] = o.depth_sqrt_info;
    }
  }

  // Sort observations within each track by ascending cam_idx (guarantees ca <= cb).
  if (num_tracks > 0) {
    ParallelForChunks(
        std::max(1, options.num_threads), num_tracks, 512,
        [&](const int begin, const int end, const int) {
          for (int nt = begin; nt < end; ++nt) {
            const int a = P.track_obs_off[nt], b = P.track_obs_off[nt + 1];
            for (int i = a + 1; i < b; ++i) {
              const int32_t kc = P.obs_cam[i];
              const double ku = P.obs_u[i], kv = P.obs_v[i];
              double ksi[4] = {0};
              if (!all_identity_cov) std::memcpy(ksi, P.obs_si.data() + 4 * i, sizeof(double) * 4);
              double kdp = 0.0, kdsi = 0.0;
              if (has_any_depth_prior) {
                kdp = P.obs_depth[i]; kdsi = P.obs_depth_sqrt_info[i];
              }
              int j = i - 1;
              while (j >= a && P.obs_cam[j] > kc) {
                P.obs_cam[j + 1] = P.obs_cam[j];
                P.obs_u[j + 1] = P.obs_u[j];
                P.obs_v[j + 1] = P.obs_v[j];
                if (!all_identity_cov) {
                  std::memcpy(P.obs_si.data() + 4 * (j + 1), P.obs_si.data() + 4 * j, sizeof(double) * 4);
                }
                if (has_any_depth_prior) {
                  P.obs_depth[j + 1] = P.obs_depth[j];
                  P.obs_depth_sqrt_info[j + 1] = P.obs_depth_sqrt_info[j];
                }
                --j;
              }
              P.obs_cam[j + 1] = kc; P.obs_u[j + 1] = ku; P.obs_v[j + 1] = kv;
              if (!all_identity_cov) std::memcpy(P.obs_si.data() + 4 * (j + 1), ksi, sizeof(double) * 4);
              if (has_any_depth_prior) {
                P.obs_depth[j + 1] = kdp; P.obs_depth_sqrt_info[j + 1] = kdsi;
              }
            }
          }
        });
  }

  std::vector<std::pair<int, int>> sparse_edges;
  if (!per_camera_fused && shared_tier == SharedTier::kBlockSparse) {
    for (int t = 0; t < num_tracks; ++t) {
      const int a = P.track_obs_off[t], b = P.track_obs_off[t + 1];
      for (int i = a; i < b && P.obs_cam[i] < num_free; ++i) {
        const int ci = P.obs_cam[i];
        for (int j = i + 1; j < b && P.obs_cam[j] < num_free; ++j) {
          sparse_edges.emplace_back(ci, P.obs_cam[j]);
        }
      }
    }
    for (const auto& e : P.rel_edges) {
      if (e.cam_i < num_free && e.cam_j < num_free && e.cam_i != e.cam_j) {
        sparse_edges.emplace_back(std::min(e.cam_i, e.cam_j),
                                  std::max(e.cam_i, e.cam_j));
      }
    }
    std::sort(sparse_edges.begin(), sparse_edges.end());
    sparse_edges.erase(std::unique(sparse_edges.begin(), sparse_edges.end()),
                       sparse_edges.end());
  }

  const double setup_time_s = setup_timer.ElapsedTimeInSeconds();

  if (per_camera_fused) {
    if (options.use_mixed_precision_solves) {
      RunPerCameraFusedLM<float>(P, options, setup_time_s, summary);
    } else {
      RunPerCameraFusedLM<double>(P, options, setup_time_s, summary);
    }
  } else {
    if (options.use_mixed_precision_solves) {
      RunSharedBorderLM<float>(P, options, col_top, shared_tier, sparse_edges,
                               setup_time_s, summary);
    } else {
      RunSharedBorderLM<double>(P, options, col_top, shared_tier, sparse_edges,
                                setup_time_s, summary);
    }
  }

  // 6. Write back optimized poses, intrinsics, and 3D points
  for (int i = 0; i < num_free; ++i) {
    const VarCamData& cd = P.cams[i];
    Camera* cam = reconstruction->MutableView(cd.view_id)->MutableCamera();
    if (!options.constant_camera_position) {
      cam->SetPosition(Eigen::Vector3d(cd.c[0], cd.c[1], cd.c[2]));
    }
    if (!options.constant_camera_orientation) {
      double aa[3];
      RotRowMajorToAngleAxis(cd.R, aa);
      cam->SetOrientationFromAngleAxis(Eigen::Vector3d(aa[0], aa[1], aa[2]));
    }
  }
  for (const auto& gd : P.groups) {
    if (gd.num_active == 0) continue;
    double* dst = gd.model_ptr->mutable_parameters();
    for (int l = 0; l < gd.num_active; ++l) {
      const int ki = gd.active_idx[l];
      dst[ki] = gd.K[ki];
    }
  }
  for (int t = 0; t < num_tracks; ++t) {
    Track* tr = reconstruction->MutableTrack(P.var_track_ids[t]);
    *tr->MutablePoint() = Eigen::Vector4d(P.pt_x[t], P.pt_y[t], P.pt_z[t], 1.0);
  }

  return true;
}

}  // namespace theia
