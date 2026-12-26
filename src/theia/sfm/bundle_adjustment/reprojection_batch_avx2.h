// Copyright (C) 2026 TheiaSfM Contributors.
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are
// met:
//
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//
//     * Redistributions in binary form must reproduce the above
//       copyright notice, this list of conditions and the following
//       disclaimer in the documentation and/or other materials provided
//       with the distribution.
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

#ifndef THEIA_SFM_BUNDLE_ADJUSTMENT_REPROJECTION_BATCH_AVX2_H_
#define THEIA_SFM_BUNDLE_ADJUSTMENT_REPROJECTION_BATCH_AVX2_H_

// The parts of a reprojection residual which do not depend on the camera model,
// for four observations at once. Together with camera_projection_avx2.h:
//
//   const double* pose[4];        // per lane R[9] (row major), then c[3]
//   LoadPoses(pose, &poses);
//   WorldToCamera(poses, X, Y, Z, q);
//   ProjectAvx2<...>(K, q[0], q[1], q[2], &projection);
//   r = projection - observation;
//   ApplySqrtInformation(si, &r[0], &r[1], jq);       // optional
//   w = SqrtLossWeight4(loss, width, SquaredNorm2(r[0], r[1]));
//   scale r and jq by w
//   PointJacobian(jq, poses.R, jp);                   // d r / d X
//   PoseJacobian(jq, jp, q, jc);                      // d r / d (c, theta)
//   PointPoseProduct(jp, jc, e);                      // E^T = Jp^T Jc
//
// The camera is R (world to camera) and the center c, q = R (X - c). Poses are
// updated as c += dc, R = exp([theta]x) R. The observation models follow the
// scalar code of fast_bundle_adjuster.cc, which is the reference.
//
// Every function has the avx2,fma target attribute: call them only from
// functions which have it too (THEIA_AVX2) and only if
// avx2::CpuSupportsAvx2Fma().

#include "theia/sfm/bundle_adjustment/create_loss_function.h"
#include "theia/sfm/bundle_adjustment/simd_math_avx2.h"

#ifdef THEIA_SIMD_MATH_X86_AVX2

#include <cmath>

namespace theia {
namespace avx2 {

struct Poses4 {
  __m256d R[9];  // row major
  __m256d c[3];
};

// pose[lane] points to 12 doubles: R row major, then c.
THEIA_AVX2_INLINE void LoadPoses(const double* const pose[4], Poses4* out) {
  __m256d v[12];
  LoadTransposed<12>(pose, v);
  for (int i = 0; i < 9; ++i) out->R[i] = v[i];
  for (int i = 0; i < 3; ++i) out->c[i] = v[9 + i];
}

// For callers which keep R and c apart. R[lane] points to 9 doubles and
// c[lane] to 3.
THEIA_AVX2_INLINE void LoadPoses(const double* const R[4],
                                 const double* const c[4],
                                 Poses4* out) {
  LoadTransposed<9>(R, out->R);
  for (int i = 0; i < 3; ++i) {
    out->c[i] = _mm256_setr_pd(c[0][i], c[1][i], c[2][i], c[3][i]);
  }
}

// q = R (X - c).
THEIA_AVX2_INLINE void WorldToCamera(const Poses4& poses,
                                     const __m256d X,
                                     const __m256d Y,
                                     const __m256d Z,
                                     __m256d q[3]) {
  const __m256d dx = X - poses.c[0];
  const __m256d dy = Y - poses.c[1];
  const __m256d dz = Z - poses.c[2];
  for (int i = 0; i < 3; ++i) {
    const __m256d* R = poses.R + 3 * i;
    q[i] = _mm256_fmadd_pd(
        R[2], dz, _mm256_fmadd_pd(R[1], dy, _mm256_mul_pd(R[0], dx)));
  }
}

// a^2 + b^2, rounded as in the scalar code: the loss functions branch on it.
THEIA_AVX2_INLINE __m256d SquaredNorm2(const __m256d a, const __m256d b) {
  return Rounded(a * a) + Rounded(b * b);
}

// sqrt(rho'(s)) of the loss of create_loss_function.h with the given width.
THEIA_AVX2_INLINE __m256d SqrtLossWeight4(const LossFunctionType type,
                                          const double width,
                                          const __m256d s) {
  const __m256d one = Set1(1.0);
  if (type == LossFunctionType::TRIVIAL || width <= 0.0) return one;
  const double a2 = width * width;
  switch (type) {
    case LossFunctionType::HUBER:
      return Select(Le(s, Set1(a2)), one, Sqrt(Set1(width) / Sqrt(s)));
    case LossFunctionType::SOFTLONE:
      return one / Sqrt(Sqrt(one + s / Set1(a2)));
    case LossFunctionType::CAUCHY:
      return one / Sqrt(one + Rounded(s * Set1(1.0 / a2)));
    case LossFunctionType::ARCTAN:
      return one / Sqrt(one + Rounded(s * s * Set1(1.0 / a2)));
    case LossFunctionType::TUKEY:
      return And(Le(s, Set1(a2)), one - s / Set1(a2));
    case LossFunctionType::TRUNCATED:
      return And(Lt(s, Set1(a2)), one);
    default:
      return one;
  }
}

// rho(s). CAUCHY and ARCTAN call libm per lane.
THEIA_AVX2_INLINE __m256d LossRho4(const LossFunctionType type,
                                   const double width,
                                   const __m256d s) {
  if (type == LossFunctionType::TRIVIAL || width <= 0.0) return s;
  const double a2 = width * width;
  switch (type) {
    case LossFunctionType::HUBER:
      return Select(
          Le(s, Set1(a2)), s, Rounded(Set1(2.0 * width) * Sqrt(s)) - Set1(a2));
    case LossFunctionType::SOFTLONE:
      return Set1(2.0 * a2) * (Sqrt(Set1(1.0) + s / Set1(a2)) - Set1(1.0));
    case LossFunctionType::CAUCHY:
    case LossFunctionType::ARCTAN: {
      alignas(32) double v[4];
      _mm256_store_pd(v, s);
      for (double& x : v) {
        x = type == LossFunctionType::CAUCHY
                ? a2 * std::log(1.0 + x * (1.0 / a2))
                : width * std::atan(x / width);
      }
      return _mm256_load_pd(v);
    }
    case LossFunctionType::TUKEY: {
      const __m256d w = Set1(1.0) - s / Set1(a2);
      return Select(Le(s, Set1(a2)),
                    Set1(a2 / 3.0) * (Set1(1.0) - w * w * w),
                    Set1(a2 / 3.0));
    }
    case LossFunctionType::TRUNCATED:
      return Select(Lt(s, Set1(a2)), s, Set1(a2));
    default:
      return s;
  }
}

// Whitens residual and Jacobian with a 2x2 matrix given row major per lane.
THEIA_AVX2_INLINE void ApplySqrtInformation(const __m256d si[4],
                                            __m256d* r0,
                                            __m256d* r1,
                                            __m256d jq[2][3]) {
  const __m256d e0 = *r0, e1 = *r1;
  *r0 = si[0] * e0 + si[1] * e1;
  *r1 = si[2] * e0 + si[3] * e1;
  for (int i = 0; i < 3; ++i) {
    const __m256d j0 = jq[0][i], j1 = jq[1][i];
    jq[0][i] = si[0] * j0 + si[1] * j1;
    jq[1][i] = si[2] * j0 + si[3] * j1;
  }
}

// jp = jq R, the Jacobian by the point.
THEIA_AVX2_INLINE void PointJacobian(const __m256d jq[2][3],
                                     const __m256d R[9],
                                     __m256d jp[2][3]) {
  for (int r = 0; r < 2; ++r) {
    for (int i = 0; i < 3; ++i) {
      jp[r][i] = _mm256_fmadd_pd(
          jq[r][2],
          R[6 + i],
          _mm256_fmadd_pd(jq[r][1], R[3 + i], _mm256_mul_pd(jq[r][0], R[i])));
    }
  }
}

// Jacobian by (c, theta): [-jp, q x jq]. Columns of constant parameters are
// left to the caller to zero.
THEIA_AVX2_INLINE void PoseJacobian(const __m256d jq[2][3],
                                    const __m256d jp[2][3],
                                    const __m256d q[3],
                                    __m256d jc[2][6]) {
  for (int r = 0; r < 2; ++r) {
    for (int i = 0; i < 3; ++i) {
      jc[r][i] = _mm256_xor_pd(jp[r][i], Set1(-0.0));
    }
    jc[r][3] = _mm256_fmsub_pd(jq[r][2], q[1], _mm256_mul_pd(jq[r][1], q[2]));
    jc[r][4] = _mm256_fmsub_pd(jq[r][0], q[2], _mm256_mul_pd(jq[r][2], q[0]));
    jc[r][5] = _mm256_fmsub_pd(jq[r][1], q[0], _mm256_mul_pd(jq[r][0], q[1]));
  }
}

// e[k][a] = jp[0][k] jc[0][a] + jp[1][k] jc[1][a].
THEIA_AVX2_INLINE void PointPoseProduct(const __m256d jp[2][3],
                                        const __m256d jc[2][6],
                                        __m256d e[3][6]) {
  for (int k = 0; k < 3; ++k) {
    for (int a = 0; a < 6; ++a) {
      e[k][a] = _mm256_fmadd_pd(
          jp[0][k], jc[0][a], _mm256_mul_pd(jp[1][k], jc[1][a]));
    }
  }
}

// Aligned load and store of four values of a double or float block row.
template <typename Scalar>
THEIA_AVX2_INLINE __m256d LoadRow4(const Scalar* src);
template <>
THEIA_AVX2_INLINE __m256d LoadRow4<double>(const double* src) {
  return _mm256_load_pd(src);
}
template <>
THEIA_AVX2_INLINE __m256d LoadRow4<float>(const float* src) {
  return _mm256_cvtps_pd(_mm_load_ps(src));
}
template <typename Scalar>
THEIA_AVX2_INLINE void StoreRow4(Scalar* dst, const __m256d v);
template <>
THEIA_AVX2_INLINE void StoreRow4<double>(double* dst, const __m256d v) {
  _mm256_store_pd(dst, v);
}
template <>
THEIA_AVX2_INLINE void StoreRow4<float>(float* dst, const __m256d v) {
  _mm_store_ps(dst, _mm256_cvtpd_ps(v));
}

// Lane l of (a, b, c, d) goes to dst + l * stride. dst and stride must keep the
// alignment of four Scalars.
template <typename Scalar>
THEIA_AVX2_INLINE void StoreTransposed4(Scalar* dst,
                                        const int stride,
                                        const __m256d a,
                                        const __m256d b,
                                        const __m256d c,
                                        const __m256d d) {
  __m256d lane[4];
  Transpose4(a, b, c, d, lane);
  for (int l = 0; l < 4; ++l) StoreRow4<Scalar>(dst + l * stride, lane[l]);
}

// Lane l of v[0..5], followed by two zeros, goes to dst + l * stride: a row of
// the 8 wide padded blocks of the solvers.
template <typename Scalar>
THEIA_AVX2_INLINE void StoreTransposed6(Scalar* dst,
                                        const int stride,
                                        const __m256d v[6]) {
  StoreTransposed4<Scalar>(dst, stride, v[0], v[1], v[2], v[3]);
  StoreTransposed4<Scalar>(dst + 4, stride, v[4], v[5], Zero(), Zero());
}

// Lane mask from the lowest four bits.
THEIA_AVX2_INLINE __m256d LaneMask(const int bits) {
  const __m256i lane = _mm256_setr_epi64x(1, 2, 4, 8);
  return _mm256_castsi256_pd(_mm256_cmpeq_epi64(
      _mm256_and_si256(_mm256_set1_epi64x(bits), lane), lane));
}

}  // namespace avx2
}  // namespace theia

#endif  // THEIA_SIMD_MATH_X86_AVX2

#endif  // THEIA_SFM_BUNDLE_ADJUSTMENT_REPROJECTION_BATCH_AVX2_H_
