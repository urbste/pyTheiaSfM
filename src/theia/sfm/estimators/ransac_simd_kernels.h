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

#ifndef THEIA_SFM_ESTIMATORS_RANSAC_SIMD_KERNELS_H_
#define THEIA_SFM_ESTIMATORS_RANSAC_SIMD_KERNELS_H_

#include <cstddef>
#include <cstdint>

#if (defined(__x86_64__) || defined(_M_X64)) && \
    (defined(__GNUC__) || defined(__clang__))
#define THEIA_RANSAC_X86_RUNTIME_SIMD 1
#include <immintrin.h>
#elif defined(__aarch64__) || defined(_M_ARM64)
#define THEIA_RANSAC_ARM64_NEON 1
#include <arm_neon.h>
#endif

namespace theia {
namespace ransac_simd_detail {

constexpr size_t kFastScoreBlockSize = 32;

// ============================================================================
// Scalar FP64 reference / fallback kernels
// ============================================================================

inline void SampsonResidualsScalar(const double F[9],
                                   const double* x1,
                                   const double* y1,
                                   const double* x2,
                                   const double* y2,
                                   const size_t n,
                                   double* out) {
  const double f00 = F[0], f01 = F[1], f02 = F[2];
  const double f10 = F[3], f11 = F[4], f12 = F[5];
  const double f20 = F[6], f21 = F[7], f22 = F[8];

  for (size_t i = 0; i < n; ++i) {
    const double u1 = x1[i];
    const double v1 = y1[i];
    const double u2 = x2[i];
    const double v2 = y2[i];
    const double fx0 = f00 * u1 + f01 * v1 + f02;
    const double fx1 = f10 * u1 + f11 * v1 + f12;
    const double fx2 = f20 * u1 + f21 * v1 + f22;
    const double ftx0 = f00 * u2 + f10 * v2 + f20;
    const double ftx1 = f01 * u2 + f11 * v2 + f21;
    const double num = u2 * fx0 + v2 * fx1 + fx2;
    const double denom = fx0 * fx0 + fx1 * fx1 + ftx0 * ftx0 + ftx1 * ftx1;
    out[i] = (num * num) / denom;
  }
}

inline double SampsonFastScoreScalar(const double F[9],
                                     const double* x1,
                                     const double* y1,
                                     const double* x2,
                                     const double* y2,
                                     const size_t n,
                                     const double error_thresh,
                                     const bool use_mle,
                                     const double best_cost) {
  if (n == 0) {
    return 0.0;
  }

  const double f00 = F[0], f01 = F[1], f02 = F[2];
  const double f10 = F[3], f11 = F[4], f12 = F[5];
  const double f20 = F[6], f21 = F[7], f22 = F[8];

  if (!use_mle) {
    size_t outliers = 0;
    for (size_t b = 0; b < n; b += kFastScoreBlockSize) {
      const size_t end =
          (b + kFastScoreBlockSize < n) ? (b + kFastScoreBlockSize) : n;
      for (size_t i = b; i < end; ++i) {
        const double u1 = x1[i];
        const double v1 = y1[i];
        const double u2 = x2[i];
        const double v2 = y2[i];
        const double fx0 = f00 * u1 + f01 * v1 + f02;
        const double fx1 = f10 * u1 + f11 * v1 + f12;
        const double fx2 = f20 * u1 + f21 * v1 + f22;
        const double ftx0 = f00 * u2 + f10 * v2 + f20;
        const double ftx1 = f01 * u2 + f11 * v2 + f21;
        const double num = u2 * fx0 + v2 * fx1 + fx2;
        const double denom = fx0 * fx0 + fx1 * fx1 + ftx0 * ftx0 + ftx1 * ftx1;
        const double err = (num * num) / denom;
        outliers += static_cast<size_t>(!(err < error_thresh));
      }
      if (static_cast<double>(outliers) >= best_cost) {
        return static_cast<double>(outliers);
      }
    }
    return static_cast<double>(outliers);
  }

  double mle_score = 0.0;
  for (size_t b = 0; b < n; b += kFastScoreBlockSize) {
    const size_t end =
        (b + kFastScoreBlockSize < n) ? (b + kFastScoreBlockSize) : n;
    for (size_t i = b; i < end; ++i) {
      const double u1 = x1[i];
      const double v1 = y1[i];
      const double u2 = x2[i];
      const double v2 = y2[i];
      const double fx0 = f00 * u1 + f01 * v1 + f02;
      const double fx1 = f10 * u1 + f11 * v1 + f12;
      const double fx2 = f20 * u1 + f21 * v1 + f22;
      const double ftx0 = f00 * u2 + f10 * v2 + f20;
      const double ftx1 = f01 * u2 + f11 * v2 + f21;
      const double num = u2 * fx0 + v2 * fx1 + fx2;
      const double denom = fx0 * fx0 + fx1 * fx1 + ftx0 * ftx0 + ftx1 * ftx1;
      const double err = (num * num) / denom;
      mle_score += (err < error_thresh) ? err : error_thresh;
    }
    if (mle_score >= best_cost) {
      return mle_score;
    }
  }
  return mle_score;
}

inline void HomographyResidualsScalar(const double H[9],
                                      const double* x1,
                                      const double* y1,
                                      const double* x2,
                                      const double* y2,
                                      const size_t n,
                                      double* out) {
  const double h00 = H[0], h01 = H[1], h02 = H[2];
  const double h10 = H[3], h11 = H[4], h12 = H[5];
  const double h20 = H[6], h21 = H[7], h22 = H[8];

  for (size_t i = 0; i < n; ++i) {
    const double px = x1[i];
    const double py = y1[i];
    const double inv_w = 1.0 / (h20 * px + h21 * py + h22);
    const double dx = (h00 * px + h01 * py + h02) * inv_w - x2[i];
    const double dy = (h10 * px + h11 * py + h12) * inv_w - y2[i];
    out[i] = dx * dx + dy * dy;
  }
}

inline double HomographyFastScoreScalar(const double H[9],
                                        const double* x1,
                                        const double* y1,
                                        const double* x2,
                                        const double* y2,
                                        const size_t n,
                                        const double error_thresh,
                                        const bool use_mle,
                                        const double best_cost) {
  if (n == 0) {
    return 0.0;
  }

  const double h00 = H[0], h01 = H[1], h02 = H[2];
  const double h10 = H[3], h11 = H[4], h12 = H[5];
  const double h20 = H[6], h21 = H[7], h22 = H[8];

  if (!use_mle) {
    size_t outliers = 0;
    for (size_t b = 0; b < n; b += kFastScoreBlockSize) {
      const size_t end =
          (b + kFastScoreBlockSize < n) ? (b + kFastScoreBlockSize) : n;
      for (size_t i = b; i < end; ++i) {
        const double px = x1[i];
        const double py = y1[i];
        const double inv_w = 1.0 / (h20 * px + h21 * py + h22);
        const double dx = (h00 * px + h01 * py + h02) * inv_w - x2[i];
        const double dy = (h10 * px + h11 * py + h12) * inv_w - y2[i];
        const double err = dx * dx + dy * dy;
        outliers += static_cast<size_t>(!(err < error_thresh));
      }
      if (static_cast<double>(outliers) >= best_cost) {
        return static_cast<double>(outliers);
      }
    }
    return static_cast<double>(outliers);
  }

  double mle_score = 0.0;
  for (size_t b = 0; b < n; b += kFastScoreBlockSize) {
    const size_t end =
        (b + kFastScoreBlockSize < n) ? (b + kFastScoreBlockSize) : n;
    for (size_t i = b; i < end; ++i) {
      const double px = x1[i];
      const double py = y1[i];
      const double inv_w = 1.0 / (h20 * px + h21 * py + h22);
      const double dx = (h00 * px + h01 * py + h02) * inv_w - x2[i];
      const double dy = (h10 * px + h11 * py + h12) * inv_w - y2[i];
      const double err = dx * dx + dy * dy;
      mle_score += (err < error_thresh) ? err : error_thresh;
    }
    if (mle_score >= best_cost) {
      return mle_score;
    }
  }
  return mle_score;
}

inline void ReprojectionResidualsScalar(const double P[12],
                                        const double* wx,
                                        const double* wy,
                                        const double* wz,
                                        const double* fx,
                                        const double* fy,
                                        const size_t n,
                                        double* out) {
  const double r00 = P[0], r01 = P[1], r02 = P[2], tx = P[3];
  const double r10 = P[4], r11 = P[5], r12 = P[6], ty = P[7];
  const double r20 = P[8], r21 = P[9], r22 = P[10], tz = P[11];

  for (size_t i = 0; i < n; ++i) {
    const double x = wx[i];
    const double y = wy[i];
    const double z = wz[i];
    const double inv_cz = 1.0 / (r20 * x + r21 * y + r22 * z + tz);
    const double dx = (r00 * x + r01 * y + r02 * z + tx) * inv_cz - fx[i];
    const double dy = (r10 * x + r11 * y + r12 * z + ty) * inv_cz - fy[i];
    out[i] = dx * dx + dy * dy;
  }
}

inline double ReprojectionFastScoreScalar(const double P[12],
                                          const double* wx,
                                          const double* wy,
                                          const double* wz,
                                          const double* fx,
                                          const double* fy,
                                          const size_t n,
                                          const double error_thresh,
                                          const bool use_mle,
                                          const double best_cost) {
  if (n == 0) {
    return 0.0;
  }

  const double r00 = P[0], r01 = P[1], r02 = P[2], tx = P[3];
  const double r10 = P[4], r11 = P[5], r12 = P[6], ty = P[7];
  const double r20 = P[8], r21 = P[9], r22 = P[10], tz = P[11];

  if (!use_mle) {
    size_t outliers = 0;
    for (size_t b = 0; b < n; b += kFastScoreBlockSize) {
      const size_t end =
          (b + kFastScoreBlockSize < n) ? (b + kFastScoreBlockSize) : n;
      for (size_t i = b; i < end; ++i) {
        const double x = wx[i];
        const double y = wy[i];
        const double z = wz[i];
        const double inv_cz = 1.0 / (r20 * x + r21 * y + r22 * z + tz);
        const double dx = (r00 * x + r01 * y + r02 * z + tx) * inv_cz - fx[i];
        const double dy = (r10 * x + r11 * y + r12 * z + ty) * inv_cz - fy[i];
        const double err = dx * dx + dy * dy;
        outliers += static_cast<size_t>(!(err < error_thresh));
      }
      if (static_cast<double>(outliers) >= best_cost) {
        return static_cast<double>(outliers);
      }
    }
    return static_cast<double>(outliers);
  }

  double mle_score = 0.0;
  for (size_t b = 0; b < n; b += kFastScoreBlockSize) {
    const size_t end =
        (b + kFastScoreBlockSize < n) ? (b + kFastScoreBlockSize) : n;
    for (size_t i = b; i < end; ++i) {
      const double x = wx[i];
      const double y = wy[i];
      const double z = wz[i];
      const double inv_cz = 1.0 / (r20 * x + r21 * y + r22 * z + tz);
      const double dx = (r00 * x + r01 * y + r02 * z + tx) * inv_cz - fx[i];
      const double dy = (r10 * x + r11 * y + r12 * z + ty) * inv_cz - fy[i];
      const double err = dx * dx + dy * dy;
      mle_score += (err < error_thresh) ? err : error_thresh;
    }
    if (mle_score >= best_cost) {
      return mle_score;
    }
  }
  return mle_score;
}

// ============================================================================
// x86-64 GCC/Clang runtime-dispatched AVX2+FMA and AVX-512F kernels
// ============================================================================
#if defined(THEIA_RANSAC_X86_RUNTIME_SIMD)

enum class SimdLevel : int {
  kScalar = 0,
  kAvx2Fma = 1,
  kAvx512F = 2,
};

inline SimdLevel DetectSimdLevel() {
  static const SimdLevel level = []() -> SimdLevel {
#if defined(__GNUC__) && !defined(__clang__)
    __builtin_cpu_init();
#endif
    if (__builtin_cpu_supports("avx512f")) {
      return SimdLevel::kAvx512F;
    }
    if (__builtin_cpu_supports("avx2") && __builtin_cpu_supports("fma")) {
      return SimdLevel::kAvx2Fma;
    }
    return SimdLevel::kScalar;
  }();
  return level;
}

// ---- AVX2 + FMA helpers & kernels (4 FP64 lanes / iter) ----

__attribute__((target("avx2,fma"))) inline double HorizontalSumAvx2(
    const __m256d v) {
  const __m128d lo = _mm256_castpd256_pd128(v);
  const __m128d hi = _mm256_extractf128_pd(v, 1);
  const __m128d sum128 = _mm_add_pd(lo, hi);
  const __m128d shuf = _mm_unpackhi_pd(sum128, sum128);
  return _mm_cvtsd_f64(_mm_add_sd(sum128, shuf));
}

__attribute__((target("avx2,fma"))) inline void SampsonResidualsAvx2(
    const double F[9],
    const double* x1,
    const double* y1,
    const double* x2,
    const double* y2,
    const size_t n,
    double* out) {
  const double f00 = F[0], f01 = F[1], f02 = F[2];
  const double f10 = F[3], f11 = F[4], f12 = F[5];
  const double f20 = F[6], f21 = F[7], f22 = F[8];

  const __m256d vf00 = _mm256_set1_pd(f00);
  const __m256d vf01 = _mm256_set1_pd(f01);
  const __m256d vf02 = _mm256_set1_pd(f02);
  const __m256d vf10 = _mm256_set1_pd(f10);
  const __m256d vf11 = _mm256_set1_pd(f11);
  const __m256d vf12 = _mm256_set1_pd(f12);
  const __m256d vf20 = _mm256_set1_pd(f20);
  const __m256d vf21 = _mm256_set1_pd(f21);
  const __m256d vf22 = _mm256_set1_pd(f22);

  size_t i = 0;
  for (; i + 4 <= n; i += 4) {
    const __m256d u1 = _mm256_loadu_pd(x1 + i);
    const __m256d v1 = _mm256_loadu_pd(y1 + i);
    const __m256d u2 = _mm256_loadu_pd(x2 + i);
    const __m256d v2 = _mm256_loadu_pd(y2 + i);

    const __m256d fx0 = _mm256_fmadd_pd(vf00, u1, _mm256_fmadd_pd(vf01, v1, vf02));
    const __m256d fx1 = _mm256_fmadd_pd(vf10, u1, _mm256_fmadd_pd(vf11, v1, vf12));
    const __m256d fx2 = _mm256_fmadd_pd(vf20, u1, _mm256_fmadd_pd(vf21, v1, vf22));
    const __m256d ftx0 = _mm256_fmadd_pd(vf00, u2, _mm256_fmadd_pd(vf10, v2, vf20));
    const __m256d ftx1 = _mm256_fmadd_pd(vf01, u2, _mm256_fmadd_pd(vf11, v2, vf21));

    const __m256d num = _mm256_fmadd_pd(u2, fx0, _mm256_fmadd_pd(v2, fx1, fx2));
    const __m256d d0 = _mm256_fmadd_pd(fx0, fx0, _mm256_mul_pd(fx1, fx1));
    const __m256d d1 = _mm256_fmadd_pd(ftx0, ftx0, _mm256_mul_pd(ftx1, ftx1));
    const __m256d denom = _mm256_add_pd(d0, d1);
    const __m256d err = _mm256_div_pd(_mm256_mul_pd(num, num), denom);
    _mm256_storeu_pd(out + i, err);
  }
  for (; i < n; ++i) {
    const double u1 = x1[i];
    const double v1 = y1[i];
    const double u2 = x2[i];
    const double v2 = y2[i];
    const double fx0 = f00 * u1 + f01 * v1 + f02;
    const double fx1 = f10 * u1 + f11 * v1 + f12;
    const double fx2 = f20 * u1 + f21 * v1 + f22;
    const double ftx0 = f00 * u2 + f10 * v2 + f20;
    const double ftx1 = f01 * u2 + f11 * v2 + f21;
    const double num = u2 * fx0 + v2 * fx1 + fx2;
    const double denom = fx0 * fx0 + fx1 * fx1 + ftx0 * ftx0 + ftx1 * ftx1;
    out[i] = (num * num) / denom;
  }
}

__attribute__((target("avx2,fma"))) inline double SampsonFastScoreAvx2(
    const double F[9],
    const double* x1,
    const double* y1,
    const double* x2,
    const double* y2,
    const size_t n,
    const double error_thresh,
    const bool use_mle,
    const double best_cost) {
  if (n == 0) {
    return 0.0;
  }

  const double f00 = F[0], f01 = F[1], f02 = F[2];
  const double f10 = F[3], f11 = F[4], f12 = F[5];
  const double f20 = F[6], f21 = F[7], f22 = F[8];

  const __m256d vf00 = _mm256_set1_pd(f00);
  const __m256d vf01 = _mm256_set1_pd(f01);
  const __m256d vf02 = _mm256_set1_pd(f02);
  const __m256d vf10 = _mm256_set1_pd(f10);
  const __m256d vf11 = _mm256_set1_pd(f11);
  const __m256d vf12 = _mm256_set1_pd(f12);
  const __m256d vf20 = _mm256_set1_pd(f20);
  const __m256d vf21 = _mm256_set1_pd(f21);
  const __m256d vf22 = _mm256_set1_pd(f22);
  const __m256d vthresh = _mm256_set1_pd(error_thresh);

  if (!use_mle) {
    size_t outliers = 0;
    for (size_t b = 0; b < n; b += kFastScoreBlockSize) {
      const size_t end =
          (b + kFastScoreBlockSize < n) ? (b + kFastScoreBlockSize) : n;
      size_t i = b;
      size_t block_inliers = 0;
      for (; i + 4 <= end; i += 4) {
        const __m256d u1 = _mm256_loadu_pd(x1 + i);
        const __m256d v1 = _mm256_loadu_pd(y1 + i);
        const __m256d u2 = _mm256_loadu_pd(x2 + i);
        const __m256d v2 = _mm256_loadu_pd(y2 + i);

        const __m256d fx0 = _mm256_fmadd_pd(vf00, u1, _mm256_fmadd_pd(vf01, v1, vf02));
        const __m256d fx1 = _mm256_fmadd_pd(vf10, u1, _mm256_fmadd_pd(vf11, v1, vf12));
        const __m256d fx2 = _mm256_fmadd_pd(vf20, u1, _mm256_fmadd_pd(vf21, v1, vf22));
        const __m256d ftx0 = _mm256_fmadd_pd(vf00, u2, _mm256_fmadd_pd(vf10, v2, vf20));
        const __m256d ftx1 = _mm256_fmadd_pd(vf01, u2, _mm256_fmadd_pd(vf11, v2, vf21));

        const __m256d num = _mm256_fmadd_pd(u2, fx0, _mm256_fmadd_pd(v2, fx1, fx2));
        const __m256d d0 = _mm256_fmadd_pd(fx0, fx0, _mm256_mul_pd(fx1, fx1));
        const __m256d d1 = _mm256_fmadd_pd(ftx0, ftx0, _mm256_mul_pd(ftx1, ftx1));
        const __m256d denom = _mm256_add_pd(d0, d1);
        const __m256d err = _mm256_div_pd(_mm256_mul_pd(num, num), denom);

        const __m256d vlt = _mm256_cmp_pd(err, vthresh, _CMP_LT_OQ);
        block_inliers += static_cast<size_t>(
            __builtin_popcount(static_cast<unsigned>(_mm256_movemask_pd(vlt))));
      }
      outliers += (i - b) - block_inliers;
      for (; i < end; ++i) {
        const double u1 = x1[i];
        const double v1 = y1[i];
        const double u2 = x2[i];
        const double v2 = y2[i];
        const double fx0 = f00 * u1 + f01 * v1 + f02;
        const double fx1 = f10 * u1 + f11 * v1 + f12;
        const double fx2 = f20 * u1 + f21 * v1 + f22;
        const double ftx0 = f00 * u2 + f10 * v2 + f20;
        const double ftx1 = f01 * u2 + f11 * v2 + f21;
        const double num = u2 * fx0 + v2 * fx1 + fx2;
        const double denom = fx0 * fx0 + fx1 * fx1 + ftx0 * ftx0 + ftx1 * ftx1;
        const double err = (num * num) / denom;
        outliers += static_cast<size_t>(!(err < error_thresh));
      }
      if (static_cast<double>(outliers) >= best_cost) {
        return static_cast<double>(outliers);
      }
    }
    return static_cast<double>(outliers);
  }

  double mle_score = 0.0;
  for (size_t b = 0; b < n; b += kFastScoreBlockSize) {
    const size_t end =
        (b + kFastScoreBlockSize < n) ? (b + kFastScoreBlockSize) : n;
    size_t i = b;
    __m256d vacc = _mm256_setzero_pd();
    for (; i + 4 <= end; i += 4) {
      const __m256d u1 = _mm256_loadu_pd(x1 + i);
      const __m256d v1 = _mm256_loadu_pd(y1 + i);
      const __m256d u2 = _mm256_loadu_pd(x2 + i);
      const __m256d v2 = _mm256_loadu_pd(y2 + i);

      const __m256d fx0 = _mm256_fmadd_pd(vf00, u1, _mm256_fmadd_pd(vf01, v1, vf02));
      const __m256d fx1 = _mm256_fmadd_pd(vf10, u1, _mm256_fmadd_pd(vf11, v1, vf12));
      const __m256d fx2 = _mm256_fmadd_pd(vf20, u1, _mm256_fmadd_pd(vf21, v1, vf22));
      const __m256d ftx0 = _mm256_fmadd_pd(vf00, u2, _mm256_fmadd_pd(vf10, v2, vf20));
      const __m256d ftx1 = _mm256_fmadd_pd(vf01, u2, _mm256_fmadd_pd(vf11, v2, vf21));

      const __m256d num = _mm256_fmadd_pd(u2, fx0, _mm256_fmadd_pd(v2, fx1, fx2));
      const __m256d d0 = _mm256_fmadd_pd(fx0, fx0, _mm256_mul_pd(fx1, fx1));
      const __m256d d1 = _mm256_fmadd_pd(ftx0, ftx0, _mm256_mul_pd(ftx1, ftx1));
      const __m256d denom = _mm256_add_pd(d0, d1);
      const __m256d err = _mm256_div_pd(_mm256_mul_pd(num, num), denom);

      const __m256d vlt = _mm256_cmp_pd(err, vthresh, _CMP_LT_OQ);
      vacc = _mm256_add_pd(vacc, _mm256_blendv_pd(vthresh, err, vlt));
    }
    mle_score += HorizontalSumAvx2(vacc);
    for (; i < end; ++i) {
      const double u1 = x1[i];
      const double v1 = y1[i];
      const double u2 = x2[i];
      const double v2 = y2[i];
      const double fx0 = f00 * u1 + f01 * v1 + f02;
      const double fx1 = f10 * u1 + f11 * v1 + f12;
      const double fx2 = f20 * u1 + f21 * v1 + f22;
      const double ftx0 = f00 * u2 + f10 * v2 + f20;
      const double ftx1 = f01 * u2 + f11 * v2 + f21;
      const double num = u2 * fx0 + v2 * fx1 + fx2;
      const double denom = fx0 * fx0 + fx1 * fx1 + ftx0 * ftx0 + ftx1 * ftx1;
      const double err = (num * num) / denom;
      mle_score += (err < error_thresh) ? err : error_thresh;
    }
    if (mle_score >= best_cost) {
      return mle_score;
    }
  }
  return mle_score;
}

__attribute__((target("avx2,fma"))) inline void HomographyResidualsAvx2(
    const double H[9],
    const double* x1,
    const double* y1,
    const double* x2,
    const double* y2,
    const size_t n,
    double* out) {
  const double h00 = H[0], h01 = H[1], h02 = H[2];
  const double h10 = H[3], h11 = H[4], h12 = H[5];
  const double h20 = H[6], h21 = H[7], h22 = H[8];

  const __m256d vh00 = _mm256_set1_pd(h00);
  const __m256d vh01 = _mm256_set1_pd(h01);
  const __m256d vh02 = _mm256_set1_pd(h02);
  const __m256d vh10 = _mm256_set1_pd(h10);
  const __m256d vh11 = _mm256_set1_pd(h11);
  const __m256d vh12 = _mm256_set1_pd(h12);
  const __m256d vh20 = _mm256_set1_pd(h20);
  const __m256d vh21 = _mm256_set1_pd(h21);
  const __m256d vh22 = _mm256_set1_pd(h22);
  const __m256d vone = _mm256_set1_pd(1.0);

  size_t i = 0;
  for (; i + 4 <= n; i += 4) {
    const __m256d px = _mm256_loadu_pd(x1 + i);
    const __m256d py = _mm256_loadu_pd(y1 + i);
    const __m256d u2 = _mm256_loadu_pd(x2 + i);
    const __m256d v2 = _mm256_loadu_pd(y2 + i);

    const __m256d w = _mm256_fmadd_pd(vh20, px, _mm256_fmadd_pd(vh21, py, vh22));
    const __m256d inv_w = _mm256_div_pd(vone, w);
    const __m256d wx = _mm256_fmadd_pd(vh00, px, _mm256_fmadd_pd(vh01, py, vh02));
    const __m256d wy = _mm256_fmadd_pd(vh10, px, _mm256_fmadd_pd(vh11, py, vh12));
    const __m256d dx = _mm256_fmsub_pd(wx, inv_w, u2);
    const __m256d dy = _mm256_fmsub_pd(wy, inv_w, v2);
    const __m256d err = _mm256_fmadd_pd(dx, dx, _mm256_mul_pd(dy, dy));
    _mm256_storeu_pd(out + i, err);
  }
  for (; i < n; ++i) {
    const double px = x1[i];
    const double py = y1[i];
    const double inv_w = 1.0 / (h20 * px + h21 * py + h22);
    const double dx = (h00 * px + h01 * py + h02) * inv_w - x2[i];
    const double dy = (h10 * px + h11 * py + h12) * inv_w - y2[i];
    out[i] = dx * dx + dy * dy;
  }
}

__attribute__((target("avx2,fma"))) inline double HomographyFastScoreAvx2(
    const double H[9],
    const double* x1,
    const double* y1,
    const double* x2,
    const double* y2,
    const size_t n,
    const double error_thresh,
    const bool use_mle,
    const double best_cost) {
  if (n == 0) {
    return 0.0;
  }

  const double h00 = H[0], h01 = H[1], h02 = H[2];
  const double h10 = H[3], h11 = H[4], h12 = H[5];
  const double h20 = H[6], h21 = H[7], h22 = H[8];

  const __m256d vh00 = _mm256_set1_pd(h00);
  const __m256d vh01 = _mm256_set1_pd(h01);
  const __m256d vh02 = _mm256_set1_pd(h02);
  const __m256d vh10 = _mm256_set1_pd(h10);
  const __m256d vh11 = _mm256_set1_pd(h11);
  const __m256d vh12 = _mm256_set1_pd(h12);
  const __m256d vh20 = _mm256_set1_pd(h20);
  const __m256d vh21 = _mm256_set1_pd(h21);
  const __m256d vh22 = _mm256_set1_pd(h22);
  const __m256d vone = _mm256_set1_pd(1.0);
  const __m256d vthresh = _mm256_set1_pd(error_thresh);

  if (!use_mle) {
    size_t outliers = 0;
    for (size_t b = 0; b < n; b += kFastScoreBlockSize) {
      const size_t end =
          (b + kFastScoreBlockSize < n) ? (b + kFastScoreBlockSize) : n;
      size_t i = b;
      size_t block_inliers = 0;
      for (; i + 4 <= end; i += 4) {
        const __m256d px = _mm256_loadu_pd(x1 + i);
        const __m256d py = _mm256_loadu_pd(y1 + i);
        const __m256d u2 = _mm256_loadu_pd(x2 + i);
        const __m256d v2 = _mm256_loadu_pd(y2 + i);

        const __m256d w = _mm256_fmadd_pd(vh20, px, _mm256_fmadd_pd(vh21, py, vh22));
        const __m256d inv_w = _mm256_div_pd(vone, w);
        const __m256d wx = _mm256_fmadd_pd(vh00, px, _mm256_fmadd_pd(vh01, py, vh02));
        const __m256d wy = _mm256_fmadd_pd(vh10, px, _mm256_fmadd_pd(vh11, py, vh12));
        const __m256d dx = _mm256_fmsub_pd(wx, inv_w, u2);
        const __m256d dy = _mm256_fmsub_pd(wy, inv_w, v2);
        const __m256d err = _mm256_fmadd_pd(dx, dx, _mm256_mul_pd(dy, dy));

        const __m256d vlt = _mm256_cmp_pd(err, vthresh, _CMP_LT_OQ);
        block_inliers += static_cast<size_t>(
            __builtin_popcount(static_cast<unsigned>(_mm256_movemask_pd(vlt))));
      }
      outliers += (i - b) - block_inliers;
      for (; i < end; ++i) {
        const double px = x1[i];
        const double py = y1[i];
        const double inv_w = 1.0 / (h20 * px + h21 * py + h22);
        const double dx = (h00 * px + h01 * py + h02) * inv_w - x2[i];
        const double dy = (h10 * px + h11 * py + h12) * inv_w - y2[i];
        const double err = dx * dx + dy * dy;
        outliers += static_cast<size_t>(!(err < error_thresh));
      }
      if (static_cast<double>(outliers) >= best_cost) {
        return static_cast<double>(outliers);
      }
    }
    return static_cast<double>(outliers);
  }

  double mle_score = 0.0;
  for (size_t b = 0; b < n; b += kFastScoreBlockSize) {
    const size_t end =
        (b + kFastScoreBlockSize < n) ? (b + kFastScoreBlockSize) : n;
    size_t i = b;
    __m256d vacc = _mm256_setzero_pd();
    for (; i + 4 <= end; i += 4) {
      const __m256d px = _mm256_loadu_pd(x1 + i);
      const __m256d py = _mm256_loadu_pd(y1 + i);
      const __m256d u2 = _mm256_loadu_pd(x2 + i);
      const __m256d v2 = _mm256_loadu_pd(y2 + i);

      const __m256d w = _mm256_fmadd_pd(vh20, px, _mm256_fmadd_pd(vh21, py, vh22));
      const __m256d inv_w = _mm256_div_pd(vone, w);
      const __m256d wx = _mm256_fmadd_pd(vh00, px, _mm256_fmadd_pd(vh01, py, vh02));
      const __m256d wy = _mm256_fmadd_pd(vh10, px, _mm256_fmadd_pd(vh11, py, vh12));
      const __m256d dx = _mm256_fmsub_pd(wx, inv_w, u2);
      const __m256d dy = _mm256_fmsub_pd(wy, inv_w, v2);
      const __m256d err = _mm256_fmadd_pd(dx, dx, _mm256_mul_pd(dy, dy));

      const __m256d vlt = _mm256_cmp_pd(err, vthresh, _CMP_LT_OQ);
      vacc = _mm256_add_pd(vacc, _mm256_blendv_pd(vthresh, err, vlt));
    }
    mle_score += HorizontalSumAvx2(vacc);
    for (; i < end; ++i) {
      const double px = x1[i];
      const double py = y1[i];
      const double inv_w = 1.0 / (h20 * px + h21 * py + h22);
      const double dx = (h00 * px + h01 * py + h02) * inv_w - x2[i];
      const double dy = (h10 * px + h11 * py + h12) * inv_w - y2[i];
      const double err = dx * dx + dy * dy;
      mle_score += (err < error_thresh) ? err : error_thresh;
    }
    if (mle_score >= best_cost) {
      return mle_score;
    }
  }
  return mle_score;
}

__attribute__((target("avx2,fma"))) inline void ReprojectionResidualsAvx2(
    const double P[12],
    const double* wx,
    const double* wy,
    const double* wz,
    const double* fx,
    const double* fy,
    const size_t n,
    double* out) {
  const double r00 = P[0], r01 = P[1], r02 = P[2], tx = P[3];
  const double r10 = P[4], r11 = P[5], r12 = P[6], ty = P[7];
  const double r20 = P[8], r21 = P[9], r22 = P[10], tz = P[11];

  const __m256d vr00 = _mm256_set1_pd(r00);
  const __m256d vr01 = _mm256_set1_pd(r01);
  const __m256d vr02 = _mm256_set1_pd(r02);
  const __m256d vtx = _mm256_set1_pd(tx);
  const __m256d vr10 = _mm256_set1_pd(r10);
  const __m256d vr11 = _mm256_set1_pd(r11);
  const __m256d vr12 = _mm256_set1_pd(r12);
  const __m256d vty = _mm256_set1_pd(ty);
  const __m256d vr20 = _mm256_set1_pd(r20);
  const __m256d vr21 = _mm256_set1_pd(r21);
  const __m256d vr22 = _mm256_set1_pd(r22);
  const __m256d vtz = _mm256_set1_pd(tz);
  const __m256d vone = _mm256_set1_pd(1.0);

  size_t i = 0;
  for (; i + 4 <= n; i += 4) {
    const __m256d x = _mm256_loadu_pd(wx + i);
    const __m256d y = _mm256_loadu_pd(wy + i);
    const __m256d z = _mm256_loadu_pd(wz + i);
    const __m256d u = _mm256_loadu_pd(fx + i);
    const __m256d v = _mm256_loadu_pd(fy + i);

    const __m256d cz =
        _mm256_fmadd_pd(vr20, x, _mm256_fmadd_pd(vr21, y, _mm256_fmadd_pd(vr22, z, vtz)));
    const __m256d inv_cz = _mm256_div_pd(vone, cz);
    const __m256d cx =
        _mm256_fmadd_pd(vr00, x, _mm256_fmadd_pd(vr01, y, _mm256_fmadd_pd(vr02, z, vtx)));
    const __m256d cy =
        _mm256_fmadd_pd(vr10, x, _mm256_fmadd_pd(vr11, y, _mm256_fmadd_pd(vr12, z, vty)));
    const __m256d dx = _mm256_fmsub_pd(cx, inv_cz, u);
    const __m256d dy = _mm256_fmsub_pd(cy, inv_cz, v);
    const __m256d err = _mm256_fmadd_pd(dx, dx, _mm256_mul_pd(dy, dy));
    _mm256_storeu_pd(out + i, err);
  }
  for (; i < n; ++i) {
    const double x = wx[i];
    const double y = wy[i];
    const double z = wz[i];
    const double inv_cz = 1.0 / (r20 * x + r21 * y + r22 * z + tz);
    const double dx = (r00 * x + r01 * y + r02 * z + tx) * inv_cz - fx[i];
    const double dy = (r10 * x + r11 * y + r12 * z + ty) * inv_cz - fy[i];
    out[i] = dx * dx + dy * dy;
  }
}

__attribute__((target("avx2,fma"))) inline double ReprojectionFastScoreAvx2(
    const double P[12],
    const double* wx,
    const double* wy,
    const double* wz,
    const double* fx,
    const double* fy,
    const size_t n,
    const double error_thresh,
    const bool use_mle,
    const double best_cost) {
  if (n == 0) {
    return 0.0;
  }

  const double r00 = P[0], r01 = P[1], r02 = P[2], tx = P[3];
  const double r10 = P[4], r11 = P[5], r12 = P[6], ty = P[7];
  const double r20 = P[8], r21 = P[9], r22 = P[10], tz = P[11];

  const __m256d vr00 = _mm256_set1_pd(r00);
  const __m256d vr01 = _mm256_set1_pd(r01);
  const __m256d vr02 = _mm256_set1_pd(r02);
  const __m256d vtx = _mm256_set1_pd(tx);
  const __m256d vr10 = _mm256_set1_pd(r10);
  const __m256d vr11 = _mm256_set1_pd(r11);
  const __m256d vr12 = _mm256_set1_pd(r12);
  const __m256d vty = _mm256_set1_pd(ty);
  const __m256d vr20 = _mm256_set1_pd(r20);
  const __m256d vr21 = _mm256_set1_pd(r21);
  const __m256d vr22 = _mm256_set1_pd(r22);
  const __m256d vtz = _mm256_set1_pd(tz);
  const __m256d vone = _mm256_set1_pd(1.0);
  const __m256d vthresh = _mm256_set1_pd(error_thresh);

  if (!use_mle) {
    size_t outliers = 0;
    for (size_t b = 0; b < n; b += kFastScoreBlockSize) {
      const size_t end =
          (b + kFastScoreBlockSize < n) ? (b + kFastScoreBlockSize) : n;
      size_t i = b;
      size_t block_inliers = 0;
      for (; i + 4 <= end; i += 4) {
        const __m256d x = _mm256_loadu_pd(wx + i);
        const __m256d y = _mm256_loadu_pd(wy + i);
        const __m256d z = _mm256_loadu_pd(wz + i);
        const __m256d u = _mm256_loadu_pd(fx + i);
        const __m256d v = _mm256_loadu_pd(fy + i);

        const __m256d cz = _mm256_fmadd_pd(
            vr20, x, _mm256_fmadd_pd(vr21, y, _mm256_fmadd_pd(vr22, z, vtz)));
        const __m256d inv_cz = _mm256_div_pd(vone, cz);
        const __m256d cx = _mm256_fmadd_pd(
            vr00, x, _mm256_fmadd_pd(vr01, y, _mm256_fmadd_pd(vr02, z, vtx)));
        const __m256d cy = _mm256_fmadd_pd(
            vr10, x, _mm256_fmadd_pd(vr11, y, _mm256_fmadd_pd(vr12, z, vty)));
        const __m256d dx = _mm256_fmsub_pd(cx, inv_cz, u);
        const __m256d dy = _mm256_fmsub_pd(cy, inv_cz, v);
        const __m256d err = _mm256_fmadd_pd(dx, dx, _mm256_mul_pd(dy, dy));

        const __m256d vlt = _mm256_cmp_pd(err, vthresh, _CMP_LT_OQ);
        block_inliers += static_cast<size_t>(
            __builtin_popcount(static_cast<unsigned>(_mm256_movemask_pd(vlt))));
      }
      outliers += (i - b) - block_inliers;
      for (; i < end; ++i) {
        const double x = wx[i];
        const double y = wy[i];
        const double z = wz[i];
        const double inv_cz = 1.0 / (r20 * x + r21 * y + r22 * z + tz);
        const double dx = (r00 * x + r01 * y + r02 * z + tx) * inv_cz - fx[i];
        const double dy = (r10 * x + r11 * y + r12 * z + ty) * inv_cz - fy[i];
        const double err = dx * dx + dy * dy;
        outliers += static_cast<size_t>(!(err < error_thresh));
      }
      if (static_cast<double>(outliers) >= best_cost) {
        return static_cast<double>(outliers);
      }
    }
    return static_cast<double>(outliers);
  }

  double mle_score = 0.0;
  for (size_t b = 0; b < n; b += kFastScoreBlockSize) {
    const size_t end =
        (b + kFastScoreBlockSize < n) ? (b + kFastScoreBlockSize) : n;
    size_t i = b;
    __m256d vacc = _mm256_setzero_pd();
    for (; i + 4 <= end; i += 4) {
      const __m256d x = _mm256_loadu_pd(wx + i);
      const __m256d y = _mm256_loadu_pd(wy + i);
      const __m256d z = _mm256_loadu_pd(wz + i);
      const __m256d u = _mm256_loadu_pd(fx + i);
      const __m256d v = _mm256_loadu_pd(fy + i);

      const __m256d cz = _mm256_fmadd_pd(
          vr20, x, _mm256_fmadd_pd(vr21, y, _mm256_fmadd_pd(vr22, z, vtz)));
      const __m256d inv_cz = _mm256_div_pd(vone, cz);
      const __m256d cx = _mm256_fmadd_pd(
          vr00, x, _mm256_fmadd_pd(vr01, y, _mm256_fmadd_pd(vr02, z, vtx)));
      const __m256d cy = _mm256_fmadd_pd(
          vr10, x, _mm256_fmadd_pd(vr11, y, _mm256_fmadd_pd(vr12, z, vty)));
      const __m256d dx = _mm256_fmsub_pd(cx, inv_cz, u);
      const __m256d dy = _mm256_fmsub_pd(cy, inv_cz, v);
      const __m256d err = _mm256_fmadd_pd(dx, dx, _mm256_mul_pd(dy, dy));

      const __m256d vlt = _mm256_cmp_pd(err, vthresh, _CMP_LT_OQ);
      vacc = _mm256_add_pd(vacc, _mm256_blendv_pd(vthresh, err, vlt));
    }
    mle_score += HorizontalSumAvx2(vacc);
    for (; i < end; ++i) {
      const double x = wx[i];
      const double y = wy[i];
      const double z = wz[i];
      const double inv_cz = 1.0 / (r20 * x + r21 * y + r22 * z + tz);
      const double dx = (r00 * x + r01 * y + r02 * z + tx) * inv_cz - fx[i];
      const double dy = (r10 * x + r11 * y + r12 * z + ty) * inv_cz - fy[i];
      const double err = dx * dx + dy * dy;
      mle_score += (err < error_thresh) ? err : error_thresh;
    }
    if (mle_score >= best_cost) {
      return mle_score;
    }
  }
  return mle_score;
}

// ---- AVX-512F helpers & kernels (8 FP64 lanes / iter) ----

__attribute__((target("avx512f"))) inline double HorizontalSumAvx512(
    const __m512d v) {
  const __m256d lo256 = _mm512_castpd512_pd256(v);
  const __m256d hi256 = _mm512_extractf64x4_pd(v, 1);
  const __m256d sum256 = _mm256_add_pd(lo256, hi256);
  const __m128d lo128 = _mm256_castpd256_pd128(sum256);
  const __m128d hi128 = _mm256_extractf128_pd(sum256, 1);
  const __m128d sum128 = _mm_add_pd(lo128, hi128);
  const __m128d shuf = _mm_unpackhi_pd(sum128, sum128);
  return _mm_cvtsd_f64(_mm_add_sd(sum128, shuf));
}

__attribute__((target("avx512f"))) inline void SampsonResidualsAvx512(
    const double F[9],
    const double* x1,
    const double* y1,
    const double* x2,
    const double* y2,
    const size_t n,
    double* out) {
  const double f00 = F[0], f01 = F[1], f02 = F[2];
  const double f10 = F[3], f11 = F[4], f12 = F[5];
  const double f20 = F[6], f21 = F[7], f22 = F[8];

  const __m512d vf00 = _mm512_set1_pd(f00);
  const __m512d vf01 = _mm512_set1_pd(f01);
  const __m512d vf02 = _mm512_set1_pd(f02);
  const __m512d vf10 = _mm512_set1_pd(f10);
  const __m512d vf11 = _mm512_set1_pd(f11);
  const __m512d vf12 = _mm512_set1_pd(f12);
  const __m512d vf20 = _mm512_set1_pd(f20);
  const __m512d vf21 = _mm512_set1_pd(f21);
  const __m512d vf22 = _mm512_set1_pd(f22);

  size_t i = 0;
  for (; i + 8 <= n; i += 8) {
    const __m512d u1 = _mm512_loadu_pd(x1 + i);
    const __m512d v1 = _mm512_loadu_pd(y1 + i);
    const __m512d u2 = _mm512_loadu_pd(x2 + i);
    const __m512d v2 = _mm512_loadu_pd(y2 + i);

    const __m512d fx0 = _mm512_fmadd_pd(vf00, u1, _mm512_fmadd_pd(vf01, v1, vf02));
    const __m512d fx1 = _mm512_fmadd_pd(vf10, u1, _mm512_fmadd_pd(vf11, v1, vf12));
    const __m512d fx2 = _mm512_fmadd_pd(vf20, u1, _mm512_fmadd_pd(vf21, v1, vf22));
    const __m512d ftx0 = _mm512_fmadd_pd(vf00, u2, _mm512_fmadd_pd(vf10, v2, vf20));
    const __m512d ftx1 = _mm512_fmadd_pd(vf01, u2, _mm512_fmadd_pd(vf11, v2, vf21));

    const __m512d num = _mm512_fmadd_pd(u2, fx0, _mm512_fmadd_pd(v2, fx1, fx2));
    const __m512d d0 = _mm512_fmadd_pd(fx0, fx0, _mm512_mul_pd(fx1, fx1));
    const __m512d d1 = _mm512_fmadd_pd(ftx0, ftx0, _mm512_mul_pd(ftx1, ftx1));
    const __m512d denom = _mm512_add_pd(d0, d1);
    const __m512d err = _mm512_div_pd(_mm512_mul_pd(num, num), denom);
    _mm512_storeu_pd(out + i, err);
  }
  for (; i < n; ++i) {
    const double u1 = x1[i];
    const double v1 = y1[i];
    const double u2 = x2[i];
    const double v2 = y2[i];
    const double fx0 = f00 * u1 + f01 * v1 + f02;
    const double fx1 = f10 * u1 + f11 * v1 + f12;
    const double fx2 = f20 * u1 + f21 * v1 + f22;
    const double ftx0 = f00 * u2 + f10 * v2 + f20;
    const double ftx1 = f01 * u2 + f11 * v2 + f21;
    const double num = u2 * fx0 + v2 * fx1 + fx2;
    const double denom = fx0 * fx0 + fx1 * fx1 + ftx0 * ftx0 + ftx1 * ftx1;
    out[i] = (num * num) / denom;
  }
}

__attribute__((target("avx512f"))) inline double SampsonFastScoreAvx512(
    const double F[9],
    const double* x1,
    const double* y1,
    const double* x2,
    const double* y2,
    const size_t n,
    const double error_thresh,
    const bool use_mle,
    const double best_cost) {
  if (n == 0) {
    return 0.0;
  }

  const double f00 = F[0], f01 = F[1], f02 = F[2];
  const double f10 = F[3], f11 = F[4], f12 = F[5];
  const double f20 = F[6], f21 = F[7], f22 = F[8];

  const __m512d vf00 = _mm512_set1_pd(f00);
  const __m512d vf01 = _mm512_set1_pd(f01);
  const __m512d vf02 = _mm512_set1_pd(f02);
  const __m512d vf10 = _mm512_set1_pd(f10);
  const __m512d vf11 = _mm512_set1_pd(f11);
  const __m512d vf12 = _mm512_set1_pd(f12);
  const __m512d vf20 = _mm512_set1_pd(f20);
  const __m512d vf21 = _mm512_set1_pd(f21);
  const __m512d vf22 = _mm512_set1_pd(f22);
  const __m512d vthresh = _mm512_set1_pd(error_thresh);

  if (!use_mle) {
    size_t outliers = 0;
    for (size_t b = 0; b < n; b += kFastScoreBlockSize) {
      const size_t end =
          (b + kFastScoreBlockSize < n) ? (b + kFastScoreBlockSize) : n;
      size_t i = b;
      size_t block_inliers = 0;
      for (; i + 8 <= end; i += 8) {
        const __m512d u1 = _mm512_loadu_pd(x1 + i);
        const __m512d v1 = _mm512_loadu_pd(y1 + i);
        const __m512d u2 = _mm512_loadu_pd(x2 + i);
        const __m512d v2 = _mm512_loadu_pd(y2 + i);

        const __m512d fx0 = _mm512_fmadd_pd(vf00, u1, _mm512_fmadd_pd(vf01, v1, vf02));
        const __m512d fx1 = _mm512_fmadd_pd(vf10, u1, _mm512_fmadd_pd(vf11, v1, vf12));
        const __m512d fx2 = _mm512_fmadd_pd(vf20, u1, _mm512_fmadd_pd(vf21, v1, vf22));
        const __m512d ftx0 = _mm512_fmadd_pd(vf00, u2, _mm512_fmadd_pd(vf10, v2, vf20));
        const __m512d ftx1 = _mm512_fmadd_pd(vf01, u2, _mm512_fmadd_pd(vf11, v2, vf21));

        const __m512d num = _mm512_fmadd_pd(u2, fx0, _mm512_fmadd_pd(v2, fx1, fx2));
        const __m512d d0 = _mm512_fmadd_pd(fx0, fx0, _mm512_mul_pd(fx1, fx1));
        const __m512d d1 = _mm512_fmadd_pd(ftx0, ftx0, _mm512_mul_pd(ftx1, ftx1));
        const __m512d denom = _mm512_add_pd(d0, d1);
        const __m512d err = _mm512_div_pd(_mm512_mul_pd(num, num), denom);

        const __mmask8 mask = _mm512_cmp_pd_mask(err, vthresh, _CMP_LT_OQ);
        block_inliers +=
            static_cast<size_t>(__builtin_popcount(static_cast<unsigned>(mask)));
      }
      outliers += (i - b) - block_inliers;
      for (; i < end; ++i) {
        const double u1 = x1[i];
        const double v1 = y1[i];
        const double u2 = x2[i];
        const double v2 = y2[i];
        const double fx0 = f00 * u1 + f01 * v1 + f02;
        const double fx1 = f10 * u1 + f11 * v1 + f12;
        const double fx2 = f20 * u1 + f21 * v1 + f22;
        const double ftx0 = f00 * u2 + f10 * v2 + f20;
        const double ftx1 = f01 * u2 + f11 * v2 + f21;
        const double num = u2 * fx0 + v2 * fx1 + fx2;
        const double denom = fx0 * fx0 + fx1 * fx1 + ftx0 * ftx0 + ftx1 * ftx1;
        const double err = (num * num) / denom;
        outliers += static_cast<size_t>(!(err < error_thresh));
      }
      if (static_cast<double>(outliers) >= best_cost) {
        return static_cast<double>(outliers);
      }
    }
    return static_cast<double>(outliers);
  }

  double mle_score = 0.0;
  for (size_t b = 0; b < n; b += kFastScoreBlockSize) {
    const size_t end =
        (b + kFastScoreBlockSize < n) ? (b + kFastScoreBlockSize) : n;
    size_t i = b;
    __m512d vacc = _mm512_setzero_pd();
    for (; i + 8 <= end; i += 8) {
      const __m512d u1 = _mm512_loadu_pd(x1 + i);
      const __m512d v1 = _mm512_loadu_pd(y1 + i);
      const __m512d u2 = _mm512_loadu_pd(x2 + i);
      const __m512d v2 = _mm512_loadu_pd(y2 + i);

      const __m512d fx0 = _mm512_fmadd_pd(vf00, u1, _mm512_fmadd_pd(vf01, v1, vf02));
      const __m512d fx1 = _mm512_fmadd_pd(vf10, u1, _mm512_fmadd_pd(vf11, v1, vf12));
      const __m512d fx2 = _mm512_fmadd_pd(vf20, u1, _mm512_fmadd_pd(vf21, v1, vf22));
      const __m512d ftx0 = _mm512_fmadd_pd(vf00, u2, _mm512_fmadd_pd(vf10, v2, vf20));
      const __m512d ftx1 = _mm512_fmadd_pd(vf01, u2, _mm512_fmadd_pd(vf11, v2, vf21));

      const __m512d num = _mm512_fmadd_pd(u2, fx0, _mm512_fmadd_pd(v2, fx1, fx2));
      const __m512d d0 = _mm512_fmadd_pd(fx0, fx0, _mm512_mul_pd(fx1, fx1));
      const __m512d d1 = _mm512_fmadd_pd(ftx0, ftx0, _mm512_mul_pd(ftx1, ftx1));
      const __m512d denom = _mm512_add_pd(d0, d1);
      const __m512d err = _mm512_div_pd(_mm512_mul_pd(num, num), denom);

      const __mmask8 mask = _mm512_cmp_pd_mask(err, vthresh, _CMP_LT_OQ);
      vacc = _mm512_add_pd(vacc, _mm512_mask_blend_pd(mask, vthresh, err));
    }
    mle_score += HorizontalSumAvx512(vacc);
    for (; i < end; ++i) {
      const double u1 = x1[i];
      const double v1 = y1[i];
      const double u2 = x2[i];
      const double v2 = y2[i];
      const double fx0 = f00 * u1 + f01 * v1 + f02;
      const double fx1 = f10 * u1 + f11 * v1 + f12;
      const double fx2 = f20 * u1 + f21 * v1 + f22;
      const double ftx0 = f00 * u2 + f10 * v2 + f20;
      const double ftx1 = f01 * u2 + f11 * v2 + f21;
      const double num = u2 * fx0 + v2 * fx1 + fx2;
      const double denom = fx0 * fx0 + fx1 * fx1 + ftx0 * ftx0 + ftx1 * ftx1;
      const double err = (num * num) / denom;
      mle_score += (err < error_thresh) ? err : error_thresh;
    }
    if (mle_score >= best_cost) {
      return mle_score;
    }
  }
  return mle_score;
}

__attribute__((target("avx512f"))) inline void HomographyResidualsAvx512(
    const double H[9],
    const double* x1,
    const double* y1,
    const double* x2,
    const double* y2,
    const size_t n,
    double* out) {
  const double h00 = H[0], h01 = H[1], h02 = H[2];
  const double h10 = H[3], h11 = H[4], h12 = H[5];
  const double h20 = H[6], h21 = H[7], h22 = H[8];

  const __m512d vh00 = _mm512_set1_pd(h00);
  const __m512d vh01 = _mm512_set1_pd(h01);
  const __m512d vh02 = _mm512_set1_pd(h02);
  const __m512d vh10 = _mm512_set1_pd(h10);
  const __m512d vh11 = _mm512_set1_pd(h11);
  const __m512d vh12 = _mm512_set1_pd(h12);
  const __m512d vh20 = _mm512_set1_pd(h20);
  const __m512d vh21 = _mm512_set1_pd(h21);
  const __m512d vh22 = _mm512_set1_pd(h22);
  const __m512d vone = _mm512_set1_pd(1.0);

  size_t i = 0;
  for (; i + 8 <= n; i += 8) {
    const __m512d px = _mm512_loadu_pd(x1 + i);
    const __m512d py = _mm512_loadu_pd(y1 + i);
    const __m512d u2 = _mm512_loadu_pd(x2 + i);
    const __m512d v2 = _mm512_loadu_pd(y2 + i);

    const __m512d w = _mm512_fmadd_pd(vh20, px, _mm512_fmadd_pd(vh21, py, vh22));
    const __m512d inv_w = _mm512_div_pd(vone, w);
    const __m512d wx = _mm512_fmadd_pd(vh00, px, _mm512_fmadd_pd(vh01, py, vh02));
    const __m512d wy = _mm512_fmadd_pd(vh10, px, _mm512_fmadd_pd(vh11, py, vh12));
    const __m512d dx = _mm512_fmsub_pd(wx, inv_w, u2);
    const __m512d dy = _mm512_fmsub_pd(wy, inv_w, v2);
    const __m512d err = _mm512_fmadd_pd(dx, dx, _mm512_mul_pd(dy, dy));
    _mm512_storeu_pd(out + i, err);
  }
  for (; i < n; ++i) {
    const double px = x1[i];
    const double py = y1[i];
    const double inv_w = 1.0 / (h20 * px + h21 * py + h22);
    const double dx = (h00 * px + h01 * py + h02) * inv_w - x2[i];
    const double dy = (h10 * px + h11 * py + h12) * inv_w - y2[i];
    out[i] = dx * dx + dy * dy;
  }
}

__attribute__((target("avx512f"))) inline double HomographyFastScoreAvx512(
    const double H[9],
    const double* x1,
    const double* y1,
    const double* x2,
    const double* y2,
    const size_t n,
    const double error_thresh,
    const bool use_mle,
    const double best_cost) {
  if (n == 0) {
    return 0.0;
  }

  const double h00 = H[0], h01 = H[1], h02 = H[2];
  const double h10 = H[3], h11 = H[4], h12 = H[5];
  const double h20 = H[6], h21 = H[7], h22 = H[8];

  const __m512d vh00 = _mm512_set1_pd(h00);
  const __m512d vh01 = _mm512_set1_pd(h01);
  const __m512d vh02 = _mm512_set1_pd(h02);
  const __m512d vh10 = _mm512_set1_pd(h10);
  const __m512d vh11 = _mm512_set1_pd(h11);
  const __m512d vh12 = _mm512_set1_pd(h12);
  const __m512d vh20 = _mm512_set1_pd(h20);
  const __m512d vh21 = _mm512_set1_pd(h21);
  const __m512d vh22 = _mm512_set1_pd(h22);
  const __m512d vone = _mm512_set1_pd(1.0);
  const __m512d vthresh = _mm512_set1_pd(error_thresh);

  if (!use_mle) {
    size_t outliers = 0;
    for (size_t b = 0; b < n; b += kFastScoreBlockSize) {
      const size_t end =
          (b + kFastScoreBlockSize < n) ? (b + kFastScoreBlockSize) : n;
      size_t i = b;
      size_t block_inliers = 0;
      for (; i + 8 <= end; i += 8) {
        const __m512d px = _mm512_loadu_pd(x1 + i);
        const __m512d py = _mm512_loadu_pd(y1 + i);
        const __m512d u2 = _mm512_loadu_pd(x2 + i);
        const __m512d v2 = _mm512_loadu_pd(y2 + i);

        const __m512d w = _mm512_fmadd_pd(vh20, px, _mm512_fmadd_pd(vh21, py, vh22));
        const __m512d inv_w = _mm512_div_pd(vone, w);
        const __m512d wx = _mm512_fmadd_pd(vh00, px, _mm512_fmadd_pd(vh01, py, vh02));
        const __m512d wy = _mm512_fmadd_pd(vh10, px, _mm512_fmadd_pd(vh11, py, vh12));
        const __m512d dx = _mm512_fmsub_pd(wx, inv_w, u2);
        const __m512d dy = _mm512_fmsub_pd(wy, inv_w, v2);
        const __m512d err = _mm512_fmadd_pd(dx, dx, _mm512_mul_pd(dy, dy));

        const __mmask8 mask = _mm512_cmp_pd_mask(err, vthresh, _CMP_LT_OQ);
        block_inliers +=
            static_cast<size_t>(__builtin_popcount(static_cast<unsigned>(mask)));
      }
      outliers += (i - b) - block_inliers;
      for (; i < end; ++i) {
        const double px = x1[i];
        const double py = y1[i];
        const double inv_w = 1.0 / (h20 * px + h21 * py + h22);
        const double dx = (h00 * px + h01 * py + h02) * inv_w - x2[i];
        const double dy = (h10 * px + h11 * py + h12) * inv_w - y2[i];
        const double err = dx * dx + dy * dy;
        outliers += static_cast<size_t>(!(err < error_thresh));
      }
      if (static_cast<double>(outliers) >= best_cost) {
        return static_cast<double>(outliers);
      }
    }
    return static_cast<double>(outliers);
  }

  double mle_score = 0.0;
  for (size_t b = 0; b < n; b += kFastScoreBlockSize) {
    const size_t end =
        (b + kFastScoreBlockSize < n) ? (b + kFastScoreBlockSize) : n;
    size_t i = b;
    __m512d vacc = _mm512_setzero_pd();
    for (; i + 8 <= end; i += 8) {
      const __m512d px = _mm512_loadu_pd(x1 + i);
      const __m512d py = _mm512_loadu_pd(y1 + i);
      const __m512d u2 = _mm512_loadu_pd(x2 + i);
      const __m512d v2 = _mm512_loadu_pd(y2 + i);

      const __m512d w = _mm512_fmadd_pd(vh20, px, _mm512_fmadd_pd(vh21, py, vh22));
      const __m512d inv_w = _mm512_div_pd(vone, w);
      const __m512d wx = _mm512_fmadd_pd(vh00, px, _mm512_fmadd_pd(vh01, py, vh02));
      const __m512d wy = _mm512_fmadd_pd(vh10, px, _mm512_fmadd_pd(vh11, py, vh12));
      const __m512d dx = _mm512_fmsub_pd(wx, inv_w, u2);
      const __m512d dy = _mm512_fmsub_pd(wy, inv_w, v2);
      const __m512d err = _mm512_fmadd_pd(dx, dx, _mm512_mul_pd(dy, dy));

      const __mmask8 mask = _mm512_cmp_pd_mask(err, vthresh, _CMP_LT_OQ);
      vacc = _mm512_add_pd(vacc, _mm512_mask_blend_pd(mask, vthresh, err));
    }
    mle_score += HorizontalSumAvx512(vacc);
    for (; i < end; ++i) {
      const double px = x1[i];
      const double py = y1[i];
      const double inv_w = 1.0 / (h20 * px + h21 * py + h22);
      const double dx = (h00 * px + h01 * py + h02) * inv_w - x2[i];
      const double dy = (h10 * px + h11 * py + h12) * inv_w - y2[i];
      const double err = dx * dx + dy * dy;
      mle_score += (err < error_thresh) ? err : error_thresh;
    }
    if (mle_score >= best_cost) {
      return mle_score;
    }
  }
  return mle_score;
}

__attribute__((target("avx512f"))) inline void ReprojectionResidualsAvx512(
    const double P[12],
    const double* wx,
    const double* wy,
    const double* wz,
    const double* fx,
    const double* fy,
    const size_t n,
    double* out) {
  const double r00 = P[0], r01 = P[1], r02 = P[2], tx = P[3];
  const double r10 = P[4], r11 = P[5], r12 = P[6], ty = P[7];
  const double r20 = P[8], r21 = P[9], r22 = P[10], tz = P[11];

  const __m512d vr00 = _mm512_set1_pd(r00);
  const __m512d vr01 = _mm512_set1_pd(r01);
  const __m512d vr02 = _mm512_set1_pd(r02);
  const __m512d vtx = _mm512_set1_pd(tx);
  const __m512d vr10 = _mm512_set1_pd(r10);
  const __m512d vr11 = _mm512_set1_pd(r11);
  const __m512d vr12 = _mm512_set1_pd(r12);
  const __m512d vty = _mm512_set1_pd(ty);
  const __m512d vr20 = _mm512_set1_pd(r20);
  const __m512d vr21 = _mm512_set1_pd(r21);
  const __m512d vr22 = _mm512_set1_pd(r22);
  const __m512d vtz = _mm512_set1_pd(tz);
  const __m512d vone = _mm512_set1_pd(1.0);

  size_t i = 0;
  for (; i + 8 <= n; i += 8) {
    const __m512d x = _mm512_loadu_pd(wx + i);
    const __m512d y = _mm512_loadu_pd(wy + i);
    const __m512d z = _mm512_loadu_pd(wz + i);
    const __m512d u = _mm512_loadu_pd(fx + i);
    const __m512d v = _mm512_loadu_pd(fy + i);

    const __m512d cz =
        _mm512_fmadd_pd(vr20, x, _mm512_fmadd_pd(vr21, y, _mm512_fmadd_pd(vr22, z, vtz)));
    const __m512d inv_cz = _mm512_div_pd(vone, cz);
    const __m512d cx =
        _mm512_fmadd_pd(vr00, x, _mm512_fmadd_pd(vr01, y, _mm512_fmadd_pd(vr02, z, vtx)));
    const __m512d cy =
        _mm512_fmadd_pd(vr10, x, _mm512_fmadd_pd(vr11, y, _mm512_fmadd_pd(vr12, z, vty)));
    const __m512d dx = _mm512_fmsub_pd(cx, inv_cz, u);
    const __m512d dy = _mm512_fmsub_pd(cy, inv_cz, v);
    const __m512d err = _mm512_fmadd_pd(dx, dx, _mm512_mul_pd(dy, dy));
    _mm512_storeu_pd(out + i, err);
  }
  for (; i < n; ++i) {
    const double x = wx[i];
    const double y = wy[i];
    const double z = wz[i];
    const double inv_cz = 1.0 / (r20 * x + r21 * y + r22 * z + tz);
    const double dx = (r00 * x + r01 * y + r02 * z + tx) * inv_cz - fx[i];
    const double dy = (r10 * x + r11 * y + r12 * z + ty) * inv_cz - fy[i];
    out[i] = dx * dx + dy * dy;
  }
}

__attribute__((target("avx512f"))) inline double ReprojectionFastScoreAvx512(
    const double P[12],
    const double* wx,
    const double* wy,
    const double* wz,
    const double* fx,
    const double* fy,
    const size_t n,
    const double error_thresh,
    const bool use_mle,
    const double best_cost) {
  if (n == 0) {
    return 0.0;
  }

  const double r00 = P[0], r01 = P[1], r02 = P[2], tx = P[3];
  const double r10 = P[4], r11 = P[5], r12 = P[6], ty = P[7];
  const double r20 = P[8], r21 = P[9], r22 = P[10], tz = P[11];

  const __m512d vr00 = _mm512_set1_pd(r00);
  const __m512d vr01 = _mm512_set1_pd(r01);
  const __m512d vr02 = _mm512_set1_pd(r02);
  const __m512d vtx = _mm512_set1_pd(tx);
  const __m512d vr10 = _mm512_set1_pd(r10);
  const __m512d vr11 = _mm512_set1_pd(r11);
  const __m512d vr12 = _mm512_set1_pd(r12);
  const __m512d vty = _mm512_set1_pd(ty);
  const __m512d vr20 = _mm512_set1_pd(r20);
  const __m512d vr21 = _mm512_set1_pd(r21);
  const __m512d vr22 = _mm512_set1_pd(r22);
  const __m512d vtz = _mm512_set1_pd(tz);
  const __m512d vone = _mm512_set1_pd(1.0);
  const __m512d vthresh = _mm512_set1_pd(error_thresh);

  if (!use_mle) {
    size_t outliers = 0;
    for (size_t b = 0; b < n; b += kFastScoreBlockSize) {
      const size_t end =
          (b + kFastScoreBlockSize < n) ? (b + kFastScoreBlockSize) : n;
      size_t i = b;
      size_t block_inliers = 0;
      for (; i + 8 <= end; i += 8) {
        const __m512d x = _mm512_loadu_pd(wx + i);
        const __m512d y = _mm512_loadu_pd(wy + i);
        const __m512d z = _mm512_loadu_pd(wz + i);
        const __m512d u = _mm512_loadu_pd(fx + i);
        const __m512d v = _mm512_loadu_pd(fy + i);

        const __m512d cz = _mm512_fmadd_pd(
            vr20, x, _mm512_fmadd_pd(vr21, y, _mm512_fmadd_pd(vr22, z, vtz)));
        const __m512d inv_cz = _mm512_div_pd(vone, cz);
        const __m512d cx = _mm512_fmadd_pd(
            vr00, x, _mm512_fmadd_pd(vr01, y, _mm512_fmadd_pd(vr02, z, vtx)));
        const __m512d cy = _mm512_fmadd_pd(
            vr10, x, _mm512_fmadd_pd(vr11, y, _mm512_fmadd_pd(vr12, z, vty)));
        const __m512d dx = _mm512_fmsub_pd(cx, inv_cz, u);
        const __m512d dy = _mm512_fmsub_pd(cy, inv_cz, v);
        const __m512d err = _mm512_fmadd_pd(dx, dx, _mm512_mul_pd(dy, dy));

        const __mmask8 mask = _mm512_cmp_pd_mask(err, vthresh, _CMP_LT_OQ);
        block_inliers +=
            static_cast<size_t>(__builtin_popcount(static_cast<unsigned>(mask)));
      }
      outliers += (i - b) - block_inliers;
      for (; i < end; ++i) {
        const double x = wx[i];
        const double y = wy[i];
        const double z = wz[i];
        const double inv_cz = 1.0 / (r20 * x + r21 * y + r22 * z + tz);
        const double dx = (r00 * x + r01 * y + r02 * z + tx) * inv_cz - fx[i];
        const double dy = (r10 * x + r11 * y + r12 * z + ty) * inv_cz - fy[i];
        const double err = dx * dx + dy * dy;
        outliers += static_cast<size_t>(!(err < error_thresh));
      }
      if (static_cast<double>(outliers) >= best_cost) {
        return static_cast<double>(outliers);
      }
    }
    return static_cast<double>(outliers);
  }

  double mle_score = 0.0;
  for (size_t b = 0; b < n; b += kFastScoreBlockSize) {
    const size_t end =
        (b + kFastScoreBlockSize < n) ? (b + kFastScoreBlockSize) : n;
    size_t i = b;
    __m512d vacc = _mm512_setzero_pd();
    for (; i + 8 <= end; i += 8) {
      const __m512d x = _mm512_loadu_pd(wx + i);
      const __m512d y = _mm512_loadu_pd(wy + i);
      const __m512d z = _mm512_loadu_pd(wz + i);
      const __m512d u = _mm512_loadu_pd(fx + i);
      const __m512d v = _mm512_loadu_pd(fy + i);

      const __m512d cz = _mm512_fmadd_pd(
          vr20, x, _mm512_fmadd_pd(vr21, y, _mm512_fmadd_pd(vr22, z, vtz)));
      const __m512d inv_cz = _mm512_div_pd(vone, cz);
      const __m512d cx = _mm512_fmadd_pd(
          vr00, x, _mm512_fmadd_pd(vr01, y, _mm512_fmadd_pd(vr02, z, vtx)));
      const __m512d cy = _mm512_fmadd_pd(
          vr10, x, _mm512_fmadd_pd(vr11, y, _mm512_fmadd_pd(vr12, z, vty)));
      const __m512d dx = _mm512_fmsub_pd(cx, inv_cz, u);
      const __m512d dy = _mm512_fmsub_pd(cy, inv_cz, v);
      const __m512d err = _mm512_fmadd_pd(dx, dx, _mm512_mul_pd(dy, dy));

      const __mmask8 mask = _mm512_cmp_pd_mask(err, vthresh, _CMP_LT_OQ);
      vacc = _mm512_add_pd(vacc, _mm512_mask_blend_pd(mask, vthresh, err));
    }
    mle_score += HorizontalSumAvx512(vacc);
    for (; i < end; ++i) {
      const double x = wx[i];
      const double y = wy[i];
      const double z = wz[i];
      const double inv_cz = 1.0 / (r20 * x + r21 * y + r22 * z + tz);
      const double dx = (r00 * x + r01 * y + r02 * z + tx) * inv_cz - fx[i];
      const double dy = (r10 * x + r11 * y + r12 * z + ty) * inv_cz - fy[i];
      const double err = dx * dx + dy * dy;
      mle_score += (err < error_thresh) ? err : error_thresh;
    }
    if (mle_score >= best_cost) {
      return mle_score;
    }
  }
  return mle_score;
}

#elif defined(THEIA_RANSAC_ARM64_NEON)

// ============================================================================
// ARM64 NEON FP64 kernels (2x2 unrolled: 4 doubles / iter)
// ============================================================================

inline void SampsonResidualsNeon(const double F[9],
                                 const double* x1,
                                 const double* y1,
                                 const double* x2,
                                 const double* y2,
                                 const size_t n,
                                 double* out) {
  const double f00 = F[0], f01 = F[1], f02 = F[2];
  const double f10 = F[3], f11 = F[4], f12 = F[5];
  const double f20 = F[6], f21 = F[7], f22 = F[8];

  const float64x2_t vf00 = vdupq_n_f64(f00);
  const float64x2_t vf01 = vdupq_n_f64(f01);
  const float64x2_t vf02 = vdupq_n_f64(f02);
  const float64x2_t vf10 = vdupq_n_f64(f10);
  const float64x2_t vf11 = vdupq_n_f64(f11);
  const float64x2_t vf12 = vdupq_n_f64(f12);
  const float64x2_t vf20 = vdupq_n_f64(f20);
  const float64x2_t vf21 = vdupq_n_f64(f21);
  const float64x2_t vf22 = vdupq_n_f64(f22);

  size_t i = 0;
  for (; i + 4 <= n; i += 4) {
    const float64x2_t u1_0 = vld1q_f64(x1 + i);
    const float64x2_t v1_0 = vld1q_f64(y1 + i);
    const float64x2_t u2_0 = vld1q_f64(x2 + i);
    const float64x2_t v2_0 = vld1q_f64(y2 + i);
    const float64x2_t u1_1 = vld1q_f64(x1 + i + 2);
    const float64x2_t v1_1 = vld1q_f64(y1 + i + 2);
    const float64x2_t u2_1 = vld1q_f64(x2 + i + 2);
    const float64x2_t v2_1 = vld1q_f64(y2 + i + 2);

    const float64x2_t fx0_0 = vfmaq_f64(vfmaq_f64(vf02, vf01, v1_0), vf00, u1_0);
    const float64x2_t fx1_0 = vfmaq_f64(vfmaq_f64(vf12, vf11, v1_0), vf10, u1_0);
    const float64x2_t fx2_0 = vfmaq_f64(vfmaq_f64(vf22, vf21, v1_0), vf20, u1_0);
    const float64x2_t ftx0_0 = vfmaq_f64(vfmaq_f64(vf20, vf10, v2_0), vf00, u2_0);
    const float64x2_t ftx1_0 = vfmaq_f64(vfmaq_f64(vf21, vf11, v2_0), vf01, u2_0);

    const float64x2_t fx0_1 = vfmaq_f64(vfmaq_f64(vf02, vf01, v1_1), vf00, u1_1);
    const float64x2_t fx1_1 = vfmaq_f64(vfmaq_f64(vf12, vf11, v1_1), vf10, u1_1);
    const float64x2_t fx2_1 = vfmaq_f64(vfmaq_f64(vf22, vf21, v1_1), vf20, u1_1);
    const float64x2_t ftx0_1 = vfmaq_f64(vfmaq_f64(vf20, vf10, v2_1), vf00, u2_1);
    const float64x2_t ftx1_1 = vfmaq_f64(vfmaq_f64(vf21, vf11, v2_1), vf01, u2_1);

    const float64x2_t num_0 = vfmaq_f64(vfmaq_f64(fx2_0, v2_0, fx1_0), u2_0, fx0_0);
    const float64x2_t d0_0 = vfmaq_f64(vmulq_f64(fx1_0, fx1_0), fx0_0, fx0_0);
    const float64x2_t d1_0 = vfmaq_f64(vmulq_f64(ftx1_0, ftx1_0), ftx0_0, ftx0_0);
    const float64x2_t err_0 =
        vdivq_f64(vmulq_f64(num_0, num_0), vaddq_f64(d0_0, d1_0));

    const float64x2_t num_1 = vfmaq_f64(vfmaq_f64(fx2_1, v2_1, fx1_1), u2_1, fx0_1);
    const float64x2_t d0_1 = vfmaq_f64(vmulq_f64(fx1_1, fx1_1), fx0_1, fx0_1);
    const float64x2_t d1_1 = vfmaq_f64(vmulq_f64(ftx1_1, ftx1_1), ftx0_1, ftx0_1);
    const float64x2_t err_1 =
        vdivq_f64(vmulq_f64(num_1, num_1), vaddq_f64(d0_1, d1_1));

    vst1q_f64(out + i, err_0);
    vst1q_f64(out + i + 2, err_1);
  }
  for (; i < n; ++i) {
    const double u1 = x1[i];
    const double v1 = y1[i];
    const double u2 = x2[i];
    const double v2 = y2[i];
    const double fx0 = f00 * u1 + f01 * v1 + f02;
    const double fx1 = f10 * u1 + f11 * v1 + f12;
    const double fx2 = f20 * u1 + f21 * v1 + f22;
    const double ftx0 = f00 * u2 + f10 * v2 + f20;
    const double ftx1 = f01 * u2 + f11 * v2 + f21;
    const double num = u2 * fx0 + v2 * fx1 + fx2;
    const double denom = fx0 * fx0 + fx1 * fx1 + ftx0 * ftx0 + ftx1 * ftx1;
    out[i] = (num * num) / denom;
  }
}

inline double SampsonFastScoreNeon(const double F[9],
                                   const double* x1,
                                   const double* y1,
                                   const double* x2,
                                   const double* y2,
                                   const size_t n,
                                   const double error_thresh,
                                   const bool use_mle,
                                   const double best_cost) {
  if (n == 0) {
    return 0.0;
  }

  const double f00 = F[0], f01 = F[1], f02 = F[2];
  const double f10 = F[3], f11 = F[4], f12 = F[5];
  const double f20 = F[6], f21 = F[7], f22 = F[8];

  const float64x2_t vf00 = vdupq_n_f64(f00);
  const float64x2_t vf01 = vdupq_n_f64(f01);
  const float64x2_t vf02 = vdupq_n_f64(f02);
  const float64x2_t vf10 = vdupq_n_f64(f10);
  const float64x2_t vf11 = vdupq_n_f64(f11);
  const float64x2_t vf12 = vdupq_n_f64(f12);
  const float64x2_t vf20 = vdupq_n_f64(f20);
  const float64x2_t vf21 = vdupq_n_f64(f21);
  const float64x2_t vf22 = vdupq_n_f64(f22);
  const float64x2_t vthresh = vdupq_n_f64(error_thresh);

  if (!use_mle) {
    size_t outliers = 0;
    for (size_t b = 0; b < n; b += kFastScoreBlockSize) {
      const size_t end =
          (b + kFastScoreBlockSize < n) ? (b + kFastScoreBlockSize) : n;
      size_t i = b;
      uint64x2_t vinliers = vdupq_n_u64(0);
      for (; i + 4 <= end; i += 4) {
        const float64x2_t u1_0 = vld1q_f64(x1 + i);
        const float64x2_t v1_0 = vld1q_f64(y1 + i);
        const float64x2_t u2_0 = vld1q_f64(x2 + i);
        const float64x2_t v2_0 = vld1q_f64(y2 + i);
        const float64x2_t u1_1 = vld1q_f64(x1 + i + 2);
        const float64x2_t v1_1 = vld1q_f64(y1 + i + 2);
        const float64x2_t u2_1 = vld1q_f64(x2 + i + 2);
        const float64x2_t v2_1 = vld1q_f64(y2 + i + 2);

        const float64x2_t fx0_0 = vfmaq_f64(vfmaq_f64(vf02, vf01, v1_0), vf00, u1_0);
        const float64x2_t fx1_0 = vfmaq_f64(vfmaq_f64(vf12, vf11, v1_0), vf10, u1_0);
        const float64x2_t fx2_0 = vfmaq_f64(vfmaq_f64(vf22, vf21, v1_0), vf20, u1_0);
        const float64x2_t ftx0_0 = vfmaq_f64(vfmaq_f64(vf20, vf10, v2_0), vf00, u2_0);
        const float64x2_t ftx1_0 = vfmaq_f64(vfmaq_f64(vf21, vf11, v2_0), vf01, u2_0);

        const float64x2_t fx0_1 = vfmaq_f64(vfmaq_f64(vf02, vf01, v1_1), vf00, u1_1);
        const float64x2_t fx1_1 = vfmaq_f64(vfmaq_f64(vf12, vf11, v1_1), vf10, u1_1);
        const float64x2_t fx2_1 = vfmaq_f64(vfmaq_f64(vf22, vf21, v1_1), vf20, u1_1);
        const float64x2_t ftx0_1 = vfmaq_f64(vfmaq_f64(vf20, vf10, v2_1), vf00, u2_1);
        const float64x2_t ftx1_1 = vfmaq_f64(vfmaq_f64(vf21, vf11, v2_1), vf01, u2_1);

        const float64x2_t num_0 = vfmaq_f64(vfmaq_f64(fx2_0, v2_0, fx1_0), u2_0, fx0_0);
        const float64x2_t d0_0 = vfmaq_f64(vmulq_f64(fx1_0, fx1_0), fx0_0, fx0_0);
        const float64x2_t d1_0 = vfmaq_f64(vmulq_f64(ftx1_0, ftx1_0), ftx0_0, ftx0_0);
        const float64x2_t err_0 =
            vdivq_f64(vmulq_f64(num_0, num_0), vaddq_f64(d0_0, d1_0));

        const float64x2_t num_1 = vfmaq_f64(vfmaq_f64(fx2_1, v2_1, fx1_1), u2_1, fx0_1);
        const float64x2_t d0_1 = vfmaq_f64(vmulq_f64(fx1_1, fx1_1), fx0_1, fx0_1);
        const float64x2_t d1_1 = vfmaq_f64(vmulq_f64(ftx1_1, ftx1_1), ftx0_1, ftx0_1);
        const float64x2_t err_1 =
            vdivq_f64(vmulq_f64(num_1, num_1), vaddq_f64(d0_1, d1_1));

        vinliers = vsubq_u64(vinliers, vcltq_f64(err_0, vthresh));
        vinliers = vsubq_u64(vinliers, vcltq_f64(err_1, vthresh));
      }
      const size_t block_inliers =
          static_cast<size_t>(vgetq_lane_u64(vinliers, 0) +
                              vgetq_lane_u64(vinliers, 1));
      outliers += (i - b) - block_inliers;
      for (; i < end; ++i) {
        const double u1 = x1[i];
        const double v1 = y1[i];
        const double u2 = x2[i];
        const double v2 = y2[i];
        const double fx0 = f00 * u1 + f01 * v1 + f02;
        const double fx1 = f10 * u1 + f11 * v1 + f12;
        const double fx2 = f20 * u1 + f21 * v1 + f22;
        const double ftx0 = f00 * u2 + f10 * v2 + f20;
        const double ftx1 = f01 * u2 + f11 * v2 + f21;
        const double num = u2 * fx0 + v2 * fx1 + fx2;
        const double denom = fx0 * fx0 + fx1 * fx1 + ftx0 * ftx0 + ftx1 * ftx1;
        const double err = (num * num) / denom;
        outliers += static_cast<size_t>(!(err < error_thresh));
      }
      if (static_cast<double>(outliers) >= best_cost) {
        return static_cast<double>(outliers);
      }
    }
    return static_cast<double>(outliers);
  }

  double mle_score = 0.0;
  for (size_t b = 0; b < n; b += kFastScoreBlockSize) {
    const size_t end =
        (b + kFastScoreBlockSize < n) ? (b + kFastScoreBlockSize) : n;
    size_t i = b;
    float64x2_t vacc0 = vdupq_n_f64(0.0);
    float64x2_t vacc1 = vdupq_n_f64(0.0);
    for (; i + 4 <= end; i += 4) {
      const float64x2_t u1_0 = vld1q_f64(x1 + i);
      const float64x2_t v1_0 = vld1q_f64(y1 + i);
      const float64x2_t u2_0 = vld1q_f64(x2 + i);
      const float64x2_t v2_0 = vld1q_f64(y2 + i);
      const float64x2_t u1_1 = vld1q_f64(x1 + i + 2);
      const float64x2_t v1_1 = vld1q_f64(y1 + i + 2);
      const float64x2_t u2_1 = vld1q_f64(x2 + i + 2);
      const float64x2_t v2_1 = vld1q_f64(y2 + i + 2);

      const float64x2_t fx0_0 = vfmaq_f64(vfmaq_f64(vf02, vf01, v1_0), vf00, u1_0);
      const float64x2_t fx1_0 = vfmaq_f64(vfmaq_f64(vf12, vf11, v1_0), vf10, u1_0);
      const float64x2_t fx2_0 = vfmaq_f64(vfmaq_f64(vf22, vf21, v1_0), vf20, u1_0);
      const float64x2_t ftx0_0 = vfmaq_f64(vfmaq_f64(vf20, vf10, v2_0), vf00, u2_0);
      const float64x2_t ftx1_0 = vfmaq_f64(vfmaq_f64(vf21, vf11, v2_0), vf01, u2_0);

      const float64x2_t fx0_1 = vfmaq_f64(vfmaq_f64(vf02, vf01, v1_1), vf00, u1_1);
      const float64x2_t fx1_1 = vfmaq_f64(vfmaq_f64(vf12, vf11, v1_1), vf10, u1_1);
      const float64x2_t fx2_1 = vfmaq_f64(vfmaq_f64(vf22, vf21, v1_1), vf20, u1_1);
      const float64x2_t ftx0_1 = vfmaq_f64(vfmaq_f64(vf20, vf10, v2_1), vf00, u2_1);
      const float64x2_t ftx1_1 = vfmaq_f64(vfmaq_f64(vf21, vf11, v2_1), vf01, u2_1);

      const float64x2_t num_0 = vfmaq_f64(vfmaq_f64(fx2_0, v2_0, fx1_0), u2_0, fx0_0);
      const float64x2_t d0_0 = vfmaq_f64(vmulq_f64(fx1_0, fx1_0), fx0_0, fx0_0);
      const float64x2_t d1_0 = vfmaq_f64(vmulq_f64(ftx1_0, ftx1_0), ftx0_0, ftx0_0);
      const float64x2_t err_0 =
          vdivq_f64(vmulq_f64(num_0, num_0), vaddq_f64(d0_0, d1_0));

      const float64x2_t num_1 = vfmaq_f64(vfmaq_f64(fx2_1, v2_1, fx1_1), u2_1, fx0_1);
      const float64x2_t d0_1 = vfmaq_f64(vmulq_f64(fx1_1, fx1_1), fx0_1, fx0_1);
      const float64x2_t d1_1 = vfmaq_f64(vmulq_f64(ftx1_1, ftx1_1), ftx0_1, ftx0_1);
      const float64x2_t err_1 =
          vdivq_f64(vmulq_f64(num_1, num_1), vaddq_f64(d0_1, d1_1));

      vacc0 = vaddq_f64(vacc0, vbslq_f64(vcltq_f64(err_0, vthresh), err_0, vthresh));
      vacc1 = vaddq_f64(vacc1, vbslq_f64(vcltq_f64(err_1, vthresh), err_1, vthresh));
    }
    const float64x2_t vsum = vaddq_f64(vacc0, vacc1);
    mle_score += vgetq_lane_f64(vsum, 0) + vgetq_lane_f64(vsum, 1);
    for (; i < end; ++i) {
      const double u1 = x1[i];
      const double v1 = y1[i];
      const double u2 = x2[i];
      const double v2 = y2[i];
      const double fx0 = f00 * u1 + f01 * v1 + f02;
      const double fx1 = f10 * u1 + f11 * v1 + f12;
      const double fx2 = f20 * u1 + f21 * v1 + f22;
      const double ftx0 = f00 * u2 + f10 * v2 + f20;
      const double ftx1 = f01 * u2 + f11 * v2 + f21;
      const double num = u2 * fx0 + v2 * fx1 + fx2;
      const double denom = fx0 * fx0 + fx1 * fx1 + ftx0 * ftx0 + ftx1 * ftx1;
      const double err = (num * num) / denom;
      mle_score += (err < error_thresh) ? err : error_thresh;
    }
    if (mle_score >= best_cost) {
      return mle_score;
    }
  }
  return mle_score;
}

inline void HomographyResidualsNeon(const double H[9],
                                    const double* x1,
                                    const double* y1,
                                    const double* x2,
                                    const double* y2,
                                    const size_t n,
                                    double* out) {
  const double h00 = H[0], h01 = H[1], h02 = H[2];
  const double h10 = H[3], h11 = H[4], h12 = H[5];
  const double h20 = H[6], h21 = H[7], h22 = H[8];

  const float64x2_t vh00 = vdupq_n_f64(h00);
  const float64x2_t vh01 = vdupq_n_f64(h01);
  const float64x2_t vh02 = vdupq_n_f64(h02);
  const float64x2_t vh10 = vdupq_n_f64(h10);
  const float64x2_t vh11 = vdupq_n_f64(h11);
  const float64x2_t vh12 = vdupq_n_f64(h12);
  const float64x2_t vh20 = vdupq_n_f64(h20);
  const float64x2_t vh21 = vdupq_n_f64(h21);
  const float64x2_t vh22 = vdupq_n_f64(h22);
  const float64x2_t vone = vdupq_n_f64(1.0);

  size_t i = 0;
  for (; i + 4 <= n; i += 4) {
    const float64x2_t px_0 = vld1q_f64(x1 + i);
    const float64x2_t py_0 = vld1q_f64(y1 + i);
    const float64x2_t u2_0 = vld1q_f64(x2 + i);
    const float64x2_t v2_0 = vld1q_f64(y2 + i);
    const float64x2_t px_1 = vld1q_f64(x1 + i + 2);
    const float64x2_t py_1 = vld1q_f64(y1 + i + 2);
    const float64x2_t u2_1 = vld1q_f64(x2 + i + 2);
    const float64x2_t v2_1 = vld1q_f64(y2 + i + 2);

    const float64x2_t w_0 = vfmaq_f64(vfmaq_f64(vh22, vh21, py_0), vh20, px_0);
    const float64x2_t inv_w_0 = vdivq_f64(vone, w_0);
    const float64x2_t wx_0 = vfmaq_f64(vfmaq_f64(vh02, vh01, py_0), vh00, px_0);
    const float64x2_t wy_0 = vfmaq_f64(vfmaq_f64(vh12, vh11, py_0), vh10, px_0);
    const float64x2_t dx_0 = vfmsq_f64(u2_0, wx_0, inv_w_0);
    const float64x2_t dy_0 = vfmsq_f64(v2_0, wy_0, inv_w_0);
    const float64x2_t err_0 = vfmaq_f64(vmulq_f64(dy_0, dy_0), dx_0, dx_0);

    const float64x2_t w_1 = vfmaq_f64(vfmaq_f64(vh22, vh21, py_1), vh20, px_1);
    const float64x2_t inv_w_1 = vdivq_f64(vone, w_1);
    const float64x2_t wx_1 = vfmaq_f64(vfmaq_f64(vh02, vh01, py_1), vh00, px_1);
    const float64x2_t wy_1 = vfmaq_f64(vfmaq_f64(vh12, vh11, py_1), vh10, px_1);
    const float64x2_t dx_1 = vfmsq_f64(u2_1, wx_1, inv_w_1);
    const float64x2_t dy_1 = vfmsq_f64(v2_1, wy_1, inv_w_1);
    const float64x2_t err_1 = vfmaq_f64(vmulq_f64(dy_1, dy_1), dx_1, dx_1);

    vst1q_f64(out + i, err_0);
    vst1q_f64(out + i + 2, err_1);
  }
  for (; i < n; ++i) {
    const double px = x1[i];
    const double py = y1[i];
    const double inv_w = 1.0 / (h20 * px + h21 * py + h22);
    const double dx = (h00 * px + h01 * py + h02) * inv_w - x2[i];
    const double dy = (h10 * px + h11 * py + h12) * inv_w - y2[i];
    out[i] = dx * dx + dy * dy;
  }
}

inline double HomographyFastScoreNeon(const double H[9],
                                      const double* x1,
                                      const double* y1,
                                      const double* x2,
                                      const double* y2,
                                      const size_t n,
                                      const double error_thresh,
                                      const bool use_mle,
                                      const double best_cost) {
  if (n == 0) {
    return 0.0;
  }

  const double h00 = H[0], h01 = H[1], h02 = H[2];
  const double h10 = H[3], h11 = H[4], h12 = H[5];
  const double h20 = H[6], h21 = H[7], h22 = H[8];

  const float64x2_t vh00 = vdupq_n_f64(h00);
  const float64x2_t vh01 = vdupq_n_f64(h01);
  const float64x2_t vh02 = vdupq_n_f64(h02);
  const float64x2_t vh10 = vdupq_n_f64(h10);
  const float64x2_t vh11 = vdupq_n_f64(h11);
  const float64x2_t vh12 = vdupq_n_f64(h12);
  const float64x2_t vh20 = vdupq_n_f64(h20);
  const float64x2_t vh21 = vdupq_n_f64(h21);
  const float64x2_t vh22 = vdupq_n_f64(h22);
  const float64x2_t vone = vdupq_n_f64(1.0);
  const float64x2_t vthresh = vdupq_n_f64(error_thresh);

  if (!use_mle) {
    size_t outliers = 0;
    for (size_t b = 0; b < n; b += kFastScoreBlockSize) {
      const size_t end =
          (b + kFastScoreBlockSize < n) ? (b + kFastScoreBlockSize) : n;
      size_t i = b;
      uint64x2_t vinliers = vdupq_n_u64(0);
      for (; i + 4 <= end; i += 4) {
        const float64x2_t px_0 = vld1q_f64(x1 + i);
        const float64x2_t py_0 = vld1q_f64(y1 + i);
        const float64x2_t u2_0 = vld1q_f64(x2 + i);
        const float64x2_t v2_0 = vld1q_f64(y2 + i);
        const float64x2_t px_1 = vld1q_f64(x1 + i + 2);
        const float64x2_t py_1 = vld1q_f64(y1 + i + 2);
        const float64x2_t u2_1 = vld1q_f64(x2 + i + 2);
        const float64x2_t v2_1 = vld1q_f64(y2 + i + 2);

        const float64x2_t w_0 = vfmaq_f64(vfmaq_f64(vh22, vh21, py_0), vh20, px_0);
        const float64x2_t inv_w_0 = vdivq_f64(vone, w_0);
        const float64x2_t wx_0 = vfmaq_f64(vfmaq_f64(vh02, vh01, py_0), vh00, px_0);
        const float64x2_t wy_0 = vfmaq_f64(vfmaq_f64(vh12, vh11, py_0), vh10, px_0);
        const float64x2_t dx_0 = vfmsq_f64(u2_0, wx_0, inv_w_0);
        const float64x2_t dy_0 = vfmsq_f64(v2_0, wy_0, inv_w_0);
        const float64x2_t err_0 = vfmaq_f64(vmulq_f64(dy_0, dy_0), dx_0, dx_0);

        const float64x2_t w_1 = vfmaq_f64(vfmaq_f64(vh22, vh21, py_1), vh20, px_1);
        const float64x2_t inv_w_1 = vdivq_f64(vone, w_1);
        const float64x2_t wx_1 = vfmaq_f64(vfmaq_f64(vh02, vh01, py_1), vh00, px_1);
        const float64x2_t wy_1 = vfmaq_f64(vfmaq_f64(vh12, vh11, py_1), vh10, px_1);
        const float64x2_t dx_1 = vfmsq_f64(u2_1, wx_1, inv_w_1);
        const float64x2_t dy_1 = vfmsq_f64(v2_1, wy_1, inv_w_1);
        const float64x2_t err_1 = vfmaq_f64(vmulq_f64(dy_1, dy_1), dx_1, dx_1);

        vinliers = vsubq_u64(vinliers, vcltq_f64(err_0, vthresh));
        vinliers = vsubq_u64(vinliers, vcltq_f64(err_1, vthresh));
      }
      const size_t block_inliers =
          static_cast<size_t>(vgetq_lane_u64(vinliers, 0) +
                              vgetq_lane_u64(vinliers, 1));
      outliers += (i - b) - block_inliers;
      for (; i < end; ++i) {
        const double px = x1[i];
        const double py = y1[i];
        const double inv_w = 1.0 / (h20 * px + h21 * py + h22);
        const double dx = (h00 * px + h01 * py + h02) * inv_w - x2[i];
        const double dy = (h10 * px + h11 * py + h12) * inv_w - y2[i];
        const double err = dx * dx + dy * dy;
        outliers += static_cast<size_t>(!(err < error_thresh));
      }
      if (static_cast<double>(outliers) >= best_cost) {
        return static_cast<double>(outliers);
      }
    }
    return static_cast<double>(outliers);
  }

  double mle_score = 0.0;
  for (size_t b = 0; b < n; b += kFastScoreBlockSize) {
    const size_t end =
        (b + kFastScoreBlockSize < n) ? (b + kFastScoreBlockSize) : n;
    size_t i = b;
    float64x2_t vacc0 = vdupq_n_f64(0.0);
    float64x2_t vacc1 = vdupq_n_f64(0.0);
    for (; i + 4 <= end; i += 4) {
      const float64x2_t px_0 = vld1q_f64(x1 + i);
      const float64x2_t py_0 = vld1q_f64(y1 + i);
      const float64x2_t u2_0 = vld1q_f64(x2 + i);
      const float64x2_t v2_0 = vld1q_f64(y2 + i);
      const float64x2_t px_1 = vld1q_f64(x1 + i + 2);
      const float64x2_t py_1 = vld1q_f64(y1 + i + 2);
      const float64x2_t u2_1 = vld1q_f64(x2 + i + 2);
      const float64x2_t v2_1 = vld1q_f64(y2 + i + 2);

      const float64x2_t w_0 = vfmaq_f64(vfmaq_f64(vh22, vh21, py_0), vh20, px_0);
      const float64x2_t inv_w_0 = vdivq_f64(vone, w_0);
      const float64x2_t wx_0 = vfmaq_f64(vfmaq_f64(vh02, vh01, py_0), vh00, px_0);
      const float64x2_t wy_0 = vfmaq_f64(vfmaq_f64(vh12, vh11, py_0), vh10, px_0);
      const float64x2_t dx_0 = vfmsq_f64(u2_0, wx_0, inv_w_0);
      const float64x2_t dy_0 = vfmsq_f64(v2_0, wy_0, inv_w_0);
      const float64x2_t err_0 = vfmaq_f64(vmulq_f64(dy_0, dy_0), dx_0, dx_0);

      const float64x2_t w_1 = vfmaq_f64(vfmaq_f64(vh22, vh21, py_1), vh20, px_1);
      const float64x2_t inv_w_1 = vdivq_f64(vone, w_1);
      const float64x2_t wx_1 = vfmaq_f64(vfmaq_f64(vh02, vh01, py_1), vh00, px_1);
      const float64x2_t wy_1 = vfmaq_f64(vfmaq_f64(vh12, vh11, py_1), vh10, px_1);
      const float64x2_t dx_1 = vfmsq_f64(u2_1, wx_1, inv_w_1);
      const float64x2_t dy_1 = vfmsq_f64(v2_1, wy_1, inv_w_1);
      const float64x2_t err_1 = vfmaq_f64(vmulq_f64(dy_1, dy_1), dx_1, dx_1);

      vacc0 = vaddq_f64(vacc0, vbslq_f64(vcltq_f64(err_0, vthresh), err_0, vthresh));
      vacc1 = vaddq_f64(vacc1, vbslq_f64(vcltq_f64(err_1, vthresh), err_1, vthresh));
    }
    const float64x2_t vsum = vaddq_f64(vacc0, vacc1);
    mle_score += vgetq_lane_f64(vsum, 0) + vgetq_lane_f64(vsum, 1);
    for (; i < end; ++i) {
      const double px = x1[i];
      const double py = y1[i];
      const double inv_w = 1.0 / (h20 * px + h21 * py + h22);
      const double dx = (h00 * px + h01 * py + h02) * inv_w - x2[i];
      const double dy = (h10 * px + h11 * py + h12) * inv_w - y2[i];
      const double err = dx * dx + dy * dy;
      mle_score += (err < error_thresh) ? err : error_thresh;
    }
    if (mle_score >= best_cost) {
      return mle_score;
    }
  }
  return mle_score;
}

inline void ReprojectionResidualsNeon(const double P[12],
                                      const double* wx,
                                      const double* wy,
                                      const double* wz,
                                      const double* fx,
                                      const double* fy,
                                      const size_t n,
                                      double* out) {
  const double r00 = P[0], r01 = P[1], r02 = P[2], tx = P[3];
  const double r10 = P[4], r11 = P[5], r12 = P[6], ty = P[7];
  const double r20 = P[8], r21 = P[9], r22 = P[10], tz = P[11];

  const float64x2_t vr00 = vdupq_n_f64(r00);
  const float64x2_t vr01 = vdupq_n_f64(r01);
  const float64x2_t vr02 = vdupq_n_f64(r02);
  const float64x2_t vtx = vdupq_n_f64(tx);
  const float64x2_t vr10 = vdupq_n_f64(r10);
  const float64x2_t vr11 = vdupq_n_f64(r11);
  const float64x2_t vr12 = vdupq_n_f64(r12);
  const float64x2_t vty = vdupq_n_f64(ty);
  const float64x2_t vr20 = vdupq_n_f64(r20);
  const float64x2_t vr21 = vdupq_n_f64(r21);
  const float64x2_t vr22 = vdupq_n_f64(r22);
  const float64x2_t vtz = vdupq_n_f64(tz);
  const float64x2_t vone = vdupq_n_f64(1.0);

  size_t i = 0;
  for (; i + 4 <= n; i += 4) {
    const float64x2_t x_0 = vld1q_f64(wx + i);
    const float64x2_t y_0 = vld1q_f64(wy + i);
    const float64x2_t z_0 = vld1q_f64(wz + i);
    const float64x2_t u_0 = vld1q_f64(fx + i);
    const float64x2_t v_0 = vld1q_f64(fy + i);
    const float64x2_t x_1 = vld1q_f64(wx + i + 2);
    const float64x2_t y_1 = vld1q_f64(wy + i + 2);
    const float64x2_t z_1 = vld1q_f64(wz + i + 2);
    const float64x2_t u_1 = vld1q_f64(fx + i + 2);
    const float64x2_t v_1 = vld1q_f64(fy + i + 2);

    const float64x2_t cz_0 =
        vfmaq_f64(vfmaq_f64(vfmaq_f64(vtz, vr22, z_0), vr21, y_0), vr20, x_0);
    const float64x2_t inv_cz_0 = vdivq_f64(vone, cz_0);
    const float64x2_t cx_0 =
        vfmaq_f64(vfmaq_f64(vfmaq_f64(vtx, vr02, z_0), vr01, y_0), vr00, x_0);
    const float64x2_t cy_0 =
        vfmaq_f64(vfmaq_f64(vfmaq_f64(vty, vr12, z_0), vr11, y_0), vr10, x_0);
    const float64x2_t dx_0 = vfmsq_f64(u_0, cx_0, inv_cz_0);
    const float64x2_t dy_0 = vfmsq_f64(v_0, cy_0, inv_cz_0);
    const float64x2_t err_0 = vfmaq_f64(vmulq_f64(dy_0, dy_0), dx_0, dx_0);

    const float64x2_t cz_1 =
        vfmaq_f64(vfmaq_f64(vfmaq_f64(vtz, vr22, z_1), vr21, y_1), vr20, x_1);
    const float64x2_t inv_cz_1 = vdivq_f64(vone, cz_1);
    const float64x2_t cx_1 =
        vfmaq_f64(vfmaq_f64(vfmaq_f64(vtx, vr02, z_1), vr01, y_1), vr00, x_1);
    const float64x2_t cy_1 =
        vfmaq_f64(vfmaq_f64(vfmaq_f64(vty, vr12, z_1), vr11, y_1), vr10, x_1);
    const float64x2_t dx_1 = vfmsq_f64(u_1, cx_1, inv_cz_1);
    const float64x2_t dy_1 = vfmsq_f64(v_1, cy_1, inv_cz_1);
    const float64x2_t err_1 = vfmaq_f64(vmulq_f64(dy_1, dy_1), dx_1, dx_1);

    vst1q_f64(out + i, err_0);
    vst1q_f64(out + i + 2, err_1);
  }
  for (; i < n; ++i) {
    const double x = wx[i];
    const double y = wy[i];
    const double z = wz[i];
    const double inv_cz = 1.0 / (r20 * x + r21 * y + r22 * z + tz);
    const double dx = (r00 * x + r01 * y + r02 * z + tx) * inv_cz - fx[i];
    const double dy = (r10 * x + r11 * y + r12 * z + ty) * inv_cz - fy[i];
    out[i] = dx * dx + dy * dy;
  }
}

inline double ReprojectionFastScoreNeon(const double P[12],
                                        const double* wx,
                                        const double* wy,
                                        const double* wz,
                                        const double* fx,
                                        const double* fy,
                                        const size_t n,
                                        const double error_thresh,
                                        const bool use_mle,
                                        const double best_cost) {
  if (n == 0) {
    return 0.0;
  }

  const double r00 = P[0], r01 = P[1], r02 = P[2], tx = P[3];
  const double r10 = P[4], r11 = P[5], r12 = P[6], ty = P[7];
  const double r20 = P[8], r21 = P[9], r22 = P[10], tz = P[11];

  const float64x2_t vr00 = vdupq_n_f64(r00);
  const float64x2_t vr01 = vdupq_n_f64(r01);
  const float64x2_t vr02 = vdupq_n_f64(r02);
  const float64x2_t vtx = vdupq_n_f64(tx);
  const float64x2_t vr10 = vdupq_n_f64(r10);
  const float64x2_t vr11 = vdupq_n_f64(r11);
  const float64x2_t vr12 = vdupq_n_f64(r12);
  const float64x2_t vty = vdupq_n_f64(ty);
  const float64x2_t vr20 = vdupq_n_f64(r20);
  const float64x2_t vr21 = vdupq_n_f64(r21);
  const float64x2_t vr22 = vdupq_n_f64(r22);
  const float64x2_t vtz = vdupq_n_f64(tz);
  const float64x2_t vone = vdupq_n_f64(1.0);
  const float64x2_t vthresh = vdupq_n_f64(error_thresh);

  if (!use_mle) {
    size_t outliers = 0;
    for (size_t b = 0; b < n; b += kFastScoreBlockSize) {
      const size_t end =
          (b + kFastScoreBlockSize < n) ? (b + kFastScoreBlockSize) : n;
      size_t i = b;
      uint64x2_t vinliers = vdupq_n_u64(0);
      for (; i + 4 <= end; i += 4) {
        const float64x2_t x_0 = vld1q_f64(wx + i);
        const float64x2_t y_0 = vld1q_f64(wy + i);
        const float64x2_t z_0 = vld1q_f64(wz + i);
        const float64x2_t u_0 = vld1q_f64(fx + i);
        const float64x2_t v_0 = vld1q_f64(fy + i);
        const float64x2_t x_1 = vld1q_f64(wx + i + 2);
        const float64x2_t y_1 = vld1q_f64(wy + i + 2);
        const float64x2_t z_1 = vld1q_f64(wz + i + 2);
        const float64x2_t u_1 = vld1q_f64(fx + i + 2);
        const float64x2_t v_1 = vld1q_f64(fy + i + 2);

        const float64x2_t cz_0 =
            vfmaq_f64(vfmaq_f64(vfmaq_f64(vtz, vr22, z_0), vr21, y_0), vr20, x_0);
        const float64x2_t inv_cz_0 = vdivq_f64(vone, cz_0);
        const float64x2_t cx_0 =
            vfmaq_f64(vfmaq_f64(vfmaq_f64(vtx, vr02, z_0), vr01, y_0), vr00, x_0);
        const float64x2_t cy_0 =
            vfmaq_f64(vfmaq_f64(vfmaq_f64(vty, vr12, z_0), vr11, y_0), vr10, x_0);
        const float64x2_t dx_0 = vfmsq_f64(u_0, cx_0, inv_cz_0);
        const float64x2_t dy_0 = vfmsq_f64(v_0, cy_0, inv_cz_0);
        const float64x2_t err_0 = vfmaq_f64(vmulq_f64(dy_0, dy_0), dx_0, dx_0);

        const float64x2_t cz_1 =
            vfmaq_f64(vfmaq_f64(vfmaq_f64(vtz, vr22, z_1), vr21, y_1), vr20, x_1);
        const float64x2_t inv_cz_1 = vdivq_f64(vone, cz_1);
        const float64x2_t cx_1 =
            vfmaq_f64(vfmaq_f64(vfmaq_f64(vtx, vr02, z_1), vr01, y_1), vr00, x_1);
        const float64x2_t cy_1 =
            vfmaq_f64(vfmaq_f64(vfmaq_f64(vty, vr12, z_1), vr11, y_1), vr10, x_1);
        const float64x2_t dx_1 = vfmsq_f64(u_1, cx_1, inv_cz_1);
        const float64x2_t dy_1 = vfmsq_f64(v_1, cy_1, inv_cz_1);
        const float64x2_t err_1 = vfmaq_f64(vmulq_f64(dy_1, dy_1), dx_1, dx_1);

        vinliers = vsubq_u64(vinliers, vcltq_f64(err_0, vthresh));
        vinliers = vsubq_u64(vinliers, vcltq_f64(err_1, vthresh));
      }
      const size_t block_inliers =
          static_cast<size_t>(vgetq_lane_u64(vinliers, 0) +
                              vgetq_lane_u64(vinliers, 1));
      outliers += (i - b) - block_inliers;
      for (; i < end; ++i) {
        const double x = wx[i];
        const double y = wy[i];
        const double z = wz[i];
        const double inv_cz = 1.0 / (r20 * x + r21 * y + r22 * z + tz);
        const double dx = (r00 * x + r01 * y + r02 * z + tx) * inv_cz - fx[i];
        const double dy = (r10 * x + r11 * y + r12 * z + ty) * inv_cz - fy[i];
        const double err = dx * dx + dy * dy;
        outliers += static_cast<size_t>(!(err < error_thresh));
      }
      if (static_cast<double>(outliers) >= best_cost) {
        return static_cast<double>(outliers);
      }
    }
    return static_cast<double>(outliers);
  }

  double mle_score = 0.0;
  for (size_t b = 0; b < n; b += kFastScoreBlockSize) {
    const size_t end =
        (b + kFastScoreBlockSize < n) ? (b + kFastScoreBlockSize) : n;
    size_t i = b;
    float64x2_t vacc0 = vdupq_n_f64(0.0);
    float64x2_t vacc1 = vdupq_n_f64(0.0);
    for (; i + 4 <= end; i += 4) {
      const float64x2_t x_0 = vld1q_f64(wx + i);
      const float64x2_t y_0 = vld1q_f64(wy + i);
      const float64x2_t z_0 = vld1q_f64(wz + i);
      const float64x2_t u_0 = vld1q_f64(fx + i);
      const float64x2_t v_0 = vld1q_f64(fy + i);
      const float64x2_t x_1 = vld1q_f64(wx + i + 2);
      const float64x2_t y_1 = vld1q_f64(wy + i + 2);
      const float64x2_t z_1 = vld1q_f64(wz + i + 2);
      const float64x2_t u_1 = vld1q_f64(fx + i + 2);
      const float64x2_t v_1 = vld1q_f64(fy + i + 2);

      const float64x2_t cz_0 =
          vfmaq_f64(vfmaq_f64(vfmaq_f64(vtz, vr22, z_0), vr21, y_0), vr20, x_0);
      const float64x2_t inv_cz_0 = vdivq_f64(vone, cz_0);
      const float64x2_t cx_0 =
          vfmaq_f64(vfmaq_f64(vfmaq_f64(vtx, vr02, z_0), vr01, y_0), vr00, x_0);
      const float64x2_t cy_0 =
          vfmaq_f64(vfmaq_f64(vfmaq_f64(vty, vr12, z_0), vr11, y_0), vr10, x_0);
      const float64x2_t dx_0 = vfmsq_f64(u_0, cx_0, inv_cz_0);
      const float64x2_t dy_0 = vfmsq_f64(v_0, cy_0, inv_cz_0);
      const float64x2_t err_0 = vfmaq_f64(vmulq_f64(dy_0, dy_0), dx_0, dx_0);

      const float64x2_t cz_1 =
          vfmaq_f64(vfmaq_f64(vfmaq_f64(vtz, vr22, z_1), vr21, y_1), vr20, x_1);
      const float64x2_t inv_cz_1 = vdivq_f64(vone, cz_1);
      const float64x2_t cx_1 =
          vfmaq_f64(vfmaq_f64(vfmaq_f64(vtx, vr02, z_1), vr01, y_1), vr00, x_1);
      const float64x2_t cy_1 =
          vfmaq_f64(vfmaq_f64(vfmaq_f64(vty, vr12, z_1), vr11, y_1), vr10, x_1);
      const float64x2_t dx_1 = vfmsq_f64(u_1, cx_1, inv_cz_1);
      const float64x2_t dy_1 = vfmsq_f64(v_1, cy_1, inv_cz_1);
      const float64x2_t err_1 = vfmaq_f64(vmulq_f64(dy_1, dy_1), dx_1, dx_1);

      vacc0 = vaddq_f64(vacc0, vbslq_f64(vcltq_f64(err_0, vthresh), err_0, vthresh));
      vacc1 = vaddq_f64(vacc1, vbslq_f64(vcltq_f64(err_1, vthresh), err_1, vthresh));
    }
    const float64x2_t vsum = vaddq_f64(vacc0, vacc1);
    mle_score += vgetq_lane_f64(vsum, 0) + vgetq_lane_f64(vsum, 1);
    for (; i < end; ++i) {
      const double x = wx[i];
      const double y = wy[i];
      const double z = wz[i];
      const double inv_cz = 1.0 / (r20 * x + r21 * y + r22 * z + tz);
      const double dx = (r00 * x + r01 * y + r02 * z + tx) * inv_cz - fx[i];
      const double dy = (r10 * x + r11 * y + r12 * z + ty) * inv_cz - fy[i];
      const double err = dx * dx + dy * dy;
      mle_score += (err < error_thresh) ? err : error_thresh;
    }
    if (mle_score >= best_cost) {
      return mle_score;
    }
  }
  return mle_score;
}

#endif  // THEIA_RANSAC_X86_RUNTIME_SIMD / THEIA_RANSAC_ARM64_NEON

}  // namespace ransac_simd_detail

// ============================================================================
// Public runtime-dispatched (x86-64) / compile-time (ARM64 NEON) entry points
// ============================================================================

inline void SampsonResidualsSimd(const double F[9],
                                 const double* x1,
                                 const double* y1,
                                 const double* x2,
                                 const double* y2,
                                 const size_t n,
                                 double* out) {
  if (n == 0) {
    return;
  }
#if defined(THEIA_RANSAC_X86_RUNTIME_SIMD)
  switch (ransac_simd_detail::DetectSimdLevel()) {
    case ransac_simd_detail::SimdLevel::kAvx512F:
      ransac_simd_detail::SampsonResidualsAvx512(F, x1, y1, x2, y2, n, out);
      return;
    case ransac_simd_detail::SimdLevel::kAvx2Fma:
      ransac_simd_detail::SampsonResidualsAvx2(F, x1, y1, x2, y2, n, out);
      return;
    case ransac_simd_detail::SimdLevel::kScalar:
      ransac_simd_detail::SampsonResidualsScalar(F, x1, y1, x2, y2, n, out);
      return;
  }
#elif defined(THEIA_RANSAC_ARM64_NEON)
  ransac_simd_detail::SampsonResidualsNeon(F, x1, y1, x2, y2, n, out);
#else
  ransac_simd_detail::SampsonResidualsScalar(F, x1, y1, x2, y2, n, out);
#endif
}

inline double SampsonFastScoreSimd(const double F[9],
                                   const double* x1,
                                   const double* y1,
                                   const double* x2,
                                   const double* y2,
                                   const size_t n,
                                   const double error_thresh,
                                   const bool use_mle,
                                   const double best_cost) {
  if (n == 0) {
    return 0.0;
  }
#if defined(THEIA_RANSAC_X86_RUNTIME_SIMD)
  switch (ransac_simd_detail::DetectSimdLevel()) {
    case ransac_simd_detail::SimdLevel::kAvx512F:
      return ransac_simd_detail::SampsonFastScoreAvx512(
          F, x1, y1, x2, y2, n, error_thresh, use_mle, best_cost);
    case ransac_simd_detail::SimdLevel::kAvx2Fma:
      return ransac_simd_detail::SampsonFastScoreAvx2(
          F, x1, y1, x2, y2, n, error_thresh, use_mle, best_cost);
    case ransac_simd_detail::SimdLevel::kScalar:
      return ransac_simd_detail::SampsonFastScoreScalar(
          F, x1, y1, x2, y2, n, error_thresh, use_mle, best_cost);
  }
  return ransac_simd_detail::SampsonFastScoreScalar(
      F, x1, y1, x2, y2, n, error_thresh, use_mle, best_cost);
#elif defined(THEIA_RANSAC_ARM64_NEON)
  return ransac_simd_detail::SampsonFastScoreNeon(
      F, x1, y1, x2, y2, n, error_thresh, use_mle, best_cost);
#else
  return ransac_simd_detail::SampsonFastScoreScalar(
      F, x1, y1, x2, y2, n, error_thresh, use_mle, best_cost);
#endif
}

inline void HomographyResidualsSimd(const double H[9],
                                    const double* x1,
                                    const double* y1,
                                    const double* x2,
                                    const double* y2,
                                    const size_t n,
                                    double* out) {
  if (n == 0) {
    return;
  }
#if defined(THEIA_RANSAC_X86_RUNTIME_SIMD)
  switch (ransac_simd_detail::DetectSimdLevel()) {
    case ransac_simd_detail::SimdLevel::kAvx512F:
      ransac_simd_detail::HomographyResidualsAvx512(H, x1, y1, x2, y2, n, out);
      return;
    case ransac_simd_detail::SimdLevel::kAvx2Fma:
      ransac_simd_detail::HomographyResidualsAvx2(H, x1, y1, x2, y2, n, out);
      return;
    case ransac_simd_detail::SimdLevel::kScalar:
      ransac_simd_detail::HomographyResidualsScalar(H, x1, y1, x2, y2, n, out);
      return;
  }
#elif defined(THEIA_RANSAC_ARM64_NEON)
  ransac_simd_detail::HomographyResidualsNeon(H, x1, y1, x2, y2, n, out);
#else
  ransac_simd_detail::HomographyResidualsScalar(H, x1, y1, x2, y2, n, out);
#endif
}

inline double HomographyFastScoreSimd(const double H[9],
                                      const double* x1,
                                      const double* y1,
                                      const double* x2,
                                      const double* y2,
                                      const size_t n,
                                      const double error_thresh,
                                      const bool use_mle,
                                      const double best_cost) {
  if (n == 0) {
    return 0.0;
  }
#if defined(THEIA_RANSAC_X86_RUNTIME_SIMD)
  switch (ransac_simd_detail::DetectSimdLevel()) {
    case ransac_simd_detail::SimdLevel::kAvx512F:
      return ransac_simd_detail::HomographyFastScoreAvx512(
          H, x1, y1, x2, y2, n, error_thresh, use_mle, best_cost);
    case ransac_simd_detail::SimdLevel::kAvx2Fma:
      return ransac_simd_detail::HomographyFastScoreAvx2(
          H, x1, y1, x2, y2, n, error_thresh, use_mle, best_cost);
    case ransac_simd_detail::SimdLevel::kScalar:
      return ransac_simd_detail::HomographyFastScoreScalar(
          H, x1, y1, x2, y2, n, error_thresh, use_mle, best_cost);
  }
  return ransac_simd_detail::HomographyFastScoreScalar(
      H, x1, y1, x2, y2, n, error_thresh, use_mle, best_cost);
#elif defined(THEIA_RANSAC_ARM64_NEON)
  return ransac_simd_detail::HomographyFastScoreNeon(
      H, x1, y1, x2, y2, n, error_thresh, use_mle, best_cost);
#else
  return ransac_simd_detail::HomographyFastScoreScalar(
      H, x1, y1, x2, y2, n, error_thresh, use_mle, best_cost);
#endif
}

inline void ReprojectionResidualsSimd(const double P[12],
                                      const double* wx,
                                      const double* wy,
                                      const double* wz,
                                      const double* fx,
                                      const double* fy,
                                      const size_t n,
                                      double* out) {
  if (n == 0) {
    return;
  }
#if defined(THEIA_RANSAC_X86_RUNTIME_SIMD)
  switch (ransac_simd_detail::DetectSimdLevel()) {
    case ransac_simd_detail::SimdLevel::kAvx512F:
      ransac_simd_detail::ReprojectionResidualsAvx512(
          P, wx, wy, wz, fx, fy, n, out);
      return;
    case ransac_simd_detail::SimdLevel::kAvx2Fma:
      ransac_simd_detail::ReprojectionResidualsAvx2(
          P, wx, wy, wz, fx, fy, n, out);
      return;
    case ransac_simd_detail::SimdLevel::kScalar:
      ransac_simd_detail::ReprojectionResidualsScalar(
          P, wx, wy, wz, fx, fy, n, out);
      return;
  }
#elif defined(THEIA_RANSAC_ARM64_NEON)
  ransac_simd_detail::ReprojectionResidualsNeon(P, wx, wy, wz, fx, fy, n, out);
#else
  ransac_simd_detail::ReprojectionResidualsScalar(
      P, wx, wy, wz, fx, fy, n, out);
#endif
}

inline double ReprojectionFastScoreSimd(const double P[12],
                                        const double* wx,
                                        const double* wy,
                                        const double* wz,
                                        const double* fx,
                                        const double* fy,
                                        const size_t n,
                                        const double error_thresh,
                                        const bool use_mle,
                                        const double best_cost) {
  if (n == 0) {
    return 0.0;
  }
#if defined(THEIA_RANSAC_X86_RUNTIME_SIMD)
  switch (ransac_simd_detail::DetectSimdLevel()) {
    case ransac_simd_detail::SimdLevel::kAvx512F:
      return ransac_simd_detail::ReprojectionFastScoreAvx512(
          P, wx, wy, wz, fx, fy, n, error_thresh, use_mle, best_cost);
    case ransac_simd_detail::SimdLevel::kAvx2Fma:
      return ransac_simd_detail::ReprojectionFastScoreAvx2(
          P, wx, wy, wz, fx, fy, n, error_thresh, use_mle, best_cost);
    case ransac_simd_detail::SimdLevel::kScalar:
      return ransac_simd_detail::ReprojectionFastScoreScalar(
          P, wx, wy, wz, fx, fy, n, error_thresh, use_mle, best_cost);
  }
  return ransac_simd_detail::ReprojectionFastScoreScalar(
      P, wx, wy, wz, fx, fy, n, error_thresh, use_mle, best_cost);
#elif defined(THEIA_RANSAC_ARM64_NEON)
  return ransac_simd_detail::ReprojectionFastScoreNeon(
      P, wx, wy, wz, fx, fy, n, error_thresh, use_mle, best_cost);
#else
  return ransac_simd_detail::ReprojectionFastScoreScalar(
      P, wx, wy, wz, fx, fy, n, error_thresh, use_mle, best_cost);
#endif
}

}  // namespace theia

#endif  // THEIA_SFM_ESTIMATORS_RANSAC_SIMD_KERNELS_H_
