// Copyright (C) 2026, Steffen Urban
// All rights reserved.
//
// BSD-style license (see LICENSE).
//
// BSD-clean left-looking Block-Sparse Cholesky (L L^T = P A P^T) with
// Block-AMD ordering and optional AVX2/AVX-512/NEON FMA block microkernels.

#ifndef THEIA_OPT_BLOCK_SPARSE_CHOLESKY_H_
#define THEIA_OPT_BLOCK_SPARSE_CHOLESKY_H_

#include <Eigen/Core>
#include <Eigen/OrderingMethods>
#include <Eigen/SparseCore>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <thread>
#include <type_traits>
#include <vector>

#include "theia/util/parallel_for.h"

#if defined(__x86_64__) || defined(_M_X64)
#include <immintrin.h>
#define THEIA_BSC_X86_64 1
#else
#define THEIA_BSC_X86_64 0
#endif

#if defined(__aarch64__) || defined(_M_ARM64)
#include <arm_neon.h>
#define THEIA_BSC_ARM64_NEON 1
#else
#define THEIA_BSC_ARM64_NEON 0
#endif

namespace theia {
namespace opt {

namespace detail {

inline bool HasAvx2FmaBsc() {
#if THEIA_BSC_X86_64 && (defined(__GNUC__) || defined(__clang__))
  static const bool supported =
      __builtin_cpu_supports("avx2") && __builtin_cpu_supports("fma");
  return supported;
#else
  return false;
#endif
}

inline bool HasAvx512FBsc() {
#if THEIA_BSC_X86_64 && (defined(__GNUC__) || defined(__clang__))
  static const bool supported = __builtin_cpu_supports("avx512f");
  return supported;
#else
  return false;
#endif
}

template <int B>
constexpr int PretransposeStride() {
  if constexpr (B == 6) {
    return 8;
  } else if constexpr (B == 9) {
    return 16;
  } else {
    return B;
  }
}

template <typename Scalar, int B>
inline void PretransposeBlock(const Scalar* __restrict__ C,
                              Scalar* __restrict__ CT) {
  constexpr int S = PretransposeStride<B>();
  for (int k = 0; k < B; ++k) {
    for (int j = 0; j < B; ++j) {
      CT[k * S + j] = C[j * B + k];
    }
    if constexpr (S > B) {
      for (int j = B; j < S; ++j) {
        CT[k * S + j] = Scalar(0);
      }
    }
  }
}

// A -= B * CT for row-major blocks where CT = C^T is pre-transposed with
// padded row stride PretransposeStride<B>().
#if THEIA_BSC_X86_64 && (defined(__GNUC__) || defined(__clang__))
__attribute__((always_inline, target("avx2,fma"))) inline void Store6_F32_Avx2(
    float* __restrict__ dst, __m256 v) {
  _mm_storeu_ps(dst, _mm256_castps256_ps128(v));
  const uint64_t hi = static_cast<uint64_t>(
      _mm_cvtsi128_si64(_mm_castps_si128(_mm256_extractf128_ps(v, 1))));
  std::memcpy(dst + 4, &hi, sizeof(hi));
}

__attribute__((always_inline, target("avx2,fma"))) inline float HSum8_F32_Avx2(
    __m256 v) {
  const __m128 lo = _mm256_castps256_ps128(v);
  const __m128 hi = _mm256_extractf128_ps(v, 1);
  __m128 s = _mm_add_ps(lo, hi);
  s = _mm_add_ps(s, _mm_movehl_ps(s, s));
  s = _mm_add_ss(s, _mm_shuffle_ps(s, s, 1));
  return _mm_cvtss_f32(s);
}

__attribute__((always_inline, target("avx2,fma"))) inline double Dot9_F64_Avx2(
    const double* __restrict__ bi,
    __m256d c0,
    __m256d c4,
    double c8) {
  const __m256d p = _mm256_fmadd_pd(_mm256_loadu_pd(bi + 4), c4,
                                    _mm256_mul_pd(_mm256_loadu_pd(bi), c0));
  const __m128d s = _mm_add_pd(_mm256_castpd256_pd128(p),
                               _mm256_extractf128_pd(p, 1));
  return _mm_cvtsd_f64(_mm_add_sd(s, _mm_unpackhi_pd(s, s))) + bi[8] * c8;
}

__attribute__((target("avx2,fma"))) inline void SubMulPretrans6x6_F32_Avx2(
    float* __restrict__ A,
    const float* __restrict__ B,
    const float* __restrict__ CT) {
  const __m256i mask = _mm256_setr_epi32(-1, -1, -1, -1, -1, -1, 0, 0);
  const __m256 ct0 = _mm256_load_ps(CT + 0 * 8);
  const __m256 ct1 = _mm256_load_ps(CT + 1 * 8);
  const __m256 ct2 = _mm256_load_ps(CT + 2 * 8);
  const __m256 ct3 = _mm256_load_ps(CT + 3 * 8);
  const __m256 ct4 = _mm256_load_ps(CT + 4 * 8);
  const __m256 ct5 = _mm256_load_ps(CT + 5 * 8);

  for (int i = 0; i < 6; i += 3) {
    const float* b0 = B + (i + 0) * 6;
    const float* b1 = B + (i + 1) * 6;
    const float* b2 = B + (i + 2) * 6;
    float* a0_p = A + (i + 0) * 6;
    float* a1_p = A + (i + 1) * 6;
    float* a2_p = A + (i + 2) * 6;

    __m256 a0 = _mm256_maskload_ps(a0_p, mask);
    __m256 a1 = _mm256_maskload_ps(a1_p, mask);
    __m256 a2 = _mm256_maskload_ps(a2_p, mask);

    a0 = _mm256_fnmadd_ps(_mm256_set1_ps(b0[0]), ct0, a0);
    a1 = _mm256_fnmadd_ps(_mm256_set1_ps(b1[0]), ct0, a1);
    a2 = _mm256_fnmadd_ps(_mm256_set1_ps(b2[0]), ct0, a2);

    a0 = _mm256_fnmadd_ps(_mm256_set1_ps(b0[1]), ct1, a0);
    a1 = _mm256_fnmadd_ps(_mm256_set1_ps(b1[1]), ct1, a1);
    a2 = _mm256_fnmadd_ps(_mm256_set1_ps(b2[1]), ct1, a2);

    a0 = _mm256_fnmadd_ps(_mm256_set1_ps(b0[2]), ct2, a0);
    a1 = _mm256_fnmadd_ps(_mm256_set1_ps(b1[2]), ct2, a1);
    a2 = _mm256_fnmadd_ps(_mm256_set1_ps(b2[2]), ct2, a2);

    a0 = _mm256_fnmadd_ps(_mm256_set1_ps(b0[3]), ct3, a0);
    a1 = _mm256_fnmadd_ps(_mm256_set1_ps(b1[3]), ct3, a1);
    a2 = _mm256_fnmadd_ps(_mm256_set1_ps(b2[3]), ct3, a2);

    a0 = _mm256_fnmadd_ps(_mm256_set1_ps(b0[4]), ct4, a0);
    a1 = _mm256_fnmadd_ps(_mm256_set1_ps(b1[4]), ct4, a1);
    a2 = _mm256_fnmadd_ps(_mm256_set1_ps(b2[4]), ct4, a2);

    a0 = _mm256_fnmadd_ps(_mm256_set1_ps(b0[5]), ct5, a0);
    a1 = _mm256_fnmadd_ps(_mm256_set1_ps(b1[5]), ct5, a1);
    a2 = _mm256_fnmadd_ps(_mm256_set1_ps(b2[5]), ct5, a2);

    Store6_F32_Avx2(a0_p, a0);
    Store6_F32_Avx2(a1_p, a1);
    Store6_F32_Avx2(a2_p, a2);
  }
}

__attribute__((target("avx2,fma"))) inline void SubMulPretrans6x6_F64_Avx2(
    double* __restrict__ A,
    const double* __restrict__ B,
    const double* __restrict__ CT) {
  for (int i = 0; i < 6; i += 3) {
    const double* b0 = B + (i + 0) * 6;
    const double* b1 = B + (i + 1) * 6;
    const double* b2 = B + (i + 2) * 6;
    double* a0 = A + (i + 0) * 6;
    double* a1 = A + (i + 1) * 6;
    double* a2 = A + (i + 2) * 6;

    __m256d a0_0 = _mm256_loadu_pd(a0);
    __m128d a0_4 = _mm_loadu_pd(a0 + 4);
    __m256d a1_0 = _mm256_loadu_pd(a1);
    __m128d a1_4 = _mm_loadu_pd(a1 + 4);
    __m256d a2_0 = _mm256_loadu_pd(a2);
    __m128d a2_4 = _mm_loadu_pd(a2 + 4);

    for (int k = 0; k < 6; ++k) {
      const __m256d ct_lo = _mm256_load_pd(CT + k * 8);
      const __m128d ct_hi = _mm_load_pd(CT + k * 8 + 4);

      const __m256d vb0 = _mm256_set1_pd(b0[k]);
      a0_0 = _mm256_fnmadd_pd(vb0, ct_lo, a0_0);
      a0_4 = _mm_fnmadd_pd(_mm256_castpd256_pd128(vb0), ct_hi, a0_4);

      const __m256d vb1 = _mm256_set1_pd(b1[k]);
      a1_0 = _mm256_fnmadd_pd(vb1, ct_lo, a1_0);
      a1_4 = _mm_fnmadd_pd(_mm256_castpd256_pd128(vb1), ct_hi, a1_4);

      const __m256d vb2 = _mm256_set1_pd(b2[k]);
      a2_0 = _mm256_fnmadd_pd(vb2, ct_lo, a2_0);
      a2_4 = _mm_fnmadd_pd(_mm256_castpd256_pd128(vb2), ct_hi, a2_4);
    }

    _mm256_storeu_pd(a0, a0_0);
    _mm_storeu_pd(a0 + 4, a0_4);
    _mm256_storeu_pd(a1, a1_0);
    _mm_storeu_pd(a1 + 4, a1_4);
    _mm256_storeu_pd(a2, a2_0);
    _mm_storeu_pd(a2 + 4, a2_4);
  }
}

__attribute__((target("avx2,fma"))) inline void SubMulPretrans9x9_F32_Avx2(
    float* __restrict__ A,
    const float* __restrict__ B,
    const float* __restrict__ CT) {
  const __m256 ct0 = _mm256_load_ps(CT + 0 * 16);
  const __m256 ct1 = _mm256_load_ps(CT + 1 * 16);
  const __m256 ct2 = _mm256_load_ps(CT + 2 * 16);
  const __m256 ct3 = _mm256_load_ps(CT + 3 * 16);
  const __m256 ct4 = _mm256_load_ps(CT + 4 * 16);
  const __m256 ct5 = _mm256_load_ps(CT + 5 * 16);
  const __m256 ct6 = _mm256_load_ps(CT + 6 * 16);
  const __m256 ct7 = _mm256_load_ps(CT + 7 * 16);
  const __m256 ct8 = _mm256_load_ps(CT + 8 * 16);
  const __m256 c8_07 = _mm256_setr_ps(
      CT[0 * 16 + 8], CT[1 * 16 + 8], CT[2 * 16 + 8], CT[3 * 16 + 8],
      CT[4 * 16 + 8], CT[5 * 16 + 8], CT[6 * 16 + 8], CT[7 * 16 + 8]);
  const float c8_8 = CT[8 * 16 + 8];

  for (int i = 0; i < 9; i += 3) {
    const float* b0 = B + (i + 0) * 9;
    const float* b1 = B + (i + 1) * 9;
    const float* b2 = B + (i + 2) * 9;
    float* a0 = A + (i + 0) * 9;
    float* a1 = A + (i + 1) * 9;
    float* a2 = A + (i + 2) * 9;

    __m256 a0_0 = _mm256_loadu_ps(a0);
    __m256 a1_0 = _mm256_loadu_ps(a1);
    __m256 a2_0 = _mm256_loadu_ps(a2);

    a0_0 = _mm256_fnmadd_ps(_mm256_set1_ps(b0[0]), ct0, a0_0);
    a1_0 = _mm256_fnmadd_ps(_mm256_set1_ps(b1[0]), ct0, a1_0);
    a2_0 = _mm256_fnmadd_ps(_mm256_set1_ps(b2[0]), ct0, a2_0);

    a0_0 = _mm256_fnmadd_ps(_mm256_set1_ps(b0[1]), ct1, a0_0);
    a1_0 = _mm256_fnmadd_ps(_mm256_set1_ps(b1[1]), ct1, a1_0);
    a2_0 = _mm256_fnmadd_ps(_mm256_set1_ps(b2[1]), ct1, a2_0);

    a0_0 = _mm256_fnmadd_ps(_mm256_set1_ps(b0[2]), ct2, a0_0);
    a1_0 = _mm256_fnmadd_ps(_mm256_set1_ps(b1[2]), ct2, a1_0);
    a2_0 = _mm256_fnmadd_ps(_mm256_set1_ps(b2[2]), ct2, a2_0);

    a0_0 = _mm256_fnmadd_ps(_mm256_set1_ps(b0[3]), ct3, a0_0);
    a1_0 = _mm256_fnmadd_ps(_mm256_set1_ps(b1[3]), ct3, a1_0);
    a2_0 = _mm256_fnmadd_ps(_mm256_set1_ps(b2[3]), ct3, a2_0);

    a0_0 = _mm256_fnmadd_ps(_mm256_set1_ps(b0[4]), ct4, a0_0);
    a1_0 = _mm256_fnmadd_ps(_mm256_set1_ps(b1[4]), ct4, a1_0);
    a2_0 = _mm256_fnmadd_ps(_mm256_set1_ps(b2[4]), ct4, a2_0);

    a0_0 = _mm256_fnmadd_ps(_mm256_set1_ps(b0[5]), ct5, a0_0);
    a1_0 = _mm256_fnmadd_ps(_mm256_set1_ps(b1[5]), ct5, a1_0);
    a2_0 = _mm256_fnmadd_ps(_mm256_set1_ps(b2[5]), ct5, a2_0);

    a0_0 = _mm256_fnmadd_ps(_mm256_set1_ps(b0[6]), ct6, a0_0);
    a1_0 = _mm256_fnmadd_ps(_mm256_set1_ps(b1[6]), ct6, a1_0);
    a2_0 = _mm256_fnmadd_ps(_mm256_set1_ps(b2[6]), ct6, a2_0);

    a0_0 = _mm256_fnmadd_ps(_mm256_set1_ps(b0[7]), ct7, a0_0);
    a1_0 = _mm256_fnmadd_ps(_mm256_set1_ps(b1[7]), ct7, a1_0);
    a2_0 = _mm256_fnmadd_ps(_mm256_set1_ps(b2[7]), ct7, a2_0);

    a0_0 = _mm256_fnmadd_ps(_mm256_set1_ps(b0[8]), ct8, a0_0);
    a1_0 = _mm256_fnmadd_ps(_mm256_set1_ps(b1[8]), ct8, a1_0);
    a2_0 = _mm256_fnmadd_ps(_mm256_set1_ps(b2[8]), ct8, a2_0);

    _mm256_storeu_ps(a0, a0_0);
    _mm256_storeu_ps(a1, a1_0);
    _mm256_storeu_ps(a2, a2_0);

    a0[8] -= HSum8_F32_Avx2(_mm256_mul_ps(_mm256_loadu_ps(b0), c8_07)) +
             b0[8] * c8_8;
    a1[8] -= HSum8_F32_Avx2(_mm256_mul_ps(_mm256_loadu_ps(b1), c8_07)) +
             b1[8] * c8_8;
    a2[8] -= HSum8_F32_Avx2(_mm256_mul_ps(_mm256_loadu_ps(b2), c8_07)) +
             b2[8] * c8_8;
  }
}

__attribute__((target("avx2,fma"))) inline void SubMulPretrans9x9_F64_Avx2(
    double* __restrict__ A,
    const double* __restrict__ B,
    const double* __restrict__ CT) {
  const __m256d c8_0 = _mm256_setr_pd(
      CT[0 * 16 + 8], CT[1 * 16 + 8], CT[2 * 16 + 8], CT[3 * 16 + 8]);
  const __m256d c8_4 = _mm256_setr_pd(
      CT[4 * 16 + 8], CT[5 * 16 + 8], CT[6 * 16 + 8], CT[7 * 16 + 8]);
  const double c8_8 = CT[8 * 16 + 8];

  for (int i = 0; i < 9; i += 3) {
    const double* b0 = B + (i + 0) * 9;
    const double* b1 = B + (i + 1) * 9;
    const double* b2 = B + (i + 2) * 9;
    double* a0 = A + (i + 0) * 9;
    double* a1 = A + (i + 1) * 9;
    double* a2 = A + (i + 2) * 9;

    __m256d a0_0 = _mm256_loadu_pd(a0);
    __m256d a0_4 = _mm256_loadu_pd(a0 + 4);
    __m256d a1_0 = _mm256_loadu_pd(a1);
    __m256d a1_4 = _mm256_loadu_pd(a1 + 4);
    __m256d a2_0 = _mm256_loadu_pd(a2);
    __m256d a2_4 = _mm256_loadu_pd(a2 + 4);

    for (int k = 0; k < 9; ++k) {
      const __m256d ct0 = _mm256_load_pd(CT + k * 16);
      const __m256d ct4 = _mm256_load_pd(CT + k * 16 + 4);

      const __m256d vb0 = _mm256_set1_pd(b0[k]);
      a0_0 = _mm256_fnmadd_pd(vb0, ct0, a0_0);
      a0_4 = _mm256_fnmadd_pd(vb0, ct4, a0_4);

      const __m256d vb1 = _mm256_set1_pd(b1[k]);
      a1_0 = _mm256_fnmadd_pd(vb1, ct0, a1_0);
      a1_4 = _mm256_fnmadd_pd(vb1, ct4, a1_4);

      const __m256d vb2 = _mm256_set1_pd(b2[k]);
      a2_0 = _mm256_fnmadd_pd(vb2, ct0, a2_0);
      a2_4 = _mm256_fnmadd_pd(vb2, ct4, a2_4);
    }

    _mm256_storeu_pd(a0, a0_0);
    _mm256_storeu_pd(a0 + 4, a0_4);
    _mm256_storeu_pd(a1, a1_0);
    _mm256_storeu_pd(a1 + 4, a1_4);
    _mm256_storeu_pd(a2, a2_0);
    _mm256_storeu_pd(a2 + 4, a2_4);

    a0[8] -= Dot9_F64_Avx2(b0, c8_0, c8_4, c8_8);
    a1[8] -= Dot9_F64_Avx2(b1, c8_0, c8_4, c8_8);
    a2[8] -= Dot9_F64_Avx2(b2, c8_0, c8_4, c8_8);
  }
}

__attribute__((target("avx512f"))) inline void SubMulPretrans6x6_F32_Avx512(
    float* __restrict__ A,
    const float* __restrict__ B,
    const float* __restrict__ CT) {
  const __mmask16 mask6 = 0x3Fu;
  const __m512 ct0 = _mm512_maskz_loadu_ps(mask6, CT + 0 * 8);
  const __m512 ct1 = _mm512_maskz_loadu_ps(mask6, CT + 1 * 8);
  const __m512 ct2 = _mm512_maskz_loadu_ps(mask6, CT + 2 * 8);
  const __m512 ct3 = _mm512_maskz_loadu_ps(mask6, CT + 3 * 8);
  const __m512 ct4 = _mm512_maskz_loadu_ps(mask6, CT + 4 * 8);
  const __m512 ct5 = _mm512_maskz_loadu_ps(mask6, CT + 5 * 8);

  __m512 a0 = _mm512_maskz_loadu_ps(mask6, A + 0 * 6);
  __m512 a1 = _mm512_maskz_loadu_ps(mask6, A + 1 * 6);
  __m512 a2 = _mm512_maskz_loadu_ps(mask6, A + 2 * 6);
  __m512 a3 = _mm512_maskz_loadu_ps(mask6, A + 3 * 6);
  __m512 a4 = _mm512_maskz_loadu_ps(mask6, A + 4 * 6);
  __m512 a5 = _mm512_maskz_loadu_ps(mask6, A + 5 * 6);

  a0 = _mm512_fnmadd_ps(_mm512_set1_ps(B[0 * 6 + 0]), ct0, a0);
  a1 = _mm512_fnmadd_ps(_mm512_set1_ps(B[1 * 6 + 0]), ct0, a1);
  a2 = _mm512_fnmadd_ps(_mm512_set1_ps(B[2 * 6 + 0]), ct0, a2);
  a3 = _mm512_fnmadd_ps(_mm512_set1_ps(B[3 * 6 + 0]), ct0, a3);
  a4 = _mm512_fnmadd_ps(_mm512_set1_ps(B[4 * 6 + 0]), ct0, a4);
  a5 = _mm512_fnmadd_ps(_mm512_set1_ps(B[5 * 6 + 0]), ct0, a5);

  a0 = _mm512_fnmadd_ps(_mm512_set1_ps(B[0 * 6 + 1]), ct1, a0);
  a1 = _mm512_fnmadd_ps(_mm512_set1_ps(B[1 * 6 + 1]), ct1, a1);
  a2 = _mm512_fnmadd_ps(_mm512_set1_ps(B[2 * 6 + 1]), ct1, a2);
  a3 = _mm512_fnmadd_ps(_mm512_set1_ps(B[3 * 6 + 1]), ct1, a3);
  a4 = _mm512_fnmadd_ps(_mm512_set1_ps(B[4 * 6 + 1]), ct1, a4);
  a5 = _mm512_fnmadd_ps(_mm512_set1_ps(B[5 * 6 + 1]), ct1, a5);

  a0 = _mm512_fnmadd_ps(_mm512_set1_ps(B[0 * 6 + 2]), ct2, a0);
  a1 = _mm512_fnmadd_ps(_mm512_set1_ps(B[1 * 6 + 2]), ct2, a1);
  a2 = _mm512_fnmadd_ps(_mm512_set1_ps(B[2 * 6 + 2]), ct2, a2);
  a3 = _mm512_fnmadd_ps(_mm512_set1_ps(B[3 * 6 + 2]), ct2, a3);
  a4 = _mm512_fnmadd_ps(_mm512_set1_ps(B[4 * 6 + 2]), ct2, a4);
  a5 = _mm512_fnmadd_ps(_mm512_set1_ps(B[5 * 6 + 2]), ct2, a5);

  a0 = _mm512_fnmadd_ps(_mm512_set1_ps(B[0 * 6 + 3]), ct3, a0);
  a1 = _mm512_fnmadd_ps(_mm512_set1_ps(B[1 * 6 + 3]), ct3, a1);
  a2 = _mm512_fnmadd_ps(_mm512_set1_ps(B[2 * 6 + 3]), ct3, a2);
  a3 = _mm512_fnmadd_ps(_mm512_set1_ps(B[3 * 6 + 3]), ct3, a3);
  a4 = _mm512_fnmadd_ps(_mm512_set1_ps(B[4 * 6 + 3]), ct3, a4);
  a5 = _mm512_fnmadd_ps(_mm512_set1_ps(B[5 * 6 + 3]), ct3, a5);

  a0 = _mm512_fnmadd_ps(_mm512_set1_ps(B[0 * 6 + 4]), ct4, a0);
  a1 = _mm512_fnmadd_ps(_mm512_set1_ps(B[1 * 6 + 4]), ct4, a1);
  a2 = _mm512_fnmadd_ps(_mm512_set1_ps(B[2 * 6 + 4]), ct4, a2);
  a3 = _mm512_fnmadd_ps(_mm512_set1_ps(B[3 * 6 + 4]), ct4, a3);
  a4 = _mm512_fnmadd_ps(_mm512_set1_ps(B[4 * 6 + 4]), ct4, a4);
  a5 = _mm512_fnmadd_ps(_mm512_set1_ps(B[5 * 6 + 4]), ct4, a5);

  a0 = _mm512_fnmadd_ps(_mm512_set1_ps(B[0 * 6 + 5]), ct5, a0);
  a1 = _mm512_fnmadd_ps(_mm512_set1_ps(B[1 * 6 + 5]), ct5, a1);
  a2 = _mm512_fnmadd_ps(_mm512_set1_ps(B[2 * 6 + 5]), ct5, a2);
  a3 = _mm512_fnmadd_ps(_mm512_set1_ps(B[3 * 6 + 5]), ct5, a3);
  a4 = _mm512_fnmadd_ps(_mm512_set1_ps(B[4 * 6 + 5]), ct5, a4);
  a5 = _mm512_fnmadd_ps(_mm512_set1_ps(B[5 * 6 + 5]), ct5, a5);

  _mm512_mask_storeu_ps(A + 0 * 6, mask6, a0);
  _mm512_mask_storeu_ps(A + 1 * 6, mask6, a1);
  _mm512_mask_storeu_ps(A + 2 * 6, mask6, a2);
  _mm512_mask_storeu_ps(A + 3 * 6, mask6, a3);
  _mm512_mask_storeu_ps(A + 4 * 6, mask6, a4);
  _mm512_mask_storeu_ps(A + 5 * 6, mask6, a5);
}

__attribute__((target("avx512f"))) inline void SubMulPretrans6x6_F64_Avx512(
    double* __restrict__ A,
    const double* __restrict__ B,
    const double* __restrict__ CT) {
  const __mmask8 mask6 = 0x3Fu;
  const __m512d ct0 = _mm512_load_pd(CT + 0 * 8);
  const __m512d ct1 = _mm512_load_pd(CT + 1 * 8);
  const __m512d ct2 = _mm512_load_pd(CT + 2 * 8);
  const __m512d ct3 = _mm512_load_pd(CT + 3 * 8);
  const __m512d ct4 = _mm512_load_pd(CT + 4 * 8);
  const __m512d ct5 = _mm512_load_pd(CT + 5 * 8);

  __m512d a0 = _mm512_maskz_loadu_pd(mask6, A + 0 * 6);
  __m512d a1 = _mm512_maskz_loadu_pd(mask6, A + 1 * 6);
  __m512d a2 = _mm512_maskz_loadu_pd(mask6, A + 2 * 6);
  __m512d a3 = _mm512_maskz_loadu_pd(mask6, A + 3 * 6);
  __m512d a4 = _mm512_maskz_loadu_pd(mask6, A + 4 * 6);
  __m512d a5 = _mm512_maskz_loadu_pd(mask6, A + 5 * 6);

  a0 = _mm512_fnmadd_pd(_mm512_set1_pd(B[0 * 6 + 0]), ct0, a0);
  a1 = _mm512_fnmadd_pd(_mm512_set1_pd(B[1 * 6 + 0]), ct0, a1);
  a2 = _mm512_fnmadd_pd(_mm512_set1_pd(B[2 * 6 + 0]), ct0, a2);
  a3 = _mm512_fnmadd_pd(_mm512_set1_pd(B[3 * 6 + 0]), ct0, a3);
  a4 = _mm512_fnmadd_pd(_mm512_set1_pd(B[4 * 6 + 0]), ct0, a4);
  a5 = _mm512_fnmadd_pd(_mm512_set1_pd(B[5 * 6 + 0]), ct0, a5);

  a0 = _mm512_fnmadd_pd(_mm512_set1_pd(B[0 * 6 + 1]), ct1, a0);
  a1 = _mm512_fnmadd_pd(_mm512_set1_pd(B[1 * 6 + 1]), ct1, a1);
  a2 = _mm512_fnmadd_pd(_mm512_set1_pd(B[2 * 6 + 1]), ct1, a2);
  a3 = _mm512_fnmadd_pd(_mm512_set1_pd(B[3 * 6 + 1]), ct1, a3);
  a4 = _mm512_fnmadd_pd(_mm512_set1_pd(B[4 * 6 + 1]), ct1, a4);
  a5 = _mm512_fnmadd_pd(_mm512_set1_pd(B[5 * 6 + 1]), ct1, a5);

  a0 = _mm512_fnmadd_pd(_mm512_set1_pd(B[0 * 6 + 2]), ct2, a0);
  a1 = _mm512_fnmadd_pd(_mm512_set1_pd(B[1 * 6 + 2]), ct2, a1);
  a2 = _mm512_fnmadd_pd(_mm512_set1_pd(B[2 * 6 + 2]), ct2, a2);
  a3 = _mm512_fnmadd_pd(_mm512_set1_pd(B[3 * 6 + 2]), ct2, a3);
  a4 = _mm512_fnmadd_pd(_mm512_set1_pd(B[4 * 6 + 2]), ct2, a4);
  a5 = _mm512_fnmadd_pd(_mm512_set1_pd(B[5 * 6 + 2]), ct2, a5);

  a0 = _mm512_fnmadd_pd(_mm512_set1_pd(B[0 * 6 + 3]), ct3, a0);
  a1 = _mm512_fnmadd_pd(_mm512_set1_pd(B[1 * 6 + 3]), ct3, a1);
  a2 = _mm512_fnmadd_pd(_mm512_set1_pd(B[2 * 6 + 3]), ct3, a2);
  a3 = _mm512_fnmadd_pd(_mm512_set1_pd(B[3 * 6 + 3]), ct3, a3);
  a4 = _mm512_fnmadd_pd(_mm512_set1_pd(B[4 * 6 + 3]), ct3, a4);
  a5 = _mm512_fnmadd_pd(_mm512_set1_pd(B[5 * 6 + 3]), ct3, a5);

  a0 = _mm512_fnmadd_pd(_mm512_set1_pd(B[0 * 6 + 4]), ct4, a0);
  a1 = _mm512_fnmadd_pd(_mm512_set1_pd(B[1 * 6 + 4]), ct4, a1);
  a2 = _mm512_fnmadd_pd(_mm512_set1_pd(B[2 * 6 + 4]), ct4, a2);
  a3 = _mm512_fnmadd_pd(_mm512_set1_pd(B[3 * 6 + 4]), ct4, a3);
  a4 = _mm512_fnmadd_pd(_mm512_set1_pd(B[4 * 6 + 4]), ct4, a4);
  a5 = _mm512_fnmadd_pd(_mm512_set1_pd(B[5 * 6 + 4]), ct4, a5);

  a0 = _mm512_fnmadd_pd(_mm512_set1_pd(B[0 * 6 + 5]), ct5, a0);
  a1 = _mm512_fnmadd_pd(_mm512_set1_pd(B[1 * 6 + 5]), ct5, a1);
  a2 = _mm512_fnmadd_pd(_mm512_set1_pd(B[2 * 6 + 5]), ct5, a2);
  a3 = _mm512_fnmadd_pd(_mm512_set1_pd(B[3 * 6 + 5]), ct5, a3);
  a4 = _mm512_fnmadd_pd(_mm512_set1_pd(B[4 * 6 + 5]), ct5, a4);
  a5 = _mm512_fnmadd_pd(_mm512_set1_pd(B[5 * 6 + 5]), ct5, a5);

  _mm512_mask_storeu_pd(A + 0 * 6, mask6, a0);
  _mm512_mask_storeu_pd(A + 1 * 6, mask6, a1);
  _mm512_mask_storeu_pd(A + 2 * 6, mask6, a2);
  _mm512_mask_storeu_pd(A + 3 * 6, mask6, a3);
  _mm512_mask_storeu_pd(A + 4 * 6, mask6, a4);
  _mm512_mask_storeu_pd(A + 5 * 6, mask6, a5);
}

__attribute__((target("avx512f"))) inline void SubMulPretrans9x9_F32_Avx512(
    float* __restrict__ A,
    const float* __restrict__ B,
    const float* __restrict__ CT) {
  const __mmask16 mask9 = 0x1FFu;
  __m512 ct[9];
  for (int k = 0; k < 9; ++k) ct[k] = _mm512_load_ps(CT + k * 16);

  for (int i = 0; i < 9; i += 3) {
    const float* b0 = B + (i + 0) * 9;
    const float* b1 = B + (i + 1) * 9;
    const float* b2 = B + (i + 2) * 9;
    float* a0_p = A + (i + 0) * 9;
    float* a1_p = A + (i + 1) * 9;
    float* a2_p = A + (i + 2) * 9;

    __m512 a0 = _mm512_maskz_loadu_ps(mask9, a0_p);
    __m512 a1 = _mm512_maskz_loadu_ps(mask9, a1_p);
    __m512 a2 = _mm512_maskz_loadu_ps(mask9, a2_p);

    for (int k = 0; k < 9; ++k) {
      a0 = _mm512_fnmadd_ps(_mm512_set1_ps(b0[k]), ct[k], a0);
      a1 = _mm512_fnmadd_ps(_mm512_set1_ps(b1[k]), ct[k], a1);
      a2 = _mm512_fnmadd_ps(_mm512_set1_ps(b2[k]), ct[k], a2);
    }

    _mm512_mask_storeu_ps(a0_p, mask9, a0);
    _mm512_mask_storeu_ps(a1_p, mask9, a1);
    _mm512_mask_storeu_ps(a2_p, mask9, a2);
  }
}

__attribute__((target("avx512f"))) inline void SubMulPretrans9x9_F64_Avx512(
    double* __restrict__ A,
    const double* __restrict__ B,
    const double* __restrict__ CT) {
  __m512d ct0[9];
  double ct8[9];
  for (int k = 0; k < 9; ++k) {
    ct0[k] = _mm512_load_pd(CT + k * 16);
    ct8[k] = CT[k * 16 + 8];
  }

  for (int i = 0; i < 9; i += 3) {
    const double* b0 = B + (i + 0) * 9;
    const double* b1 = B + (i + 1) * 9;
    const double* b2 = B + (i + 2) * 9;
    double* a0_p = A + (i + 0) * 9;
    double* a1_p = A + (i + 1) * 9;
    double* a2_p = A + (i + 2) * 9;

    __m512d a0 = _mm512_loadu_pd(a0_p);
    double a0_8 = a0_p[8];
    __m512d a1 = _mm512_loadu_pd(a1_p);
    double a1_8 = a1_p[8];
    __m512d a2 = _mm512_loadu_pd(a2_p);
    double a2_8 = a2_p[8];

    for (int k = 0; k < 9; ++k) {
      const double b0k = b0[k];
      a0 = _mm512_fnmadd_pd(_mm512_set1_pd(b0k), ct0[k], a0);
      a0_8 -= b0k * ct8[k];

      const double b1k = b1[k];
      a1 = _mm512_fnmadd_pd(_mm512_set1_pd(b1k), ct0[k], a1);
      a1_8 -= b1k * ct8[k];

      const double b2k = b2[k];
      a2 = _mm512_fnmadd_pd(_mm512_set1_pd(b2k), ct0[k], a2);
      a2_8 -= b2k * ct8[k];
    }

    _mm512_storeu_pd(a0_p, a0);
    a0_p[8] = a0_8;
    _mm512_storeu_pd(a1_p, a1);
    a1_p[8] = a1_8;
    _mm512_storeu_pd(a2_p, a2);
    a2_p[8] = a2_8;
  }
}

template <typename Scalar>
__attribute__((target("avx2,fma"))) inline void TrsmStore4_Avx2(
    Scalar* r0, Scalar* r1, Scalar* r2, Scalar* r3, int c, __m256d s) {
  if constexpr (std::is_same_v<Scalar, double>) {
    const __m128d lo = _mm256_castpd256_pd128(s);
    const __m128d hi = _mm256_extractf128_pd(s, 1);
    _mm_storel_pd(r0 + c, lo);
    _mm_storeh_pd(r1 + c, lo);
    _mm_storel_pd(r2 + c, hi);
    _mm_storeh_pd(r3 + c, hi);
  } else {
    const __m128 f4 = _mm256_cvtpd_ps(s);
    _mm_store_ss(r0 + c, f4);
    _mm_store_ss(r1 + c, _mm_shuffle_ps(f4, f4, 0x55));
    _mm_store_ss(r2 + c, _mm_shuffle_ps(f4, f4, 0xAA));
    _mm_store_ss(r3 + c, _mm_shuffle_ps(f4, f4, 0xFF));
  }
}

template <typename Scalar>
__attribute__((target("avx2,fma"))) inline void TrsmStore2_Avx2(
    Scalar* r0, Scalar* r1, int c, __m128d s) {
  if constexpr (std::is_same_v<Scalar, double>) {
    _mm_storel_pd(r0 + c, s);
    _mm_storeh_pd(r1 + c, s);
  } else {
    const __m128 f2 = _mm_cvtpd_ps(s);
    _mm_store_ss(r0 + c, f2);
    _mm_store_ss(r1 + c, _mm_shuffle_ps(f2, f2, 0x55));
  }
}

template <typename Scalar, int B>
__attribute__((target("avx2,fma"))) inline void TrsmRightLowerT_Avx2(
    Scalar* __restrict__ X,
    const double* __restrict__ L_d,
    const double* __restrict__ inv_diag) {
  if constexpr (B == 6) {
    Scalar* r0 = X + 0 * 6;
    Scalar* r1 = X + 1 * 6;
    Scalar* r2 = X + 2 * 6;
    Scalar* r3 = X + 3 * 6;
    Scalar* r4 = X + 4 * 6;
    Scalar* r5 = X + 5 * 6;
    __m256d col4[6];
    __m128d col2[6];
    for (int c = 0; c < 6; ++c) {
      __m256d s4 = _mm256_set_pd(static_cast<double>(r3[c]),
                                 static_cast<double>(r2[c]),
                                 static_cast<double>(r1[c]),
                                 static_cast<double>(r0[c]));
      __m128d s2 = _mm_set_pd(static_cast<double>(r5[c]),
                              static_cast<double>(r4[c]));
      const double* lc = L_d + c * 6;
      for (int p = 0; p < c; ++p) {
        const __m256d vl = _mm256_set1_pd(lc[p]);
        s4 = _mm256_fnmadd_pd(col4[p], vl, s4);
        s2 = _mm_fnmadd_pd(col2[p], _mm256_castpd256_pd128(vl), s2);
      }
      const __m256d vinv = _mm256_set1_pd(inv_diag[c]);
      s4 = _mm256_mul_pd(s4, vinv);
      s2 = _mm_mul_pd(s2, _mm256_castpd256_pd128(vinv));
      col4[c] = s4;
      col2[c] = s2;
      TrsmStore4_Avx2(r0, r1, r2, r3, c, s4);
      TrsmStore2_Avx2(r4, r5, c, s2);
    }
    return;
  }

  int r = 0;
  for (; r + 3 < B; r += 4) {
    Scalar* r0 = X + (r + 0) * B;
    Scalar* r1 = X + (r + 1) * B;
    Scalar* r2 = X + (r + 2) * B;
    Scalar* r3 = X + (r + 3) * B;
    __m256d col4[B];
    for (int c = 0; c < B; ++c) {
      __m256d s = _mm256_set_pd(static_cast<double>(r3[c]),
                                static_cast<double>(r2[c]),
                                static_cast<double>(r1[c]),
                                static_cast<double>(r0[c]));
      const double* lc = L_d + c * B;
      for (int p = 0; p < c; ++p) {
        s = _mm256_fnmadd_pd(col4[p], _mm256_set1_pd(lc[p]), s);
      }
      s = _mm256_mul_pd(s, _mm256_set1_pd(inv_diag[c]));
      col4[c] = s;
      TrsmStore4_Avx2(r0, r1, r2, r3, c, s);
    }
  }
  for (; r + 1 < B; r += 2) {
    Scalar* r0 = X + (r + 0) * B;
    Scalar* r1 = X + (r + 1) * B;
    __m128d col2[B];
    for (int c = 0; c < B; ++c) {
      __m128d s = _mm_set_pd(static_cast<double>(r1[c]),
                             static_cast<double>(r0[c]));
      const double* lc = L_d + c * B;
      for (int p = 0; p < c; ++p) {
        s = _mm_fnmadd_pd(col2[p], _mm_set1_pd(lc[p]), s);
      }
      s = _mm_mul_pd(s, _mm_set1_pd(inv_diag[c]));
      col2[c] = s;
      TrsmStore2_Avx2(r0, r1, c, s);
    }
  }
  if constexpr ((B & 1) != 0) {
    Scalar* row = X + (B - 1) * B;
    double col1[B];
    for (int c = 0; c < B; ++c) {
      double sum = static_cast<double>(row[c]);
      const double* lc = L_d + c * B;
      for (int p = 0; p < c; ++p) {
        sum -= col1[p] * lc[p];
      }
      sum *= inv_diag[c];
      col1[c] = sum;
      row[c] = static_cast<Scalar>(sum);
    }
  }
}

template <typename Scalar, int B>
__attribute__((target("avx2,fma"))) inline void TrsmRightLowerT_Avx2Range(
    Scalar* __restrict__ values,
    const int idx_begin,
    const int idx_end,
    const double* __restrict__ L_d,
    const double* __restrict__ inv_diag) {
  constexpr size_t kBlockElems = static_cast<size_t>(B) * B;
  for (int idx = idx_begin; idx < idx_end; ++idx) {
    TrsmRightLowerT_Avx2<Scalar, B>(values + static_cast<size_t>(idx) * kBlockElems,
                                    L_d, inv_diag);
  }
}

template <typename Scalar, int B, bool kCheckSkip>
__attribute__((target("avx2,fma"))) inline void UpdateContributorRange_Avx2(
    Scalar* dst_base,
    const Scalar* src_base,
    const Scalar* __restrict__ CT,
    const int* __restrict__ row_idx,
    const int* __restrict__ row_to_slot,
    const int pos_start,
    const int pos_end) {
  constexpr size_t kBlockElems = static_cast<size_t>(B) * B;
  for (int idx = pos_start; idx < pos_end; ++idx) {
    const int dst_slot = row_to_slot[row_idx[idx]];
    if constexpr (kCheckSkip) {
      if (dst_slot < 0) continue;
    }
    Scalar* dst = dst_base + static_cast<size_t>(dst_slot) * kBlockElems;
    const Scalar* src = src_base + static_cast<size_t>(idx) * kBlockElems;
    if constexpr (B == 6 && std::is_same_v<Scalar, float>) {
      SubMulPretrans6x6_F32_Avx2(dst, src, CT);
    } else if constexpr (B == 6 && std::is_same_v<Scalar, double>) {
      SubMulPretrans6x6_F64_Avx2(dst, src, CT);
    } else if constexpr (B == 9 && std::is_same_v<Scalar, float>) {
      SubMulPretrans9x9_F32_Avx2(dst, src, CT);
    } else if constexpr (B == 9 && std::is_same_v<Scalar, double>) {
      SubMulPretrans9x9_F64_Avx2(dst, src, CT);
    }
  }
}

template <typename Scalar, int B, bool kCheckSkip>
__attribute__((target("avx512f"))) inline void UpdateContributorRange_Avx512(
    Scalar* dst_base,
    const Scalar* src_base,
    const Scalar* __restrict__ CT,
    const int* __restrict__ row_idx,
    const int* __restrict__ row_to_slot,
    const int pos_start,
    const int pos_end) {
  constexpr size_t kBlockElems = static_cast<size_t>(B) * B;
  for (int idx = pos_start; idx < pos_end; ++idx) {
    const int dst_slot = row_to_slot[row_idx[idx]];
    if constexpr (kCheckSkip) {
      if (dst_slot < 0) continue;
    }
    Scalar* dst = dst_base + static_cast<size_t>(dst_slot) * kBlockElems;
    const Scalar* src = src_base + static_cast<size_t>(idx) * kBlockElems;
    if constexpr (B == 6 && std::is_same_v<Scalar, float>) {
      SubMulPretrans6x6_F32_Avx512(dst, src, CT);
    } else if constexpr (B == 6 && std::is_same_v<Scalar, double>) {
      SubMulPretrans6x6_F64_Avx512(dst, src, CT);
    } else if constexpr (B == 9 && std::is_same_v<Scalar, float>) {
      SubMulPretrans9x9_F32_Avx512(dst, src, CT);
    } else if constexpr (B == 9 && std::is_same_v<Scalar, double>) {
      SubMulPretrans9x9_F64_Avx512(dst, src, CT);
    }
  }
}
#endif

#if THEIA_BSC_ARM64_NEON
inline void SubMulPretrans6x6_F32_Neon(float* __restrict__ A,
                                       const float* __restrict__ B,
                                       const float* __restrict__ CT) {
  float32x4_t ct0[6];
  float32x2_t ct4[6];
  for (int k = 0; k < 6; ++k) {
    ct0[k] = vld1q_f32(CT + k * 8);
    ct4[k] = vld1_f32(CT + k * 8 + 4);
  }
  for (int i = 0; i < 6; i += 3) {
    const float* b0 = B + (i + 0) * 6;
    const float* b1 = B + (i + 1) * 6;
    const float* b2 = B + (i + 2) * 6;
    float* a0_p = A + (i + 0) * 6;
    float* a1_p = A + (i + 1) * 6;
    float* a2_p = A + (i + 2) * 6;
    float32x4_t a0_0 = vld1q_f32(a0_p);
    float32x2_t a0_4 = vld1_f32(a0_p + 4);
    float32x4_t a1_0 = vld1q_f32(a1_p);
    float32x2_t a1_4 = vld1_f32(a1_p + 4);
    float32x4_t a2_0 = vld1q_f32(a2_p);
    float32x2_t a2_4 = vld1_f32(a2_p + 4);
    for (int k = 0; k < 6; ++k) {
      const float b0k = b0[k];
      a0_0 = vfmsq_n_f32(a0_0, ct0[k], b0k);
      a0_4 = vfms_n_f32(a0_4, ct4[k], b0k);
      const float b1k = b1[k];
      a1_0 = vfmsq_n_f32(a1_0, ct0[k], b1k);
      a1_4 = vfms_n_f32(a1_4, ct4[k], b1k);
      const float b2k = b2[k];
      a2_0 = vfmsq_n_f32(a2_0, ct0[k], b2k);
      a2_4 = vfms_n_f32(a2_4, ct4[k], b2k);
    }
    vst1q_f32(a0_p, a0_0);
    vst1_f32(a0_p + 4, a0_4);
    vst1q_f32(a1_p, a1_0);
    vst1_f32(a1_p + 4, a1_4);
    vst1q_f32(a2_p, a2_0);
    vst1_f32(a2_p + 4, a2_4);
  }
}

inline void SubMulPretrans6x6_F64_Neon(double* __restrict__ A,
                                       const double* __restrict__ B,
                                       const double* __restrict__ CT) {
  float64x2_t ct0[6], ct2[6], ct4[6];
  for (int k = 0; k < 6; ++k) {
    ct0[k] = vld1q_f64(CT + k * 8);
    ct2[k] = vld1q_f64(CT + k * 8 + 2);
    ct4[k] = vld1q_f64(CT + k * 8 + 4);
  }
  for (int i = 0; i < 6; i += 2) {
    const double* b0 = B + (i + 0) * 6;
    const double* b1 = B + (i + 1) * 6;
    double* a0_p = A + (i + 0) * 6;
    double* a1_p = A + (i + 1) * 6;
    float64x2_t a0_0 = vld1q_f64(a0_p);
    float64x2_t a0_2 = vld1q_f64(a0_p + 2);
    float64x2_t a0_4 = vld1q_f64(a0_p + 4);
    float64x2_t a1_0 = vld1q_f64(a1_p);
    float64x2_t a1_2 = vld1q_f64(a1_p + 2);
    float64x2_t a1_4 = vld1q_f64(a1_p + 4);
    for (int k = 0; k < 6; ++k) {
      const double b0k = b0[k];
      a0_0 = vfmsq_n_f64(a0_0, ct0[k], b0k);
      a0_2 = vfmsq_n_f64(a0_2, ct2[k], b0k);
      a0_4 = vfmsq_n_f64(a0_4, ct4[k], b0k);
      const double b1k = b1[k];
      a1_0 = vfmsq_n_f64(a1_0, ct0[k], b1k);
      a1_2 = vfmsq_n_f64(a1_2, ct2[k], b1k);
      a1_4 = vfmsq_n_f64(a1_4, ct4[k], b1k);
    }
    vst1q_f64(a0_p, a0_0);
    vst1q_f64(a0_p + 2, a0_2);
    vst1q_f64(a0_p + 4, a0_4);
    vst1q_f64(a1_p, a1_0);
    vst1q_f64(a1_p + 2, a1_2);
    vst1q_f64(a1_p + 4, a1_4);
  }
}

inline void SubMulPretrans9x9_F32_Neon(float* __restrict__ A,
                                       const float* __restrict__ B,
                                       const float* __restrict__ CT) {
  float32x4_t ct0[9], ct4[9];
  for (int k = 0; k < 9; ++k) {
    ct0[k] = vld1q_f32(CT + k * 16);
    ct4[k] = vld1q_f32(CT + k * 16 + 4);
  }
  for (int i = 0; i < 9; i += 3) {
    const float* b0 = B + (i + 0) * 9;
    const float* b1 = B + (i + 1) * 9;
    const float* b2 = B + (i + 2) * 9;
    float* a0_p = A + (i + 0) * 9;
    float* a1_p = A + (i + 1) * 9;
    float* a2_p = A + (i + 2) * 9;
    float32x4_t a0_0 = vld1q_f32(a0_p);
    float32x4_t a0_4 = vld1q_f32(a0_p + 4);
    float a0_8 = a0_p[8];
    float32x4_t a1_0 = vld1q_f32(a1_p);
    float32x4_t a1_4 = vld1q_f32(a1_p + 4);
    float a1_8 = a1_p[8];
    float32x4_t a2_0 = vld1q_f32(a2_p);
    float32x4_t a2_4 = vld1q_f32(a2_p + 4);
    float a2_8 = a2_p[8];
    for (int k = 0; k < 9; ++k) {
      const float ct8 = CT[k * 16 + 8];
      const float b0k = b0[k];
      a0_0 = vfmsq_n_f32(a0_0, ct0[k], b0k);
      a0_4 = vfmsq_n_f32(a0_4, ct4[k], b0k);
      a0_8 -= b0k * ct8;
      const float b1k = b1[k];
      a1_0 = vfmsq_n_f32(a1_0, ct0[k], b1k);
      a1_4 = vfmsq_n_f32(a1_4, ct4[k], b1k);
      a1_8 -= b1k * ct8;
      const float b2k = b2[k];
      a2_0 = vfmsq_n_f32(a2_0, ct0[k], b2k);
      a2_4 = vfmsq_n_f32(a2_4, ct4[k], b2k);
      a2_8 -= b2k * ct8;
    }
    vst1q_f32(a0_p, a0_0);
    vst1q_f32(a0_p + 4, a0_4);
    a0_p[8] = a0_8;
    vst1q_f32(a1_p, a1_0);
    vst1q_f32(a1_p + 4, a1_4);
    a1_p[8] = a1_8;
    vst1q_f32(a2_p, a2_0);
    vst1q_f32(a2_p + 4, a2_4);
    a2_p[8] = a2_8;
  }
}

inline void SubMulPretrans9x9_F64_Neon(double* __restrict__ A,
                                       const double* __restrict__ B,
                                       const double* __restrict__ CT) {
  for (int i = 0; i < 9; i += 3) {
    const double* b0 = B + (i + 0) * 9;
    const double* b1 = B + (i + 1) * 9;
    const double* b2 = B + (i + 2) * 9;
    double* a0_p = A + (i + 0) * 9;
    double* a1_p = A + (i + 1) * 9;
    double* a2_p = A + (i + 2) * 9;
    float64x2_t a0_0 = vld1q_f64(a0_p), a0_2 = vld1q_f64(a0_p + 2);
    float64x2_t a0_4 = vld1q_f64(a0_p + 4), a0_6 = vld1q_f64(a0_p + 6);
    double a0_8 = a0_p[8];
    float64x2_t a1_0 = vld1q_f64(a1_p), a1_2 = vld1q_f64(a1_p + 2);
    float64x2_t a1_4 = vld1q_f64(a1_p + 4), a1_6 = vld1q_f64(a1_p + 6);
    double a1_8 = a1_p[8];
    float64x2_t a2_0 = vld1q_f64(a2_p), a2_2 = vld1q_f64(a2_p + 2);
    float64x2_t a2_4 = vld1q_f64(a2_p + 4), a2_6 = vld1q_f64(a2_p + 6);
    double a2_8 = a2_p[8];
    for (int k = 0; k < 9; ++k) {
      const double* ctk = CT + k * 16;
      const float64x2_t c0 = vld1q_f64(ctk);
      const float64x2_t c2 = vld1q_f64(ctk + 2);
      const float64x2_t c4 = vld1q_f64(ctk + 4);
      const float64x2_t c6 = vld1q_f64(ctk + 6);
      const double c8 = ctk[8];

      const double b0k = b0[k];
      a0_0 = vfmsq_n_f64(a0_0, c0, b0k);
      a0_2 = vfmsq_n_f64(a0_2, c2, b0k);
      a0_4 = vfmsq_n_f64(a0_4, c4, b0k);
      a0_6 = vfmsq_n_f64(a0_6, c6, b0k);
      a0_8 -= b0k * c8;

      const double b1k = b1[k];
      a1_0 = vfmsq_n_f64(a1_0, c0, b1k);
      a1_2 = vfmsq_n_f64(a1_2, c2, b1k);
      a1_4 = vfmsq_n_f64(a1_4, c4, b1k);
      a1_6 = vfmsq_n_f64(a1_6, c6, b1k);
      a1_8 -= b1k * c8;

      const double b2k = b2[k];
      a2_0 = vfmsq_n_f64(a2_0, c0, b2k);
      a2_2 = vfmsq_n_f64(a2_2, c2, b2k);
      a2_4 = vfmsq_n_f64(a2_4, c4, b2k);
      a2_6 = vfmsq_n_f64(a2_6, c6, b2k);
      a2_8 -= b2k * c8;
    }
    vst1q_f64(a0_p, a0_0);
    vst1q_f64(a0_p + 2, a0_2);
    vst1q_f64(a0_p + 4, a0_4);
    vst1q_f64(a0_p + 6, a0_6);
    a0_p[8] = a0_8;
    vst1q_f64(a1_p, a1_0);
    vst1q_f64(a1_p + 2, a1_2);
    vst1q_f64(a1_p + 4, a1_4);
    vst1q_f64(a1_p + 6, a1_6);
    a1_p[8] = a1_8;
    vst1q_f64(a2_p, a2_0);
    vst1q_f64(a2_p + 2, a2_2);
    vst1q_f64(a2_p + 4, a2_4);
    vst1q_f64(a2_p + 6, a2_6);
    a2_p[8] = a2_8;
  }
}

// Generic ARM64 NEON FMA A -= B * CT for arbitrary fixed block sizes B
// (e.g., B = 7, 8, 10, 11, 12 used by variable-intrinsics BA), where CT = C^T
// has row stride PretransposeStride<B>().
template <int B>
inline void SubMulPretransGeneral_F32_Neon(float* __restrict__ A,
                                           const float* __restrict__ Bmat,
                                           const float* __restrict__ CT) {
  constexpr int S = PretransposeStride<B>();
  constexpr int kVec4 = B / 4;
  constexpr int kRem = B % 4;
  for (int i = 0; i < B; ++i) {
    const float* bi = Bmat + i * B;
    float* ai = A + i * B;
    float32x4_t acc[kVec4 > 0 ? kVec4 : 1];
    for (int v = 0; v < kVec4; ++v) acc[v] = vld1q_f32(ai + v * 4);
    float32x2_t acc2 = vdup_n_f32(0.0f);
    if constexpr (kRem >= 2) acc2 = vld1_f32(ai + kVec4 * 4);
    float acc1 = 0.0f;
    if constexpr (kRem == 1 || kRem == 3) acc1 = ai[B - 1];
    for (int k = 0; k < B; ++k) {
      const float* ctk = CT + k * S;
      const float bik = bi[k];
      for (int v = 0; v < kVec4; ++v) {
        acc[v] = vfmsq_n_f32(acc[v], vld1q_f32(ctk + v * 4), bik);
      }
      if constexpr (kRem >= 2) {
        acc2 = vfms_n_f32(acc2, vld1_f32(ctk + kVec4 * 4), bik);
      }
      if constexpr (kRem == 1 || kRem == 3) {
        acc1 -= bik * ctk[B - 1];
      }
    }
    for (int v = 0; v < kVec4; ++v) vst1q_f32(ai + v * 4, acc[v]);
    if constexpr (kRem >= 2) vst1_f32(ai + kVec4 * 4, acc2);
    if constexpr (kRem == 1 || kRem == 3) ai[B - 1] = acc1;
  }
}

template <int B>
inline void SubMulPretransGeneral_F64_Neon(double* __restrict__ A,
                                           const double* __restrict__ Bmat,
                                           const double* __restrict__ CT) {
  constexpr int S = PretransposeStride<B>();
  constexpr int kVec2 = B / 2;
  constexpr int kRem = B % 2;
  for (int i = 0; i < B; ++i) {
    const double* bi = Bmat + i * B;
    double* ai = A + i * B;
    float64x2_t acc[kVec2 > 0 ? kVec2 : 1];
    for (int v = 0; v < kVec2; ++v) acc[v] = vld1q_f64(ai + v * 2);
    double acc1 = 0.0;
    if constexpr (kRem == 1) acc1 = ai[B - 1];
    for (int k = 0; k < B; ++k) {
      const double* ctk = CT + k * S;
      const double bik = bi[k];
      for (int v = 0; v < kVec2; ++v) {
        acc[v] = vfmsq_n_f64(acc[v], vld1q_f64(ctk + v * 2), bik);
      }
      if constexpr (kRem == 1) {
        acc1 -= bik * ctk[B - 1];
      }
    }
    for (int v = 0; v < kVec2; ++v) vst1q_f64(ai + v * 2, acc[v]);
    if constexpr (kRem == 1) ai[B - 1] = acc1;
  }
}

// ARM64 NEON right-looking lower-triangular TRSM: solve X * L^T = X in-place
// in double precision (processing 2 rows of X at a time via float64x2_t FMA).
template <typename Scalar, int B>
inline void TrsmRightLowerT_Neon(Scalar* __restrict__ X,
                                 const double* __restrict__ L_d,
                                 const double* __restrict__ inv_diag) {
  int r = 0;
  for (; r + 1 < B; r += 2) {
    Scalar* row0 = X + r * B;
    Scalar* row1 = X + (r + 1) * B;
    float64x2_t col_pair[B];
    for (int c = 0; c < B; ++c) {
      const double init[2] = {static_cast<double>(row0[c]),
                              static_cast<double>(row1[c])};
      float64x2_t s = vld1q_f64(init);
      const double* lc = L_d + c * B;
      for (int p = 0; p < c; ++p) {
        s = vfmsq_n_f64(s, col_pair[p], lc[p]);
      }
      s = vmulq_n_f64(s, inv_diag[c]);
      col_pair[c] = s;
      double out[2];
      vst1q_f64(out, s);
      row0[c] = static_cast<Scalar>(out[0]);
      row1[c] = static_cast<Scalar>(out[1]);
    }
  }
  if constexpr ((B & 1) != 0) {
    Scalar* row = X + (B - 1) * B;
    for (int c = 0; c < B; ++c) {
      double sum = static_cast<double>(row[c]);
      const double* lc = L_d + c * B;
      for (int p = 0; p < c; ++p) {
        sum -= static_cast<double>(row[p]) * lc[p];
      }
      row[c] = static_cast<Scalar>(sum * inv_diag[c]);
    }
  }
}

// ARM64 NEON y -= M * x (M is B x B row-major Scalar, x and y are double[B]).
template <typename Scalar, int B>
inline void SubMatVec_Neon(double* __restrict__ y,
                           const Scalar* __restrict__ M,
                           const double* __restrict__ x) {
  constexpr int kVec2 = B / 2;
  constexpr int kRem = B % 2;
  float64x2_t xv[kVec2 > 0 ? kVec2 : 1];
  for (int v = 0; v < kVec2; ++v) xv[v] = vld1q_f64(x + v * 2);
  for (int r = 0; r < B; ++r) {
    const Scalar* mr = M + r * B;
    float64x2_t acc = vdupq_n_f64(0.0);
    for (int v = 0; v < kVec2; ++v) {
      float64x2_t mv;
      if constexpr (std::is_same_v<Scalar, double>) {
        mv = vld1q_f64(mr + v * 2);
      } else {
        mv = vcvt_f64_f32(vld1_f32(mr + v * 2));
      }
      acc = vfmaq_f64(acc, mv, xv[v]);
    }
    double sum = vaddvq_f64(acc);
    if constexpr (kRem == 1) {
      sum += static_cast<double>(mr[B - 1]) * x[B - 1];
    }
    y[r] -= sum;
  }
}

// ARM64 NEON y -= M^T * x (M is B x B row-major Scalar, x and y are double[B]).
template <typename Scalar, int B>
inline void SubMatTransVec_Neon(double* __restrict__ y,
                                const Scalar* __restrict__ M,
                                const double* __restrict__ x) {
  constexpr int kVec2 = B / 2;
  constexpr int kRem = B % 2;
  float64x2_t yv[kVec2 > 0 ? kVec2 : 1];
  for (int v = 0; v < kVec2; ++v) yv[v] = vld1q_f64(y + v * 2);
  double y_last = 0.0;
  if constexpr (kRem == 1) y_last = y[B - 1];
  for (int r = 0; r < B; ++r) {
    const Scalar* mr = M + r * B;
    const double xr = x[r];
    for (int v = 0; v < kVec2; ++v) {
      float64x2_t mv;
      if constexpr (std::is_same_v<Scalar, double>) {
        mv = vld1q_f64(mr + v * 2);
      } else {
        mv = vcvt_f64_f32(vld1_f32(mr + v * 2));
      }
      yv[v] = vfmsq_n_f64(yv[v], mv, xr);
    }
    if constexpr (kRem == 1) {
      y_last -= static_cast<double>(mr[B - 1]) * xr;
    }
  }
  for (int v = 0; v < kVec2; ++v) vst1q_f64(y + v * 2, yv[v]);
  if constexpr (kRem == 1) y[B - 1] = y_last;
}
#endif

template <typename Scalar, int B>
inline void SubMulPretransDispatch(Scalar* __restrict__ dst,
                                   const Scalar* __restrict__ L_ik,
                                   const Scalar* __restrict__ CT,
                                   const bool use_avx512,
                                   const bool use_avx2) {
  (void)use_avx512;
  (void)use_avx2;
  if constexpr (B == 6 && std::is_same_v<Scalar, float>) {
#if THEIA_BSC_X86_64 && (defined(__GNUC__) || defined(__clang__))
    if (use_avx512) { SubMulPretrans6x6_F32_Avx512(dst, L_ik, CT); return; }
    if (use_avx2) { SubMulPretrans6x6_F32_Avx2(dst, L_ik, CT); return; }
#elif THEIA_BSC_ARM64_NEON
    SubMulPretrans6x6_F32_Neon(dst, L_ik, CT);
    return;
#endif
  } else if constexpr (B == 6 && std::is_same_v<Scalar, double>) {
#if THEIA_BSC_X86_64 && (defined(__GNUC__) || defined(__clang__))
    if (use_avx512) { SubMulPretrans6x6_F64_Avx512(dst, L_ik, CT); return; }
    if (use_avx2) { SubMulPretrans6x6_F64_Avx2(dst, L_ik, CT); return; }
#elif THEIA_BSC_ARM64_NEON
    SubMulPretrans6x6_F64_Neon(dst, L_ik, CT);
    return;
#endif
  } else if constexpr (B == 9 && std::is_same_v<Scalar, float>) {
#if THEIA_BSC_X86_64 && (defined(__GNUC__) || defined(__clang__))
    if (use_avx512) { SubMulPretrans9x9_F32_Avx512(dst, L_ik, CT); return; }
    if (use_avx2) { SubMulPretrans9x9_F32_Avx2(dst, L_ik, CT); return; }
#elif THEIA_BSC_ARM64_NEON
    SubMulPretrans9x9_F32_Neon(dst, L_ik, CT);
    return;
#endif
  } else if constexpr (B == 9 && std::is_same_v<Scalar, double>) {
#if THEIA_BSC_X86_64 && (defined(__GNUC__) || defined(__clang__))
    if (use_avx512) { SubMulPretrans9x9_F64_Avx512(dst, L_ik, CT); return; }
    if (use_avx2) { SubMulPretrans9x9_F64_Avx2(dst, L_ik, CT); return; }
#elif THEIA_BSC_ARM64_NEON
    SubMulPretrans9x9_F64_Neon(dst, L_ik, CT);
    return;
#endif
  } else if constexpr (B >= 4 && std::is_same_v<Scalar, float>) {
#if THEIA_BSC_ARM64_NEON
    SubMulPretransGeneral_F32_Neon<B>(dst, L_ik, CT);
    return;
#endif
  } else if constexpr (B >= 2 && std::is_same_v<Scalar, double>) {
#if THEIA_BSC_ARM64_NEON
    SubMulPretransGeneral_F64_Neon<B>(dst, L_ik, CT);
    return;
#endif
  }
  using BlockMat = Eigen::Matrix<Scalar, B, B, Eigen::RowMajor>;
  constexpr int S = PretransposeStride<B>();
  if constexpr (S == B) {
    Eigen::Map<BlockMat>(dst).noalias() -=
        Eigen::Map<const BlockMat>(L_ik) * Eigen::Map<const BlockMat>(CT);
  } else {
    using StridedMap =
        Eigen::Map<const BlockMat, Eigen::Unaligned, Eigen::OuterStride<S>>;
    Eigen::Map<BlockMat>(dst).noalias() -=
        Eigen::Map<const BlockMat>(L_ik) * StridedMap(CT);
  }
}

template <typename Scalar, int B>
inline void SubMulTransDispatch(Scalar* __restrict__ dst,
                                const Scalar* __restrict__ L_ik,
                                const Scalar* __restrict__ L_jk,
                                const bool use_avx512,
                                const bool use_avx2) {
  constexpr int S = PretransposeStride<B>();
  alignas(64) Scalar CT[B * S];
  PretransposeBlock<Scalar, B>(L_jk, CT);
  SubMulPretransDispatch<Scalar, B>(dst, L_ik, CT, use_avx512, use_avx2);
}

template <typename Scalar, int B, bool kCheckSkip>
inline void UpdateContributorRange(Scalar* dst_base,
                                   const Scalar* src_base,
                                   const Scalar* __restrict__ CT,
                                   const int* __restrict__ row_idx,
                                   const int* __restrict__ row_to_slot,
                                   const int pos_start,
                                   const int pos_end,
                                   const bool use_avx512,
                                   const bool use_avx2) {
#if THEIA_BSC_X86_64 && (defined(__GNUC__) || defined(__clang__))
  if constexpr ((B == 6 || B == 9) &&
                (std::is_same_v<Scalar, float> ||
                 std::is_same_v<Scalar, double>)) {
    if (use_avx512) {
      UpdateContributorRange_Avx512<Scalar, B, kCheckSkip>(
          dst_base, src_base, CT, row_idx, row_to_slot, pos_start, pos_end);
      return;
    }
    if (use_avx2) {
      UpdateContributorRange_Avx2<Scalar, B, kCheckSkip>(
          dst_base, src_base, CT, row_idx, row_to_slot, pos_start, pos_end);
      return;
    }
  }
#endif
  constexpr size_t kBlockElems = static_cast<size_t>(B) * B;
  for (int idx = pos_start; idx < pos_end; ++idx) {
    const int dst_slot = row_to_slot[row_idx[idx]];
    if constexpr (kCheckSkip) {
      if (dst_slot < 0) continue;
    }
    SubMulPretransDispatch<Scalar, B>(
        dst_base + static_cast<size_t>(dst_slot) * kBlockElems,
        src_base + static_cast<size_t>(idx) * kBlockElems,
        CT, use_avx512, use_avx2);
  }
}

}  // namespace detail

// Left-looking Block-Sparse Cholesky solver for symmetric positive definite
// block matrices with fixed block size B (e.g., B=6 for SE(3) poses).
//
// Usage:
//   1. AnalyzePattern(num_blocks, block_edges):
//      Computes Block-AMD fill-reducing permutation, elimination tree, and
//      exact lower-triangular CSC sparsity pattern of L.
//   2. Factorize(diag_blocks, lower_off_blocks_per_orig_edge):
//      Or populate blocks directly into the permuted CSC storage via
//      ZeroValues() + AddBlock(orig_r, orig_c, block_ptr) + Factorize().
//   3. Solve(rhs, sol):
//      Permutes rhs, solves L y = P rhs and L^T z = y, unpermutes sol = P^T z.
template <typename Scalar, int B>
class BlockSparseCholesky {
 public:
  using BlockMat = Eigen::Matrix<Scalar, B, B, Eigen::RowMajor>;
  using BlockVec = Eigen::Matrix<Scalar, B, 1>;
  static constexpr int kBlockElems = B * B;

  // Analyze sparsity pattern from undirected off-diagonal block edges (u, v)
  // with 0 <= u, v < num_blocks (duplicates and diagonal edges are ignored).
  void AnalyzePattern(int num_blocks,
                      const std::vector<std::pair<int, int>>& edges) {
    n_ = num_blocks;
    if (n_ == 0) return;

    // 1. Build symmetric block adjacency graph as Eigen::SparseMatrix for AMD.
    std::vector<Eigen::Triplet<int>> triplets;
    triplets.reserve(edges.size() * 2 + n_);
    for (int i = 0; i < n_; ++i) triplets.emplace_back(i, i, 1);
    for (const auto& e : edges) {
      if (e.first != e.second && e.first >= 0 && e.first < n_ &&
          e.second >= 0 && e.second < n_) {
        triplets.emplace_back(e.first, e.second, 1);
        triplets.emplace_back(e.second, e.first, 1);
      }
    }
    Eigen::SparseMatrix<int> adj(n_, n_);
    adj.setFromTriplets(triplets.begin(), triplets.end());

    // 2. Compute Block-AMD fill-reducing ordering.
    Eigen::AMDOrdering<int> amd;
    Eigen::PermutationMatrix<Eigen::Dynamic, Eigen::Dynamic, int> perm;
    amd(adj, perm);
    // perm.indices()[new_idx] = orig_idx  (Eigen AMD: P^T A P where col j of
    // permuted matrix is orig col perm.indices()[j]).
    perm_.resize(n_);
    inv_perm_.resize(n_);
    for (int new_i = 0; new_i < n_; ++new_i) {
      int orig_i = perm.indices()[new_i];
      perm_[new_i] = orig_i;
      inv_perm_[orig_i] = new_i;
    }

    // 3. Build permuted lower-triangular adjacency lists (row > col).
    std::vector<std::vector<int>> a_upper_cols(n_);  // for row r, cols c < r
    for (const auto& e : edges) {
      if (e.first == e.second) continue;
      int p1 = inv_perm_[e.first];
      int p2 = inv_perm_[e.second];
      int r = std::max(p1, p2);
      int c = std::min(p1, p2);
      a_upper_cols[r].push_back(c);
    }
    for (int r = 0; r < n_; ++r) {
      auto& v = a_upper_cols[r];
      std::sort(v.begin(), v.end());
      v.erase(std::unique(v.begin(), v.end()), v.end());
    }

    // 4. Compute elimination tree (Liu's algorithm).
    parent_.assign(n_, -1);
    std::vector<int> ancestor(n_, -1);
    for (int r = 0; r < n_; ++r) {
      for (int c : a_upper_cols[r]) {
        int curr = c;
        while (curr != -1 && curr < r) {
          int next = ancestor[curr];
          ancestor[curr] = r;
          if (next == -1) {
            parent_[curr] = r;
          }
          curr = next;
        }
      }
    }

    // 5. Compute exact lower-triangular CSC sparsity pattern of L via etree
    //    row-reach (standard CSparse / Davis algorithm, BSD-clean).
    std::vector<std::vector<int>> l_cols(n_);
    std::vector<int> visited(n_, -1);
    for (int r = 0; r < n_; ++r) {
      visited[r] = r;
      l_cols[r].push_back(r);  // diagonal block is always first
      for (int c : a_upper_cols[r]) {
        int curr = c;
        while (curr != -1 && visited[curr] != r) {
          visited[curr] = r;
          l_cols[curr].push_back(r);
          curr = parent_[curr];
        }
      }
    }

    // Sort row indices within each column (diagonal first, strictly ascending).
    col_ptr_.assign(n_ + 1, 0);
    for (int c = 0; c < n_; ++c) {
      std::sort(l_cols[c].begin(), l_cols[c].end());
      col_ptr_[c + 1] = col_ptr_[c] + static_cast<int>(l_cols[c].size());
    }
    const int nnz_blocks = col_ptr_[n_];
    row_idx_.resize(nnz_blocks);
    for (int c = 0; c < n_; ++c) {
      std::copy(l_cols[c].begin(), l_cols[c].end(),
                row_idx_.begin() + col_ptr_[c]);
    }
    values_.assign(static_cast<size_t>(nnz_blocks) * kBlockElems, Scalar(0));
    BuildSchedule();
    analyzed_ = true;
  }

  // Zero-fill-in Incomplete Block Cholesky IC(0) symbolic pattern: keeps ONLY
  // diagonal + provided undirected off-diagonal edges (no etree fill-in),
  // guaranteeing O(edges) memory and O(deg^2 * N) factorization for PCG.
  void AnalyzePatternIC0(int num_blocks,
                         const std::vector<std::pair<int, int>>& edges) {
    n_ = num_blocks;
    if (n_ == 0) return;
    perm_.resize(n_);
    inv_perm_.resize(n_);
    for (int i = 0; i < n_; ++i) perm_[i] = inv_perm_[i] = i;

    std::vector<std::vector<int>> l_cols(n_);
    for (int c = 0; c < n_; ++c) l_cols[c].push_back(c);
    for (const auto& e : edges) {
      if (e.first == e.second || e.first < 0 || e.first >= n_ ||
          e.second < 0 || e.second >= n_) {
        continue;
      }
      const int c = std::min(e.first, e.second);
      const int r = std::max(e.first, e.second);
      l_cols[c].push_back(r);
    }
    col_ptr_.assign(n_ + 1, 0);
    for (int c = 0; c < n_; ++c) {
      std::sort(l_cols[c].begin(), l_cols[c].end());
      l_cols[c].erase(std::unique(l_cols[c].begin(), l_cols[c].end()),
                      l_cols[c].end());
      col_ptr_[c + 1] = col_ptr_[c] + static_cast<int>(l_cols[c].size());
    }
    const int nnz_blocks = col_ptr_[n_];
    row_idx_.resize(nnz_blocks);
    for (int c = 0; c < n_; ++c) {
      std::copy(l_cols[c].begin(), l_cols[c].end(),
                row_idx_.begin() + col_ptr_[c]);
    }
    values_.assign(static_cast<size_t>(nnz_blocks) * kBlockElems, Scalar(0));
    parent_.assign(n_, -1);
    col_deps_.clear();
    level_cols_.clear();
    analyzed_ = true;
  }

  int NumBlocks() const { return n_; }
  int NumNonZeroBlocks() const { return row_idx_.empty() ? 0 : col_ptr_[n_]; }
  const std::vector<int>& Perm() const { return perm_; }
  const std::vector<int>& InvPerm() const { return inv_perm_; }

  void ZeroValues() {
    std::fill(values_.begin(), values_.end(), Scalar(0));
  }

  // Find slot index in CSC L for permuted (row >= col). Returns -1 if absent.
  int FindSlotPermuted(int p_row, int p_col) const {
    const int begin = col_ptr_[p_col];
    const int end = col_ptr_[p_col + 1];
    auto it = std::lower_bound(row_idx_.begin() + begin, row_idx_.begin() + end,
                               p_row);
    if (it == row_idx_.begin() + end || *it != p_row) return -1;
    return static_cast<int>(it - row_idx_.begin());
  }

  // The stored block that holds original (orig_r, orig_c), for callers that add
  // to the same blocks repeatedly: -1 if it is not in the pattern. *transpose
  // is set if it holds the transpose. Valid until the next AnalyzePattern.
  int FindBlock(int orig_r, int orig_c, bool* transpose) const {
    const int pr = inv_perm_[orig_r];
    const int pc = inv_perm_[orig_c];
    *transpose = pr < pc;
    return FindSlotPermuted(std::max(pr, pc), std::min(pr, pc));
  }

  // Adds blk, given as original (orig_r, orig_c), to a block from FindBlock.
  void AddToBlock(int block, bool transpose, const BlockMat& blk) {
    if (block < 0) return;
    Eigen::Map<BlockMat> dst(values_.data() +
                             static_cast<size_t>(block) * kBlockElems);
    if (transpose) {
      dst += blk.transpose();
    } else {
      dst += blk;
    }
  }

  // Add a symmetric block into original (orig_r, orig_c).
  // Automatically maps to lower triangle of P A P^T (transposing if needed).
  void AddBlock(int orig_r, int orig_c, const BlockMat& blk) {
    bool transpose = false;
    const int block = FindBlock(orig_r, orig_c, &transpose);
    AddToBlock(block, transpose, blk);
  }

  // Add diagonal block into original (orig_i, orig_i).
  void AddDiagonalBlock(int orig_i, const BlockMat& blk) {
    const int p = inv_perm_[orig_i];
    const int slot = col_ptr_[p];  // diagonal is always first entry in col p
    Eigen::Map<BlockMat>(values_.data() +
                         static_cast<size_t>(slot) * kBlockElems) += blk;
  }

  // In-place left-looking Block Cholesky: L L^T = P A P^T.
  // With num_threads > 1, ARM64 runs FactorizeInOrder; elsewhere the columns
  // of an elimination-tree level run in parallel, and the contributors of wide
  // columns are reduced in parallel.
  bool Factorize(int num_threads = 1) {
    if (!analyzed_ || n_ == 0) return false;

    const bool use_avx512 = detail::HasAvx512FBsc();
    const bool use_avx2 = detail::HasAvx2FmaBsc();

    if (num_threads <= 1 || level_cols_.empty() || n_ < 32) {
      return FactorizeSequential(use_avx512, use_avx2, /*ic0=*/false);
    }
#if THEIA_BSC_ARM64_NEON
    return FactorizeInOrder(num_threads);
#else

    const int max_thr = std::max(1, num_threads);
    std::atomic<bool> ok{true};
    std::vector<std::vector<int>> row_to_slots(max_thr,
                                               std::vector<int>(n_, -1));

    for (const auto& wave : level_cols_) {
      if (!ok.load(std::memory_order_relaxed)) return false;
      const int wsize = static_cast<int>(wave.size());
      if (wsize == 1) {
        const int j = wave[0];
        if (!FactorizeColumnParallel(j, max_thr, row_to_slots[0], use_avx512,
                                     use_avx2)) {
          return false;
        }
      } else {
        const int n_thr = std::min(max_thr, wsize);
        auto run_slice = [&](const size_t tid_u) {
          const int tid = static_cast<int>(tid_u);
          std::vector<int>& row_to_slot = row_to_slots[tid];
          const int beg = (wsize * tid) / n_thr;
          const int end = (wsize * (tid + 1)) / n_thr;
          for (int idx = beg; idx < end; ++idx) {
            if (!ok.load(std::memory_order_relaxed)) return;
            if (!FactorizeSingleColumn(wave[idx], row_to_slot, use_avx512,
                                       use_avx2)) {
              ok.store(false, std::memory_order_relaxed);
              return;
            }
          }
        };
        if (n_thr == 1) {
          run_slice(0);
        } else {
          theia::ParallelFor(n_thr, static_cast<size_t>(n_thr), run_slice);
        }
      }
    }
    return ok.load(std::memory_order_relaxed);
#endif
  }

  // Zero-fill-in Incomplete Block Cholesky IC(0) factorization (for PCG).
  // Drops any fill-in updates outside the sparsity pattern of A.
  bool FactorizeIC0() {
    if (!analyzed_ || n_ == 0) return false;
    const bool use_avx512 = detail::HasAvx512FBsc();
    const bool use_avx2 = detail::HasAvx2FmaBsc();
    return FactorizeSequential(use_avx512, use_avx2, /*ic0=*/true);
  }

  // Solve A * x = b (where x and b have length n_ * B in double precision).
  void Solve(const double* b, double* x) const {
    std::vector<double> y(static_cast<size_t>(n_) * B);
    // Permute rhs: y_perm[p] = b[perm_[p]]
    for (int p = 0; p < n_; ++p) {
      const int orig = perm_[p];
      for (int k = 0; k < B; ++k) y[p * B + k] = b[orig * B + k];
    }

    // Forward substitution: L * z = y_perm
    for (int j = 0; j < n_; ++j) {
      const int j_start = col_ptr_[j];
      const int j_end = col_ptr_[j + 1];
      const Scalar* Ljj =
          values_.data() + static_cast<size_t>(j_start) * kBlockElems;
      double* yj = y.data() + j * B;
      for (int r = 0; r < B; ++r) {
        double sum = yj[r];
        for (int c = 0; c < r; ++c) {
          sum -= static_cast<double>(Ljj[r * B + c]) * yj[c];
        }
        yj[r] = sum / static_cast<double>(Ljj[r * B + r]);
      }
      for (int idx = j_start + 1; idx < j_end; ++idx) {
        const int i = row_idx_[idx];
        const Scalar* Lij =
            values_.data() + static_cast<size_t>(idx) * kBlockElems;
        double* yi = y.data() + i * B;
#if THEIA_BSC_ARM64_NEON
        if constexpr (B >= 2 && (std::is_same_v<Scalar, float> ||
                                 std::is_same_v<Scalar, double>)) {
          detail::SubMatVec_Neon<Scalar, B>(yi, Lij, yj);
          continue;
        }
#endif
        for (int r = 0; r < B; ++r) {
          double acc = 0.0;
          for (int c = 0; c < B; ++c) {
            acc += static_cast<double>(Lij[r * B + c]) * yj[c];
          }
          yi[r] -= acc;
        }
      }
    }

    // Backward substitution: L^T * w = z
    for (int j = n_ - 1; j >= 0; --j) {
      const int j_start = col_ptr_[j];
      const int j_end = col_ptr_[j + 1];
      double* yj = y.data() + j * B;
      for (int idx = j_start + 1; idx < j_end; ++idx) {
        const int i = row_idx_[idx];
        const Scalar* Lij =
            values_.data() + static_cast<size_t>(idx) * kBlockElems;
        const double* yi = y.data() + i * B;
#if THEIA_BSC_ARM64_NEON
        if constexpr (B >= 2 && (std::is_same_v<Scalar, float> ||
                                 std::is_same_v<Scalar, double>)) {
          detail::SubMatTransVec_Neon<Scalar, B>(yj, Lij, yi);
          continue;
        }
#endif
        for (int c = 0; c < B; ++c) {
          double acc = 0.0;
          for (int r = 0; r < B; ++r) {
            acc += static_cast<double>(Lij[r * B + c]) * yi[r];
          }
          yj[c] -= acc;
        }
      }
      const Scalar* Ljj =
          values_.data() + static_cast<size_t>(j_start) * kBlockElems;
      for (int r = B - 1; r >= 0; --r) {
        double sum = yj[r];
        for (int c = r + 1; c < B; ++c) {
          sum -= static_cast<double>(Ljj[c * B + r]) * yj[c];
        }
        yj[r] = sum / static_cast<double>(Ljj[r * B + r]);
      }
    }

    // Unpermute: x[perm_[p]] = w[p]
    for (int p = 0; p < n_; ++p) {
      const int orig = perm_[p];
      for (int k = 0; k < B; ++k) x[orig * B + k] = y[p * B + k];
    }
  }

 private:
  struct DepEntry {
    int col;
    int pos;
  };

  void BuildSchedule() {
    col_deps_.assign(n_, {});
    for (int k = 0; k < n_; ++k) {
      for (int idx = col_ptr_[k] + 1; idx < col_ptr_[k + 1]; ++idx) {
        col_deps_[row_idx_[idx]].push_back({k, idx});
      }
    }
    std::vector<int> level(n_, 0);
    int max_lv = 0;
    for (int c = 0; c < n_; ++c) {
      const int p = parent_[c];
      if (p >= 0) {
        level[p] = std::max(level[p], level[c] + 1);
        max_lv = std::max(max_lv, level[p]);
      }
    }
    level_cols_.assign(max_lv + 1, {});
    for (int c = 0; c < n_; ++c) level_cols_[level[c]].push_back(c);
  }

#if THEIA_BSC_ARM64_NEON
  // Left-looking factorization in one parallel region: each thread takes the
  // next column in elimination-tree level order and applies its contributors
  // in ascending order, waiting for those that are not finished. No thread
  // waits at a barrier or for a slice of a slower core. The operations on each
  // block are those of FactorizeSingleColumn, so the result does not depend on
  // the thread count.
  bool FactorizeInOrder(const int num_threads) {
    std::vector<int> order;
    order.reserve(n_);
    for (const auto& wave : level_cols_) {
      order.insert(order.end(), wave.begin(), wave.end());
    }
    std::vector<std::atomic<bool>> done(n_);
    for (auto& d : done) d.store(false, std::memory_order_relaxed);
    std::atomic<int> next{0};
    std::atomic<bool> ok{true};
    const auto worker = [&](const size_t) {
      std::vector<int> row_to_slot(n_, -1);
      constexpr int kCTStride = detail::PretransposeStride<B>();
      alignas(64) Scalar CT[B * kCTStride];
      for (int o; (o = next.fetch_add(1, std::memory_order_relaxed)) < n_;) {
        const int j = order[o];
        const int j_start = col_ptr_[j];
        const int j_end = col_ptr_[j + 1];
        for (int idx = j_start; idx < j_end; ++idx) {
          row_to_slot[row_idx_[idx]] = idx;
        }
        for (const auto& dep : col_deps_[j]) {
          for (int spin = 0; !done[dep.col].load(std::memory_order_acquire);
               ++spin) {
            if (!ok.load(std::memory_order_relaxed)) return;
#if defined(__GNUC__) || defined(__clang__)
            if (spin < 2000) {
              __asm__ __volatile__("yield");
              continue;
            }
#endif
            std::this_thread::yield();
          }
          const Scalar* L_jk =
              values_.data() + static_cast<size_t>(dep.pos) * kBlockElems;
          detail::PretransposeBlock<Scalar, B>(L_jk, CT);
          detail::UpdateContributorRange<Scalar, B, /*kCheckSkip=*/false>(
              values_.data(), values_.data(), CT, row_idx_.data(),
              row_to_slot.data(), dep.pos, col_ptr_[dep.col + 1],
              /*use_avx512=*/false, /*use_avx2=*/false);
        }
        if (!FactorizeDiagAndOff(j, /*use_avx2=*/false)) {
          ok.store(false, std::memory_order_relaxed);
          return;
        }
        done[j].store(true, std::memory_order_release);
      }
    };
    theia::ParallelFor(num_threads, static_cast<size_t>(num_threads), worker);
    return ok.load(std::memory_order_relaxed);
  }
#endif

  bool FactorizeDiagAndOff(const int j, const bool use_avx2) {
    (void)use_avx2;
    const int j_start = col_ptr_[j];
    const int j_end = col_ptr_[j + 1];
    Scalar* diag_ptr =
        values_.data() + static_cast<size_t>(j_start) * kBlockElems;
    BlockMat Ljj = BlockMat::Zero();
    double diag_inv_tmp[B];
    for (int r = 0; r < B; ++r) {
      for (int c = 0; c <= r; ++c) {
        double sum = static_cast<double>(diag_ptr[r * B + c]);
        for (int p = 0; p < c; ++p) {
          sum -= static_cast<double>(Ljj(r, p)) *
                 static_cast<double>(Ljj(c, p));
        }
        if (r == c) {
          if (!(sum > 1e-18) || !std::isfinite(sum)) return false;
          const double diag_val = std::sqrt(sum);
          Ljj(r, r) = static_cast<Scalar>(diag_val);
          diag_inv_tmp[r] = 1.0 / static_cast<double>(Ljj(r, r));
        } else {
          Ljj(r, c) = static_cast<Scalar>(sum * diag_inv_tmp[c]);
        }
      }
    }
    Eigen::Map<BlockMat> diag_map(diag_ptr);
    diag_map = Ljj;

    if (j_start + 1 >= j_end) return true;

    double Ljj_d[B * B];
    double inv_diag[B];
    for (int r = 0; r < B; ++r) {
      inv_diag[r] = diag_inv_tmp[r];
      for (int c = 0; c <= r; ++c) {
        Ljj_d[r * B + c] = static_cast<double>(Ljj(r, c));
      }
    }

#if THEIA_BSC_ARM64_NEON
    for (int idx = j_start + 1; idx < j_end; ++idx) {
      Scalar* Lij_ptr =
          values_.data() + static_cast<size_t>(idx) * kBlockElems;
      detail::TrsmRightLowerT_Neon<Scalar, B>(Lij_ptr, Ljj_d, inv_diag);
    }
#else
#if THEIA_BSC_X86_64 && (defined(__GNUC__) || defined(__clang__))
    if constexpr (B >= 4 && (std::is_same_v<Scalar, float> ||
                             std::is_same_v<Scalar, double>)) {
      if (use_avx2) {
        detail::TrsmRightLowerT_Avx2Range<Scalar, B>(
            values_.data(), j_start + 1, j_end, Ljj_d, inv_diag);
        return true;
      }
    }
#endif
    for (int idx = j_start + 1; idx < j_end; ++idx) {
      Scalar* Lij_ptr =
          values_.data() + static_cast<size_t>(idx) * kBlockElems;
      for (int r = 0; r < B; ++r) {
        Scalar* row = Lij_ptr + r * B;
        double col_d[B];
        for (int c = 0; c < B; ++c) {
          double sum = static_cast<double>(row[c]);
          const double* lc = Ljj_d + c * B;
          for (int p = 0; p < c; ++p) {
            sum -= col_d[p] * lc[p];
          }
          sum *= inv_diag[c];
          col_d[c] = sum;
          row[c] = static_cast<Scalar>(sum);
        }
      }
    }
#endif
    return true;
  }

  bool FactorizeSingleColumn(const int j,
                             std::vector<int>& row_to_slot,
                             const bool use_avx512,
                             const bool use_avx2) {
    const int j_start = col_ptr_[j];
    const int j_end = col_ptr_[j + 1];
    for (int idx = j_start; idx < j_end; ++idx) row_to_slot[row_idx_[idx]] = idx;
    constexpr int kCTStride = detail::PretransposeStride<B>();
    alignas(64) Scalar CT[B * kCTStride];
    for (const auto& dep : col_deps_[j]) {
      const int k_end = col_ptr_[dep.col + 1];
      const Scalar* L_jk =
          values_.data() + static_cast<size_t>(dep.pos) * kBlockElems;
      detail::PretransposeBlock<Scalar, B>(L_jk, CT);
      detail::UpdateContributorRange<Scalar, B, /*kCheckSkip=*/false>(
          values_.data(), values_.data(), CT, row_idx_.data(),
          row_to_slot.data(), dep.pos, k_end, use_avx512, use_avx2);
    }
    for (int idx = j_start; idx < j_end; ++idx) row_to_slot[row_idx_[idx]] = -1;
    return FactorizeDiagAndOff(j, use_avx2);
  }

  bool FactorizeColumnParallel(const int j,
                               const int max_thr,
                               std::vector<int>& row_to_slot,
                               const bool use_avx512,
                               const bool use_avx2) {
    const auto& deps = col_deps_[j];
    const int nd = static_cast<int>(deps.size());
    const int j_start = col_ptr_[j];
    const int j_end = col_ptr_[j + 1];
    const int j_len = j_end - j_start;
    if (nd < 32 || max_thr <= 1 || j_len < 4) {
      return FactorizeSingleColumn(j, row_to_slot, use_avx512, use_avx2);
    }
    std::vector<int> row_to_rel(n_, -1);
    for (int r = 0; r < j_len; ++r) row_to_rel[row_idx_[j_start + r]] = r;

    const int n_thr = std::min(max_thr, nd / 16);
    std::vector<std::vector<Scalar>> partials(
        n_thr, std::vector<Scalar>(static_cast<size_t>(j_len) * kBlockElems,
                                   Scalar(0)));
    auto worker_fn = [&](const size_t tid_u) {
      const int tid = static_cast<int>(tid_u);
      const int beg = (nd * tid) / n_thr;
      const int end = (nd * (tid + 1)) / n_thr;
      Scalar* buf = partials[tid].data();
      constexpr int kCTStride = detail::PretransposeStride<B>();
      alignas(64) Scalar CT[B * kCTStride];
      for (int d = beg; d < end; ++d) {
        const auto& dep = deps[d];
        const int k_end = col_ptr_[dep.col + 1];
        const Scalar* L_jk =
            values_.data() + static_cast<size_t>(dep.pos) * kBlockElems;
        detail::PretransposeBlock<Scalar, B>(L_jk, CT);
        detail::UpdateContributorRange<Scalar, B, /*kCheckSkip=*/false>(
            buf, values_.data(), CT, row_idx_.data(), row_to_rel.data(),
            dep.pos, k_end, use_avx512, use_avx2);
      }
    };
    theia::ParallelFor(n_thr, static_cast<size_t>(n_thr), worker_fn);

    Scalar* col_dst = values_.data() + static_cast<size_t>(j_start) * kBlockElems;
    const size_t total_elems = static_cast<size_t>(j_len) * kBlockElems;
    for (int t = 0; t < n_thr; ++t) {
      const Scalar* src = partials[t].data();
      for (size_t e = 0; e < total_elems; ++e) col_dst[e] += src[e];
    }
    return FactorizeDiagAndOff(j, use_avx2);
  }

  bool FactorizeSequential(const bool use_avx512,
                           const bool use_avx2,
                           const bool ic0) {
    std::vector<int> list_head(n_, -1);
    std::vector<int> list_next(n_, -1);
    std::vector<int> col_pos(n_, 0);
    std::vector<int> row_to_slot(n_, -1);
    constexpr int kCTStride = detail::PretransposeStride<B>();
    alignas(64) Scalar CT[B * kCTStride];

    for (int j = 0; j < n_; ++j) {
      const int j_start = col_ptr_[j];
      const int j_end = col_ptr_[j + 1];
      for (int idx = j_start; idx < j_end; ++idx) {
        row_to_slot[row_idx_[idx]] = idx;
      }

      int k = list_head[j];
      while (k != -1) {
        const int next_k = list_next[k];
        const int k_pos = col_pos[k];
        const int k_end = col_ptr_[k + 1];
        const Scalar* L_jk =
            values_.data() + static_cast<size_t>(k_pos) * kBlockElems;
        detail::PretransposeBlock<Scalar, B>(L_jk, CT);

        if (ic0) {
          detail::UpdateContributorRange<Scalar, B, /*kCheckSkip=*/true>(
              values_.data(), values_.data(), CT, row_idx_.data(),
              row_to_slot.data(), k_pos, k_end, use_avx512, use_avx2);
        } else {
          detail::UpdateContributorRange<Scalar, B, /*kCheckSkip=*/false>(
              values_.data(), values_.data(), CT, row_idx_.data(),
              row_to_slot.data(), k_pos, k_end, use_avx512, use_avx2);
        }

        const int next_pos = k_pos + 1;
        col_pos[k] = next_pos;
        if (next_pos < k_end) {
          const int next_row = row_idx_[next_pos];
          list_next[k] = list_head[next_row];
          list_head[next_row] = k;
        }
        k = next_k;
      }

      for (int idx = j_start; idx < j_end; ++idx) {
        row_to_slot[row_idx_[idx]] = -1;
      }

      if (!FactorizeDiagAndOff(j, use_avx2)) return false;

      if (j_start + 1 < j_end) {
        col_pos[j] = j_start + 1;
        const int first_row = row_idx_[j_start + 1];
        list_next[j] = list_head[first_row];
        list_head[first_row] = j;
      }
    }
    return true;
  }

  int n_ = 0;
  bool analyzed_ = false;
  std::vector<int> perm_;
  std::vector<int> inv_perm_;
  std::vector<int> parent_;
  std::vector<int> col_ptr_;
  std::vector<int> row_idx_;
  std::vector<Scalar> values_;
  std::vector<std::vector<DepEntry>> col_deps_;
  std::vector<std::vector<int>> level_cols_;
};

}  // namespace opt
}  // namespace theia

#endif  // THEIA_OPT_BLOCK_SPARSE_CHOLESKY_H_
