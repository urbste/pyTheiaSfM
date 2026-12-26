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

#ifndef THEIA_SFM_BUNDLE_ADJUSTMENT_FAST_BUNDLE_ADJUSTER_INTRINSICS_KERNELS_H_
#define THEIA_SFM_BUNDLE_ADJUSTMENT_FAST_BUNDLE_ADJUSTER_INTRINSICS_KERNELS_H_

// AVX2 kernels for the small dense products of the variable intrinsics solver,
// whose camera blocks have 6 to 22 columns. The number of columns is a template
// parameter, so that every width gets an unrolled loop; VarKernelTable()
// selects it at runtime.
//
// The "vectors" x of the kernels are K rows of kKernelRowWidth doubles. The
// kernels read them in whole groups of four, but write only N columns.

#include <array>
#include <utility>

#include "theia/sfm/bundle_adjustment/simd_math_avx2.h"

#ifdef THEIA_SIMD_MATH_X86_AVX2

namespace theia {
namespace avx2 {

// Columns of the padded Jacobian rows: the next multiple of four above 6 + 16.
constexpr int kKernelRowWidth = 24;

// dst[0..n) += or -= the first n lanes of v, rounded to Scalar first.
template <int n, bool kSubtract>
THEIA_AVX2_INLINE void AccumulateLanes(double* dst, const __m256d v) {
  if constexpr (n == 4) {
    const __m256d d = _mm256_loadu_pd(dst);
    _mm256_storeu_pd(dst, kSubtract ? d - v : d + v);
  } else {
    const __m128d lo = _mm256_castpd256_pd128(v);
    if constexpr (n >= 2) {
      const __m128d d = _mm_loadu_pd(dst);
      _mm_storeu_pd(dst, kSubtract ? _mm_sub_pd(d, lo) : _mm_add_pd(d, lo));
    } else {
      const __m128d d = _mm_load_sd(dst);
      _mm_store_sd(dst, kSubtract ? _mm_sub_sd(d, lo) : _mm_add_sd(d, lo));
    }
    if constexpr (n == 3) {
      const __m128d hi = _mm256_extractf128_pd(v, 1);
      const __m128d d = _mm_load_sd(dst + 2);
      _mm_store_sd(dst + 2, kSubtract ? _mm_sub_sd(d, hi) : _mm_add_sd(d, hi));
    }
  }
}

template <int n, bool kSubtract>
THEIA_AVX2_INLINE void AccumulateLanes(float* dst, const __m256d v) {
  const __m128 f = _mm256_cvtpd_ps(v);
  __m128 d;
  __m64* lo = reinterpret_cast<__m64*>(dst);
  if constexpr (n == 4) {
    d = _mm_loadu_ps(dst);
  } else if constexpr (n == 3) {
    d = _mm_movelh_ps(_mm_loadl_pi(_mm_setzero_ps(), lo), _mm_load_ss(dst + 2));
  } else if constexpr (n == 2) {
    d = _mm_loadl_pi(_mm_setzero_ps(), lo);
  } else {
    d = _mm_load_ss(dst);
  }
  d = kSubtract ? _mm_sub_ps(d, f) : _mm_add_ps(d, f);
  if constexpr (n == 4) {
    _mm_storeu_ps(dst, d);
  } else if constexpr (n == 3) {
    _mm_storel_pi(lo, d);
    _mm_store_ss(dst + 2, _mm_movehl_ps(d, d));
  } else if constexpr (n == 2) {
    _mm_storel_pi(lo, d);
  } else {
    _mm_store_ss(dst, d);
  }
}

// For r < rows and c < N:
//   dst[r * stride + c] +=/-= sum_k a[k * a_stride + r] x[k * 24 + c].
template <int K, int N, bool kSubtract, typename Scalar>
THEIA_AVX2 void RankUpdate(Scalar* dst,
                           const int stride,
                           const int rows,
                           const double* a,
                           const int a_stride,
                           const double* x) {
  constexpr int kBlocks = (N + 3) / 4;
  __m256d v[K][kBlocks];
#pragma GCC unroll 3
  for (int k = 0; k < K; ++k) {
#pragma GCC unroll 6
    for (int b = 0; b < kBlocks; ++b) {
      v[k][b] = _mm256_loadu_pd(x + k * kKernelRowWidth + 4 * b);
    }
  }
  for (int r = 0; r < rows; ++r, dst += stride) {
    __m256d m[K];
#pragma GCC unroll 3
    for (int k = 0; k < K; ++k)
      m[k] = _mm256_broadcast_sd(a + k * a_stride + r);
#pragma GCC unroll 6
    for (int b = 0; b < kBlocks; ++b) {
      __m256d sum = _mm256_mul_pd(m[0], v[0][b]);
#pragma GCC unroll 3
      for (int k = 1; k < K; ++k) sum = _mm256_fmadd_pd(m[k], v[k][b], sum);
      constexpr int kTail = N - 4 * (kBlocks - 1);
      if (b + 1 < kBlocks) {
        AccumulateLanes<4, kSubtract>(dst + 4 * b, sum);
      } else {
        AccumulateLanes<kTail, kSubtract>(dst + 4 * b, sum);
      }
    }
  }
}

// w[k * 24 + c] = sum_l e[l * 24 + c] Hinv(l, k) for c < N rounded up to four,
// with the symmetric 3x3 Hinv given as (00, 01, 02, 11, 12, 22).
template <int N>
THEIA_AVX2 void MultiplyInverse(const double* e,
                                const double* hinv,
                                double* w) {
  const __m256d h0 = Set1(hinv[0]), h1 = Set1(hinv[1]), h2 = Set1(hinv[2]);
  const __m256d h3 = Set1(hinv[3]), h4 = Set1(hinv[4]), h5 = Set1(hinv[5]);
  for (int c = 0; c < N; c += 4) {
    const __m256d e0 = _mm256_loadu_pd(e + c);
    const __m256d e1 = _mm256_loadu_pd(e + kKernelRowWidth + c);
    const __m256d e2 = _mm256_loadu_pd(e + 2 * kKernelRowWidth + c);
    _mm256_storeu_pd(w + c,
                     _mm256_fmadd_pd(e2, h2, _mm256_fmadd_pd(e1, h1, e0 * h0)));
    _mm256_storeu_pd(w + kKernelRowWidth + c,
                     _mm256_fmadd_pd(e2, h4, _mm256_fmadd_pd(e1, h3, e0 * h1)));
    _mm256_storeu_pd(w + 2 * kKernelRowWidth + c,
                     _mm256_fmadd_pd(e2, h5, _mm256_fmadd_pd(e1, h4, e0 * h2)));
  }
}

// e[k * 24 + c] = jp[k] jc[c] + jp[4 + k] jc[24 + c] for c < N rounded up to
// four: E^T = Jp^T Jc of one observation.
template <int N>
THEIA_AVX2 void PointCameraProduct(const double* jp,
                                   const double* jc,
                                   double* e) {
  for (int k = 0; k < 3; ++k) {
    const __m256d a = Set1(jp[k]), b = Set1(jp[4 + k]);
    for (int c = 0; c < N; c += 4) {
      _mm256_storeu_pd(
          e + k * kKernelRowWidth + c,
          _mm256_fmadd_pd(a,
                          _mm256_loadu_pd(jc + c),
                          b * _mm256_loadu_pd(jc + kKernelRowWidth + c)));
    }
  }
}

// diag[c] += jc[c]^2 + jc[24 + c]^2 for c < N.
template <int N>
THEIA_AVX2 void AddSquaredNorms(double* diag, const double* jc) {
  for (int c = 0; c < N; c += 4) {
    const __m256d a = _mm256_loadu_pd(jc + c);
    const __m256d b = _mm256_loadu_pd(jc + kKernelRowWidth + c);
    const __m256d v = _mm256_fmadd_pd(a, a, b * b);
    if (N - c >= 4) {
      AccumulateLanes<4, false>(diag + c, v);
    } else {
      AccumulateLanes<(N % 4 == 0 ? 4 : N % 4), false>(diag + c, v);
    }
  }
}

// The kernels of one width N.
template <typename Scalar>
struct VarKernels {
  using Update = void (*)(Scalar*, int, int, const double*, int, const double*);
  using DoubleUpdate =
      void (*)(double*, int, int, const double*, int, const double*);
  Update add2;         // camera block
  Update sub3;         // Schur complement
  DoubleUpdate dadd2;  // blocks which stay in double
  DoubleUpdate dsub2;  // gradient, with rows = 1
  DoubleUpdate dsub3;
  void (*multiply_inverse)(const double*, const double*, double*);
  void (*point_camera)(const double*, const double*, double*);
  void (*add_squared_norms)(double*, const double*);
};

template <typename Scalar, int N>
constexpr VarKernels<Scalar> MakeVarKernels() {
  return {&RankUpdate<2, N, false, Scalar>,
          &RankUpdate<3, N, true, Scalar>,
          &RankUpdate<2, N, false, double>,
          &RankUpdate<2, N, true, double>,
          &RankUpdate<3, N, true, double>,
          &MultiplyInverse<N>,
          &PointCameraProduct<N>,
          &AddSquaredNorms<N>};
}

template <typename Scalar, int... I>
constexpr std::array<VarKernels<Scalar>, sizeof...(I)> MakeVarKernelTable(
    std::integer_sequence<int, I...>) {
  return {{MakeVarKernels<Scalar, I + 1>()...}};
}

// Kernels for N = 1 to 22 columns, indexed by N - 1.
template <typename Scalar>
const VarKernels<Scalar>* VarKernelTable() {
  static constexpr auto kTable =
      MakeVarKernelTable<Scalar>(std::make_integer_sequence<int, 22>{});
  return kTable.data();
}

}  // namespace avx2
}  // namespace theia

#endif  // THEIA_SIMD_MATH_X86_AVX2

#endif  // THEIA_SFM_BUNDLE_ADJUSTMENT_FAST_BUNDLE_ADJUSTER_INTRINSICS_KERNELS_H_
