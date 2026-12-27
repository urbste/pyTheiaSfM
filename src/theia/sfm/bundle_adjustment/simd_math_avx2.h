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

#ifndef THEIA_SFM_BUNDLE_ADJUSTMENT_SIMD_MATH_AVX2_H_
#define THEIA_SFM_BUNDLE_ADJUSTMENT_SIMD_MATH_AVX2_H_

// Four wide double precision helpers for the SIMD kernels of the bundle
// adjusters, for x86-64 (AVX2 and FMA) and aarch64 (NEON, see
// simd_math_neon.h; the names of x86 are used there too). The library is built
// without -mavx2, so every function carries its own target attribute and can
// only be used from functions which have it too (THEIA_AVX2, empty on ARM).
// Arithmetic uses the vector operators of GCC and Clang. THEIA_SIMD_MATH is
// defined if the kernels exist; 32 bit ARM has none.

#if (defined(__x86_64__) || defined(_M_X64)) && \
    (defined(__GNUC__) || defined(__clang__))
#define THEIA_SIMD_MATH 1
#define THEIA_SIMD_MATH_X86_AVX2 1
#include <immintrin.h>

#define THEIA_AVX2 __attribute__((target("avx2,fma")))
#define THEIA_AVX2_INLINE \
  __attribute__((target("avx2,fma"), always_inline)) inline
#elif defined(__aarch64__) && !defined(__AARCH64EB__) && \
    (defined(__GNUC__) || defined(__clang__))
#define THEIA_SIMD_MATH 1
#define THEIA_SIMD_MATH_ARM64_NEON 1
#include "theia/sfm/bundle_adjustment/simd_math_neon.h"

#define THEIA_AVX2
#define THEIA_AVX2_INLINE __attribute__((always_inline)) inline
#endif

#ifdef THEIA_SIMD_MATH

#include <cstdlib>
#include <cstring>

namespace theia {
namespace avx2 {

// Whether the CPU can run the SIMD kernels. NEON is part of aarch64, so there
// is nothing to detect there.
inline bool CpuHasKernelSupport() {
#ifdef THEIA_SIMD_MATH_X86_AVX2
  return __builtin_cpu_supports("avx2") && __builtin_cpu_supports("fma");
#else
  return true;
#endif
}

namespace internal {
// The environment variable THEIA_DISABLE_AVX2_BA=1 (x86) or
// THEIA_DISABLE_NEON_BA=1 (aarch64) turns the kernels off. Read only once.
inline bool& KernelsEnabledFlag() {
  static bool enabled = [] {
#ifdef THEIA_SIMD_MATH_X86_AVX2
    const char* disable = std::getenv("THEIA_DISABLE_AVX2_BA");
#else
    const char* disable = std::getenv("THEIA_DISABLE_NEON_BA");
#endif
    if (disable != nullptr && std::strcmp(disable, "1") == 0) return false;
    return CpuHasKernelSupport();
  }();
  return enabled;
}
}  // namespace internal

// Whether the SIMD kernels of the bundle adjusters are used.
inline bool KernelsEnabled() { return internal::KernelsEnabledFlag(); }

// For tests which compare the two paths in one process. Overrides the
// environment variable; not to be called while a bundle adjustment runs.
inline void SetKernelsEnabledForTesting(const bool enabled) {
  internal::KernelsEnabledFlag() = enabled && CpuHasKernelSupport();
}

THEIA_AVX2_INLINE __m256d Set1(const double x) { return _mm256_set1_pd(x); }
THEIA_AVX2_INLINE __m256d Zero() { return _mm256_setzero_pd(); }
THEIA_AVX2_INLINE __m256d Sqrt(const __m256d x) { return _mm256_sqrt_pd(x); }
THEIA_AVX2_INLINE __m256d Abs(const __m256d x) {
  return _mm256_andnot_pd(_mm256_set1_pd(-0.0), x);
}

// Comparisons return lane masks and, like their C++ operators, are false if an
// operand is NaN. NotLt(a, b) is !(a < b), which is true for NaN.
THEIA_AVX2_INLINE __m256d Lt(const __m256d a, const __m256d b) {
  return _mm256_cmp_pd(a, b, _CMP_LT_OQ);
}
THEIA_AVX2_INLINE __m256d Le(const __m256d a, const __m256d b) {
  return _mm256_cmp_pd(a, b, _CMP_LE_OQ);
}
THEIA_AVX2_INLINE __m256d Gt(const __m256d a, const __m256d b) {
  return _mm256_cmp_pd(a, b, _CMP_GT_OQ);
}
THEIA_AVX2_INLINE __m256d Eq(const __m256d a, const __m256d b) {
  return _mm256_cmp_pd(a, b, _CMP_EQ_OQ);
}
THEIA_AVX2_INLINE __m256d NotLt(const __m256d a, const __m256d b) {
  return _mm256_cmp_pd(a, b, _CMP_NLT_UQ);
}
THEIA_AVX2_INLINE __m256d IsFinite(const __m256d x) {
  return _mm256_cmp_pd(x - x, _mm256_setzero_pd(), _CMP_EQ_OQ);
}
THEIA_AVX2_INLINE __m256d And(const __m256d a, const __m256d b) {
  return _mm256_and_pd(a, b);
}
THEIA_AVX2_INLINE __m256d Or(const __m256d a, const __m256d b) {
  return _mm256_or_pd(a, b);
}
// !a && b
THEIA_AVX2_INLINE __m256d AndNot(const __m256d a, const __m256d b) {
  return _mm256_andnot_pd(a, b);
}
// mask ? a : b, per lane.
THEIA_AVX2_INLINE __m256d Select(const __m256d mask,
                                 const __m256d a,
                                 const __m256d b) {
  return _mm256_blendv_pd(b, a, mask);
}

// Returns x and hides how it was computed, so that the compiler cannot fuse a
// product with a following addition. Used where the result has to be rounded as
// in the scalar code, which is built without FMA: values compared with a branch
// threshold and formulas which cancel.
THEIA_AVX2_INLINE __m256d Rounded(__m256d x) {
#ifdef THEIA_SIMD_MATH_X86_AVX2
  asm("" : "+x"(x));
#else
  asm("" : "+w"(x.lo), "+w"(x.hi));
#endif
  return x;
}

// Rows r0..r3 to columns c[0]..c[3].
THEIA_AVX2_INLINE void Transpose4(const __m256d r0,
                                  const __m256d r1,
                                  const __m256d r2,
                                  const __m256d r3,
                                  __m256d c[4]) {
  const __m256d t0 = _mm256_unpacklo_pd(r0, r1);
  const __m256d t1 = _mm256_unpackhi_pd(r0, r1);
  const __m256d t2 = _mm256_unpacklo_pd(r2, r3);
  const __m256d t3 = _mm256_unpackhi_pd(r2, r3);
  c[0] = _mm256_permute2f128_pd(t0, t2, 0x20);
  c[1] = _mm256_permute2f128_pd(t1, t3, 0x20);
  c[2] = _mm256_permute2f128_pd(t0, t2, 0x31);
  c[3] = _mm256_permute2f128_pd(t1, t3, 0x31);
}

// Array of four structures of N >= 4 doubles to N lane vectors. Reads exactly N
// values per pointer.
template <int N>
THEIA_AVX2_INLINE void LoadTransposed(const double* const p[4],
                                      __m256d out[N]) {
  static_assert(N >= 4, "needs at least one full block");
  for (int j = 0; j < N; j += 4) {
    const int k = j + 4 <= N ? j : N - 4;  // the last block overlaps
    Transpose4(_mm256_loadu_pd(p[0] + k), _mm256_loadu_pd(p[1] + k),
               _mm256_loadu_pd(p[2] + k), _mm256_loadu_pd(p[3] + k), out + k);
  }
}

// atan(num / den) for num, den >= 0, not both zero or both infinite, and not
// both above DBL_MAX / 2.
//
// Argument reduction, rational approximation and coefficients are those of
// atan.c of the Cephes Math Library (Stephen L. Moshier, netlib.org/cephes,
// double/atan.c). The reduced argument is formed directly from num and den, so
// that only one division rounds it.
THEIA_AVX2_INLINE __m256d AtanRatio(const __m256d num, const __m256d den) {
  // num > tan(3 pi / 8) den, written so that the product cannot overflow.
  const __m256d big = Gt(Set1(0.41421356237309504880) * num, den);
  const __m256d mid = AndNot(big, Gt(num, Set1(0.66) * den));
  // t = -den / num, (num - den) / (num + den) or num / den.
  const __m256d t_num =
      Select(big, -den, Select(mid, num - den, num));
  const __m256d t_den = Select(big, num, Select(mid, num + den, den));
  const __m256d t = t_num / t_den;
  const __m256d offset =
      Select(big, Set1(1.57079632679489661923),
             And(mid, Set1(0.78539816339744830962)));
  // Low bits of pi/2 and pi/4.
  const __m256d offset_lo =
      Select(big, Set1(6.123233995736765886130e-17),
             And(mid, Set1(3.061616997868382943065e-17)));

  const __m256d z = t * t;
  __m256d p = Set1(-8.750608600031904122785e-1);
  p = _mm256_fmadd_pd(p, z, Set1(-1.615753718733365076637e1));
  p = _mm256_fmadd_pd(p, z, Set1(-7.500855792314704667340e1));
  p = _mm256_fmadd_pd(p, z, Set1(-1.228866684490136173410e2));
  p = _mm256_fmadd_pd(p, z, Set1(-6.485021904942025371773e1));
  __m256d q = z + Set1(2.485846490142306297962e1);
  q = _mm256_fmadd_pd(q, z, Set1(1.650270098316988542046e2));
  q = _mm256_fmadd_pd(q, z, Set1(4.328810604912902668951e2));
  q = _mm256_fmadd_pd(q, z, Set1(4.853903996359136964868e2));
  q = _mm256_fmadd_pd(q, z, Set1(1.945506571482613964425e2));
  const __m256d r = _mm256_fmadd_pd(t, z * p / q, t);
  return offset + (r + offset_lo);
}

THEIA_AVX2_INLINE __m256d Atan(const __m256d x) {
  const __m256d sign = And(x, Set1(-0.0));
  return _mm256_xor_pd(AtanRatio(Abs(x), Set1(1.0)), sign);
}

THEIA_AVX2_INLINE __m256d Atan2(const __m256d y, const __m256d x) {
  const __m256d sign_y = And(y, Set1(-0.0));
  __m256d ay = Abs(y);
  __m256d ax = Abs(x);
  const __m256d inf = Set1(__builtin_inf());
  const __m256d both_inf = And(Eq(ay, inf), Eq(ax, inf));
  ay = Select(both_inf, Set1(1.0), ay);
  ax = Select(both_inf, Set1(1.0), ax);
  const __m256d both_zero = And(Eq(ay, Zero()), Eq(ax, Zero()));
  ax = Select(both_zero, Set1(1.0), ax);
  __m256d r = AtanRatio(ay, ax);
  // blendv looks at the sign bit only, so this also handles x = -0.
  r = Select(x,
             Set1(3.14159265358979323846) - (r - Set1(1.2246467991473532e-16)),
             r);
  return _mm256_xor_pd(r, sign_y);
}

}  // namespace avx2
}  // namespace theia

#endif  // THEIA_SIMD_MATH

#endif  // THEIA_SFM_BUNDLE_ADJUSTMENT_SIMD_MATH_AVX2_H_
