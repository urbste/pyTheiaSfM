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

#ifndef THEIA_SFM_BUNDLE_ADJUSTMENT_SIMD_MATH_NEON_H_
#define THEIA_SFM_BUNDLE_ADJUSTMENT_SIMD_MATH_NEON_H_

// The vector types and intrinsics of x86 which the kernels of the bundle
// adjusters use, on top of NEON for aarch64, so that both share one source. A
// pack of four doubles (__m256d) is two float64x2_t. Only what the kernels need
// is provided, with the semantics of the Intel intrinsics of the same name.
//
// The names live in namespace theia. Include simd_math_avx2.h, not this header.

#include <arm_neon.h>

#include <cstdint>

#define THEIA_SIMD_INLINE __attribute__((always_inline)) inline

// Arithmetic of the packs may be fused to FMA across the operator functions, as
// GCC does with the vector types of x86. avx2::Rounded() stops it where the
// rounding matters. GCC does this by default; Clang only with the pragma.
#if defined(__clang__)
#define THEIA_SIMD_FP_CONTRACT _Pragma("clang fp contract(fast)")
#else
#define THEIA_SIMD_FP_CONTRACT
#endif

namespace theia {

struct __m256d {
  float64x2_t lo, hi;
};
using __m128d = float64x2_t;
using __m128 = float32x4_t;
using __m64 = float32x2_t;
struct __m256i {
  uint64x2_t lo, hi;
};

// ----------------------------------------------------------------------------
// Operators of the four wide pack, also with a double on either side.
// ----------------------------------------------------------------------------
#define THEIA_SIMD_OPERATOR(OP)                                              \
  THEIA_SIMD_INLINE __m256d operator OP(const __m256d a, const __m256d b) {  \
    THEIA_SIMD_FP_CONTRACT                                                   \
    return {a.lo OP b.lo, a.hi OP b.hi};                                     \
  }                                                                          \
  THEIA_SIMD_INLINE __m256d operator OP(const __m256d a, const double b) {   \
    THEIA_SIMD_FP_CONTRACT                                                   \
    const float64x2_t v = vdupq_n_f64(b);                                    \
    return {a.lo OP v, a.hi OP v};                                           \
  }                                                                          \
  THEIA_SIMD_INLINE __m256d operator OP(const double a, const __m256d b) {   \
    THEIA_SIMD_FP_CONTRACT                                                   \
    const float64x2_t v = vdupq_n_f64(a);                                    \
    return {v OP b.lo, v OP b.hi};                                           \
  }                                                                          \
  THEIA_SIMD_INLINE __m256d& operator OP##=(__m256d& a, const __m256d b) {   \
    a = a OP b;                                                              \
    return a;                                                                \
  }
THEIA_SIMD_OPERATOR(+)
THEIA_SIMD_OPERATOR(-)
THEIA_SIMD_OPERATOR(*)
THEIA_SIMD_OPERATOR(/)
#undef THEIA_SIMD_OPERATOR

THEIA_SIMD_INLINE __m256d operator-(const __m256d a) {
  return {vnegq_f64(a.lo), vnegq_f64(a.hi)};
}

// ----------------------------------------------------------------------------
// Four doubles.
// ----------------------------------------------------------------------------
THEIA_SIMD_INLINE __m256d _mm256_set1_pd(const double x) {
  return {vdupq_n_f64(x), vdupq_n_f64(x)};
}
THEIA_SIMD_INLINE __m256d _mm256_setzero_pd() { return _mm256_set1_pd(0.0); }
THEIA_SIMD_INLINE __m256d _mm256_setr_pd(const double a,
                                         const double b,
                                         const double c,
                                         const double d) {
  return {float64x2_t{a, b}, float64x2_t{c, d}};
}
THEIA_SIMD_INLINE __m256d _mm256_set_pd(const double d,
                                        const double c,
                                        const double b,
                                        const double a) {
  return _mm256_setr_pd(a, b, c, d);
}
THEIA_SIMD_INLINE __m256d _mm256_loadu_pd(const double* p) {
  return {vld1q_f64(p), vld1q_f64(p + 2)};
}
THEIA_SIMD_INLINE __m256d _mm256_load_pd(const double* p) {
  return _mm256_loadu_pd(p);
}
THEIA_SIMD_INLINE void _mm256_storeu_pd(double* p, const __m256d v) {
  vst1q_f64(p, v.lo);
  vst1q_f64(p + 2, v.hi);
}
THEIA_SIMD_INLINE void _mm256_store_pd(double* p, const __m256d v) {
  _mm256_storeu_pd(p, v);
}
THEIA_SIMD_INLINE __m256d _mm256_broadcast_sd(const double* p) {
  const float64x2_t v = vld1q_dup_f64(p);
  return {v, v};
}
THEIA_SIMD_INLINE __m256d _mm256_mul_pd(const __m256d a, const __m256d b) {
  return a * b;
}
THEIA_SIMD_INLINE __m256d _mm256_sqrt_pd(const __m256d a) {
  return {vsqrtq_f64(a.lo), vsqrtq_f64(a.hi)};
}
// a b + c
THEIA_SIMD_INLINE __m256d _mm256_fmadd_pd(const __m256d a,
                                          const __m256d b,
                                          const __m256d c) {
  return {vfmaq_f64(c.lo, a.lo, b.lo), vfmaq_f64(c.hi, a.hi, b.hi)};
}
// a b - c
THEIA_SIMD_INLINE __m256d _mm256_fmsub_pd(const __m256d a,
                                          const __m256d b,
                                          const __m256d c) {
  return {vfmaq_f64(vnegq_f64(c.lo), a.lo, b.lo),
          vfmaq_f64(vnegq_f64(c.hi), a.hi, b.hi)};
}
// c - a b
THEIA_SIMD_INLINE __m256d _mm256_fnmadd_pd(const __m256d a,
                                           const __m256d b,
                                           const __m256d c) {
  return {vfmsq_f64(c.lo, a.lo, b.lo), vfmsq_f64(c.hi, a.hi, b.hi)};
}
// (a0 + a1, b0 + b1, a2 + a3, b2 + b3)
THEIA_SIMD_INLINE __m256d _mm256_hadd_pd(const __m256d a, const __m256d b) {
  return {vpaddq_f64(a.lo, b.lo), vpaddq_f64(a.hi, b.hi)};
}

// Bitwise operations and comparisons. A comparison sets all bits of a lane.
namespace neon_internal {
THEIA_SIMD_INLINE uint64x2_t Bits(const float64x2_t x) {
  return vreinterpretq_u64_f64(x);
}
THEIA_SIMD_INLINE float64x2_t Value(const uint64x2_t x) {
  return vreinterpretq_f64_u64(x);
}
}  // namespace neon_internal

#define THEIA_SIMD_BITWISE(NAME, EXPRESSION)                             \
  THEIA_SIMD_INLINE __m256d NAME(const __m256d a, const __m256d b) {     \
    using neon_internal::Bits;                                           \
    using neon_internal::Value;                                          \
    const auto f = [](const uint64x2_t x, const uint64x2_t y) {          \
      return Value(EXPRESSION);                                          \
    };                                                                   \
    return {f(Bits(a.lo), Bits(b.lo)), f(Bits(a.hi), Bits(b.hi))};       \
  }
THEIA_SIMD_BITWISE(_mm256_and_pd, vandq_u64(x, y))
THEIA_SIMD_BITWISE(_mm256_or_pd, vorrq_u64(x, y))
THEIA_SIMD_BITWISE(_mm256_xor_pd, veorq_u64(x, y))
// !a && b
THEIA_SIMD_BITWISE(_mm256_andnot_pd, vbicq_u64(y, x))
#undef THEIA_SIMD_BITWISE

// The predicates the kernels use.
enum { _CMP_EQ_OQ, _CMP_LT_OQ, _CMP_LE_OQ, _CMP_GT_OQ, _CMP_NLT_UQ };

THEIA_SIMD_INLINE float64x2_t neon_compare(const float64x2_t a,
                                           const float64x2_t b,
                                           const int predicate) {
  using neon_internal::Value;
  switch (predicate) {
    case _CMP_EQ_OQ:
      return Value(vceqq_f64(a, b));
    case _CMP_LT_OQ:
      return Value(vcltq_f64(a, b));
    case _CMP_LE_OQ:
      return Value(vcleq_f64(a, b));
    case _CMP_GT_OQ:
      return Value(vcgtq_f64(a, b));
    default:  // !(a < b), true if an operand is NaN.
      return Value(veorq_u64(vcltq_f64(a, b), vdupq_n_u64(~0ull)));
  }
}
THEIA_SIMD_INLINE __m256d _mm256_cmp_pd(const __m256d a,
                                        const __m256d b,
                                        const int predicate) {
  return {neon_compare(a.lo, b.lo, predicate),
          neon_compare(a.hi, b.hi, predicate)};
}

// mask < 0 ? b : a per lane: only the sign bit of the mask counts.
THEIA_SIMD_INLINE __m256d _mm256_blendv_pd(const __m256d a,
                                           const __m256d b,
                                           const __m256d mask) {
  const auto sign = [](const float64x2_t m) {
    return vcltzq_s64(vreinterpretq_s64_f64(m));
  };
  return {vbslq_f64(sign(mask.lo), b.lo, a.lo),
          vbslq_f64(sign(mask.hi), b.hi, a.hi)};
}
// Bit i of imm selects lane i of b, else of a.
THEIA_SIMD_INLINE __m256d _mm256_blend_pd(const __m256d a,
                                          const __m256d b,
                                          const int imm) {
  const uint64x2_t lo = {(imm & 1) ? ~0ull : 0ull, (imm & 2) ? ~0ull : 0ull};
  const uint64x2_t hi = {(imm & 4) ? ~0ull : 0ull, (imm & 8) ? ~0ull : 0ull};
  return {vbslq_f64(lo, b.lo, a.lo), vbslq_f64(hi, b.hi, a.hi)};
}
THEIA_SIMD_INLINE int _mm256_movemask_pd(const __m256d a) {
  const uint64x2_t lo = vshrq_n_u64(neon_internal::Bits(a.lo), 63);
  const uint64x2_t hi = vshrq_n_u64(neon_internal::Bits(a.hi), 63);
  return static_cast<int>(vgetq_lane_u64(lo, 0) |
                          (vgetq_lane_u64(lo, 1) << 1) |
                          (vgetq_lane_u64(hi, 0) << 2) |
                          (vgetq_lane_u64(hi, 1) << 3));
}

// Lane i of the result is lane (imm >> 2 i) & 3 of a.
THEIA_SIMD_INLINE __m256d _mm256_permute4x64_pd(const __m256d a,
                                                const int imm) {
  double in[4];
  _mm256_storeu_pd(in, a);
  return _mm256_setr_pd(in[imm & 3],
                        in[(imm >> 2) & 3],
                        in[(imm >> 4) & 3],
                        in[(imm >> 6) & 3]);
}
THEIA_SIMD_INLINE __m256d _mm256_unpacklo_pd(const __m256d a, const __m256d b) {
  return {vzip1q_f64(a.lo, b.lo), vzip1q_f64(a.hi, b.hi)};
}
THEIA_SIMD_INLINE __m256d _mm256_unpackhi_pd(const __m256d a, const __m256d b) {
  return {vzip2q_f64(a.lo, b.lo), vzip2q_f64(a.hi, b.hi)};
}
// The halves 0x20: (a.lo, b.lo), 0x31: (a.hi, b.hi).
THEIA_SIMD_INLINE __m256d _mm256_permute2f128_pd(const __m256d a,
                                                 const __m256d b,
                                                 const int imm) {
  if (imm == 0x20) return {a.lo, b.lo};
  return {a.hi, b.hi};
}

THEIA_SIMD_INLINE __m128d _mm256_castpd256_pd128(const __m256d a) {
  return a.lo;
}
// The upper half is zero; x86 leaves it undefined.
THEIA_SIMD_INLINE __m256d _mm256_castpd128_pd256(const __m128d a) {
  return {a, vdupq_n_f64(0.0)};
}
THEIA_SIMD_INLINE __m128d _mm256_extractf128_pd(const __m256d a,
                                                const int half) {
  return half != 0 ? a.hi : a.lo;
}
THEIA_SIMD_INLINE __m256d _mm256_set_m128d(const __m128d hi,
                                           const __m128d lo) {
  return {lo, hi};
}
THEIA_SIMD_INLINE __m256d _mm256_cvtps_pd(const __m128 a) {
  return {vcvt_f64_f32(vget_low_f32(a)), vcvt_high_f64_f32(a)};
}
THEIA_SIMD_INLINE __m128 _mm256_cvtpd_ps(const __m256d a) {
  return vcvt_high_f32_f64(vcvt_f32_f64(a.lo), a.hi);
}

// Integer lane masks, used to build a mask from bits.
THEIA_SIMD_INLINE __m256i _mm256_set1_epi64x(const long long x) {
  const uint64x2_t v = vdupq_n_u64(static_cast<uint64_t>(x));
  return {v, v};
}
THEIA_SIMD_INLINE __m256i _mm256_setr_epi64x(const long long a,
                                             const long long b,
                                             const long long c,
                                             const long long d) {
  return {uint64x2_t{static_cast<uint64_t>(a), static_cast<uint64_t>(b)},
          uint64x2_t{static_cast<uint64_t>(c), static_cast<uint64_t>(d)}};
}
THEIA_SIMD_INLINE __m256i _mm256_and_si256(const __m256i a, const __m256i b) {
  return {vandq_u64(a.lo, b.lo), vandq_u64(a.hi, b.hi)};
}
THEIA_SIMD_INLINE __m256i _mm256_cmpeq_epi64(const __m256i a,
                                             const __m256i b) {
  return {vceqq_u64(a.lo, b.lo), vceqq_u64(a.hi, b.hi)};
}
THEIA_SIMD_INLINE __m256d _mm256_castsi256_pd(const __m256i a) {
  return {neon_internal::Value(a.lo), neon_internal::Value(a.hi)};
}

// ----------------------------------------------------------------------------
// Two doubles.
// ----------------------------------------------------------------------------
THEIA_SIMD_INLINE __m128d _mm_loadu_pd(const double* p) { return vld1q_f64(p); }
THEIA_SIMD_INLINE void _mm_storeu_pd(double* p, const __m128d v) {
  vst1q_f64(p, v);
}
THEIA_SIMD_INLINE __m128d _mm_add_pd(const __m128d a, const __m128d b) {
  return vaddq_f64(a, b);
}
THEIA_SIMD_INLINE __m128d _mm_sub_pd(const __m128d a, const __m128d b) {
  return vsubq_f64(a, b);
}
THEIA_SIMD_INLINE __m128d _mm_fmadd_pd(const __m128d a,
                                       const __m128d b,
                                       const __m128d c) {
  return vfmaq_f64(c, a, b);
}
// (x, 0)
THEIA_SIMD_INLINE __m128d _mm_load_sd(const double* p) {
  return vsetq_lane_f64(*p, vdupq_n_f64(0.0), 0);
}
THEIA_SIMD_INLINE void _mm_store_sd(double* p, const __m128d v) {
  *p = vgetq_lane_f64(v, 0);
}
// Scalar operations in the lower lane, the upper lane of a is kept.
THEIA_SIMD_INLINE __m128d _mm_add_sd(const __m128d a, const __m128d b) {
  return vsetq_lane_f64(vgetq_lane_f64(a, 0) + vgetq_lane_f64(b, 0), a, 0);
}
THEIA_SIMD_INLINE __m128d _mm_sub_sd(const __m128d a, const __m128d b) {
  return vsetq_lane_f64(vgetq_lane_f64(a, 0) - vgetq_lane_f64(b, 0), a, 0);
}

// ----------------------------------------------------------------------------
// Four and two floats.
// ----------------------------------------------------------------------------
THEIA_SIMD_INLINE __m128 _mm_setzero_ps() { return vdupq_n_f32(0.0f); }
THEIA_SIMD_INLINE __m128 _mm_setr_ps(const float a,
                                     const float b,
                                     const float c,
                                     const float d) {
  return float32x4_t{a, b, c, d};
}
THEIA_SIMD_INLINE __m128 _mm_loadu_ps(const float* p) { return vld1q_f32(p); }
THEIA_SIMD_INLINE __m128 _mm_load_ps(const float* p) { return vld1q_f32(p); }
THEIA_SIMD_INLINE void _mm_storeu_ps(float* p, const __m128 v) {
  vst1q_f32(p, v);
}
THEIA_SIMD_INLINE void _mm_store_ps(float* p, const __m128 v) {
  vst1q_f32(p, v);
}
THEIA_SIMD_INLINE __m128 _mm_add_ps(const __m128 a, const __m128 b) {
  return vaddq_f32(a, b);
}
THEIA_SIMD_INLINE __m128 _mm_sub_ps(const __m128 a, const __m128 b) {
  return vsubq_f32(a, b);
}
// (x, 0, 0, 0)
THEIA_SIMD_INLINE __m128 _mm_load_ss(const float* p) {
  return vsetq_lane_f32(*p, vdupq_n_f32(0.0f), 0);
}
THEIA_SIMD_INLINE void _mm_store_ss(float* p, const __m128 v) {
  *p = vgetq_lane_f32(v, 0);
}
// Loads and stores the two lower floats; a gives the upper two.
THEIA_SIMD_INLINE __m128 _mm_loadl_pi(const __m128 a, const __m64* p) {
  return vcombine_f32(vld1_f32(reinterpret_cast<const float*>(p)),
                      vget_high_f32(a));
}
THEIA_SIMD_INLINE void _mm_storel_pi(__m64* p, const __m128 v) {
  vst1_f32(reinterpret_cast<float*>(p), vget_low_f32(v));
}
// (a0, a1, b0, b1)
THEIA_SIMD_INLINE __m128 _mm_movelh_ps(const __m128 a, const __m128 b) {
  return vcombine_f32(vget_low_f32(a), vget_low_f32(b));
}
// (b2, b3, a2, a3)
THEIA_SIMD_INLINE __m128 _mm_movehl_ps(const __m128 a, const __m128 b) {
  return vcombine_f32(vget_high_f32(b), vget_high_f32(a));
}
THEIA_SIMD_INLINE __m128 _mm_cvtpd_ps(const __m128d a) {
  return vcombine_f32(vcvt_f32_f64(a), vdup_n_f32(0.0f));
}
THEIA_SIMD_INLINE __m128d _mm_castps_pd(const __m128 a) {
  return vreinterpretq_f64_f32(a);
}
THEIA_SIMD_INLINE __m128 _mm_castpd_ps(const __m128d a) {
  return vreinterpretq_f32_f64(a);
}

THEIA_SIMD_INLINE void neon_transpose4(float32x4_t& r0,
                                       float32x4_t& r1,
                                       float32x4_t& r2,
                                       float32x4_t& r3) {
  const float32x4x2_t t01 = vtrnq_f32(r0, r1);
  const float32x4x2_t t23 = vtrnq_f32(r2, r3);
  r0 = vcombine_f32(vget_low_f32(t01.val[0]), vget_low_f32(t23.val[0]));
  r1 = vcombine_f32(vget_low_f32(t01.val[1]), vget_low_f32(t23.val[1]));
  r2 = vcombine_f32(vget_high_f32(t01.val[0]), vget_high_f32(t23.val[0]));
  r3 = vcombine_f32(vget_high_f32(t01.val[1]), vget_high_f32(t23.val[1]));
}

}  // namespace theia

#define _MM_TRANSPOSE4_PS(r0, r1, r2, r3) \
  ::theia::neon_transpose4(r0, r1, r2, r3)

#endif  // THEIA_SFM_BUNDLE_ADJUSTMENT_SIMD_MATH_NEON_H_
