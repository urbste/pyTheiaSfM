// Copyright (C) 2026 TheiaSfM Contributors.
// All rights reserved. BSD license, see license.txt.
//
// SIMD kernels of RelativePoseSampsonRefiner for x86-64 (AVX2 and FMA) and
// aarch64 (NEON). They give the robust cost and the normal equations of the
// scalar code up to rounding; a whole pack of correspondences is processed at
// a time and no 9 x 5 product of derivatives is formed. Only to be called if
// avx2::KernelsEnabled().

#ifndef THEIA_SFM_POSE_REFINE_RELATIVE_POSE_KERNELS_H_
#define THEIA_SFM_POSE_REFINE_RELATIVE_POSE_KERNELS_H_

#include "theia/math/lmlsq/robust_loss.h"
#include "theia/sfm/bundle_adjustment/simd_math_avx2.h"

#ifdef THEIA_SIMD_MATH

#include <Eigen/Core>
#include <cstddef>

namespace theia {
namespace sampson_kernels {

// Sums over all correspondences. jtj is the lower triangle, row by row.
struct Sums {
  double jtj[15];
  double jtr[5];
  double cost;   // sum of the losses
  double count;  // number of correspondences with a nonzero weight
};

constexpr int kPackSize = 4;

// Four interleaved points to their x and y coordinates. The order of the lanes
// is not that of the points, but the same for every call.
THEIA_AVX2_INLINE void LoadPoints(const double* p, __m256d* x, __m256d* y) {
  const __m256d a = _mm256_loadu_pd(p);
  const __m256d b = _mm256_loadu_pd(p + 4);
  *x = _mm256_unpacklo_pd(a, b);
  *y = _mm256_unpackhi_pd(a, b);
}

THEIA_AVX2_INLINE double LaneSum(const __m256d a) {
  double v[4];
  _mm256_storeu_pd(v, a);
  return (v[0] + v[1]) + (v[2] + v[3]);
}

// Linear interpolation of two tables at u >= 0, inside the tables.
#ifdef THEIA_SIMD_MATH_X86_AVX2
THEIA_AVX2_INLINE void Interpolate(const double* table0,
                                   const double* table1,
                                   const __m256d u,
                                   __m256d* v0,
                                   __m256d* v1) {
  const __m128i idx = _mm256_cvttpd_epi32(u);
  const int i0 = _mm_cvtsi128_si32(idx);
  const int i1 = _mm_extract_epi32(idx, 1);
  const int i2 = _mm_extract_epi32(idx, 2);
  const int i3 = _mm_extract_epi32(idx, 3);
  const __m256d frac = u - _mm256_cvtepi32_pd(idx);
  const auto at = [&](const double* t) __attribute__((target("avx2,fma"))) {
    const __m256d a = _mm256_insertf128_pd(
        _mm256_castpd128_pd256(_mm_loadu_pd(t + i0)), _mm_loadu_pd(t + i2), 1);
    const __m256d b = _mm256_insertf128_pd(
        _mm256_castpd128_pd256(_mm_loadu_pd(t + i1)), _mm_loadu_pd(t + i3), 1);
    const __m256d lo = _mm256_unpacklo_pd(a, b);
    return lo + frac * (_mm256_unpackhi_pd(a, b) - lo);
  };
  *v0 = at(table0);
  *v1 = at(table1);
}
#else
// One half of a pack.
THEIA_AVX2_INLINE void Interpolate2(const double* table0,
                                    const double* table1,
                                    const float64x2_t u,
                                    float64x2_t* v0,
                                    float64x2_t* v1) {
  const int64x2_t idx = vcvtq_s64_f64(u);
  const int64_t i0 = vgetq_lane_s64(idx, 0);
  const int64_t i1 = vgetq_lane_s64(idx, 1);
  const float64x2_t frac = vsubq_f64(u, vcvtq_f64_s64(idx));
  const auto at = [&](const double* t) {
    const float64x2_t a = vld1q_f64(t + i0);
    const float64x2_t b = vld1q_f64(t + i1);
    const float64x2_t lo = vzip1q_f64(a, b);
    return vfmaq_f64(lo, frac, vsubq_f64(vzip2q_f64(a, b), lo));
  };
  *v0 = at(table0);
  *v1 = at(table1);
}

THEIA_AVX2_INLINE void Interpolate(const double* table0,
                                   const double* table1,
                                   const __m256d u,
                                   __m256d* v0,
                                   __m256d* v1) {
  Interpolate2(table0, table1, u.lo, &v0->lo, &v1->lo);
  Interpolate2(table0, table1, u.hi, &v0->hi, &v1->hi);
}
#endif

// ----------------------------------------------------------------------------
// The kernel.
// ----------------------------------------------------------------------------
struct Constants {
  __m256d E[3][3];
  // Derivatives of E with respect to the two translation parameters.
  __m256d D[2][3][3];
  __m256d threshold, scale, table_size, loss_end;
  __m256d zero, one;
  const double* loss_table;
  const double* weight_table;
};

struct Accumulators {
  __m256d jtj[15];
  __m256d jtr[5];
  __m256d cost, count;
};

// Adds one pack of correspondences (a, b) <-> (c, d). Lanes which are not set
// in valid are ignored.
template <bool kJacobian, bool kCost, bool kTable>
THEIA_AVX2_INLINE void AddPack(const Constants& k,
                               const __m256d a,
                               const __m256d b,
                               const __m256d c,
                               const __m256d d,
                               const __m256d valid,
                               Accumulators* acc) {
  // e = E x1, f = E^T x2, C = x2^T E x1.
  const __m256d e0 = k.E[0][0] * a + k.E[0][1] * b + k.E[0][2];
  const __m256d e1 = k.E[1][0] * a + k.E[1][1] * b + k.E[1][2];
  const __m256d e2 = k.E[2][0] * a + k.E[2][1] * b + k.E[2][2];
  const __m256d f0 = k.E[0][0] * c + k.E[1][0] * d + k.E[2][0];
  const __m256d f1 = k.E[0][1] * c + k.E[1][1] * d + k.E[2][1];
  const __m256d C = c * e0 + d * e1 + e2;
  // The squared Sampson error is r2 = C^2 / nsq. Neither it nor the normal
  // equations need the square root of nsq.
  const __m256d inv = k.one / (e0 * e0 + e1 * e1 + (f0 * f0 + f1 * f1));
  const __m256d s = C * inv;
  const __m256d r2 = C * s;

  __m256d weight = k.zero, loss = k.zero;
  if constexpr (kTable) {
    const __m256d u = r2 * k.scale;
    const __m256d inside = avx2::Lt(u, k.table_size);
    __m256d w, l;
    Interpolate(
        k.weight_table, k.loss_table, avx2::And(inside, u), &w, &l);
    weight = avx2::And(inside, w);
    loss = avx2::Select(inside, l * k.threshold, k.loss_end);
  } else {
    weight = avx2::And(avx2::Lt(r2, k.threshold), k.one);
    // std::min(r2, threshold), also for a NaN.
    loss = avx2::Select(avx2::Lt(k.threshold, r2), k.threshold, r2);
  }
  if constexpr (kCost) {
    acc->cost += avx2::And(valid, loss);
  }
  if constexpr (kJacobian) {
    weight = avx2::And(valid, weight);
    const __m256d used = avx2::Lt(k.zero, weight);
    acc->count += avx2::And(used, k.one);

    // J is nsq^(1/2) times the derivative of r.
    __m256d J[5];
    // Rotation: x1 x (f - s g) + s f x (f0, f1, 0), g = E^T (e0, e1, 0).
    const __m256d f2 = k.E[0][2] * c + k.E[1][2] * d + k.E[2][2];
    const __m256d h0 = f0 - s * (k.E[0][0] * e0 + k.E[1][0] * e1);
    const __m256d h1 = f1 - s * (k.E[0][1] * e0 + k.E[1][1] * e1);
    const __m256d h2 = f2 - s * (k.E[0][2] * e0 + k.E[1][2] * e1);
    const __m256d sf2 = s * f2;
    J[0] = b * h2 - h1 - f1 * sf2;
    J[1] = h0 - a * h2 + f0 * sf2;
    J[2] = a * h1 - b * h0;
    // Translation.
    const __m256d p0 = c - s * e0;
    const __m256d p1 = d - s * e1;
    for (int i = 0; i < 2; ++i) {
      const auto& D = k.D[i];
      const __m256d m0 = D[0][0] * a + D[0][1] * b + D[0][2];
      const __m256d m1 = D[1][0] * a + D[1][1] * b + D[1][2];
      const __m256d m2 = D[2][0] * a + D[2][1] * b + D[2][2];
      const __m256d n0 = D[0][0] * c + D[1][0] * d + D[2][0];
      const __m256d n1 = D[0][1] * c + D[1][1] * d + D[2][1];
      J[3 + i] = p0 * m0 + p1 * m1 + m2 - s * (f0 * n0 + f1 * n1);
    }

    // A zero gradient (nsq = 0) gives a NaN J, which must not reach the sums.
    for (int i = 0; i < 5; ++i) J[i] = avx2::And(used, J[i]);
    const __m256d w_JtJ = avx2::And(used, weight * inv);
    const __m256d w_Jtr = avx2::And(used, weight * s);
    for (int i = 0, n = 0; i < 5; ++i) {
      const __m256d wJ = w_JtJ * J[i];
      for (int j = 0; j <= i; ++j, ++n) acc->jtj[n] += wJ * J[j];
      acc->jtr[i] += w_Jtr * J[i];
    }
  }
}

template <bool kJacobian, bool kCost, bool kTable>
THEIA_AVX2 __attribute__((noinline)) void Accumulate(
    const Eigen::Matrix3d& E,
    const Eigen::Matrix3d* dE,  // two, only used with kJacobian
    const LossKernelData& loss,
    const double* x1,
    const double* x2,
    const size_t num_points,
    Sums* sums) {
  Constants k;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      k.E[i][j] = avx2::Set1(E(i, j));
      if constexpr (kJacobian) {
        k.D[0][i][j] = avx2::Set1(dE[0](i, j));
        k.D[1][i][j] = avx2::Set1(dE[1](i, j));
      }
    }
  }
  k.threshold = avx2::Set1(loss.squared_threshold);
  k.zero = avx2::Set1(0.0);
  k.one = avx2::Set1(1.0);
  if constexpr (kTable) {
    k.scale = avx2::Set1(loss.scale);
    k.table_size = avx2::Set1(loss.table_size);
    k.loss_end =
        avx2::Set1(loss.loss_table[loss.table_size] * loss.squared_threshold);
    k.loss_table = loss.loss_table;
    k.weight_table = loss.weight_table;
  }

  Accumulators acc;
  for (__m256d& v : acc.jtj) v = k.zero;
  for (__m256d& v : acc.jtr) v = k.zero;
  acc.cost = k.zero;
  acc.count = k.zero;

  const __m256d all = avx2::Lt(k.zero, k.one);
  __m256d a, b, c, d;
  size_t i = 0;
  for (; i + kPackSize <= num_points; i += kPackSize) {
    LoadPoints(x1 + 2 * i, &a, &b);
    LoadPoints(x2 + 2 * i, &c, &d);
    AddPack<kJacobian, kCost, kTable>(k, a, b, c, d, all, &acc);
  }
  if (i < num_points) {
    // The remaining points, padded to a full pack.
    double p1[2 * kPackSize] = {}, p2[2 * kPackSize] = {};
    double flag[2 * kPackSize] = {};
    for (size_t j = 0; i + j < num_points; ++j) {
      for (int m = 0; m < 2; ++m) {
        p1[2 * j + m] = x1[2 * (i + j) + m];
        p2[2 * j + m] = x2[2 * (i + j) + m];
        flag[2 * j + m] = 1.0;
      }
    }
    __m256d valid, unused;
    LoadPoints(flag, &valid, &unused);
    LoadPoints(p1, &a, &b);
    LoadPoints(p2, &c, &d);
    AddPack<kJacobian, kCost, kTable>(
        k, a, b, c, d, avx2::Lt(k.zero, valid), &acc);
  }

  if constexpr (kJacobian) {
    for (int n = 0; n < 15; ++n) sums->jtj[n] = LaneSum(acc.jtj[n]);
    for (int n = 0; n < 5; ++n) sums->jtr[n] = LaneSum(acc.jtr[n]);
    sums->count = LaneSum(acc.count);
  }
  if constexpr (kCost) sums->cost = LaneSum(acc.cost);
}

}  // namespace sampson_kernels
}  // namespace theia

#endif  // THEIA_SIMD_MATH

#endif  // THEIA_SFM_POSE_REFINE_RELATIVE_POSE_KERNELS_H_
