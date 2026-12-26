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

#ifndef THEIA_SFM_BUNDLE_ADJUSTMENT_CAMERA_PROJECTION_AVX2_H_
#define THEIA_SFM_BUNDLE_ADJUSTMENT_CAMERA_PROJECTION_AVX2_H_

// AVX2 versions of analytic::AnalyticModel<>::Project
// (analytic_reprojection_error.h) for four observations at once, for all camera
// models of the native bundle adjusters. The math, the branches and the
// parameter order are those of the scalar code, which is the reference. All
// branches are evaluated and blended per lane.
//
// The four lanes use the same camera model, each with its own intrinsics. The
// outputs of a lane whose validity bit is zero are unspecified.
//
// Usage, one loop instantiated per model so that the kernel inlines:
//
//   template <class Model>
//   THEIA_AVX2 void Loop(...) {
//     IntrinsicsAvx2<Model> K;
//     ProjectionAvx2<Model::kIntrinsicsSize> proj;
//     for (...) {  // four observations
//       LoadIntrinsics(K_ptr, &K);  // or once: BroadcastIntrinsics(K, &K)
//       const int valid = ProjectAvx2<ProjectionOutput::kPixelJq,
//                                     ProjectionGuard::kFastBundleAdjuster>(
//           K, qx, qy, qz, &proj);
//       ...
//     }
//   }
//   DispatchCameraModel(type, [&](auto tag) {
//     Loop<typename decltype(tag)::type>(...);
//   });
//
// ProjectBatchAvx2() instead selects the model for every batch.

#include "theia/sfm/bundle_adjustment/analytic_reprojection_error.h"
#include "theia/sfm/bundle_adjustment/simd_math_avx2.h"
#include "theia/sfm/camera/camera_intrinsics_model_type.h"

#ifdef THEIA_SIMD_MATH_X86_AVX2
#define THEIA_CAMERA_PROJECTION_AVX2 1

namespace theia {
namespace avx2 {

enum class ProjectionOutput {
  kPixel,      // residual only
  kPixelJq,    // and d pixel / d q (2x3)
  kPixelJqJk,  // and d pixel / d intrinsics (2xN)
};

// Which scalar function the validity mask and the math of a lane reproduce.
enum class ProjectionGuard {
  // AnalyticModel<>::Project. Only DOUBLE_SPHERE rejects points.
  kAnalytic,
  // ProjectGenericCamera of fast_bundle_adjuster.cc. PINHOLE is not guarded.
  // DIVISION_UNDISTORTION rejects |qz| < 1e-12 and uses ProjectDivisionScalar,
  // which differs from the analytic model (no series, identity if the
  // discriminant is <= 0) and has no JK. No finiteness check.
  kFastBundleAdjuster,
  // ProjectGenericCamera of fast_rig_bundle_adjuster.cc: rejects |q|^2 < 1e-8,
  // for the not ray based models |qz| < 1e-12, and non finite pixels.
  kFastRigBundleAdjuster,
  // ProjectCameraWithJK of fast_bundle_adjuster_intrinsics.cc: the ray based
  // models (FISHEYE, DOUBLE_SPHERE, EXTENDED_UNIFIED) reject |q|^2 < 1e-24, the
  // others |qz| < 1e-12. Rejects non finite pixels.
  kFastIntrinsicsBundleAdjuster,
};

constexpr int kMaxProjectionIntrinsics = 16;  // RAD_TAN_THIN_PRISM_FISHEYE

template <class Model>
struct IntrinsicsAvx2 {
  static constexpr int N = Model::kIntrinsicsSize;
  __m256d k[N];
  // FOV: tan(omega / 2). Unused otherwise.
  __m256d tan_half_omega;
};

template <int N>
struct ProjectionAvx2 {
  __m256d px, py;
  __m256d jq[2][3];
  __m256d jk[2][N];  // first Model::kIntrinsicsSize columns
  __m256d valid;     // lane mask, the return value as a vector
};

namespace internal {

struct DivisionTag {};
template <class P>
P PolicyOfModel(const analytic::Projector<P>*);
DivisionTag PolicyOfModel(const analytic::DivisionProjector*);
template <class Model>
using Policy = decltype(PolicyOfModel(
    static_cast<const analytic::AnalyticModel<Model>*>(nullptr)));

template <class A, class B>
struct IsSame {
  static constexpr bool value = false;
};
template <class A>
struct IsSame<A, A> {
  static constexpr bool value = true;
};

THEIA_AVX2_INLINE __m256d AllLanes() {
  return Eq(Zero(), Zero());
}

// Distort() of the scalar policy P. Din = d d / d in, Dp = d d / d e. Returns
// the mask of accepted lanes.
template <class P>
struct Distortion;

template <>
struct Distortion<analytic::PinholePolicy> {
  template <bool kJq, bool kJk>
  static THEIA_AVX2_INLINE __m256d Run(const __m256d* e,
                                       const __m256d& /*aux*/,
                                       const __m256d* in,
                                       __m256d d[2],
                                       __m256d Din[2][2],
                                       __m256d Dp[2][2]) {
    const __m256d u = in[0], v = in[1], k1 = e[0], k2 = e[1];
    const __m256d r2 = u * u + v * v;
    const __m256d dd = 1.0 + r2 * (k1 + k2 * r2);
    d[0] = u * dd;
    d[1] = v * dd;
    if constexpr (kJq) {
      const __m256d dr = k1 + 2.0 * k2 * r2;
      Din[0][0] = dd + 2.0 * u * u * dr;
      Din[0][1] = 2.0 * u * v * dr;
      Din[1][0] = Din[0][1];
      Din[1][1] = dd + 2.0 * v * v * dr;
    }
    if constexpr (kJk) {
      Dp[0][0] = u * r2;
      Dp[0][1] = u * r2 * r2;
      Dp[1][0] = v * r2;
      Dp[1][1] = v * r2 * r2;
    }
    return AllLanes();
  }
};

template <>
struct Distortion<analytic::RadTanPolicy> {
  template <bool kJq, bool kJk>
  static THEIA_AVX2_INLINE __m256d Run(const __m256d* e,
                                       const __m256d& /*aux*/,
                                       const __m256d* in,
                                       __m256d d[2],
                                       __m256d Din[2][2],
                                       __m256d Dp[2][5]) {
    const __m256d u = in[0], v = in[1];
    const __m256d k1 = e[0], k2 = e[1], k3 = e[2], t1 = e[3], t2 = e[4];
    const __m256d r2 = u * u + v * v, r4 = r2 * r2, r6 = r4 * r2;
    const __m256d rd = 1.0 + k1 * r2 + k2 * r4 + k3 * r6;
    d[0] = u * rd + t2 * (r2 + 2.0 * u * u) + 2.0 * t1 * u * v;
    d[1] = v * rd + t1 * (r2 + 2.0 * v * v) + 2.0 * t2 * u * v;
    if constexpr (kJq) {
      const __m256d dr = k1 + 2.0 * k2 * r2 + 3.0 * k3 * r4;
      const __m256d off = 2.0 * u * v * dr + 2.0 * t2 * v + 2.0 * t1 * u;
      Din[0][0] = rd + 2.0 * u * u * dr + 6.0 * t2 * u + 2.0 * t1 * v;
      Din[0][1] = off;
      Din[1][0] = off;
      Din[1][1] = rd + 2.0 * v * v * dr + 6.0 * t1 * v + 2.0 * t2 * u;
    }
    if constexpr (kJk) {
      const __m256d uv2 = 2.0 * u * v;
      Dp[0][0] = u * r2;
      Dp[0][1] = u * r4;
      Dp[0][2] = u * r6;
      Dp[0][3] = uv2;
      Dp[0][4] = r2 + 2.0 * u * u;
      Dp[1][0] = v * r2;
      Dp[1][1] = v * r4;
      Dp[1][2] = v * r6;
      Dp[1][3] = r2 + 2.0 * v * v;
      Dp[1][4] = uv2;
    }
    return AllLanes();
  }
};

template <>
struct Distortion<analytic::FullOpenCVPolicy> {
  template <bool kJq, bool kJk>
  static THEIA_AVX2_INLINE __m256d Run(const __m256d* e,
                                       const __m256d& /*aux*/,
                                       const __m256d* in,
                                       __m256d d[2],
                                       __m256d Din[2][2],
                                       __m256d Dp[2][8]) {
    const __m256d u = in[0], v = in[1];
    const __m256d k1 = e[0], k2 = e[1], p1 = e[2], p2 = e[3], k3 = e[4],
                  k4 = e[5], k5 = e[6], k6 = e[7];
    const __m256d r2 = u * u + v * v, r4 = r2 * r2, r6 = r4 * r2;
    const __m256d num = 1.0 + k1 * r2 + k2 * r4 + k3 * r6;
    const __m256d den = 1.0 + k4 * r2 + k5 * r4 + k6 * r6;
    const __m256d rad = num / den;
    d[0] = u * rad + 2.0 * p1 * u * v + p2 * (r2 + 2.0 * u * u);
    d[1] = v * rad + 2.0 * p2 * u * v + p1 * (r2 + 2.0 * v * v);
    if constexpr (kJq) {
      const __m256d dnum = k1 + 2.0 * k2 * r2 + 3.0 * k3 * r4;
      const __m256d dden = k4 + 2.0 * k5 * r2 + 3.0 * k6 * r4;
      const __m256d drad = (dnum * den - num * dden) / (den * den);
      const __m256d off = 2.0 * u * v * drad + 2.0 * p1 * u + 2.0 * p2 * v;
      Din[0][0] = rad + 2.0 * u * u * drad + 2.0 * p1 * v + 6.0 * p2 * u;
      Din[0][1] = off;
      Din[1][0] = off;
      Din[1][1] = rad + 2.0 * v * v * drad + 2.0 * p2 * u + 6.0 * p1 * v;
    }
    if constexpr (kJk) {
      const __m256d i1 = 1.0 / den, i2 = -num / (den * den);
      const __m256d uv2 = 2.0 * u * v;
      const __m256d radius[2] = {u, v};
      for (int r = 0; r < 2; ++r) {
        const __m256d a = radius[r];
        Dp[r][0] = a * r2 * i1;
        Dp[r][1] = a * r4 * i1;
        Dp[r][4] = a * r6 * i1;
        Dp[r][5] = a * r2 * i2;
        Dp[r][6] = a * r4 * i2;
        Dp[r][7] = a * r6 * i2;
      }
      Dp[0][2] = uv2;
      Dp[0][3] = r2 + 2.0 * u * u;
      Dp[1][2] = r2 + 2.0 * v * v;
      Dp[1][3] = uv2;
    }
    return AllLanes();
  }
};

template <>
struct Distortion<analytic::FovPolicy> {
  template <bool kJq, bool kJk>
  static THEIA_AVX2_INLINE __m256d Run(const __m256d* e,
                                       const __m256d& tan_half_omega,
                                       const __m256d* in,
                                       __m256d d[2],
                                       __m256d Din[2][2],
                                       __m256d Dp[2][1]) {
    const __m256d u = in[0], v = in[1], w = e[0];
    const __m256d t = tan_half_omega;
    const __m256d r2 = Rounded(u * u) + Rounded(v * v);
    // w < 1e-3: series in omega. r2 < 1e-3: series in r. Otherwise atan.
    const __m256d small_w = Lt(w, Set1(1e-3));
    const __m256d small_r = Lt(r2, Set1(1e-3));

    const __m256d r = Sqrt(r2);
    const __m256d A = 2.0 * r * t;
    const __m256d at = Atan(A);
    __m256d rd = at / (r * w);
    rd = Select(small_r,
                (-2.0 * t * (4.0 * r2 * t * t - 3.0)) / (3.0 * w), rd);
    rd = Select(small_w, (w * w * r2) / 3.0 - w * w / 12.0 + 1.0, rd);
    d[0] = rd * u;
    d[1] = rd * v;
    if constexpr (kJq) {
      const __m256d q = 2.0 * t / (1.0 + A * A);
      const __m256d drd_dr = (Rounded(q * r) - at) / (r * r * w);
      __m256d drd_dr2 = drd_dr / (2.0 * r);
      drd_dr2 = Select(small_r, -(8.0 / 3.0) * t * t * t / w, drd_dr2);
      drd_dr2 = Select(small_w, w * w / 3.0, drd_dr2);
      Din[0][0] = rd + Rounded(2.0 * u * u * drd_dr2);
      Din[0][1] = 2.0 * u * v * drd_dr2;
      Din[1][0] = Din[0][1];
      Din[1][1] = rd + Rounded(2.0 * v * v * drd_dr2);
    }
    if constexpr (kJk) {
      const __m256d large =
          Rounded((1.0 + t * t) / ((1.0 + A * A) * w)) -
          Rounded(at / (r * w * w));
      const __m256d series =
          Rounded((1.0 + t * t) / w) - Rounded(2.0 * t / (w * w)) -
          (8.0 / 3.0) * r2 *
              (Rounded(1.5 * t * t * (1.0 + t * t) / w) -
               Rounded(t * t * t / (w * w)));
      __m256d drd_dw = Select(small_r, series, large);
      drd_dw = Select(small_w,
                      Rounded(2.0 * w * r2 / 3.0) - Rounded(w / 6.0), drd_dw);
      Dp[0][0] = u * drd_dw;
      Dp[1][0] = v * drd_dw;
    }
    return AllLanes();
  }
};

template <>
struct Distortion<analytic::RadialFisheyePolicy> {
  template <bool kJq, bool kJk>
  static THEIA_AVX2_INLINE __m256d Run(const __m256d* e,
                                       const __m256d& /*aux*/,
                                       const __m256d* in,
                                       __m256d d[2],
                                       __m256d Din[2][2],
                                       __m256d Dp[2][2]) {
    const __m256d u = in[0], v = in[1], k1 = e[0], k2 = e[1];
    const __m256d t2 = u * u + v * v, t4 = t2 * t2;
    const __m256d radial = k1 * t2 + k2 * t4;
    d[0] = u + u * radial;
    d[1] = v + v * radial;
    if constexpr (kJq) {
      const __m256d dr = k1 + 2.0 * k2 * t2;
      Din[0][0] = 1.0 + radial + 2.0 * u * u * dr;
      Din[0][1] = 2.0 * u * v * dr;
      Din[1][0] = Din[0][1];
      Din[1][1] = 1.0 + radial + 2.0 * v * v * dr;
    }
    if constexpr (kJk) {
      Dp[0][0] = u * t2;
      Dp[0][1] = u * t4;
      Dp[1][0] = v * t2;
      Dp[1][1] = v * t4;
    }
    return AllLanes();
  }
};

template <>
struct Distortion<analytic::ThinPrismFisheyePolicy> {
  template <bool kJq, bool kJk>
  static THEIA_AVX2_INLINE __m256d Run(const __m256d* e,
                                       const __m256d& /*aux*/,
                                       const __m256d* in,
                                       __m256d d[2],
                                       __m256d Din[2][2],
                                       __m256d Dp[2][8]) {
    const __m256d u = in[0], v = in[1];
    const __m256d k1 = e[0], k2 = e[1], p1 = e[2], p2 = e[3], k3 = e[4],
                  k4 = e[5], sx1 = e[6], sy1 = e[7];
    const __m256d r2 = u * u + v * v, r4 = r2 * r2, r6 = r4 * r2, r8 = r6 * r2;
    const __m256d radial = k1 * r2 + k2 * r4 + k3 * r6 + k4 * r8;
    d[0] = u + u * radial + 2.0 * p1 * u * v + p2 * (r2 + 2.0 * u * u) +
           sx1 * r2;
    d[1] = v + v * radial + 2.0 * p2 * u * v + p1 * (r2 + 2.0 * v * v) +
           sy1 * r2;
    if constexpr (kJq) {
      const __m256d dr =
          k1 + 2.0 * k2 * r2 + 3.0 * k3 * r4 + 4.0 * k4 * r6;
      Din[0][0] = 1.0 + radial + 2.0 * u * u * dr + 2.0 * p1 * v +
                  6.0 * p2 * u + 2.0 * sx1 * u;
      Din[0][1] =
          2.0 * u * v * dr + 2.0 * p1 * u + 2.0 * p2 * v + 2.0 * sx1 * v;
      Din[1][0] =
          2.0 * u * v * dr + 2.0 * p2 * v + 2.0 * p1 * u + 2.0 * sy1 * u;
      Din[1][1] = 1.0 + radial + 2.0 * v * v * dr + 2.0 * p2 * u +
                  6.0 * p1 * v + 2.0 * sy1 * v;
    }
    if constexpr (kJk) {
      const __m256d uv2 = 2.0 * u * v;
      const __m256d radius[2] = {u, v};
      for (int r = 0; r < 2; ++r) {
        const __m256d a = radius[r];
        Dp[r][0] = a * r2;
        Dp[r][1] = a * r4;
        Dp[r][4] = a * r6;
        Dp[r][5] = a * r8;
      }
      Dp[0][2] = uv2;
      Dp[0][3] = r2 + 2.0 * u * u;
      Dp[0][6] = r2;
      Dp[0][7] = Zero();
      Dp[1][2] = r2 + 2.0 * v * v;
      Dp[1][3] = uv2;
      Dp[1][6] = Zero();
      Dp[1][7] = r2;
    }
    return AllLanes();
  }
};

template <>
struct Distortion<analytic::RadTanThinPrismFisheyePolicy> {
  template <bool kJq, bool kJk>
  static THEIA_AVX2_INLINE __m256d Run(const __m256d* e,
                                       const __m256d& /*aux*/,
                                       const __m256d* in,
                                       __m256d d[2],
                                       __m256d Din[2][2],
                                       __m256d Dp[2][12]) {
    const __m256d u = in[0], v = in[1];
    const __m256d th2 = u * u + v * v;
    __m256d th_pow[7];  // th2^i
    th_pow[0] = Set1(1.0);
    __m256d th = Set1(1.0), dth = Zero();
    for (int i = 0; i < 6; ++i) {
      th_pow[i + 1] = th_pow[i] * th2;
      th += e[i] * th_pow[i + 1];
      if constexpr (kJq) dth += (i + 1.0) * e[i] * th_pow[i];
    }
    const __m256d p0 = e[6], p1 = e[7], s0 = e[8], s1 = e[9], s2 = e[10],
                  s3 = e[11];
    const __m256d X = th * u, Y = th * v;
    const __m256d X2 = X * X, Y2 = Y * Y, XY = X * Y, R = X2 + Y2;
    d[0] = X + 2.0 * p1 * XY + p0 * (R + 2.0 * X2) + s0 * R + s1 * R * R;
    d[1] = Y + 2.0 * p0 * XY + p1 * (R + 2.0 * Y2) + s2 * R + s3 * R * R;
    if constexpr (kJq) {
      __m256d dF[2][2];  // d d / d (X, Y)
      dF[0][0] = 1.0 + 2.0 * p1 * Y + 6.0 * p0 * X + 2.0 * s0 * X +
                 4.0 * s1 * X * R;
      dF[0][1] = 2.0 * p1 * X + 2.0 * p0 * Y + 2.0 * s0 * Y + 4.0 * s1 * Y * R;
      dF[1][0] = 2.0 * p0 * Y + 2.0 * p1 * X + 2.0 * s2 * X + 4.0 * s3 * X * R;
      dF[1][1] = 1.0 + 2.0 * p0 * X + 6.0 * p1 * Y + 2.0 * s2 * Y +
                 4.0 * s3 * Y * R;
      // d (X, Y) / d (u, v)
      const __m256d a00 = th + 2.0 * u * u * dth;
      const __m256d a01 = 2.0 * u * v * dth;
      const __m256d a11 = th + 2.0 * v * v * dth;
      for (int r = 0; r < 2; ++r) {
        Din[r][0] = dF[r][0] * a00 + dF[r][1] * a01;
        Din[r][1] = dF[r][0] * a01 + dF[r][1] * a11;
      }
      if constexpr (kJk) {
        for (int i = 0; i < 6; ++i) {
          const __m256d a = u * th_pow[i + 1], b = v * th_pow[i + 1];
          Dp[0][i] = dF[0][0] * a + dF[0][1] * b;
          Dp[1][i] = dF[1][0] * a + dF[1][1] * b;
        }
        Dp[0][6] = 3.0 * X2 + Y2;
        Dp[1][6] = 2.0 * XY;
        Dp[0][7] = 2.0 * XY;
        Dp[1][7] = X2 + 3.0 * Y2;
        Dp[0][8] = R;
        Dp[0][9] = R * R;
        Dp[0][10] = Zero();
        Dp[0][11] = Zero();
        Dp[1][8] = Zero();
        Dp[1][9] = Zero();
        Dp[1][10] = R;
        Dp[1][11] = R * R;
      }
    }
    return AllLanes();
  }
};

// Ray based; Din is 2x3.
template <>
struct Distortion<analytic::FisheyePolicy> {
  template <bool kJq, bool kJk>
  static THEIA_AVX2_INLINE __m256d Run(const __m256d* e,
                                       const __m256d& /*aux*/,
                                       const __m256d* q,
                                       __m256d d[2],
                                       __m256d Dq[2][3],
                                       __m256d Dp[2][4]) {
    const __m256d x = q[0], y = q[1], z = q[2];
    const __m256d r2 = Rounded(x * x) + Rounded(y * y);
    // On the optical axis the model only projects, (x, y) / z, also for z < 0.
    // The camera center (z = 0) is passed through.
    const __m256d axis = Le(r2, Set1(1e-16) * z * z);
    const __m256d depth = Select(Eq(z, Zero()), Set1(1.0), z);
    const __m256d xn = x / depth, yn = y / depth;
    const __m256d r = Sqrt(r2);
    const __m256d az = Abs(z);
    const __m256d theta = Atan2(r, az);
    const __m256d th2 = theta * theta;
    const __m256d poly =
        1.0 + th2 * (e[0] + th2 * (e[1] + th2 * (e[2] + th2 * e[3])));
    const __m256d thd = theta * poly;
    const __m256d sgn = Select(Lt(z, Zero()), Set1(-1.0), Set1(1.0));
    const __m256d g = sgn * thd / r;
    d[0] = Select(axis, xn, g * x);
    d[1] = Select(axis, yn, g * y);
    if constexpr (kJq) {
      const __m256d denom = r2 + z * z;
      const __m256d dth_dr = az / denom;
      const __m256d dth_dz = -sgn * r / denom;
      const __m256d P1 =
          1.0 +
          th2 * (3.0 * e[0] +
                 th2 * (5.0 * e[1] + th2 * (7.0 * e[2] + th2 * 9.0 * e[3])));
      const __m256d dg_dr = sgn * (P1 * dth_dr / r - thd / r2);
      const __m256d dg_dz = sgn * P1 * dth_dz / r;
      const __m256d zero = Zero(), iz = 1.0 / depth;
      Dq[0][0] = Select(axis, iz, g + x * dg_dr * x / r);
      Dq[0][1] = Select(axis, zero, x * dg_dr * y / r);
      Dq[0][2] = Select(axis, -xn * iz, x * dg_dz);
      Dq[1][0] = Select(axis, zero, y * dg_dr * x / r);
      Dq[1][1] = Select(axis, iz, g + y * dg_dr * y / r);
      Dq[1][2] = Select(axis, -yn * iz, y * dg_dz);
    }
    if constexpr (kJk) {
      const __m256d cx = sgn * x / r, cy = sgn * y / r;
      __m256d tp = theta * th2;  // theta^3
      for (int j = 0; j < 4; ++j) {
        Dp[0][j] = AndNot(axis, cx * tp);
        Dp[1][j] = AndNot(axis, cy * tp);
        tp *= th2;
      }
    }
    return AllLanes();
  }
};

template <>
struct Distortion<analytic::DoubleSpherePolicy> {
  template <bool kJq, bool kJk>
  static THEIA_AVX2_INLINE __m256d Run(const __m256d* e,
                                       const __m256d& /*aux*/,
                                       const __m256d* q,
                                       __m256d d[2],
                                       __m256d Dq[2][3],
                                       __m256d Dp[2][2]) {
    const __m256d xi = e[0], alpha = e[1];
    const __m256d x = q[0], y = q[1], z = q[2];
    const __m256d r2 = Rounded(x * x) + Rounded(y * y);
    const __m256d d1 = Sqrt(r2 + Rounded(z * z));
    const __m256d w1 = Select(Gt(alpha, Set1(0.5)), (1.0 - alpha) / alpha,
                              alpha / (1.0 - alpha));
    const __m256d w2 = (w1 + xi) / Sqrt(Rounded(2.0 * w1 * xi) +
                                        Rounded(xi * xi) + 1.0);
    const __m256d rejected = Le(z, -w2 * d1);
    const __m256d k = xi * d1 + z;
    const __m256d d2 = Sqrt(r2 + k * k);
    const __m256d N = alpha * d2 + (1.0 - alpha) * k;
    const __m256d iN = 1.0 / N;
    d[0] = x * iN;
    d[1] = y * iN;
    const __m256d iN2 = iN * iN;
    if constexpr (kJq) {
      const __m256d dk0 = xi * (x / d1), dk1 = xi * (y / d1);
      const __m256d dk2 = xi * (z / d1) + 1.0;
      const __m256d dN0 = alpha * ((x + k * dk0) / d2) + (1.0 - alpha) * dk0;
      const __m256d dN1 = alpha * ((y + k * dk1) / d2) + (1.0 - alpha) * dk1;
      const __m256d dN2 = alpha * ((k * dk2) / d2) + (1.0 - alpha) * dk2;
      Dq[0][0] = iN - x * iN2 * dN0;
      Dq[0][1] = -x * iN2 * dN1;
      Dq[0][2] = -x * iN2 * dN2;
      Dq[1][0] = -y * iN2 * dN0;
      Dq[1][1] = iN - y * iN2 * dN1;
      Dq[1][2] = -y * iN2 * dN2;
    }
    if constexpr (kJk) {
      const __m256d dN_dxi = alpha * k * d1 / d2 + (1.0 - alpha) * d1;
      const __m256d dN_dal = d2 - k;
      Dp[0][0] = -x * iN2 * dN_dxi;
      Dp[0][1] = -x * iN2 * dN_dal;
      Dp[1][0] = -y * iN2 * dN_dxi;
      Dp[1][1] = -y * iN2 * dN_dal;
    }
    return AndNot(rejected, AllLanes());
  }
};

template <>
struct Distortion<analytic::ExtendedUnifiedPolicy> {
  template <bool kJq, bool kJk>
  static THEIA_AVX2_INLINE __m256d Run(const __m256d* e,
                                       const __m256d& /*aux*/,
                                       const __m256d* q,
                                       __m256d d[2],
                                       __m256d Dq[2][3],
                                       __m256d Dp[2][2]) {
    const __m256d alpha = e[0], beta = e[1];
    const __m256d x = q[0], y = q[1], z = q[2];
    const __m256d r2 = Rounded(x * x) + Rounded(y * y);
    const __m256d rho = Sqrt(Rounded(beta * r2) + Rounded(z * z));
    const __m256d N = Rounded(alpha * rho) + Rounded((1.0 - alpha) * z);
    const __m256d C = (alpha - 1.0) / (alpha + alpha - 1.0);
    // The model returns a constant (0, 0) with zero derivatives in these cases.
    const __m256d constant =
        Or(Lt(N, Set1(1e-3)), And(Gt(alpha, Set1(0.5)), Lt(z / N, C)));
    const __m256d iN = 1.0 / N;
    d[0] = AndNot(constant, x * iN);
    d[1] = AndNot(constant, y * iN);
    const __m256d iN2 = iN * iN;
    if constexpr (kJq) {
      const __m256d dN0 = alpha * beta * x / rho;
      const __m256d dN1 = alpha * beta * y / rho;
      const __m256d dN2 = alpha * z / rho + (1.0 - alpha);
      Dq[0][0] = AndNot(constant, iN - x * iN2 * dN0);
      Dq[0][1] = AndNot(constant, -x * iN2 * dN1);
      Dq[0][2] = AndNot(constant, -x * iN2 * dN2);
      Dq[1][0] = AndNot(constant, -y * iN2 * dN0);
      Dq[1][1] = AndNot(constant, iN - y * iN2 * dN1);
      Dq[1][2] = AndNot(constant, -y * iN2 * dN2);
    }
    if constexpr (kJk) {
      const __m256d dN_dal = rho - z;
      const __m256d dN_dbe = alpha * r2 / (2.0 * rho);
      Dp[0][0] = AndNot(constant, -x * iN2 * dN_dal);
      Dp[0][1] = AndNot(constant, -x * iN2 * dN_dbe);
      Dp[1][0] = AndNot(constant, -y * iN2 * dN_dal);
      Dp[1][1] = AndNot(constant, -y * iN2 * dN_dbe);
    }
    return AllLanes();
  }
};

// analytic::Projector<P>::Project.
template <class P, bool kJq, bool kJk, int Cap>
THEIA_AVX2_INLINE __m256d Project(const __m256d* K,
                                  const __m256d& aux,
                                  const __m256d qx,
                                  const __m256d qy,
                                  const __m256d qz,
                                  ProjectionAvx2<Cap>* out) {
  const __m256d* e = K + P::kExtra;
  __m256d d[2];
  __m256d Dq[2][3];
  __m256d Dp[2][P::M];
  __m256d valid;
  if constexpr (P::kInput == analytic::kRay) {
    const __m256d q[3] = {qx, qy, qz};
    valid = Distortion<P>::template Run<kJq, kJk>(e, aux, q, d, Dq, Dp);
  } else {
    const __m256d inv_z = 1.0 / qz;
    const __m256d n[2] = {qx * inv_z, qy * inv_z};
    __m256d a[2] = {n[0], n[1]};
    __m256d r2, scale, scaled;
    if constexpr (P::kInput == analytic::kFisheyeNormalized) {
      r2 = Rounded(n[0] * n[0]) + Rounded(n[1] * n[1]);
      scaled = Gt(r2, Set1(__DBL_EPSILON__));
      const __m256d r = Sqrt(r2);
      scale = Select(scaled, Atan(r) / r, Set1(1.0));
      a[0] = n[0] * scale;
      a[1] = n[1] * scale;
    }
    __m256d Din[2][2];
    valid = Distortion<P>::template Run<kJq, kJk>(e, aux, a, d, Din, Dp);
    if constexpr (kJq) {
      __m256d B[2][2];  // d d / d n
      if constexpr (P::kInput == analytic::kFisheyeNormalized) {
        // (1 / (1 + r2) - scale) / r2, with a series for small r2.
        const __m256d series =
            -2.0 / 3.0 +
            r2 * (4.0 / 5.0 + r2 * (-6.0 / 7.0 + r2 * 8.0 / 9.0));
        const __m256d c = Select(Lt(r2, Set1(1e-3)), series,
                                 (Rounded(1.0 / (1.0 + r2)) - scale) / r2);
        const __m256d Da00 =
            Select(scaled, scale + Rounded(c * n[0] * n[0]), Set1(1.0));
        const __m256d Da01 = And(scaled, c * n[0] * n[1]);
        const __m256d Da11 =
            Select(scaled, scale + Rounded(c * n[1] * n[1]), Set1(1.0));
        for (int r = 0; r < 2; ++r) {
          B[r][0] = Rounded(Din[r][0] * Da00) + Rounded(Din[r][1] * Da01);
          B[r][1] = Rounded(Din[r][0] * Da01) + Rounded(Din[r][1] * Da11);
        }
      } else {
        for (int r = 0; r < 2; ++r) {
          B[r][0] = Din[r][0];
          B[r][1] = Din[r][1];
        }
      }
      const __m256d dn0 = -n[0] * inv_z, dn1 = -n[1] * inv_z;
      for (int r = 0; r < 2; ++r) {
        Dq[r][0] = B[r][0] * inv_z;
        Dq[r][1] = B[r][1] * inv_z;
        Dq[r][2] = Rounded(B[r][0] * dn0) + Rounded(B[r][1] * dn1);
      }
    }
  }

  const __m256d f = K[0], asp = K[1];
  const __m256d fy = f * asp;
  if constexpr (P::kSkew >= 0) {
    out->px = f * d[0] + K[P::kSkew] * d[1] + K[P::kCx];
  } else {
    out->px = f * d[0] + K[P::kCx];
  }
  out->py = fy * d[1] + K[P::kCy];
  if constexpr (kJq) {
    for (int c = 0; c < 3; ++c) {
      if constexpr (P::kSkew >= 0) {
        out->jq[0][c] = f * Dq[0][c] + K[P::kSkew] * Dq[1][c];
      } else {
        out->jq[0][c] = f * Dq[0][c];
      }
      out->jq[1][c] = fy * Dq[1][c];
    }
  }
  if constexpr (kJk) {
    static_assert(Cap >= P::N, "output too small for this camera model");
    const __m256d zero = Zero(), one = Set1(1.0);
    out->jk[0][0] = d[0];
    out->jk[1][0] = asp * d[1];
    out->jk[0][1] = zero;
    out->jk[1][1] = f * d[1];
    if constexpr (P::kSkew >= 0) {
      out->jk[0][P::kSkew] = d[1];
      out->jk[1][P::kSkew] = zero;
    }
    out->jk[0][P::kCx] = one;
    out->jk[1][P::kCx] = zero;
    out->jk[0][P::kCy] = zero;
    out->jk[1][P::kCy] = one;
    for (int c = 0; c < P::M; ++c) {
      if constexpr (P::kSkew >= 0) {
        out->jk[0][P::kExtra + c] = f * Dp[0][c] + K[P::kSkew] * Dp[1][c];
      } else {
        out->jk[0][P::kExtra + c] = f * Dp[0][c];
      }
      out->jk[1][P::kExtra + c] = fy * Dp[1][c];
    }
  }
  return valid;
}

// analytic::DivisionProjector::Project.
template <bool kJq, bool kJk, int Cap>
THEIA_AVX2_INLINE __m256d ProjectDivision(const __m256d* K,
                                          const __m256d qx,
                                          const __m256d qy,
                                          const __m256d qz,
                                          ProjectionAvx2<Cap>* out) {
  const __m256d f = K[0], a = K[1], cx = K[2], cy = K[3], k = K[4];
  const __m256d inv_z = 1.0 / qz;
  const __m256d nx = qx * inv_z, ny = qy * inv_z;
  const __m256d ux = f * nx, uy = f * a * ny;
  const __m256d r2 = Rounded(ux * ux) + Rounded(uy * uy);
  const __m256d x = Rounded(4.0 * k * r2);
  const __m256d inner = 1.0 - x;

  // s(x) = 2 (1 - sqrt(1 - x)) / x; identity for a negative discriminant.
  const __m256d identity =
      Or(Lt(inner, Zero()), Lt(Abs(2.0 * k * r2), Set1(1e-300)));
  const __m256d series = Lt(Abs(x), Set1(1e-3));
  const __m256d S = Sqrt(inner);
  __m256d s = 2.0 * (1.0 - S) / x;
  s = Select(series,
             1.0 + x * (0.25 + x * (0.125 + x * (5.0 / 64.0 + x * 7.0 / 128.0))),
             s);
  s = Select(identity, Set1(1.0), s);
  out->px = s * ux + cx;
  out->py = s * uy + cy;
  if constexpr (kJq) {
    __m256d ds = (Rounded(x / S) - Rounded(2.0 * (1.0 - S))) / (x * x);
    ds = Select(series,
                0.25 + x * (0.25 + x * (15.0 / 64.0 + x * (7.0 / 32.0))), ds);
    const __m256d c = ds * 8.0 * k;
    // d distorted / d undistorted
    const __m256d d00 =
        Select(identity, Set1(1.0), s + Rounded(c * ux * ux));
    const __m256d d01 = AndNot(identity, c * ux * uy);
    const __m256d d11 =
        Select(identity, Set1(1.0), s + Rounded(c * uy * uy));
    const __m256d fz = f * inv_z, faz = f * a * inv_z;
    const __m256d du02 = -f * nx * inv_z, du12 = -f * a * ny * inv_z;
    out->jq[0][0] = d00 * fz;
    out->jq[0][1] = d01 * faz;
    out->jq[0][2] = Rounded(d00 * du02) + Rounded(d01 * du12);
    out->jq[1][0] = d01 * fz;
    out->jq[1][1] = d11 * faz;
    out->jq[1][2] = Rounded(d01 * du02) + Rounded(d11 * du12);
    if constexpr (kJk) {
      static_assert(Cap >= 5, "output too small for this camera model");
      const __m256d zero = Zero(), one = Set1(1.0);
      const __m256d any = a * ny, fny = f * ny;
      const __m256d dk = AndNot(identity, ds * 4.0 * r2);
      out->jk[0][0] = d00 * nx + d01 * any;
      out->jk[1][0] = d01 * nx + d11 * any;
      out->jk[0][1] = d01 * fny;
      out->jk[1][1] = d11 * fny;
      out->jk[0][2] = one;
      out->jk[1][2] = zero;
      out->jk[0][3] = zero;
      out->jk[1][3] = one;
      out->jk[0][4] = ux * dk;
      out->jk[1][4] = uy * dk;
    }
  }
  return AllLanes();
}

// ProjectDivisionScalar of fast_bundle_adjuster.cc.
template <bool kJq, int Cap>
THEIA_AVX2_INLINE __m256d ProjectDivisionClamped(const __m256d* K,
                                                 const __m256d qx,
                                                 const __m256d qy,
                                                 const __m256d qz,
                                                 ProjectionAvx2<Cap>* out) {
  const __m256d f = K[0], a = K[1], cx = K[2], cy = K[3], k = K[4];
  const __m256d fy = f * a;
  const __m256d inv_z = 1.0 / qz;
  const __m256d nx = qx * inv_z, ny = qy * inv_z;
  const __m256d ux = f * nx, uy = fy * ny;
  const __m256d r2 = Rounded(ux * ux) + Rounded(uy * uy);
  const __m256d inner = 1.0 - Rounded(4.0 * k * r2);
  const __m256d distorted = Gt(inner, Zero());
  const __m256d S = Sqrt(inner);
  const __m256d s = Select(distorted, 2.0 / (1.0 + S), Set1(1.0));
  out->px = s * ux + cx;
  out->py = s * uy + cy;
  if constexpr (kJq) {
    const __m256d c_d = And(distorted, 2.0 * k * s * s / S);
    const __m256d d00 = s + Rounded(c_d * ux * ux);
    const __m256d d01 = c_d * ux * uy;
    const __m256d d11 = s + Rounded(c_d * uy * uy);
    const __m256d fz = f * inv_z, fyz = fy * inv_z;
    out->jq[0][0] = d00 * fz;
    out->jq[0][1] = d01 * fyz;
    out->jq[0][2] = -(Rounded(out->jq[0][0] * nx) +
                      Rounded(out->jq[0][1] * ny));
    out->jq[1][0] = d01 * fz;
    out->jq[1][1] = d11 * fyz;
    out->jq[1][2] = -(Rounded(out->jq[1][0] * nx) +
                      Rounded(out->jq[1][1] * ny));
  }
  return AllLanes();
}

}  // namespace internal

// Parameters of four lanes from four intrinsics arrays of the model.
// tan_half_omega (FOV only) may point to four cached tan(omega / 2); without it
// std::tan is evaluated here, once per run of equal omega.
template <class Model>
THEIA_AVX2_INLINE void LoadIntrinsics(const double* const K[4],
                                      IntrinsicsAvx2<Model>* out,
                                      const double* tan_half_omega = nullptr) {
  LoadTransposed<Model::kIntrinsicsSize>(K, out->k);
  if constexpr (internal::IsSame<internal::Policy<Model>,
                                 analytic::FovPolicy>::value) {
    if (tan_half_omega != nullptr) {
      out->tan_half_omega = _mm256_loadu_pd(tan_half_omega);
    } else {
      constexpr int kOmega = analytic::FovPolicy::kExtra;
      double t[4];
      t[0] = __builtin_tan(K[0][kOmega] / 2.0);
      for (int i = 1; i < 4; ++i) {
        t[i] = K[i][kOmega] == K[i - 1][kOmega]
                   ? t[i - 1]
                   : __builtin_tan(K[i][kOmega] / 2.0);
      }
      out->tan_half_omega = _mm256_loadu_pd(t);
    }
  }
}

// The same intrinsics in all lanes; can be reused for many batches.
template <class Model>
THEIA_AVX2_INLINE void BroadcastIntrinsics(const double* K,
                                           IntrinsicsAvx2<Model>* out) {
  for (int i = 0; i < Model::kIntrinsicsSize; ++i) out->k[i] = Set1(K[i]);
  if constexpr (internal::IsSame<internal::Policy<Model>,
                                 analytic::FovPolicy>::value) {
    out->tan_half_omega =
        Set1(__builtin_tan(K[analytic::FovPolicy::kExtra] / 2.0));
  }
}

// Projects four camera frame points. Returns the validity bits of the lanes.
template <ProjectionOutput kOutput,
          ProjectionGuard kGuard = ProjectionGuard::kAnalytic,
          class Model,
          int Cap>
THEIA_AVX2_INLINE int ProjectAvx2(const IntrinsicsAvx2<Model>& K,
                                  const __m256d qx,
                                  const __m256d qy,
                                  const __m256d qz,
                                  ProjectionAvx2<Cap>* out) {
  using P = internal::Policy<Model>;
  constexpr bool kJq = kOutput != ProjectionOutput::kPixel;
  constexpr bool kJk = kOutput == ProjectionOutput::kPixelJqJk;
  constexpr bool kDivision = internal::IsSame<P, internal::DivisionTag>::value;
  constexpr bool kClamped =
      kDivision && kGuard == ProjectionGuard::kFastBundleAdjuster;

  __m256d valid;
  if constexpr (kClamped) {
    static_assert(!kJk, "ProjectDivisionScalar has no intrinsics Jacobian");
    valid = internal::ProjectDivisionClamped<kJq>(K.k, qx, qy, qz, out);
  } else if constexpr (kDivision) {
    valid = internal::ProjectDivision<kJq, kJk>(K.k, qx, qy, qz, out);
  } else {
    valid = internal::Project<P, kJq, kJk>(K.k, K.tan_half_omega, qx, qy, qz,
                                           out);
  }

  bool ray = false;
  if constexpr (!kDivision) ray = P::kInput == analytic::kRay;
  const __m256d min_depth = Set1(1e-12);
  if constexpr (kClamped) {
    valid = And(valid, NotLt(Abs(qz), min_depth));
  } else if constexpr (kGuard == ProjectionGuard::kFastRigBundleAdjuster ||
                       kGuard ==
                           ProjectionGuard::kFastIntrinsicsBundleAdjuster) {
    constexpr bool kRig = kGuard == ProjectionGuard::kFastRigBundleAdjuster;
    if (kRig || ray) {
      const __m256d q2 =
          Rounded(qx * qx) + Rounded(qy * qy) + Rounded(qz * qz);
      valid = And(valid, NotLt(q2, Set1(kRig ? 1e-8 : 1e-24)));
    }
    if (!ray) valid = And(valid, NotLt(Abs(qz), min_depth));
    valid = And(valid, And(IsFinite(out->px), IsFinite(out->py)));
  }
  out->valid = valid;
  return _mm256_movemask_pd(valid);
}

// The camera models with kernels.
#define THEIA_AVX2_CAMERA_MODEL_LIST(X)                             \
  X(PINHOLE, PinholeCameraModel)                                    \
  X(PINHOLE_RADIAL_TANGENTIAL, PinholeRadialTangentialCameraModel)  \
  X(FISHEYE, FisheyeCameraModel)                                    \
  X(FOV, FOVCameraModel)                                            \
  X(DIVISION_UNDISTORTION, DivisionUndistortionCameraModel)         \
  X(DOUBLE_SPHERE, DoubleSphereCameraModel)                         \
  X(EXTENDED_UNIFIED, ExtendedUnifiedCameraModel)                   \
  X(FULL_OPENCV, FullOpenCVCameraModel)                             \
  X(RADIAL_FISHEYE, RadialFisheyeCameraModel)                       \
  X(THIN_PRISM_FISHEYE, ThinPrismFisheyeCameraModel)                \
  X(RAD_TAN_THIN_PRISM_FISHEYE, RadTanThinPrismFisheyeCameraModel)

template <class Model>
struct CameraModelTag {
  using type = Model;
};

// Calls f(CameraModelTag<Model>{}) for the model of the type. Returns false for
// models without kernel (ORTHOGRAPHIC). Plain code, not AVX2.
template <class F>
bool DispatchCameraModel(const CameraIntrinsicsModelType type, F&& f) {
  switch (type) {
#define THEIA_AVX2_CASE(NAME, MODEL)    \
  case CameraIntrinsicsModelType::NAME: \
    f(CameraModelTag<MODEL>{});         \
    return true;
    THEIA_AVX2_CAMERA_MODEL_LIST(THEIA_AVX2_CASE)
#undef THEIA_AVX2_CASE
    default:
      return false;
  }
}

// Per batch dispatch: all four lanes have model `type`. Returns 0 for models
// without kernel. With kFastBundleAdjuster and kPixelJqJk, jk is not written
// for DIVISION_UNDISTORTION.
template <ProjectionOutput kOutput, ProjectionGuard kGuard>
THEIA_AVX2 int ProjectBatchAvx2(
    const CameraIntrinsicsModelType type,
    const double* const K[4],
    const __m256d& qx,
    const __m256d& qy,
    const __m256d& qz,
    ProjectionAvx2<kMaxProjectionIntrinsics>* out) {
  // The clamped division kernel has no JK.
  constexpr ProjectionOutput kDivisionOutput =
      kGuard == ProjectionGuard::kFastBundleAdjuster &&
              kOutput == ProjectionOutput::kPixelJqJk
          ? ProjectionOutput::kPixelJq
          : kOutput;
  switch (type) {
#define THEIA_AVX2_CASE(NAME, MODEL)                                         \
  case CameraIntrinsicsModelType::NAME: {                                    \
    constexpr ProjectionOutput kModelOutput =                                \
        CameraIntrinsicsModelType::NAME ==                                   \
                CameraIntrinsicsModelType::DIVISION_UNDISTORTION             \
            ? kDivisionOutput                                                \
            : kOutput;                                                       \
    IntrinsicsAvx2<MODEL> intrinsics;                                        \
    LoadIntrinsics(K, &intrinsics);                                          \
    return ProjectAvx2<kModelOutput, kGuard>(intrinsics, qx, qy, qz, out);   \
  }
    THEIA_AVX2_CAMERA_MODEL_LIST(THEIA_AVX2_CASE)
#undef THEIA_AVX2_CASE
    default:
      return 0;
  }
}

}  // namespace avx2
}  // namespace theia

#endif  // THEIA_SIMD_MATH_X86_AVX2

#endif  // THEIA_SFM_BUNDLE_ADJUSTMENT_CAMERA_PROJECTION_AVX2_H_
