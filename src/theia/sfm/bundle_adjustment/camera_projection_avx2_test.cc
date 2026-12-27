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

// The AVX2 projection kernels against the scalar AnalyticModel<>::Project and
// the guards of the fast bundle adjusters.

#include "theia/sfm/bundle_adjustment/camera_projection_avx2.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <random>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#ifdef THEIA_CAMERA_PROJECTION_AVX2

namespace theia {
namespace {

using avx2::ProjectionGuard;
using avx2::ProjectionOutput;

// Relative to the largest magnitude in the group (pixel, Jq or JK).
constexpr double kTolerance = 1e-12;
constexpr int kMaxN = avx2::kMaxProjectionIntrinsics;

struct Case {
  double K[kMaxN];
  double q[3];
  const char* category;
};

// Scalar or one kernel lane.
struct Result {
  bool valid = false;
  double pix[2] = {0.0, 0.0};
  double jq[6] = {0.0};
  double jk[2][kMaxN] = {{0.0}};
};

double Uniform(std::mt19937_64& rng, const double lo, const double hi) {
  return std::uniform_real_distribution<double>(lo, hi)(rng);
}

// x shifted by k units in the last place.
double Ulps(double x, const int k) {
  const double to = k > 0 ? std::numeric_limits<double>::infinity()
                          : -std::numeric_limits<double>::infinity();
  for (int i = 0; i < std::abs(k); ++i) x = std::nextafter(x, to);
  return x;
}

bool HasSkew(const CameraIntrinsicsModelType type) {
  return type == CameraIntrinsicsModelType::PINHOLE ||
         type == CameraIntrinsicsModelType::PINHOLE_RADIAL_TANGENTIAL ||
         type == CameraIntrinsicsModelType::FISHEYE ||
         type == CameraIntrinsicsModelType::DOUBLE_SPHERE ||
         type == CameraIntrinsicsModelType::EXTENDED_UNIFIED;
}

bool IsRayModel(const CameraIntrinsicsModelType type) {
  return type == CameraIntrinsicsModelType::FISHEYE ||
         type == CameraIntrinsicsModelType::DOUBLE_SPHERE ||
         type == CameraIntrinsicsModelType::EXTENDED_UNIFIED;
}

void RandomIntrinsics(const CameraIntrinsicsModelType type,
                      std::mt19937_64& rng,
                      double* K) {
  for (int i = 0; i < kMaxN; ++i) K[i] = 0.0;
  int i = 0;
  const auto add = [&](const double lo, const double hi) {
    K[i++] = Uniform(rng, lo, hi);
  };
  const auto add_coefficients = [&](const std::vector<double>& magnitudes) {
    for (const double m : magnitudes) add(-m, m);
  };
  add(300, 2500);  // focal length
  add(0.9, 1.1);   // aspect ratio
  if (HasSkew(type)) add(-2, 2);
  add(300, 2000);  // principal point
  add(200, 1500);
  switch (type) {
    case CameraIntrinsicsModelType::PINHOLE:
    case CameraIntrinsicsModelType::RADIAL_FISHEYE:
      add_coefficients({0.3, 0.05});
      break;
    case CameraIntrinsicsModelType::PINHOLE_RADIAL_TANGENTIAL:
      add_coefficients({0.3, 0.05, 0.01, 0.01, 0.01});
      break;
    case CameraIntrinsicsModelType::FOV:
      add(0.05, 2.0);
      break;
    case CameraIntrinsicsModelType::DIVISION_UNDISTORTION:
      add_coefficients({3e-7});
      break;
    case CameraIntrinsicsModelType::DOUBLE_SPHERE:
      add(-0.8, 0.8);
      add(0.0, 0.95);
      break;
    case CameraIntrinsicsModelType::EXTENDED_UNIFIED:
      add(0.0, 1.0);
      add(0.5, 2.0);
      break;
    case CameraIntrinsicsModelType::FULL_OPENCV:
      add_coefficients({0.2, 0.05, 0.01, 0.01, 0.01, 0.05, 0.01, 0.005});
      break;
    case CameraIntrinsicsModelType::FISHEYE:
      add_coefficients({0.1, 0.02, 0.005, 0.001});
      break;
    case CameraIntrinsicsModelType::THIN_PRISM_FISHEYE:
      add_coefficients(
          {0.1, 0.02, 0.005, 0.005, 0.005, 0.001, 0.005, 0.005});
      break;
    case CameraIntrinsicsModelType::RAD_TAN_THIN_PRISM_FISHEYE:
      add_coefficients({0.1, 0.02, 0.005, 0.001, 5e-4, 1e-4, 0.005, 0.005,
                        0.005, 0.001, 0.005, 0.001});
      break;
    default:
      break;
  }
}

std::vector<Case> MakeCases(const CameraIntrinsicsModelType type,
                            const int num_random) {
  std::mt19937_64 rng(1234 + static_cast<int>(type));
  std::vector<Case> cases;
  const auto U = [&rng](const double a, const double b) {
    return Uniform(rng, a, b);
  };
  const auto add = [&](const char* category, const double x, const double y,
                       const double z) -> Case& {
    Case c;
    RandomIntrinsics(type, rng, c.K);
    c.q[0] = x;
    c.q[1] = y;
    c.q[2] = z;
    c.category = category;
    cases.push_back(c);
    return cases.back();
  };

  for (int i = 0; i < num_random; ++i) {
    const double z = U(0.5, 20.0);
    add("generic", z * U(-0.8, 0.8), z * U(-0.8, 0.8), z);
    add("near_axis", z * U(-0.04, 0.04), z * U(-0.04, 0.04), z);
    add("r2_below_1e-8", U(-7e-5, 7e-5), U(-7e-5, 7e-5), z);
    add("on_the_axis", U(-7e-9, 7e-9) * z, U(-7e-9, 7e-9) * z,
        rng() & 1 ? z : -z);
    add("wide_angle", U(-30, 30), U(-30, 30), U(0.05, 2.0));
    add("negative_depth", U(-5, 5), U(-5, 5), -z);
    add("small", U(-3, 3) * 1e-3, U(-3, 3) * 1e-3, U(1, 3) * 1e-3);
  }
  add("axis", 0.0, 0.0, 2.0);
  add("axis_back", 0.0, 0.0, -2.0);
  add("zero_depth", 1.0, 0.5, 0.0);
  add("zero_depth_negative", 1.0, 0.5, -0.0);
  add("origin", 0.0, 0.0, 0.0);

  // Exactly at and next to the thresholds of the callers and the models.
  for (int k = -2; k <= 2; ++k) {
    add("guard_depth", 0.3, 0.2, Ulps(1e-12, k));
    add("guard_depth_neg", 0.3, 0.2, -Ulps(1e-12, k));
    add("guard_rig_q2", Ulps(1e-4, k), 0.0, 0.0);
    add("guard_rig_q2_z", 0.0, 0.0, Ulps(1e-4, k));
    add("guard_intrinsics_q2", Ulps(1e-12, k), 0.0, 0.0);
    // FOV and fisheye series (r2 = 1e-3), atan scale (r2 = machine epsilon),
    // FISHEYE axis (r2 = 1e-16 z^2).
    for (const double t :
         {1e-3, std::numeric_limits<double>::epsilon(), 1e-16}) {
      for (const double z : {1.0, 2.0, -1.0}) {
        add("threshold_r2", Ulps(std::sqrt(t), k) * std::abs(z), 0.0, z);
        const double x = 0.6 * std::sqrt(t);
        add("threshold_r2_xy", x * std::abs(z),
            Ulps(std::sqrt(t - x * x), k) * std::abs(z), z);
      }
    }
    if (type == CameraIntrinsicsModelType::FOV) {
      for (const double x : {0.0, 1e-3, 0.4}) {
        add("threshold_omega", x, 0.1 * x, 1.0).K[4] = Ulps(1e-3, k);
      }
      add("small_omega", 0.4, -0.2, 1.0).K[4] = 1e-5 * (k + 3);
    }
    if (type == CameraIntrinsicsModelType::DOUBLE_SPHERE) {
      // alpha = 0.5, xi = 0: w2 = 1, rejected iff z <= -d1.
      Case& a = add("threshold_ds_axis", Ulps(0.0, std::abs(k)), 0.0, -1.0);
      a.K[5] = 0.0;
      a.K[6] = Ulps(0.5, k);
      for (const double alpha : {0.2, 0.5, 0.8}) {
        Case& c = add("threshold_ds", 1.0, 0.0, 1.0);
        c.K[6] = alpha;
        const double xi = c.K[5];
        const double w1 =
            alpha > 0.5 ? (1.0 - alpha) / alpha : alpha / (1.0 - alpha);
        const double w2 =
            (w1 + xi) / std::sqrt(2.0 * w1 * xi + xi * xi + 1.0);
        c.q[0] = std::sqrt(1.0 - w2 * w2);
        c.q[2] = Ulps(-w2, k);
      }
    }
    if (type == CameraIntrinsicsModelType::EXTENDED_UNIFIED) {
      // alpha = 0: N = z.
      add("threshold_eu_n", 0.3, 0.1, Ulps(1e-3, k)).K[5] = 0.0;
      add("below_eu_n", 0.3, 0.1, -3.0 - k).K[5] = 0.2;
      add("threshold_eu_alpha", 0.3, 0.1, -0.1).K[5] = Ulps(0.5, k);
      for (const double alpha : {0.6, 0.75, 0.95}) {
        Case& c = add("threshold_eu_zn", 1.0, 0.0, 1.0);
        c.K[5] = alpha;
        const double C = (alpha - 1.0) / (alpha + alpha - 1.0);
        const double m = C * alpha / (1.0 - C * (1.0 - alpha));
        c.q[2] = Ulps(m * std::sqrt(c.K[6]) / std::sqrt(1.0 - m * m), k);
      }
    }
    if (type == CameraIntrinsicsModelType::DIVISION_UNDISTORTION) {
      // focal length = aspect ratio = depth = 1: r2 = x^2, x = 4 k x^2.
      for (const double dist : {0.25, 2.5e-4, -2.5e-4, 0.0, 1e-301, 1.0}) {
        Case& c = add("threshold_division", Ulps(1.0, k), 0.0, 1.0);
        c.K[0] = c.K[1] = 1.0;
        c.K[4] = dist;
      }
      for (const double dist : {0.25, 2.5e-4, 5e-301}) {
        Case& c = add("threshold_division_k", 1.0, 0.0, 1.0);
        c.K[0] = c.K[1] = 1.0;
        c.K[4] = Ulps(dist, k);
      }
      add("division_negative_discriminant", 2.0, 1.0, 1.0).K[4] = 1e-4;
    }
  }
  return cases;
}

// ProjectDivisionScalar of fast_bundle_adjuster.cc, which is in an anonymous
// namespace.
void DivisionClampedScalar(const double* K, const double* q, Result* r) {
  const double f = K[0], a = K[1], cx = K[2], cy = K[3], k = K[4];
  const double fy = f * a;
  const double inv_z = 1.0 / q[2];
  const double nx = q[0] * inv_z, ny = q[1] * inv_z;
  const double ux = f * nx, uy = fy * ny;
  const double r2 = ux * ux + uy * uy;
  const double inner = 1.0 - 4.0 * k * r2;
  double s = 1.0, c_d = 0.0;
  if (inner > 0.0) {
    const double Sq = std::sqrt(inner);
    s = 2.0 / (1.0 + Sq);
    c_d = 2.0 * k * s * s / Sq;
  }
  r->pix[0] = s * ux + cx;
  r->pix[1] = s * uy + cy;
  const double d00 = s + c_d * ux * ux;
  const double d01 = c_d * ux * uy;
  const double d11 = s + c_d * uy * uy;
  const double fz = f * inv_z, fyz = fy * inv_z;
  r->jq[0] = d00 * fz;
  r->jq[1] = d01 * fyz;
  r->jq[2] = -(r->jq[0] * nx + r->jq[1] * ny);
  r->jq[3] = d01 * fz;
  r->jq[4] = d11 * fyz;
  r->jq[5] = -(r->jq[3] * nx + r->jq[4] * ny);
}

template <class Model, ProjectionGuard kGuard>
Result Scalar(const Case& c) {
  constexpr int N = Model::kIntrinsicsSize;
  const CameraIntrinsicsModelType type = Model().Type();
  const bool ray = IsRayModel(type);
  const double x = c.q[0], y = c.q[1], z = c.q[2];
  Result r;
  if constexpr (kGuard == ProjectionGuard::kFastBundleAdjuster) {
    if (type == CameraIntrinsicsModelType::DIVISION_UNDISTORTION) {
      if (std::abs(z) < 1e-12) return r;
      DivisionClampedScalar(c.K, c.q, &r);
      r.valid = true;
      return r;
    }
  }
  if constexpr (kGuard == ProjectionGuard::kFastRigBundleAdjuster) {
    if (x * x + y * y + z * z < 1e-8) return r;
    if (!ray && std::abs(z) < 1e-12) return r;
  }
  if constexpr (kGuard == ProjectionGuard::kFastIntrinsicsBundleAdjuster) {
    if (ray) {
      if (x * x + y * y + z * z < 1e-24) return r;
    } else if (std::abs(z) < 1e-12) {
      return r;
    }
  }
  analytic::Mat23 Jq;
  analytic::Mat2N<N> JK;
  r.valid = analytic::AnalyticModel<Model>::Project(c.K, c.q, r.pix, &Jq, &JK);
  if (r.valid) {
    for (int i = 0; i < 2; ++i) {
      for (int j = 0; j < 3; ++j) r.jq[3 * i + j] = Jq(i, j);
      for (int j = 0; j < N; ++j) r.jk[i][j] = JK(i, j);
    }
  }
  if constexpr (kGuard == ProjectionGuard::kFastRigBundleAdjuster ||
                kGuard == ProjectionGuard::kFastIntrinsicsBundleAdjuster) {
    r.valid = r.valid && std::isfinite(r.pix[0]) && std::isfinite(r.pix[1]);
  }
  return r;
}

enum class Entry { kPerLane, kBroadcast, kBatch };

template <int Cap>
THEIA_AVX2 void Unpack(const avx2::ProjectionAvx2<Cap>& p,
                       const ProjectionOutput output,
                       const int N,
                       const int valid,
                       Result r[4]) {
  alignas(32) double v[4];
  for (int l = 0; l < 4; ++l) r[l].valid = (valid >> l) & 1;
  _mm256_store_pd(v, p.px);
  for (int l = 0; l < 4; ++l) r[l].pix[0] = v[l];
  _mm256_store_pd(v, p.py);
  for (int l = 0; l < 4; ++l) r[l].pix[1] = v[l];
  if (output == ProjectionOutput::kPixel) return;
  for (int i = 0; i < 6; ++i) {
    _mm256_store_pd(v, p.jq[i / 3][i % 3]);
    for (int l = 0; l < 4; ++l) r[l].jq[i] = v[l];
  }
  if (output != ProjectionOutput::kPixelJqJk) return;
  for (int i = 0; i < 2; ++i) {
    for (int j = 0; j < N; ++j) {
      _mm256_store_pd(v, p.jk[i][j]);
      for (int l = 0; l < 4; ++l) r[l].jk[i][j] = v[l];
    }
  }
}

template <class Model, ProjectionOutput kOutput, ProjectionGuard kGuard>
THEIA_AVX2 void Kernel(const Case* const c[4],
                       const Entry entry,
                       Result r[4]) {
  constexpr int N = Model::kIntrinsicsSize;
  const double* K[4] = {c[0]->K, c[1]->K, c[2]->K, c[3]->K};
  __m256d q[3];
  for (int a = 0; a < 3; ++a) {
    q[a] = _mm256_set_pd(c[3]->q[a], c[2]->q[a], c[1]->q[a], c[0]->q[a]);
  }
  if (entry == Entry::kBatch) {
    avx2::ProjectionAvx2<kMaxN> p;
    const int valid = avx2::ProjectBatchAvx2<kOutput, kGuard>(
        Model().Type(), K, q[0], q[1], q[2], &p);
    Unpack(p, kOutput, N, valid, r);
    return;
  }
  avx2::IntrinsicsAvx2<Model> intrinsics;
  if (entry == Entry::kBroadcast) {
    avx2::BroadcastIntrinsics(K[0], &intrinsics);
  } else {
    avx2::LoadIntrinsics(K, &intrinsics);
  }
  avx2::ProjectionAvx2<N> p;
  const int valid = avx2::ProjectAvx2<kOutput, kGuard>(intrinsics, q[0], q[1],
                                                       q[2], &p);
  Unpack(p, kOutput, N, valid, r);
}

struct Stats {
  double worst = 0.0;
  int failures = 0;
  int lanes = 0, valid = 0;
};

// Error of a group of n values relative to its largest finite magnitude. A
// value which is not finite in one has to be not finite in the other.
double GroupError(const double* a, const double* b, const int n) {
  double scale = 0.0, diff = 0.0;
  for (int i = 0; i < n; ++i) {
    if (std::isfinite(a[i]) != std::isfinite(b[i])) {
      return std::numeric_limits<double>::infinity();
    }
    if (!std::isfinite(a[i])) continue;
    scale = std::max(scale, std::abs(a[i]));
    diff = std::max(diff, std::abs(a[i] - b[i]));
  }
  return diff == 0.0 ? 0.0 : diff / scale;
}

// The models which scale (x / z, y / z) by atan(r) / r have d a / d n nearly
// singular in the radial direction far off axis. The depth column of Jq,
// -(B n) / z, then is what is left after cancelling terms |n| times as large, in
// the scalar code as well, so the 1 ulp between the two atan shows with a factor
// of |n|. This exceeds kTolerance only for |n| > 1e3, here the |z| = 1e-12
// cases. If the reference is compiled for FMA (-march=native), Eigen fuses its
// products and the same happens at those points in the other models, whose
// depth column cancels as well.
double JqTolerance(const CameraIntrinsicsModelType type, const Case& c) {
#ifdef __FMA__
  constexpr bool kFusedReference = true;
#else
  constexpr bool kFusedReference = false;
#endif
  bool fused = kFusedReference;
  // On aarch64 Clang fuses the products of the FOV and DIVISION kernels whose
  // difference is the depth column, where GCC for x86 does not.
#ifdef __aarch64__
  if (type == CameraIntrinsicsModelType::FOV ||
      type == CameraIntrinsicsModelType::DIVISION_UNDISTORTION) {
    fused = true;
  }
#endif
  if (!fused &&
      type != CameraIntrinsicsModelType::RADIAL_FISHEYE &&
      type != CameraIntrinsicsModelType::THIN_PRISM_FISHEYE &&
      type != CameraIntrinsicsModelType::RAD_TAN_THIN_PRISM_FISHEYE) {
    return kTolerance;
  }
  const double n = std::hypot(c.q[0], c.q[1]) / std::abs(c.q[2]);
  if (!std::isfinite(n)) return kTolerance;
  return std::max(kTolerance,
                  4.0 * std::numeric_limits<double>::epsilon() * n);
}

void Compare(const Case& c,
             const Result& scalar,
             const Result& kernel,
             const ProjectionOutput output,
             const int N,
             const double jq_tolerance,
             Stats* stats) {
  ++stats->lanes;
  double err[3] = {0.0, 0.0, 0.0};
  bool ok = scalar.valid == kernel.valid;
  if (ok && scalar.valid) {
    ++stats->valid;
    err[0] = GroupError(scalar.pix, kernel.pix, 2);
    // With a non finite pixel (zero depth) the derivatives mean nothing.
    const bool finite =
        std::isfinite(scalar.pix[0]) && std::isfinite(scalar.pix[1]);
    if (finite && output != ProjectionOutput::kPixel) {
      err[1] = GroupError(scalar.jq, kernel.jq, 6);
    }
    if (finite && output == ProjectionOutput::kPixelJqJk) {
      double a[2 * kMaxN], b[2 * kMaxN];
      for (int j = 0; j < N; ++j) {
        a[j] = scalar.jk[0][j];
        a[N + j] = scalar.jk[1][j];
        b[j] = kernel.jk[0][j];
        b[N + j] = kernel.jk[1][j];
      }
      err[2] = GroupError(a, b, 2 * N);
    }
    const double tolerance[3] = {kTolerance, jq_tolerance, kTolerance};
    for (int i = 0; i < 3; ++i) {
      if (err[i] <= kTolerance) stats->worst = std::max(stats->worst, err[i]);
      ok = ok && err[i] <= tolerance[i];
    }
  }
  if (!ok && stats->failures++ < 5) {
    ADD_FAILURE() << c.category << " q = (" << c.q[0] << ", " << c.q[1] << ", "
                  << c.q[2] << ") valid " << scalar.valid << "/"
                  << kernel.valid << " error pixel " << err[0] << " Jq "
                  << err[1] << " JK " << err[2];
  }
}

template <class Model, ProjectionOutput kOutput, ProjectionGuard kGuard>
void Check(const std::vector<Case>& cases, const std::string& name) {
  constexpr int N = Model::kIntrinsicsSize;
  Stats stats;
  std::mt19937_64 rng(99);
  std::vector<size_t> order(cases.size());
  for (size_t i = 0; i < order.size(); ++i) order[i] = i;
  // In order (similar points share a batch), then shuffled (lanes mix branches,
  // valid and invalid points).
  for (int pass = 0; pass < 4; ++pass) {
    if (pass > 0) std::shuffle(order.begin(), order.end(), rng);
    const Entry entry = pass == 3 ? Entry::kBatch : Entry::kPerLane;
    for (size_t i = 0; i < order.size(); i += 4) {
      const Case* c[4];
      for (int l = 0; l < 4; ++l) {
        c[l] = &cases[order[std::min(i + l, order.size() - 1)]];
      }
      Result r[4];
      Kernel<Model, kOutput, kGuard>(c, entry, r);
      for (int l = 0; l < 4; ++l) {
        Compare(*c[l], Scalar<Model, kGuard>(*c[l]), r[l], kOutput, N,
                JqTolerance(Model().Type(), *c[l]), &stats);
      }
    }
  }
  // One camera for all lanes.
  for (size_t i = 0; i + 4 <= cases.size(); i += 4) {
    Case shared[4];
    const Case* c[4];
    for (int l = 0; l < 4; ++l) {
      shared[l] = cases[i + l];
      std::copy(cases[i].K, cases[i].K + kMaxN, shared[l].K);
      c[l] = &shared[l];
    }
    Result r[4];
    Kernel<Model, kOutput, kGuard>(c, Entry::kBroadcast, r);
    for (int l = 0; l < 4; ++l) {
      Compare(shared[l], Scalar<Model, kGuard>(shared[l]), r[l], kOutput, N,
              JqTolerance(Model().Type(), shared[l]), &stats);
    }
  }
  EXPECT_EQ(stats.failures, 0) << name;
  EXPECT_GT(stats.valid, stats.lanes / 2) << name;
  std::printf("    %-20s lanes %7d valid %7d failed %5d worst error %.2e\n",
              name.c_str(), stats.lanes, stats.valid, stats.failures,
              stats.worst);
}

template <class Model, ProjectionGuard kGuard>
void CheckOutputs(const std::vector<Case>& cases, const std::string& guard) {
  Check<Model, ProjectionOutput::kPixel, kGuard>(cases, guard + " pixel");
  Check<Model, ProjectionOutput::kPixelJq, kGuard>(cases, guard + " Jq");
  // The fast bundle adjuster has no JK for the division model.
  constexpr bool kNoJk =
      kGuard == ProjectionGuard::kFastBundleAdjuster &&
      avx2::internal::IsSame<Model, DivisionUndistortionCameraModel>::value;
  if constexpr (!kNoJk) {
    Check<Model, ProjectionOutput::kPixelJqJk, kGuard>(cases, guard + " Jq+JK");
  }
}

template <class Model>
void CheckModel() {
  if (!avx2::KernelsEnabled()) {
    std::printf("    skipped, the CPU has no AVX2 and FMA\n");
    return;
  }
  const std::vector<Case> cases = MakeCases(Model().Type(), 4000);
  CheckOutputs<Model, ProjectionGuard::kAnalytic>(cases, "analytic");
  CheckOutputs<Model, ProjectionGuard::kFastBundleAdjuster>(cases, "fast");
  CheckOutputs<Model, ProjectionGuard::kFastRigBundleAdjuster>(cases, "rig");
  CheckOutputs<Model, ProjectionGuard::kFastIntrinsicsBundleAdjuster>(
      cases, "intrinsics");
}

#define THEIA_TEST_MODEL(NAME, MODEL) \
  TEST(CameraProjectionAvx2, MODEL) { CheckModel<MODEL>(); }
THEIA_AVX2_CAMERA_MODEL_LIST(THEIA_TEST_MODEL)
#undef THEIA_TEST_MODEL

TEST(CameraProjectionAvx2, DispatchCoversTheModels) {
  int count = 0;
  for (int t = 0; t < 32; ++t) {
    const auto type = static_cast<CameraIntrinsicsModelType>(t);
    avx2::DispatchCameraModel(type, [&](auto tag) {
      EXPECT_EQ(typename decltype(tag)::type().Type(), type);
      ++count;
    });
  }
  EXPECT_EQ(count, 11);
}

// ----------------------------------------------------------------------------
// atan
// ----------------------------------------------------------------------------
THEIA_AVX2 void VectorAtan(const double* x, double* out) {
  _mm256_storeu_pd(out, avx2::Atan(_mm256_loadu_pd(x)));
}
THEIA_AVX2 void VectorAtan2(const double* y, const double* x, double* out) {
  _mm256_storeu_pd(out,
                   avx2::Atan2(_mm256_loadu_pd(y), _mm256_loadu_pd(x)));
}

double UlpError(const double value, const long double reference) {
  const double a = std::abs(static_cast<double>(reference));
  const double ulp =
      std::nextafter(a, std::numeric_limits<double>::infinity()) - a;
  return static_cast<double>(std::abs(value - reference) / ulp);
}

// Random sign and logarithmic magnitude, or close to a breakpoint of the
// argument reduction.
double AtanArgument(std::mt19937_64& rng, const int i) {
  const double sign = rng() & 1 ? 1.0 : -1.0;
  switch (i % 4) {
    case 0:
      return sign * std::pow(10.0, Uniform(rng, -300, 300));
    case 1:
      return sign * std::pow(10.0, Uniform(rng, -4, 4));
    case 2:
      return sign * Uniform(rng, 0.0, 4.0);
    default: {
      const double points[3] = {0.66, 1.0, 2.41421356237309504880};
      return sign * points[rng() % 3] * (1.0 + Uniform(rng, -1e-6, 1e-6));
    }
  }
}

TEST(CameraProjectionAvx2, Atan) {
  if (!avx2::KernelsEnabled()) return;
  std::mt19937_64 rng(5);
  double worst = 0.0;
  for (int i = 0; i < 1000000; ++i) {
    double x[4], out[4];
    for (double& v : x) v = AtanArgument(rng, i);
    VectorAtan(x, out);
    for (int l = 0; l < 4; ++l) {
      const long double reference = std::atan(static_cast<long double>(x[l]));
      worst = std::max(worst, UlpError(out[l], reference));
    }
  }
  std::printf("    atan: worst error %.3f ulp\n", worst);
  EXPECT_LT(worst, 2.0);
}

TEST(CameraProjectionAvx2, Atan2) {
  if (!avx2::KernelsEnabled()) return;
  std::mt19937_64 rng(6);
  double worst = 0.0;
  for (int i = 0; i < 1000000; ++i) {
    double y[4], x[4], out[4];
    for (int l = 0; l < 4; ++l) {
      y[l] = AtanArgument(rng, i);
      x[l] = AtanArgument(rng, i + (l & 1));
    }
    VectorAtan2(y, x, out);
    for (int l = 0; l < 4; ++l) {
      const long double reference = std::atan2(
          static_cast<long double>(y[l]), static_cast<long double>(x[l]));
      // Subnormal results have fewer digits.
      if (std::abs(reference) < 1e-300L) continue;
      worst = std::max(worst, UlpError(out[l], reference));
    }
  }
  std::printf("    atan2: worst error %.3f ulp\n", worst);
  EXPECT_LT(worst, 2.0);
}

TEST(CameraProjectionAvx2, AtanSpecialValues) {
  if (!avx2::KernelsEnabled()) return;
  const double inf = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double values[] = {0.0,   -0.0,    1.0,  -1.0, inf,    -inf,
                           1e308, -1e-308, 0.66, -2.5, 4e-320, nan};
  for (const double a : values) {
    const double x1[4] = {a, a, a, a};
    double out[4];
    VectorAtan(x1, out);
    if (std::isnan(a)) {
      EXPECT_TRUE(std::isnan(out[0]));
    } else {
      EXPECT_DOUBLE_EQ(out[0], std::atan(a)) << a;
      EXPECT_EQ(std::signbit(out[0]), std::signbit(std::atan(a))) << a;
    }
    for (const double b : values) {
      const double x2[4] = {b, b, b, b};
      VectorAtan2(x1, x2, out);
      const double expected = std::atan2(a, b);
      if (std::isnan(expected)) {
        EXPECT_TRUE(std::isnan(out[0])) << a << " " << b;
      } else {
        EXPECT_DOUBLE_EQ(out[0], expected) << a << " " << b;
        EXPECT_EQ(std::signbit(out[0]), std::signbit(expected))
            << a << " " << b;
      }
    }
  }
}

}  // namespace
}  // namespace theia

#endif  // THEIA_CAMERA_PROJECTION_AVX2
