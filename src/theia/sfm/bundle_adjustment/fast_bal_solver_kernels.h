// Copyright (C) 2026, Steffen Urban
// All rights reserved.
//
// BSD-style license (see LICENSE).

#ifndef THEIA_SFM_BUNDLE_ADJUSTMENT_FAST_BAL_SOLVER_KERNELS_H_
#define THEIA_SFM_BUNDLE_ADJUSTMENT_FAST_BAL_SOLVER_KERNELS_H_

// Data layout of the native BAL solver and its AVX2 + FMA kernels. Internal to
// fast_bal_solver.cc.
//
// The kernels compute the same quantities as the scalar code of the solver, with
// the same precision, up to rounding. They are used if
// avx2::CpuSupportsAvx2Fma() holds. Inside them there is no Eigen and no
// allocation: all buffers come from the caller.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

#include "theia/sfm/bundle_adjustment/bundle_adjustment.h"
#include "theia/sfm/bundle_adjustment/reprojection_batch_avx2.h"
#include "theia/sfm/bundle_adjustment/simd_math_avx2.h"

namespace theia {
namespace bal_internal {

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

// ============================================================================
// Robust loss functions matching create_loss_function.cc.
// ============================================================================
struct LossEval {
  double rho;
  double sqrt_weight;
};

inline LossEval EvaluateLoss(const LossFunctionType type,
                             const double a,
                             const double s) {
  if (type == LossFunctionType::TRIVIAL || a <= 0.0) {
    return {s, 1.0};
  }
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

// ============================================================================
// Compact flat SoA BAL Problem representation.
// ============================================================================
struct BALCam {
  double c[3] = {0.0, 0.0, 0.0};
  double R[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  double f = 1.0;
  double k1 = 0.0;
  double k2 = 0.0;
  double f_lb = 1.0;
};

struct BALProblem {
  int num_cams = 0;
  int num_pts = 0;
  int num_obs = 0;
  std::vector<BALCam> cams;
  std::vector<double> pt_x;
  std::vector<double> pt_y;
  std::vector<double> pt_z;
  std::vector<int32_t> track_obs_off;
  std::vector<int32_t> obs_cam;
  std::vector<double> obs_u;
  std::vector<double> obs_v;
};

template <int D>
struct CachedBALObsJ;

template <>
struct CachedBALObsJ<6> {
  float j00, j01, j02;
  float j10, j11, j12;
  float qx, qy, qz;
};

template <>
struct CachedBALObsJ<9> {
  float j00, j01, j02;
  float j10, j11, j12;
  float qx, qy, qz;
  float jk[6];
};

template <int D>
struct LocalObsJ;

template <>
struct LocalObsJ<6> {
  int32_t cid;
  double j00, j01, j02;
  double j10, j11, j12;
  double qx, qy, qz;
};

template <>
struct LocalObsJ<9> {
  int32_t cid;
  double j00, j01, j02;
  double j10, j11, j12;
  double qx, qy, qz;
  double jk[6];
};

}  // namespace bal_internal
}  // namespace theia

#ifdef THEIA_SIMD_MATH_X86_AVX2

namespace theia {
namespace bal_internal {

static_assert(sizeof(BALCam) == 16 * sizeof(double), "transposed as 4 x 4");
static_assert(sizeof(CachedBALObsJ<6>) == 9 * sizeof(float), "packed");
static_assert(sizeof(CachedBALObsJ<9>) == 15 * sizeof(float), "packed");

// Observations projected together. A longer track is one block of its own.
constexpr int kObsBlock = 256;

// Jacobians of one observation in double precision. Zero if the observation is
// not valid.
struct ObsJac {
  double j00, j01, j02;
  double j10, j11, j12;
  double qx, qy, qz;
  double r0, r1;
  double valid;  // != 0 (all bits set) if valid
  double jk[6];
};

// Scratch of one thread.
struct BlockScratch {
  std::vector<double> x, y, z;
  std::vector<ObsJac> jac;

  void Resize(const int max_track_length) {
    // Rounded up to whole batches of four.
    const size_t n = std::max(kObsBlock, max_track_length) + 3;
    x.resize(n);
    y.resize(n);
    z.resize(n);
    jac.resize(n);
  }
};

// Camera side of the Schur operator for one vector v.
struct alignas(32) CamOperand {
  double col[3][4];  // columns of R
  double a[4];       // -R v_position
  double w[4];       // v_orientation
  double w_yzx[4];
  double k[4];  // v_intrinsics
};

// Sums of one camera over the observations of a chunk.
struct alignas(32) CamSums {
  double q[4];  // rotated into the position block at the end
  double c[4];  // orientation block, cyclically shifted
  double k[4];  // intrinsics block
};

THEIA_AVX2_INLINE __m256d Load4(const double* p) { return _mm256_loadu_pd(p); }
THEIA_AVX2_INLINE __m256d Load4(const float* p) {
  return _mm256_cvtps_pd(_mm_loadu_ps(p));
}
// (x, y, z, w) -> (y, z, x, w)
THEIA_AVX2_INLINE __m256d Yzx(const __m256d x) {
  return _mm256_permute4x64_pd(x, 0xC9);
}
// (x, y, z, w) -> (y, z, w, x)
THEIA_AVX2_INLINE __m256d Shift1(const __m256d x) {
  return _mm256_permute4x64_pd(x, 0x39);
}

THEIA_AVX2 inline void BuildCamOperands(const BALCam* cams,
                                        const double* v,
                                        const int num_cams,
                                        const int D,
                                        const bool fix_pos,
                                        const bool fix_ori,
                                        CamOperand* out) {
  for (int i = 0; i < num_cams; ++i) {
    const double* R = cams[i].R;
    const double* vc = v + static_cast<size_t>(i) * D;
    CamOperand& o = out[i];
    for (int c = 0; c < 3; ++c) {
      o.col[c][0] = R[c];
      o.col[c][1] = R[3 + c];
      o.col[c][2] = R[6 + c];
      o.col[c][3] = 0.0;
    }
    for (int r = 0; r < 3; ++r) {
      o.a[r] = fix_pos ? 0.0
                       : -(R[3 * r] * vc[0] + R[3 * r + 1] * vc[1] +
                           R[3 * r + 2] * vc[2]);
      o.w[r] = fix_ori ? 0.0 : vc[3 + r];
      o.k[r] = D == 9 ? vc[D - 3 + r] : 0.0;
    }
    o.a[3] = o.w[3] = o.k[3] = 0.0;
    o.w_yzx[0] = o.w[1];
    o.w_yzx[1] = o.w[2];
    o.w_yzx[2] = o.w[0];
    o.w_yzx[3] = 0.0;
  }
}

// (dot(j0, x0) + dot(k0, y0), dot(j1, x0) + dot(k1, y0)) as two broadcasts.
THEIA_AVX2_INLINE void SumPairToBroadcasts(const __m256d m0,
                                           const __m256d m1,
                                           __m256d* s0,
                                           __m256d* s1) {
  const __m256d h = _mm256_hadd_pd(m0, m1);
  const __m256d s = _mm256_castpd128_pd256(
      _mm_add_pd(_mm256_castpd256_pd128(h), _mm256_extractf128_pd(h, 1)));
  *s0 = _mm256_permute4x64_pd(s, 0x00);
  *s1 = _mm256_permute4x64_pd(s, 0x55);
}

// u = E^T v of one point: sum over its n observations of J_point^T J_cam v.
// Rec is CachedBALObsJ<D> or ObsJac.
template <int D, typename Rec>
THEIA_AVX2_INLINE void PointPass(const BALCam* cams,
                                 const CamOperand* op,
                                 const int32_t* cid,
                                 const Rec* jac,
                                 const int n,
                                 double u[4]) {
  __m256d sum = _mm256_setzero_pd();
  for (int i = 0; i < n; ++i) {
    const Rec& J = jac[i];
    const CamOperand& c = op[cid[i]];
    const double* R = cams[cid[i]].R;
    const __m256d j0 = Load4(&J.j00);
    const __m256d j1 = Load4(&J.j10);
    const __m256d q = Shift1(Load4(&J.j12));  // qx, qy, qz, j12
    // dq = a + w x q. Lane 3 is zero.
    const __m256d cross = _mm256_fmsub_pd(_mm256_loadu_pd(c.w), Yzx(q),
                                          _mm256_loadu_pd(c.w_yzx) * q);
    const __m256d dq = _mm256_loadu_pd(c.a) + Yzx(cross);
    __m256d m0 = j0 * dq;
    __m256d m1 = j1 * dq;
    if constexpr (D == 9) {
      const __m256d k = _mm256_loadu_pd(c.k);
      m0 = _mm256_fmadd_pd(Load4(&J.jk[0]), k, m0);
      m1 = _mm256_fmadd_pd(Shift1(Load4(&J.jk[2])), k, m1);
    }
    __m256d dr0, dr1;
    SumPairToBroadcasts(m0, m1, &dr0, &dr1);
    const __m256d v = _mm256_fmadd_pd(j0, dr0, j1 * dr1);
    // R^T v. Lane 3 is not used.
    sum = _mm256_fmadd_pd(_mm256_loadu_pd(R),
                          _mm256_permute4x64_pd(v, 0x00), sum);
    sum = _mm256_fmadd_pd(_mm256_loadu_pd(R + 3),
                          _mm256_permute4x64_pd(v, 0x55), sum);
    sum = _mm256_fmadd_pd(_mm256_loadu_pd(R + 6),
                          _mm256_permute4x64_pd(v, 0xAA), sum);
  }
  _mm256_storeu_pd(u, sum);
}

// Adds J_cam^T J_point w of one point to the camera sums.
template <int D, typename Rec>
THEIA_AVX2_INLINE void CameraPass(const CamOperand* op,
                                  const int32_t* cid,
                                  const Rec* jac,
                                  const int n,
                                  const double w0,
                                  const double w1,
                                  const double w2,
                                  CamSums* sums) {
  const __m256d vw0 = _mm256_set1_pd(w0);
  const __m256d vw1 = _mm256_set1_pd(w1);
  const __m256d vw2 = _mm256_set1_pd(w2);
  for (int i = 0; i < n; ++i) {
    const Rec& J = jac[i];
    const CamOperand& c = op[cid[i]];
    CamSums& s = sums[cid[i]];
    const __m256d j0 = Load4(&J.j00);
    const __m256d j1 = Load4(&J.j10);
    const __m256d qo = Shift1(Load4(&J.j12));
    __m256d dqw = _mm256_loadu_pd(c.col[0]) * vw0;
    dqw = _mm256_fmadd_pd(_mm256_loadu_pd(c.col[1]), vw1, dqw);
    dqw = _mm256_fmadd_pd(_mm256_loadu_pd(c.col[2]), vw2, dqw);
    __m256d dr0, dr1;
    SumPairToBroadcasts(j0 * dqw, j1 * dqw, &dr0, &dr1);
    const __m256d q = _mm256_fmadd_pd(j0, dr0, j1 * dr1);
    _mm256_storeu_pd(s.q, _mm256_loadu_pd(s.q) + q);
    const __m256d cross = _mm256_fmsub_pd(qo, Yzx(q), Yzx(qo) * q);
    _mm256_storeu_pd(s.c, _mm256_loadu_pd(s.c) + cross);
    if constexpr (D == 9) {
      const __m256d k = _mm256_fmadd_pd(Load4(&J.jk[0]), dr0,
                                        Shift1(Load4(&J.jk[2])) * dr1);
      _mm256_storeu_pd(s.k, _mm256_loadu_pd(s.k) + k);
    }
  }
}

// ============================================================================
// Batched projection.
// ============================================================================
struct LossSetup {
  LossFunctionType type;
  double a;
};

// Four observations: camera, point and measurement of each.
struct BatchProjection {
  __m256d c[16];  // BALCam, transposed
  __m256d qx, qy, qz, inv_z, nx, ny, r2, dd;
  __m256d ex, ey;
  __m256d valid;
};

// Lane l takes observation min(o + l, last).
THEIA_AVX2_INLINE void ProjectBatch(const BALCam* cams,
                                    const int32_t* cid,
                                    const double* u,
                                    const double* v,
                                    const double* x,
                                    const double* y,
                                    const double* z,
                                    const int i,
                                    const int n,
                                    BatchProjection* p) {
  const int i1 = std::min(i + 1, n - 1);
  const int i2 = std::min(i + 2, n - 1);
  const int i3 = std::min(i + 3, n - 1);
  const double* cam[4] = {cams[cid[i]].c, cams[cid[i1]].c, cams[cid[i2]].c,
                          cams[cid[i3]].c};
  avx2::LoadTransposed<16>(cam, p->c);
  __m256d ou, ov;
  if (i + 4 <= n) {
    ou = _mm256_loadu_pd(u + i);
    ov = _mm256_loadu_pd(v + i);
  } else {
    ou = _mm256_setr_pd(u[i], u[i1], u[i2], u[i3]);
    ov = _mm256_setr_pd(v[i], v[i1], v[i2], v[i3]);
  }
  // The scratch holds whole batches, padded with the last point.
  const __m256d dx = _mm256_loadu_pd(x + i) - p->c[0];
  const __m256d dy = _mm256_loadu_pd(y + i) - p->c[1];
  const __m256d dz = _mm256_loadu_pd(z + i) - p->c[2];
  const __m256d* R = p->c + 3;
  p->qx = R[0] * dx + R[1] * dy + R[2] * dz;
  p->qy = R[3] * dx + R[4] * dy + R[5] * dz;
  // Compared with a threshold, so rounded as in the scalar code.
  p->qz = avx2::Rounded(R[6] * dx) + avx2::Rounded(R[7] * dy) +
          avx2::Rounded(R[8] * dz);
  const __m256d f = p->c[12], k1 = p->c[13], k2 = p->c[14];
  p->inv_z = avx2::Set1(1.0) / p->qz;
  p->nx = p->qx * p->inv_z;
  p->ny = p->qy * p->inv_z;
  p->r2 = p->nx * p->nx + p->ny * p->ny;
  p->dd = avx2::Set1(1.0) + p->r2 * (k1 + k2 * p->r2);
  const __m256d u_pred = f * (p->nx * p->dd);
  const __m256d v_pred = f * (p->ny * p->dd);
  p->valid = avx2::And(
      avx2::NotLt(avx2::Abs(p->qz), avx2::Set1(1e-12)),
      avx2::And(avx2::IsFinite(u_pred), avx2::IsFinite(v_pred)));
  p->ex = u_pred - ou;
  p->ey = v_pred - ov;
}

// Weighted Jacobians and residuals of the n observations starting at cid, u, v.
// Writes n rounded up to a multiple of four records.
template <int D>
THEIA_AVX2_INLINE void JacobianBlock(const BALCam* cams,
                                     const int32_t* cid,
                                     const double* u,
                                     const double* v,
                                     const LossSetup& loss,
                                     const int n,
                                     BlockScratch* scratch) {
  for (int i = 0; i < n; i += 4) {
    BatchProjection p;
    ProjectBatch(cams, cid, u, v, scratch->x.data(), scratch->y.data(),
                 scratch->z.data(), i, n, &p);
    const __m256d f = p.c[12], k1 = p.c[13], k2 = p.c[14];
    const __m256d w = avx2::SqrtLossWeight4(
        loss.type, loss.a, p.ex * p.ex + p.ey * p.ey);
    const __m256d two = avx2::Set1(2.0);
    const __m256d dr = k1 + two * k2 * p.r2;
    const __m256d din00 = p.dd + two * p.nx * p.nx * dr;
    const __m256d din01 = two * p.nx * p.ny * dr;
    const __m256d din11 = p.dd + two * p.ny * p.ny * dr;
    const __m256d fwz = f * p.inv_z * w;
    const __m256d m = p.valid;
    const __m256d j00 = avx2::And(m, fwz * din00);
    const __m256d j01 = avx2::And(m, fwz * din01);
    const __m256d j02 = avx2::And(m, -(j00 * p.nx + j01 * p.ny));
    const __m256d j10 = j01;
    const __m256d j11 = avx2::And(m, fwz * din11);
    const __m256d j12 = avx2::And(m, -(j10 * p.nx + j11 * p.ny));
    const __m256d qx = avx2::And(m, p.qx);
    const __m256d qy = avx2::And(m, p.qy);
    const __m256d qz = avx2::And(m, p.qz);
    const __m256d r0 = avx2::And(m, w * p.ex);
    const __m256d r1 = avx2::And(m, w * p.ey);

    ObsJac* out = scratch->jac.data() + i;
    __m256d t[4];
    avx2::Transpose4(j00, j01, j02, j10, t);
    for (int l = 0; l < 4; ++l) _mm256_storeu_pd(&out[l].j00, t[l]);
    avx2::Transpose4(j11, j12, qx, qy, t);
    for (int l = 0; l < 4; ++l) _mm256_storeu_pd(&out[l].j11, t[l]);
    avx2::Transpose4(qz, r0, r1, m, t);
    for (int l = 0; l < 4; ++l) _mm256_storeu_pd(&out[l].qz, t[l]);
    if constexpr (D == 9) {
      const __m256d fw = f * w;
      const __m256d r4 = p.r2 * p.r2;
      const __m256d jk0 = avx2::And(m, w * (p.nx * p.dd));
      const __m256d jk1 = avx2::And(m, fw * p.nx * p.r2);
      const __m256d jk2 = avx2::And(m, fw * p.nx * r4);
      const __m256d jk3 = avx2::And(m, w * (p.ny * p.dd));
      const __m256d jk4 = avx2::And(m, fw * p.ny * p.r2);
      const __m256d jk5 = avx2::And(m, fw * p.ny * r4);
      avx2::Transpose4(jk0, jk1, jk2, jk3, t);
      for (int l = 0; l < 4; ++l) _mm256_storeu_pd(&out[l].jk[0], t[l]);
      avx2::Transpose4(jk2, jk3, jk4, jk5, t);
      for (int l = 0; l < 4; ++l) _mm256_storeu_pd(&out[l].jk[2], t[l]);
    }
  }
}

// Collects tracks from t on into the point arrays of the scratch and returns the
// end of the block. *n is its number of observations.
THEIA_AVX2_INLINE int FillBlock(const int32_t* track_obs_off,
                                const double* px,
                                const double* py,
                                const double* pz,
                                const int t,
                                const int end,
                                BlockScratch* scratch,
                                int* n) {
  double* x = scratch->x.data();
  double* y = scratch->y.data();
  double* z = scratch->z.data();
  const int32_t first = track_obs_off[t];
  int te = t;
  int count = 0;
  while (te < end) {
    const int32_t next = track_obs_off[te + 1] - first;
    if (next > kObsBlock && count > 0) break;
    for (int i = count; i < next; ++i) {
      x[i] = px[te];
      y[i] = py[te];
      z[i] = pz[te];
    }
    count = next;
    ++te;
  }
  for (int i = count; i < ((count + 3) & ~3); ++i) {
    x[i] = x[count - 1];
    y[i] = y[count - 1];
    z[i] = z[count - 1];
  }
  *n = count;
  return te;
}

// Cost of the tracks [begin, end), infinity if an observation is not valid.
THEIA_AVX2 inline double CostRange(const BALProblem& P,
                                   const LossSetup loss,
                                   const BALCam* cams,
                                   const double* px,
                                   const double* py,
                                   const double* pz,
                                   const int begin,
                                   const int end,
                                   BlockScratch* scratch) {
  const int32_t* off = P.track_obs_off.data();
  const __m256d lane = _mm256_setr_pd(0.0, 1.0, 2.0, 3.0);
  __m256d sum = _mm256_setzero_pd();
  __m256d all_valid = _mm256_cmp_pd(sum, sum, _CMP_EQ_OQ);
  for (int t = begin; t < end;) {
    int n = 0;
    const int te = FillBlock(off, px, py, pz, t, end, scratch, &n);
    const int32_t first = off[t];
    for (int i = 0; i < n; i += 4) {
      BatchProjection p;
      ProjectBatch(cams, P.obs_cam.data() + first, P.obs_u.data() + first,
                   P.obs_v.data() + first, scratch->x.data(),
                   scratch->y.data(), scratch->z.data(), i, n, &p);
      all_valid = avx2::And(all_valid, p.valid);
      __m256d rho = avx2::LossRho4(
          loss.type, loss.a, p.ex * p.ex + p.ey * p.ey);
      if (i + 4 > n) {
        rho = avx2::And(rho, avx2::Lt(lane, avx2::Set1(n - i)));
      }
      sum += avx2::Set1(0.5) * rho;
    }
    t = te;
  }
  if (_mm256_movemask_pd(all_valid) != 0xF) {
    return std::numeric_limits<double>::infinity();
  }
  alignas(32) double s[4];
  _mm256_store_pd(s, sum);
  return (s[0] + s[1]) + (s[2] + s[3]);
}

// ============================================================================
// Schur complement operator.
// ============================================================================
struct OperatorArgs {
  const BALProblem* P;
  const CamOperand* op;
  const double* Hpp_inv;
  LossSetup loss;
  bool fix_pos;
  bool fix_ori;
};

template <int D>
THEIA_AVX2_INLINE void OperatorTrack(const OperatorArgs& a,
                                     const int t,
                                     const int32_t* cid,
                                     const int n,
                                     const CachedBALObsJ<D>* cached,
                                     const ObsJac* local,
                                     CamSums* sums) {
  const BALCam* cams = a.P->cams.data();
  const double* Hinv = a.Hpp_inv + 6 * t;
  double u[4];
  if (cached != nullptr) {
    PointPass<D>(cams, a.op, cid, cached, n, u);
  } else {
    PointPass<D>(cams, a.op, cid, local, n, u);
  }
  const double w0 = Hinv[0] * u[0] + Hinv[1] * u[1] + Hinv[2] * u[2];
  const double w1 = Hinv[1] * u[0] + Hinv[3] * u[1] + Hinv[4] * u[2];
  const double w2 = Hinv[2] * u[0] + Hinv[4] * u[1] + Hinv[5] * u[2];
  if (cached != nullptr) {
    CameraPass<D>(a.op, cid, cached, n, w0, w1, w2, sums);
  } else {
    CameraPass<D>(a.op, cid, local, n, w0, w1, w2, sums);
  }
}

// y = E Hpp^-1 E^T v over the tracks [begin, end). cached is null if the
// Jacobians are recomputed.
template <int D>
THEIA_AVX2 void OperatorRange(const OperatorArgs& a,
                              const int begin,
                              const int end,
                              const CachedBALObsJ<D>* cached,
                              BlockScratch* scratch,
                              CamSums* sums,
                              double* y) {
  const BALProblem& P = *a.P;
  const int N = P.num_cams;
  const int32_t* off = P.track_obs_off.data();
  const int32_t* obs_cam = P.obs_cam.data();
  std::memset(sums, 0, sizeof(CamSums) * N);
  if (cached != nullptr) {
    for (int t = begin; t < end; ++t) {
      OperatorTrack<D>(a, t, obs_cam + off[t], off[t + 1] - off[t],
                       cached + off[t], nullptr, sums);
    }
  } else {
    for (int t = begin; t < end;) {
      int n = 0;
      const int te = FillBlock(off, P.pt_x.data(), P.pt_y.data(),
                               P.pt_z.data(), t, end, scratch, &n);
      const int32_t first = off[t];
      JacobianBlock<D>(P.cams.data(), obs_cam + first, P.obs_u.data() + first,
                       P.obs_v.data() + first, a.loss, n, scratch);
      for (; t < te; ++t) {
        OperatorTrack<D>(a, t, obs_cam + off[t], off[t + 1] - off[t], nullptr,
                         scratch->jac.data() + (off[t] - first), sums);
      }
    }
  }
  for (int i = 0; i < N; ++i) {
    const double* R = P.cams[i].R;
    const CamSums& s = sums[i];
    double* yc = y + static_cast<size_t>(i) * D;
    for (int r = 0; r < 3; ++r) {
      yc[r] = a.fix_pos ? 0.0
                        : -(R[r] * s.q[0] + R[3 + r] * s.q[1] +
                            R[6 + r] * s.q[2]);
    }
    // c holds (y, z, x) = (c[0], c[1], c[2]) of the cross product sum.
    yc[3] = a.fix_ori ? 0.0 : s.c[1];
    yc[4] = a.fix_ori ? 0.0 : s.c[2];
    yc[5] = a.fix_ori ? 0.0 : s.c[0];
    if constexpr (D == 9) {
      yc[6] = s.k[0];
      yc[7] = s.k[1];
      yc[8] = s.k[2];
    }
  }
}

// ============================================================================
// Point back-substitution.
// ============================================================================
struct BackSubstitutionArgs {
  OperatorArgs common;  // op holds the camera step
  const double* gp;
  const double* pt_diag;
  double lambda;
  double* trial_px;
  double* trial_py;
  double* trial_pz;
};

// Returns the predicted reduction of the points [begin, end).
template <int D>
THEIA_AVX2 double BackSubstituteRange(const BackSubstitutionArgs& a,
                                      const int begin,
                                      const int end,
                                      const CachedBALObsJ<D>* cached,
                                      BlockScratch* scratch) {
  const BALProblem& P = *a.common.P;
  const BALCam* cams = P.cams.data();
  const int32_t* off = P.track_obs_off.data();
  const int32_t* obs_cam = P.obs_cam.data();
  const double lambda = a.lambda;
  double local_pred = 0.0;
  for (int t = begin; t < end;) {
    int te = end;
    int32_t first = 0;
    if (cached == nullptr) {
      int n = 0;
      te = FillBlock(off, P.pt_x.data(), P.pt_y.data(), P.pt_z.data(), t, end,
                     scratch, &n);
      first = off[t];
      JacobianBlock<D>(cams, obs_cam + first, P.obs_u.data() + first,
                       P.obs_v.data() + first, a.common.loss, n, scratch);
    }
    for (; t < te; ++t) {
      const int32_t oa = off[t];
      const int n = off[t + 1] - oa;
      double u[4];
      if (cached != nullptr) {
        PointPass<D>(cams, a.common.op, obs_cam + oa, cached + oa, n, u);
      } else {
        PointPass<D>(cams, a.common.op, obs_cam + oa,
                     scratch->jac.data() + (oa - first), n, u);
      }
      const double* Hinv = a.common.Hpp_inv + 6 * t;
      const double* gp = a.gp + 3 * t;
      const double* diag = a.pt_diag + 3 * t;
      const double b0 = gp[0] - u[0], b1 = gp[1] - u[1], b2 = gp[2] - u[2];
      const double dx0 = Hinv[0] * b0 + Hinv[1] * b1 + Hinv[2] * b2;
      const double dx1 = Hinv[1] * b0 + Hinv[3] * b1 + Hinv[4] * b2;
      const double dx2 = Hinv[2] * b0 + Hinv[4] * b1 + Hinv[5] * b2;
      local_pred += 0.5 * (dx0 * (lambda * diag[0] * dx0 + gp[0]) +
                           dx1 * (lambda * diag[1] * dx1 + gp[1]) +
                           dx2 * (lambda * diag[2] * dx2 + gp[2]));
      a.trial_px[t] = P.pt_x[t] + dx0;
      a.trial_py[t] = P.pt_y[t] + dx1;
      a.trial_pz[t] = P.pt_z[t] + dx2;
    }
  }
  return local_pred;
}

// ============================================================================
// Jacobian and Schur complement accumulation.
// ============================================================================

// D doubles in registers.
template <int D>
struct Row;

template <>
struct Row<6> {
  __m256d a;  // 0..3
  __m128d b;  // 4..5
};

template <>
struct Row<9> {
  __m256d a, b;  // 0..3, 4..7
  __m128d c;     // 8, upper lane zero
};

template <int D>
THEIA_AVX2_INLINE Row<D> LoadRow(const double* p) {
  if constexpr (D == 6) {
    return {_mm256_loadu_pd(p), _mm_loadu_pd(p + 4)};
  } else {
    return {_mm256_loadu_pd(p), _mm256_loadu_pd(p + 4), _mm_load_sd(p + 8)};
  }
}

template <int D>
THEIA_AVX2_INLINE void StoreRow(double* p, const Row<D>& r) {
  _mm256_storeu_pd(p, r.a);
  if constexpr (D == 6) {
    _mm_storeu_pd(p + 4, r.b);
  } else {
    _mm256_storeu_pd(p + 4, r.b);
    _mm_store_sd(p + 8, r.c);
  }
}

// x s + y t
template <int D>
THEIA_AVX2_INLINE Row<D> Combine(const Row<D>& x,
                                 const double s,
                                 const Row<D>& y,
                                 const double t) {
  const __m256d vs = _mm256_set1_pd(s), vt = _mm256_set1_pd(t);
  const __m128d xs = _mm256_castpd256_pd128(vs);
  const __m128d xt = _mm256_castpd256_pd128(vt);
  if constexpr (D == 6) {
    return {_mm256_fmadd_pd(x.a, vs, y.a * vt),
            _mm_fmadd_pd(x.b, xs, y.b * xt)};
  } else {
    return {_mm256_fmadd_pd(x.a, vs, y.a * vt),
            _mm256_fmadd_pd(x.b, vs, y.b * vt),
            _mm_fmadd_pd(x.c, xs, y.c * xt)};
  }
}

// x s + y t + z r
template <int D>
THEIA_AVX2_INLINE Row<D> Combine(const Row<D>& x,
                                 const double s,
                                 const Row<D>& y,
                                 const double t,
                                 const Row<D>& z,
                                 const double r) {
  Row<D> out = Combine<D>(x, s, y, t);
  const __m256d vr = _mm256_set1_pd(r);
  const __m128d xr = _mm256_castpd256_pd128(vr);
  out.a = _mm256_fmadd_pd(z.a, vr, out.a);
  if constexpr (D == 6) {
    out.b = _mm_fmadd_pd(z.b, xr, out.b);
  } else {
    out.b = _mm256_fmadd_pd(z.b, vr, out.b);
    out.c = _mm_fmadd_pd(z.c, xr, out.c);
  }
  return out;
}

// dst += x or dst -= x, converted to the scalar type of dst first.
template <int D, bool kSubtract>
THEIA_AVX2_INLINE void Accumulate(double* dst, const Row<D>& x) {
  const Row<D> d = LoadRow<D>(dst);
  Row<D> out;
  out.a = kSubtract ? d.a - x.a : d.a + x.a;
  out.b = kSubtract ? d.b - x.b : d.b + x.b;
  if constexpr (D == 9) out.c = kSubtract ? d.c - x.c : d.c + x.c;
  StoreRow<D>(dst, out);
}

template <int D, bool kSubtract>
THEIA_AVX2_INLINE void Accumulate(float* dst, const Row<D>& x) {
  const __m128 a = _mm256_cvtpd_ps(x.a);
  const __m128 d0 = _mm_loadu_ps(dst);
  _mm_storeu_ps(dst, kSubtract ? d0 - a : d0 + a);
  if constexpr (D == 6) {
    const __m128 b = _mm_cvtpd_ps(x.b);
    const __m128 d1 = _mm_castpd_ps(
        _mm_load_sd(reinterpret_cast<const double*>(dst + 4)));
    _mm_store_sd(reinterpret_cast<double*>(dst + 4),
                 _mm_castps_pd(kSubtract ? d1 - b : d1 + b));
  } else {
    const __m128 b = _mm256_cvtpd_ps(x.b);
    const __m128 d1 = _mm_loadu_ps(dst + 4);
    _mm_storeu_ps(dst + 4, kSubtract ? d1 - b : d1 + b);
    const __m128 c = _mm_cvtpd_ps(x.c);
    const __m128 d2 = _mm_load_ss(dst + 8);
    _mm_store_ss(dst + 8, kSubtract ? d2 - c : d2 + c);
  }
}

// (-jp, q x j, jk), zero for a fixed block.
template <int D>
THEIA_AVX2_INLINE Row<D> CameraJacobianRow(const __m256d jp,
                                           const __m256d j,
                                           const __m256d q,
                                           const double* jk,
                                           const __m256d pos_mask,
                                           const __m256d ori_mask) {
  const __m256d position = avx2::And(pos_mask, -jp);
  const __m256d cross = avx2::And(
      ori_mask, Yzx(_mm256_fmsub_pd(q, Yzx(j), Yzx(q) * j)));
  // (position, cross[0])
  const __m256d a = _mm256_blend_pd(
      position, _mm256_permute4x64_pd(cross, 0x00), 0x8);
  const __m128d tail = _mm256_castpd256_pd128(Shift1(cross));  // cross[1], [2]
  if constexpr (D == 6) {
    return {a, tail};
  } else {
    return {a, _mm256_set_m128d(_mm_loadu_pd(jk), tail), _mm_load_sd(jk + 2)};
  }
}

template <int D>
THEIA_AVX2_INLINE void StoreCachedJacobian(const ObsJac& J,
                                           CachedBALObsJ<D>* out) {
  float* f = &out->j00;
  _mm_storeu_ps(f, _mm256_cvtpd_ps(_mm256_loadu_pd(&J.j00)));
  _mm_storeu_ps(f + 4, _mm256_cvtpd_ps(_mm256_loadu_pd(&J.j11)));
  out->qz = static_cast<float>(J.qz);
  if constexpr (D == 9) {
    _mm_storeu_ps(out->jk, _mm256_cvtpd_ps(_mm256_loadu_pd(&J.jk[0])));
    _mm_storeu_ps(out->jk + 2, _mm256_cvtpd_ps(_mm256_loadu_pd(&J.jk[2])));
  }
}

template <int D, typename SchurScalar>
struct AccumulateArgs {
  const BALProblem* P;
  LossSetup loss;
  bool fix_pos;
  bool fix_ori;
  double lambda;
  CachedBALObsJ<D>* obs_j;  // null if not cached
  double* Hpp_inv;
  double* gp;
  double* pt_diag;
  // Accumulators of the chunk. bcc_diag and s_diag are used by PCG, S by the
  // dense solver (then they are null).
  double* g;
  double* b_diag;
  SchurScalar* bcc_diag;
  SchurScalar* s_diag;
  SchurScalar* S;
  // 3 * D doubles per observation of the longest track.
  double* Et;
  double* W;
  int32_t* cams_t;
};

// S[rows of a, columns of b] -= W_a^T E_b.
template <int D, typename SchurScalar>
THEIA_AVX2_INLINE void SubtractBlock(const double* Wa,
                                     const double* Eb,
                                     SchurScalar* dst,
                                     const size_t stride) {
  const Row<D> e0 = LoadRow<D>(Eb);
  const Row<D> e1 = LoadRow<D>(Eb + D);
  const Row<D> e2 = LoadRow<D>(Eb + 2 * D);
  for (int r = 0; r < D; ++r) {
    Accumulate<D, true>(dst + r * stride, Combine<D>(e0, Wa[r], e1, Wa[D + r],
                                                     e2, Wa[2 * D + r]));
  }
}

template <int D, typename SchurScalar>
THEIA_AVX2 void AccumulateRange(const AccumulateArgs<D, SchurScalar>& a,
                                const int begin,
                                const int end,
                                BlockScratch* scratch) {
  const BALProblem& P = *a.P;
  const BALCam* cams = P.cams.data();
  const int32_t* off = P.track_obs_off.data();
  const int32_t* obs_cam = P.obs_cam.data();
  const size_t P_dim = static_cast<size_t>(D) * P.num_cams;
  const __m256d all = _mm256_castsi256_pd(_mm256_set1_epi64x(-1));
  const __m256d pos_mask = a.fix_pos ? _mm256_setzero_pd() : all;
  const __m256d ori_mask = a.fix_ori ? _mm256_setzero_pd() : all;
  int32_t* cams_t = a.cams_t;

  for (int t = begin; t < end;) {
    int num_block_obs = 0;
    const int te = FillBlock(off, P.pt_x.data(), P.pt_y.data(),
                             P.pt_z.data(), t, end, scratch, &num_block_obs);
    const int32_t first = off[t];
    JacobianBlock<D>(cams, obs_cam + first, P.obs_u.data() + first,
                     P.obs_v.data() + first, a.loss, num_block_obs, scratch);

    for (; t < te; ++t) {
      const int32_t oa = off[t];
      const int32_t ob = off[t + 1];
      // Point Hessian: its diagonal and (01, 12, 20).
      __m256d h_diag = _mm256_setzero_pd();
      __m256d h_off = _mm256_setzero_pd();
      __m256d g_pt = _mm256_setzero_pd();
      int nf = 0;

      for (int32_t o = oa; o < ob; ++o) {
        const ObsJac& J = scratch->jac[o - first];
        if (a.obs_j != nullptr) StoreCachedJacobian<D>(J, a.obs_j + o);
        uint64_t valid;
        std::memcpy(&valid, &J.valid, sizeof(valid));
        if (valid == 0) continue;
        const int32_t cid = obs_cam[o];
        const double* R = cams[cid].R;
        const __m256d R0 = _mm256_loadu_pd(R);
        const __m256d R1 = _mm256_loadu_pd(R + 3);
        const __m256d R2 = _mm256_loadu_pd(R + 6);
        // Point Jacobian rows J R.
        __m256d jp0 = _mm256_set1_pd(J.j00) * R0;
        jp0 = _mm256_fmadd_pd(_mm256_set1_pd(J.j01), R1, jp0);
        jp0 = _mm256_fmadd_pd(_mm256_set1_pd(J.j02), R2, jp0);
        __m256d jp1 = _mm256_set1_pd(J.j10) * R0;
        jp1 = _mm256_fmadd_pd(_mm256_set1_pd(J.j11), R1, jp1);
        jp1 = _mm256_fmadd_pd(_mm256_set1_pd(J.j12), R2, jp1);

        h_diag = _mm256_fmadd_pd(jp0, jp0, _mm256_fmadd_pd(jp1, jp1, h_diag));
        h_off = _mm256_fmadd_pd(
            jp0, Yzx(jp0), _mm256_fmadd_pd(jp1, Yzx(jp1), h_off));
        g_pt = _mm256_fnmadd_pd(
            jp0, _mm256_set1_pd(J.r0),
            _mm256_fnmadd_pd(jp1, _mm256_set1_pd(J.r1), g_pt));

        const __m256d q = _mm256_loadu_pd(&J.qx);  // lane 3 is masked or unused
        const Row<D> jc0 = CameraJacobianRow<D>(
            jp0, _mm256_loadu_pd(&J.j00), q, J.jk, pos_mask, ori_mask);
        const Row<D> jc1 = CameraJacobianRow<D>(
            jp1, _mm256_loadu_pd(&J.j10), q, J.jk + 3, pos_mask, ori_mask);
        double c0[D], c1[D];
        StoreRow<D>(c0, jc0);
        StoreRow<D>(c1, jc1);

        const size_t cam_off = static_cast<size_t>(cid) * D;
        Accumulate<D, true>(a.g + cam_off, Combine<D>(jc0, J.r0, jc1, J.r1));
        double* bd = a.b_diag + cam_off;
        for (int k = 0; k < D; ++k) bd[k] += c0[k] * c0[k] + c1[k] * c1[k];

        if (a.S == nullptr) {
          SchurScalar* Bii =
              a.bcc_diag + static_cast<size_t>(cid) * D * D;
          for (int r = 0; r < D; ++r) {
            Accumulate<D, false>(Bii + r * D,
                                 Combine<D>(jc0, c0[r], jc1, c1[r]));
          }
        } else {
          // The lower part of the diagonal block is overwritten later.
          SchurScalar* block = a.S + cam_off * P_dim + cam_off;
          for (int r = 0; r < D; ++r) {
            Accumulate<D, false>(block + r * P_dim,
                                 Combine<D>(jc0, c0[r], jc1, c1[r]));
          }
        }

        // E^T of this observation, row k belongs to point coordinate k.
        double p0[4], p1[4];
        _mm256_storeu_pd(p0, jp0);
        _mm256_storeu_pd(p1, jp1);
        double* Et = a.Et + static_cast<size_t>(nf) * 3 * D;
        for (int k = 0; k < 3; ++k) {
          StoreRow<D>(Et + k * D, Combine<D>(jc0, p0[k], jc1, p1[k]));
        }
        cams_t[nf++] = cid;
      }

      double hd[4], ho[4], gp[4];
      _mm256_storeu_pd(hd, h_diag);
      _mm256_storeu_pd(ho, h_off);
      _mm256_storeu_pd(gp, g_pt);
      double Hpp[6] = {hd[0], ho[0], ho[2], hd[1], ho[1], hd[2]};
      const double dp0 = std::max(Hpp[0], 1e-6);
      const double dp1 = std::max(Hpp[3], 1e-6);
      const double dp2 = std::max(Hpp[5], 1e-6);
      a.pt_diag[3 * t + 0] = dp0;
      a.pt_diag[3 * t + 1] = dp1;
      a.pt_diag[3 * t + 2] = dp2;
      Hpp[0] += a.lambda * dp0 + 1e-9;
      Hpp[3] += a.lambda * dp1 + 1e-9;
      Hpp[5] += a.lambda * dp2 + 1e-9;

      double Hinv[6];
      if (!InvSym3x3(Hpp, Hinv)) {
        std::memset(a.Hpp_inv + 6 * static_cast<size_t>(t), 0,
                    sizeof(double) * 6);
        a.gp[3 * t + 0] = a.gp[3 * t + 1] = a.gp[3 * t + 2] = 0.0;
        continue;
      }
      std::memcpy(a.Hpp_inv + 6 * static_cast<size_t>(t), Hinv,
                  sizeof(double) * 6);
      a.gp[3 * t + 0] = gp[0];
      a.gp[3 * t + 1] = gp[1];
      a.gp[3 * t + 2] = gp[2];

      // W = Hpp^-1 E^T.
      for (int i = 0; i < nf; ++i) {
        const double* Et = a.Et + static_cast<size_t>(i) * 3 * D;
        double* W = a.W + static_cast<size_t>(i) * 3 * D;
        const Row<D> e0 = LoadRow<D>(Et);
        const Row<D> e1 = LoadRow<D>(Et + D);
        const Row<D> e2 = LoadRow<D>(Et + 2 * D);
        const Row<D> w0 =
            Combine<D>(e0, Hinv[0], e1, Hinv[1], e2, Hinv[2]);
        const Row<D> w1 =
            Combine<D>(e0, Hinv[1], e1, Hinv[3], e2, Hinv[4]);
        const Row<D> w2 =
            Combine<D>(e0, Hinv[2], e1, Hinv[4], e2, Hinv[5]);
        StoreRow<D>(W, w0);
        StoreRow<D>(W + D, w1);
        StoreRow<D>(W + 2 * D, w2);
        Accumulate<D, true>(a.g + static_cast<size_t>(cams_t[i]) * D,
                            Combine<D>(w0, gp[0], w1, gp[1], w2, gp[2]));
      }

      for (int i = 0; i < nf; ++i) {
        const size_t ca = cams_t[i];
        const double* Wa = a.W + static_cast<size_t>(i) * 3 * D;
        if (a.S == nullptr) {
          SubtractBlock<D>(Wa, a.Et + static_cast<size_t>(i) * 3 * D,
                           a.s_diag + ca * D * D, D);
          continue;
        }
        for (int j = i; j < nf; ++j) {
          const size_t cb = cams_t[j];
          const double* Eb = a.Et + static_cast<size_t>(j) * 3 * D;
          if (ca <= cb) {
            SubtractBlock<D>(Wa, Eb, a.S + ca * D * P_dim + cb * D, P_dim);
          } else {
            // Transpose into the upper block (cb, ca).
            SubtractBlock<D>(Eb, Wa, a.S + cb * D * P_dim + ca * D, P_dim);
          }
        }
      }
    }
  }
}

}  // namespace bal_internal
}  // namespace theia

#endif  // THEIA_SIMD_MATH_X86_AVX2

#endif  // THEIA_SFM_BUNDLE_ADJUSTMENT_FAST_BAL_SOLVER_KERNELS_H_
