// Plain scalar bodies and AVX2 intrinsics variants of the kernels.
//
// Must be included after fast_bundle_adjuster.cc, whose anonymous namespace
// functions it uses.
#ifndef DEV_BENCHMARKS_BA_KERNELS_BA_KERNELS_SIMD_H_
#define DEV_BENCHMARKS_BA_KERNELS_BA_KERNELS_SIMD_H_

#include <immintrin.h>

#include <vector>

#include "ba_kernels_types.h"

#define BA_AVX2 __attribute__((target("avx2,fma")))
#define BA_AVX2_INLINE \
  __attribute__((target("avx2,fma"), always_inline)) inline
#define BA_INLINE __attribute__((always_inline)) inline

namespace ba_kernels {

using theia::CameraIntrinsicsModelType;
using theia::CamData;

// Problem data as the solver holds it.
struct Scene {
  std::vector<CamData> cams;
  std::vector<double> K;  // 7 or more per camera, cams[i].intrinsics points here
  std::vector<double> pt_x, pt_y, pt_z;
  std::vector<int32_t> obs_cam, obs_pt;
  std::vector<double> obs_u, obs_v;
  int num_obs() const { return static_cast<int>(obs_cam.size()); }
};

struct Res3 {
  double ex, ey;
};

struct Res4 {
  double ex, ey;
  double jq[6], jp[6], jc[12];
};

// ----------------------------------------------------------------------------
// Scalar code. These bodies are compiled twice: with the wheel flags
// (production baseline) and inside a target("avx2,fma") function.
// ----------------------------------------------------------------------------

// The product loop of LeftExpMulRot.
BA_INLINE void Mat3Mul(const double A[9], const double B[9], double C[9]) {
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      C[3 * i + j] = A[3 * i + 0] * B[0 + j] + A[3 * i + 1] * B[3 + j] +
                     A[3 * i + 2] * B[6 + j];
    }
  }
}

// Projection as the solver calls it (kInlinePinhole = false), or with the
// PINHOLE branch of ProjectGenericCamera inlined into the caller. The latter is
// needed to compile the projection for AVX2: GCC does not inline the large
// ProjectGenericCamera, which then stays SSE2 code whatever the caller's target.
template <bool kInlinePinhole>
BA_INLINE bool ProjectObs(const CamData& cam, const double qx, const double qy,
                          const double qz, double* u, double* v, double* Jq) {
  if constexpr (kInlinePinhole) {
    if (cam.model_type == CameraIntrinsicsModelType::PINHOLE) {
      return theia::ProjectPinholeScalar(cam.intrinsics, qx, qy, qz, u, v, Jq);
    }
  }
  return theia::ProjectGenericCamera(cam.model_type, cam.intrinsics, qx, qy,
                                     qz, u, v, Jq);
}

// One observation of the cost loop of the solver (no loss function).
template <bool kInlinePinhole = false>
BA_INLINE void CostObs(const Scene& s, const int o, Res3* out) {
  const CamData& cam = s.cams[s.obs_cam[o]];
  const int t = s.obs_pt[o];
  const double dx = s.pt_x[t] - cam.c[0];
  const double dy = s.pt_y[t] - cam.c[1];
  const double dz = s.pt_z[t] - cam.c[2];
  const double qx = cam.R[0] * dx + cam.R[1] * dy + cam.R[2] * dz;
  const double qy = cam.R[3] * dx + cam.R[4] * dy + cam.R[5] * dz;
  const double qz = cam.R[6] * dx + cam.R[7] * dy + cam.R[8] * dz;
  double u_pred = 0.0, v_pred = 0.0;
  if (!ProjectObs<kInlinePinhole>(cam, qx, qy, qz, &u_pred, &v_pred,
                                  nullptr)) {
    return;
  }
  out->ex = u_pred - s.obs_u[o];
  out->ey = v_pred - s.obs_v[o];
}

// Residual and Jacobians of one observation. The Jp and Jc lines are
// TRANSCRIBED from the process_obs lambda of AccumulateSchurChunkImpl (identity
// covariance, trivial loss, free camera), which cannot be called from outside.
template <bool kInlinePinhole = false>
BA_INLINE void JacObs(const Scene& s, const int o, Res4* out) {
  const CamData& cam = s.cams[s.obs_cam[o]];
  const int t = s.obs_pt[o];
  const double dx = s.pt_x[t] - cam.c[0];
  const double dy = s.pt_y[t] - cam.c[1];
  const double dz = s.pt_z[t] - cam.c[2];
  const double qx = cam.R[0] * dx + cam.R[1] * dy + cam.R[2] * dz;
  const double qy = cam.R[3] * dx + cam.R[4] * dy + cam.R[5] * dz;
  const double qz = cam.R[6] * dx + cam.R[7] * dy + cam.R[8] * dz;
  double u_pred = 0.0, v_pred = 0.0;
  double Jq[6];
  if (!ProjectObs<kInlinePinhole>(cam, qx, qy, qz, &u_pred, &v_pred, Jq)) {
    return;
  }
  out->ex = u_pred - s.obs_u[o];
  out->ey = v_pred - s.obs_v[o];
  const double j00 = Jq[0], j01 = Jq[1], j02 = Jq[2];
  const double j10 = Jq[3], j11 = Jq[4], j12 = Jq[5];
  const double* R = cam.R;
  const double jp00 = j00 * R[0] + j01 * R[3] + j02 * R[6];
  const double jp01 = j00 * R[1] + j01 * R[4] + j02 * R[7];
  const double jp02 = j00 * R[2] + j01 * R[5] + j02 * R[8];
  const double jp10 = j10 * R[0] + j11 * R[3] + j12 * R[6];
  const double jp11 = j10 * R[1] + j11 * R[4] + j12 * R[7];
  const double jp12 = j10 * R[2] + j11 * R[5] + j12 * R[8];
  for (int i = 0; i < 6; ++i) out->jq[i] = Jq[i];
  out->jp[0] = jp00;
  out->jp[1] = jp01;
  out->jp[2] = jp02;
  out->jp[3] = jp10;
  out->jp[4] = jp11;
  out->jp[5] = jp12;
  double* jc0 = out->jc;
  double* jc1 = out->jc + 6;
  jc0[0] = -jp00;
  jc0[1] = -jp01;
  jc0[2] = -jp02;
  jc1[0] = -jp10;
  jc1[1] = -jp11;
  jc1[2] = -jp12;
  jc0[3] = -j01 * qz + j02 * qy;
  jc0[4] = j00 * qz - j02 * qx;
  jc0[5] = -j00 * qy + j01 * qx;
  jc1[3] = -j11 * qz + j12 * qy;
  jc1[4] = j10 * qz - j12 * qx;
  jc1[5] = -j10 * qy + j11 * qx;
}

// ----------------------------------------------------------------------------
// AVX2 intrinsics.
// ----------------------------------------------------------------------------

BA_AVX2_INLINE void Mat3Mul_Avx2(const double* A, const double* B, double* C) {
  const __m256d b0 = _mm256_loadu_pd(B);
  const __m256d b1 = _mm256_loadu_pd(B + 3);
  // [b5 b6 b7 b8] -> [b6 b7 b8 b5], avoids reading past the matrix.
  const __m256d b2 = _mm256_permute4x64_pd(_mm256_loadu_pd(B + 5), 0x39);
  __m256d r[3];
  for (int i = 0; i < 3; ++i) {
    r[i] = _mm256_mul_pd(_mm256_broadcast_sd(A + 3 * i), b0);
    r[i] = _mm256_fmadd_pd(_mm256_broadcast_sd(A + 3 * i + 1), b1, r[i]);
    r[i] = _mm256_fmadd_pd(_mm256_broadcast_sd(A + 3 * i + 2), b2, r[i]);
  }
  _mm256_storeu_pd(C, r[0]);
  _mm256_storeu_pd(C + 3, r[1]);
  _mm_storeu_pd(C + 6, _mm256_castpd256_pd128(r[2]));
  _mm_store_sd(C + 8, _mm256_extractf128_pd(r[2], 1));
}

// 4x4 transpose: rows in, columns out.
BA_AVX2_INLINE void Transpose4(__m256d* a, __m256d* b, __m256d* c, __m256d* d) {
  const __m256d t0 = _mm256_unpacklo_pd(*a, *b);
  const __m256d t1 = _mm256_unpackhi_pd(*a, *b);
  const __m256d t2 = _mm256_unpacklo_pd(*c, *d);
  const __m256d t3 = _mm256_unpackhi_pd(*c, *d);
  *a = _mm256_permute2f128_pd(t0, t2, 0x20);
  *b = _mm256_permute2f128_pd(t1, t3, 0x20);
  *c = _mm256_permute2f128_pd(t0, t2, 0x31);
  *d = _mm256_permute2f128_pd(t1, t3, 0x31);
}

// Loads p[0][off..off+3] ... p[3][off..off+3] and stores them as four lanes.
BA_AVX2_INLINE void GatherTranspose(const double* const p[4], const int off,
                                    double* o0, double* o1, double* o2,
                                    double* o3) {
  __m256d a = _mm256_loadu_pd(p[0] + off);
  __m256d b = _mm256_loadu_pd(p[1] + off);
  __m256d c = _mm256_loadu_pd(p[2] + off);
  __m256d d = _mm256_loadu_pd(p[3] + off);
  Transpose4(&a, &b, &c, &d);
  _mm256_store_pd(o0, a);
  _mm256_store_pd(o1, b);
  _mm256_store_pd(o2, c);
  _mm256_store_pd(o3, d);
}

static_assert(offsetof(CamData, R) == offsetof(CamData, c) + 3 * sizeof(double),
              "the gather reads c and R as one array of 12 doubles");

// Fills the lanes of the observations o .. o+3 from the solver data.
BA_AVX2_INLINE void Gather(const Scene& s, const int o, Lanes* l) {
  const double* cr[4];
  const double* k[4];
  for (int i = 0; i < 4; ++i) {
    const CamData& cam = s.cams[s.obs_cam[o + i]];
    cr[i] = cam.c;
    k[i] = cam.intrinsics;
  }
  GatherTranspose(cr, 0, l->c[0], l->c[1], l->c[2], l->R[0]);
  GatherTranspose(cr, 4, l->R[1], l->R[2], l->R[3], l->R[4]);
  GatherTranspose(cr, 8, l->R[5], l->R[6], l->R[7], l->R[8]);
  // K = f, aspect, skew, cx, cy, k1, k2.
  alignas(32) double aspect[4];
  GatherTranspose(k, 0, l->f, aspect, l->skew, l->cx);
  GatherTranspose(k, 3, l->cx, l->cy, l->k1, l->k2);
  _mm256_store_pd(l->fy, _mm256_mul_pd(_mm256_load_pd(l->f),
                                       _mm256_load_pd(aspect)));
  const int32_t* t = s.obs_pt.data() + o;
  const double* const xyz[3] = {s.pt_x.data(), s.pt_y.data(), s.pt_z.data()};
  for (int a = 0; a < 3; ++a) {
    _mm256_store_pd(l->X[a], _mm256_set_pd(xyz[a][t[3]], xyz[a][t[2]],
                                           xyz[a][t[1]], xyz[a][t[0]]));
  }
  _mm256_store_pd(l->u, _mm256_loadu_pd(s.obs_u.data() + o));
  _mm256_store_pd(l->v, _mm256_loadu_pd(s.obs_v.data() + o));
}

struct ProjectionHead {
  __m256d qx, qy, qz, inv_z, u, v, r2, d;
};

BA_AVX2_INLINE __m256d Load(const double* p) { return _mm256_load_pd(p); }

// a0 b0 + a1 b1 + a2 b2.
BA_AVX2_INLINE __m256d Dot3(const __m256d a0, const __m256d b0,
                            const __m256d a1, const __m256d b1,
                            const __m256d a2, const __m256d b2) {
  return _mm256_fmadd_pd(a0, b0,
                         _mm256_fmadd_pd(a2, b2, _mm256_mul_pd(a1, b1)));
}

BA_AVX2_INLINE ProjectionHead Project(const Lanes& l, double* ex, double* ey) {
  ProjectionHead h;
  const __m256d dx = _mm256_sub_pd(Load(l.X[0]), Load(l.c[0]));
  const __m256d dy = _mm256_sub_pd(Load(l.X[1]), Load(l.c[1]));
  const __m256d dz = _mm256_sub_pd(Load(l.X[2]), Load(l.c[2]));
  h.qx = Dot3(Load(l.R[0]), dx, Load(l.R[1]), dy, Load(l.R[2]), dz);
  h.qy = Dot3(Load(l.R[3]), dx, Load(l.R[4]), dy, Load(l.R[5]), dz);
  h.qz = Dot3(Load(l.R[6]), dx, Load(l.R[7]), dy, Load(l.R[8]), dz);
  const __m256d one = _mm256_set1_pd(1.0);
  h.inv_z = _mm256_div_pd(one, h.qz);
  h.u = _mm256_mul_pd(h.qx, h.inv_z);
  h.v = _mm256_mul_pd(h.qy, h.inv_z);
  h.r2 = _mm256_fmadd_pd(h.v, h.v, _mm256_mul_pd(h.u, h.u));
  h.d = _mm256_fmadd_pd(
      _mm256_fmadd_pd(Load(l.k2), h.r2, Load(l.k1)), h.r2, one);
  const __m256d du = _mm256_mul_pd(h.u, h.d);
  const __m256d dv = _mm256_mul_pd(h.v, h.d);
  const __m256d px = _mm256_add_pd(
      _mm256_fmadd_pd(Load(l.skew), dv, _mm256_mul_pd(Load(l.f), du)),
      Load(l.cx));
  const __m256d py =
      _mm256_add_pd(_mm256_mul_pd(Load(l.fy), dv), Load(l.cy));
  _mm256_store_pd(ex, _mm256_sub_pd(px, Load(l.u)));
  _mm256_store_pd(ey, _mm256_sub_pd(py, Load(l.v)));
  return h;
}

BA_AVX2_INLINE void PinholeCost4_Avx2(const Lanes& l, Out3* out) {
  Project(l, out->ex, out->ey);
}

BA_AVX2_INLINE void PinholeJac4_Avx2(const Lanes& l, Out4* out) {
  const ProjectionHead h = Project(l, out->ex, out->ey);
  const __m256d k2 = Load(l.k2);
  const __m256d dr =
      _mm256_fmadd_pd(_mm256_add_pd(k2, k2), h.r2, Load(l.k1));
  const __m256d u2 = _mm256_add_pd(h.u, h.u);
  const __m256d v2 = _mm256_add_pd(h.v, h.v);
  const __m256d d00 = _mm256_fmadd_pd(_mm256_mul_pd(u2, h.u), dr, h.d);
  const __m256d d01 = _mm256_mul_pd(_mm256_mul_pd(u2, h.v), dr);
  const __m256d d11 = _mm256_fmadd_pd(_mm256_mul_pd(v2, h.v), dr, h.d);
  const __m256d f = Load(l.f), fy = Load(l.fy), skew = Load(l.skew);
  const __m256d a00 = _mm256_fmadd_pd(skew, d01, _mm256_mul_pd(f, d00));
  const __m256d a01 = _mm256_fmadd_pd(skew, d11, _mm256_mul_pd(f, d01));
  const __m256d a10 = _mm256_mul_pd(fy, d01);
  const __m256d a11 = _mm256_mul_pd(fy, d11);
  const __m256d sign = _mm256_set1_pd(-0.0);
  const __m256d minus_inv_z = _mm256_xor_pd(h.inv_z, sign);
  __m256d j[6];
  j[0] = _mm256_mul_pd(a00, h.inv_z);
  j[1] = _mm256_mul_pd(a01, h.inv_z);
  j[2] = _mm256_mul_pd(
      _mm256_fmadd_pd(a01, h.v, _mm256_mul_pd(a00, h.u)), minus_inv_z);
  j[3] = _mm256_mul_pd(a10, h.inv_z);
  j[4] = _mm256_mul_pd(a11, h.inv_z);
  j[5] = _mm256_mul_pd(
      _mm256_fmadd_pd(a11, h.v, _mm256_mul_pd(a10, h.u)), minus_inv_z);
  for (int i = 0; i < 6; ++i) _mm256_store_pd(out->jq[i], j[i]);
  for (int row = 0; row < 2; ++row) {
    const __m256d j0 = j[3 * row], j1 = j[3 * row + 1], j2 = j[3 * row + 2];
    double(*jc)[4] = out->jc + 6 * row;
    for (int col = 0; col < 3; ++col) {
      const __m256d jp = _mm256_fmadd_pd(
          j2, Load(l.R[6 + col]),
          _mm256_fmadd_pd(j1, Load(l.R[3 + col]),
                          _mm256_mul_pd(j0, Load(l.R[col]))));
      _mm256_store_pd(out->jp[3 * row + col], jp);
      _mm256_store_pd(jc[col], _mm256_xor_pd(jp, sign));
    }
    _mm256_store_pd(jc[3],
                    _mm256_fnmadd_pd(j1, h.qz, _mm256_mul_pd(j2, h.qy)));
    _mm256_store_pd(jc[4],
                    _mm256_fnmadd_pd(j2, h.qx, _mm256_mul_pd(j0, h.qz)));
    _mm256_store_pd(jc[5],
                    _mm256_fnmadd_pd(j0, h.qy, _mm256_mul_pd(j1, h.qx)));
  }
}

// ----------------------------------------------------------------------------
// K1: Rout = exp(d) R for four cameras at once.
// ----------------------------------------------------------------------------
struct alignas(32) RotLanes {
  double d[3][4];
  double R[9][4];
};
struct alignas(32) RotOut {
  double R[9][4];
};

// Taylor coefficients of sin(h)/h and cos(h) in h^2. With h = |d|/2 <= pi/2
// the first omitted term is below 3e-17.
constexpr double kSincCoeff[] = {1.0,
                                 -1.0 / 6.0,
                                 1.0 / 120.0,
                                 -1.0 / 5040.0,
                                 1.0 / 362880.0,
                                 -1.0 / 39916800.0,
                                 1.0 / 6227020800.0,
                                 -1.0 / 1307674368000.0,
                                 1.0 / 355687428096000.0,
                                 -1.0 / 121645100408832000.0,
                                 1.0 / 51090942171709440000.0};
constexpr double kCosCoeff[] = {1.0,
                                -1.0 / 2.0,
                                1.0 / 24.0,
                                -1.0 / 720.0,
                                1.0 / 40320.0,
                                -1.0 / 3628800.0,
                                1.0 / 479001600.0,
                                -1.0 / 87178291200.0,
                                1.0 / 20922789888000.0,
                                -1.0 / 6402373705728000.0,
                                1.0 / 2432902008176640000.0};
// |d|^2 up to which the vector path is used (slightly above pi^2).
constexpr double kMaxTheta2 = 10.0;

BA_AVX2_INLINE __m256d Horner(const double (&c)[11], const __m256d x) {
  __m256d p = _mm256_set1_pd(c[10]);
  for (int i = 9; i >= 0; --i) {
    p = _mm256_fmadd_pd(p, x, _mm256_set1_pd(c[i]));
  }
  return p;
}

// Rout = exp(d) R = (c I + A [d]x + B d d^T) R with A = sin(th)/th and
// B = (1 - cos(th)) / th^2. A and B are even functions of th, so both follow
// from polynomials in th^2: no square root, no division and no special case
// near zero. Lanes with |d| > pi are redone with the production function.
BA_AVX2_INLINE void LeftExpMulRot4_Avx2(const RotLanes& in, RotOut* out) {
  const __m256d x = Load(in.d[0]), y = Load(in.d[1]), z = Load(in.d[2]);
  const __m256d t = Dot3(x, x, y, y, z, z);
  const __m256d h2 = _mm256_mul_pd(t, _mm256_set1_pd(0.25));
  const __m256d sinc_h = Horner(kSincCoeff, h2);
  const __m256d A = _mm256_mul_pd(sinc_h, Horner(kCosCoeff, h2));
  const __m256d B = _mm256_mul_pd(_mm256_mul_pd(sinc_h, sinc_h),
                                  _mm256_set1_pd(0.5));
  const __m256d c = _mm256_fnmadd_pd(B, t, _mm256_set1_pd(1.0));
  const __m256d Bx = _mm256_mul_pd(B, x), By = _mm256_mul_pd(B, y);
  const __m256d Ax = _mm256_mul_pd(A, x), Ay = _mm256_mul_pd(A, y);
  const __m256d Az = _mm256_mul_pd(A, z);
  const __m256d Bxy = _mm256_mul_pd(Bx, y), Bxz = _mm256_mul_pd(Bx, z);
  const __m256d Byz = _mm256_mul_pd(By, z);
  __m256d dR[9];
  dR[0] = _mm256_fmadd_pd(Bx, x, c);
  dR[1] = _mm256_sub_pd(Bxy, Az);
  dR[2] = _mm256_add_pd(Bxz, Ay);
  dR[3] = _mm256_add_pd(Bxy, Az);
  dR[4] = _mm256_fmadd_pd(By, y, c);
  dR[5] = _mm256_sub_pd(Byz, Ax);
  dR[6] = _mm256_sub_pd(Bxz, Ay);
  dR[7] = _mm256_add_pd(Byz, Ax);
  dR[8] = _mm256_fmadd_pd(_mm256_mul_pd(B, z), z, c);
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      _mm256_store_pd(
          out->R[3 * i + j],
          Dot3(dR[3 * i], Load(in.R[j]), dR[3 * i + 1], Load(in.R[3 + j]),
               dR[3 * i + 2], Load(in.R[6 + j])));
    }
  }
  const int large = _mm256_movemask_pd(
      _mm256_cmp_pd(t, _mm256_set1_pd(kMaxTheta2), _CMP_GT_OQ));
  if (__builtin_expect(large != 0, 0)) {
    for (int lane = 0; lane < 4; ++lane) {
      if (!(large & (1 << lane))) continue;
      const double d[3] = {in.d[0][lane], in.d[1][lane], in.d[2][lane]};
      double R[9], Rout[9];
      for (int i = 0; i < 9; ++i) R[i] = in.R[i][lane];
      theia::LeftExpMulRot(d, R, Rout);
      for (int i = 0; i < 9; ++i) out->R[i][lane] = Rout[i];
    }
  }
}

// Gathers the rotations of four cameras and their updates, applies them and
// writes the result back, as the back-substitution of the solver would.
BA_AVX2_INLINE void LeftExpMulRot4Gather(const CamData* cams,
                                         const double* dx_cam,
                                         CamData* trial) {
  RotLanes in;
  RotOut out;
  const double* r[4] = {cams[0].R, cams[1].R, cams[2].R, cams[3].R};
  GatherTranspose(r, 0, in.R[0], in.R[1], in.R[2], in.R[3]);
  GatherTranspose(r, 4, in.R[4], in.R[5], in.R[6], in.R[7]);
  for (int lane = 0; lane < 4; ++lane) {
    in.R[8][lane] = cams[lane].R[8];
    for (int a = 0; a < 3; ++a) in.d[a][lane] = dx_cam[6 * lane + 3 + a];
  }
  LeftExpMulRot4_Avx2(in, &out);
  for (int half = 0; half < 2; ++half) {
    __m256d a = Load(out.R[4 * half + 0]), b = Load(out.R[4 * half + 1]);
    __m256d c = Load(out.R[4 * half + 2]), d = Load(out.R[4 * half + 3]);
    Transpose4(&a, &b, &c, &d);
    _mm256_storeu_pd(trial[0].R + 4 * half, a);
    _mm256_storeu_pd(trial[1].R + 4 * half, b);
    _mm256_storeu_pd(trial[2].R + 4 * half, c);
    _mm256_storeu_pd(trial[3].R + 4 * half, d);
  }
  for (int lane = 0; lane < 4; ++lane) trial[lane].R[8] = out.R[8][lane];
}

}  // namespace ba_kernels

#endif  // DEV_BENCHMARKS_BA_KERNELS_BA_KERNELS_SIMD_H_
