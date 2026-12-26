// Correctness of every variant against production, and finite difference checks
// of the production Jacobians. Include after ba_kernels_simd.h.
#ifndef DEV_BENCHMARKS_BA_KERNELS_BA_KERNELS_CHECKS_H_
#define DEV_BENCHMARKS_BA_KERNELS_BA_KERNELS_CHECKS_H_

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>
#include <string>
#include <vector>

#include "ba_kernels_data.h"

namespace ba_kernels {

// Error statistics of one comparison. The error of a value is measured relative
// to max(scale, |reference|), where scale is the magnitude of the group the
// value belongs to (the rotation matrix, the predicted pixel, the Jacobian
// block). Single entries of these groups cancel to (almost) zero, where an
// entry wise relative error has no meaning.
struct ErrStat {
  double worst = 0.0;
  long count = 0;
  void Add(const double value, const double ref, const double scale) {
    double e = 0.0;
    if (value != ref) {
      e = std::abs(value - ref) / std::max(scale, std::abs(ref));
      if (!(e >= 0.0)) e = HUGE_VAL;  // NaN
    }
    worst = std::max(worst, e);
    ++count;
  }
};

inline bool Report(const std::string& name, const ErrStat& e,
                   const double tol) {
  const bool ok = e.worst <= tol && e.count > 0;
  std::printf("  %-52s worst %.2e  tol %.0e  values %9ld  %s\n", name.c_str(),
              e.worst, tol, e.count, ok ? "ok" : "FAIL");
  return ok;
}

inline double MaxAbs(const double* v, const int n) {
  double m = 0.0;
  for (int i = 0; i < n; ++i) m = std::max(m, std::abs(v[i]));
  return m;
}

// ---------------------------------------------------------------------------
// K1
// ---------------------------------------------------------------------------
BA_AVX2 inline void RunRot4(const RotLanes& in, RotOut* out) {
  LeftExpMulRot4_Avx2(in, out);
}

BA_AVX2 inline void RunRotGather(const CamData* c, const double* dx,
                                 CamData* t) {
  LeftExpMulRot4Gather(c, dx, t);
}

inline bool CheckRot() {
  std::mt19937_64 rng(1);
  const double pi = M_PI;
  const double special[] = {0.0,  1e-12,     1e-9,  1e-8,     1e-7,
                            1e-4, pi - 1e-4, pi,    pi - 1e-9, 3.2,
                            4.5};  // the last two take the fallback
  ErrStat soa, gather;
  for (int it = 0; it < 100000; ++it) {
    RotLanes in;
    RotOut out;
    CamData cams[4], trial[4];
    double dx_cam[24] = {0};
    double ref[4][9];
    for (int lane = 0; lane < 4; ++lane) {
      double axis[3];
      RandomUnit(rng, axis);
      const double th = (it < 2000) ? special[(it + lane) % 11]
                                    : Uniform(rng, 0.0, pi);
      double d[3] = {axis[0] * th, axis[1] * th, axis[2] * th};
      RandomRotation(rng, cams[lane].R);
      for (int i = 0; i < 9; ++i) in.R[i][lane] = cams[lane].R[i];
      for (int a = 0; a < 3; ++a) in.d[a][lane] = dx_cam[6 * lane + 3 + a] = d[a];
      theia::LeftExpMulRot(d, cams[lane].R, ref[lane]);
    }
    RunRot4(in, &out);
    RunRotGather(cams, dx_cam, trial);
    for (int lane = 0; lane < 4; ++lane) {
      for (int i = 0; i < 9; ++i) {
        soa.Add(out.R[i][lane], ref[lane][i], 1.0);
        gather.Add(trial[lane].R[i], ref[lane][i], 1.0);
      }
    }
  }
  bool ok = Report("K1 intrinsics x4 (SoA)", soa, 1e-12);
  ok &= Report("K1 intrinsics x4 (gather/scatter)", gather, 1e-12);
  return ok;
}

// ---------------------------------------------------------------------------
// K2
// ---------------------------------------------------------------------------
BA_AVX2 inline void Mat3MulScalarAvx2(const double* A, const double* B,
                                      double* C) {
  Mat3Mul(A, B, C);
}
BA_AVX2 inline void Mat3MulIntrinsics(const double* A, const double* B,
                                      double* C) {
  Mat3Mul_Avx2(A, B, C);
}

inline bool CheckMat3() {
  std::mt19937_64 rng(2);
  ErrStat s, i, a;
  for (int it = 0; it < 100000; ++it) {
    double A[9], B[9], ref[9], cs[9], ci[9], ca[9];
    if (it & 1) {
      RandomRotation(rng, A);
      RandomRotation(rng, B);
    } else {
      for (int k = 0; k < 9; ++k) A[k] = Uniform(rng, -10, 10);
      for (int k = 0; k < 9; ++k) B[k] = Uniform(rng, -10, 10);
    }
    Mat3Mul(A, B, ref);
    Mat3MulScalarAvx2(A, B, cs);
    Mat3MulIntrinsics(A, B, ci);
    ba_mat3_mul_asm(A, B, ca);
    const double scale = 3.0 * MaxAbs(A, 9) * MaxAbs(B, 9);
    for (int k = 0; k < 9; ++k) {
      s.Add(cs[k], ref[k], scale);
      i.Add(ci[k], ref[k], scale);
      a.Add(ca[k], ref[k], scale);
    }
  }
  bool ok = Report("K2 scalar C++ AVX2+FMA", s, 1e-12);
  ok &= Report("K2 intrinsics", i, 1e-12);
  ok &= Report("K2 assembler", a, 1e-12);
  return ok;
}

// ---------------------------------------------------------------------------
// K3 / K4
// ---------------------------------------------------------------------------
BA_AVX2 inline void CostObsAvx2(const Scene& s,
                                                         const int o,
                                                         Res3* r) {
  CostObs<true>(s, o, r);
}
BA_AVX2 inline void JacObsAvx2(const Scene& s,
                                                        const int o, Res4* r) {
  JacObs<true>(s, o, r);
}
BA_AVX2 inline void Run3(const Lanes& l, Out3* o) { PinholeCost4_Avx2(l, o); }
BA_AVX2 inline void Run4(const Lanes& l, Out4* o) { PinholeJac4_Avx2(l, o); }
BA_AVX2 inline void RunGather(const Scene& s, const int o, Lanes* l) {
  Gather(s, o, l);
}

struct ProjStats {
  ErrStat res, jq, jp, jc;
  void Add3(const double ex, const double ey, const Res3& ref,
            const double pix) {
    res.Add(ex, ref.ex, pix);
    res.Add(ey, ref.ey, pix);
  }
  void Add4(const Res4& v, const Res4& ref, const double pix) {
    res.Add(v.ex, ref.ex, pix);
    res.Add(v.ey, ref.ey, pix);
    const double sq = MaxAbs(ref.jq, 6), sp = MaxAbs(ref.jp, 6),
                 sc = MaxAbs(ref.jc, 12);
    for (int i = 0; i < 6; ++i) jq.Add(v.jq[i], ref.jq[i], sq);
    for (int i = 0; i < 6; ++i) jp.Add(v.jp[i], ref.jp[i], sp);
    for (int i = 0; i < 12; ++i) jc.Add(v.jc[i], ref.jc[i], sc);
  }
  bool Print(const std::string& name, const bool jac) const {
    bool ok = Report(name + " residual", res, 1e-12);
    if (jac) {
      ok &= Report(name + " Jq", jq, 1e-12);
      ok &= Report(name + " Jp", jp, 1e-12);
      ok &= Report(name + " Jc", jc, 1e-12);
    }
    return ok;
  }
};

inline Res4 LaneOf(const Out4& o, const int lane) {
  Res4 r;
  r.ex = o.ex[lane];
  r.ey = o.ey[lane];
  for (int i = 0; i < 6; ++i) r.jq[i] = o.jq[i][lane];
  for (int i = 0; i < 6; ++i) r.jp[i] = o.jp[i][lane];
  for (int i = 0; i < 12; ++i) r.jc[i] = o.jc[i][lane];
  return r;
}

inline bool CheckProjection() {
  struct Case {
    const char* name;
    SceneOptions opt;
  };
  std::vector<Case> cases(5);
  cases[0] = {"generic", {}};
  cases[1] = {"image edge |u|,|v|<=1.5", {}};
  cases[1].opt.max_uv = 1.5;
  cases[2] = {"strong distortion", {}};
  cases[2].opt.max_k1 = 0.6;
  cases[2].opt.max_k2 = 0.4;
  cases[2].opt.max_uv = 1.2;
  cases[3] = {"negative depth", {}};
  cases[3].opt.negative_depth = true;
  cases[4] = {"camera angles 0, tiny, near pi", {}};
  cases[4].opt.special_angles = true;

  bool ok = true;
  for (const Case& c : cases) {
    ProjStats s3, i3, a3, gi3, ga3, s4, i4, a4, gi4, ga4;
    for (int rep = 0; rep < 20; ++rep) {
      Scene s;
      MakeScene(100 + rep, 40, 200, 2000, c.opt, &s);
      for (int o = 0; o + 4 <= s.num_obs(); o += 4) {
        Lanes l, lg;
        RunGather(s, o, &lg);
        // The SoA lanes are filled with scalar code, independently of Gather.
        FillLanes(s, o, &l);
        Out3 oi, oa, ogi, oga;
        Out4 ji, ja, jgi, jga;
        Run3(l, &oi);
        Run3(lg, &ogi);
        ba_pinhole_cost4_asm(&l, &oa);
        ba_pinhole_cost4_asm(&lg, &oga);
        Run4(l, &ji);
        Run4(lg, &jgi);
        ba_pinhole_jac4_asm(&l, &ja);
        ba_pinhole_jac4_asm(&lg, &jga);
        for (int lane = 0; lane < 4; ++lane) {
          Res3 r3, v3;
          Res4 r4, v4;
          CostObs(s, o + lane, &r3);
          JacObs(s, o + lane, &r4);
          const double pix =
              std::max({1.0, std::abs(r3.ex + s.obs_u[o + lane]),
                        std::abs(r3.ey + s.obs_v[o + lane])});
          CostObsAvx2(s, o + lane, &v3);
          JacObsAvx2(s, o + lane, &v4);
          s3.Add3(v3.ex, v3.ey, r3, pix);
          i3.Add3(oi.ex[lane], oi.ey[lane], r3, pix);
          a3.Add3(oa.ex[lane], oa.ey[lane], r3, pix);
          gi3.Add3(ogi.ex[lane], ogi.ey[lane], r3, pix);
          ga3.Add3(oga.ex[lane], oga.ey[lane], r3, pix);
          s4.Add4(v4, r4, pix);
          i4.Add4(LaneOf(ji, lane), r4, pix);
          a4.Add4(LaneOf(ja, lane), r4, pix);
          gi4.Add4(LaneOf(jgi, lane), r4, pix);
          ga4.Add4(LaneOf(jga, lane), r4, pix);
        }
      }
    }
    std::printf(" scene: %s\n", c.name);
    ok &= s3.Print("K3 scalar C++ AVX2+FMA", false);
    ok &= i3.Print("K3 intrinsics x4", false);
    ok &= a3.Print("K3 assembler x4", false);
    ok &= gi3.Print("K3 intrinsics x4 + gather", false);
    ok &= ga3.Print("K3 assembler x4 + gather", false);
    ok &= s4.Print("K4 scalar C++ AVX2+FMA", true);
    ok &= i4.Print("K4 intrinsics x4", true);
    ok &= a4.Print("K4 assembler x4", true);
    ok &= gi4.Print("K4 intrinsics x4 + gather", true);
    ok &= ga4.Print("K4 assembler x4 + gather", true);
  }
  return ok;
}

// ---------------------------------------------------------------------------
// K5
// ---------------------------------------------------------------------------
BA_AVX2 inline void SubIntrinsics(double* C, const double* W, const double* E) {
  theia::SubMat6x3_Fp64_Avx2(C, W, E);
}
BA_AVX2 inline void SubIntrinsics(float* C, const float* W, const float* E) {
  theia::SubMat6x3_Fp32_Avx2(C, W, E);
}
inline void SubAsm(double* C, const double* W, const double* E) {
  ba_submat6x3_f64_asm(C, W, E);
}
inline void SubAsm(float* C, const float* W, const float* E) {
  ba_submat6x3_f32_asm(C, W, E);
}

template <typename T>
bool CheckSubMat(const std::string& name, const double tol) {
  std::mt19937_64 rng(3);
  ErrStat i, a;
  bool padding_ok = true;
  for (int it = 0; it < 100000; ++it) {
    alignas(32) T C0[48], W[24], E[24], cr[48], ci[48], ca[48];
    for (int k = 0; k < 48; ++k) C0[k] = static_cast<T>(Uniform(rng, -10, 10));
    for (int k = 0; k < 24; ++k) W[k] = static_cast<T>(Uniform(rng, -3, 3));
    for (int k = 0; k < 24; ++k) E[k] = static_cast<T>(Uniform(rng, -3, 3));
    // As in the solver, the padding of W and Et is zero.
    for (int r = 0; r < 6; ++r) W[4 * r + 3] = T(0);
    for (int r = 0; r < 3; ++r) E[8 * r + 6] = E[8 * r + 7] = T(0);
    std::memcpy(cr, C0, sizeof(C0));
    std::memcpy(ci, C0, sizeof(C0));
    std::memcpy(ca, C0, sizeof(C0));
    theia::SubMat6x3_Scalar(cr, W, E);
    SubIntrinsics(ci, W, E);
    SubAsm(ca, W, E);
    for (int k = 0; k < 48; ++k) {
      // |C| <= 10, |W Et| <= 27.
      i.Add(ci[k], cr[k], 37.0);
      a.Add(ca[k], cr[k], 37.0);
      // Scalar code leaves the padding columns alone.
      if (k % 8 >= 6) padding_ok &= (ci[k] == C0[k] && ca[k] == C0[k]);
    }
  }
  bool ok = Report("K5 " + name + " production intrinsics", i, tol);
  ok &= Report("K5 " + name + " assembler", a, tol);
  if (!padding_ok) std::printf("  K5 %s padding columns changed: FAIL\n",
                               name.c_str());
  return ok && padding_ok;
}

// The division model has a square root singularity where 1 - 4 k r^2 = 0.
constexpr double kDivisionBoundary = 0.01;

inline double DivisionInner(const double* K, const double qx, const double qy,
                            const double qz) {
  const double ux = K[0] * qx / qz, uy = K[0] * K[1] * qy / qz;
  return 1.0 - 4.0 * K[4] * (ux * ux + uy * uy);
}

// ---------------------------------------------------------------------------
// Production ProjectDivision4_Avx2 against production ProjectDivisionScalar.
// ---------------------------------------------------------------------------
inline bool CheckDivision4() {
  std::mt19937_64 rng(4);
  ErrStat res, jac, near_res, near_jac;
  for (int it = 0; it < 100000; ++it) {
    const double K[5] = {1000.0, 1.02, 640.0, 480.0,
                         Uniform(rng, -5e-7, 2e-7)};
    alignas(32) double qx[4], qy[4], qz[4], ou[4], ov[4], out[8][4];
    for (int l = 0; l < 4; ++l) {
      qz[l] = Uniform(rng, 1, 10);
      qx[l] = Uniform(rng, -1.5, 1.5) * qz[l];
      qy[l] = Uniform(rng, -1.5, 1.5) * qz[l];
      ou[l] = ov[l] = 0.0;
    }
    theia::ProjectDivision4_Avx2(K[0], K[0] * K[1], K[2], K[3], K[4], qx, qy,
                                 qz, ou, ov, out[0], out[1], out[2], out[3],
                                 out[4], out[5], out[6], out[7]);
    for (int l = 0; l < 4; ++l) {
      double px, py, J[6];
      theia::ProjectDivisionScalar(K, qx[l], qy[l], qz[l], &px, &py, J);
      const bool near = std::abs(DivisionInner(K, qx[l], qy[l], qz[l])) <
                        kDivisionBoundary;
      ErrStat& res_l = near ? near_res : res;
      ErrStat& jac_l = near ? near_jac : jac;
      const double pix = std::max({1.0, std::abs(px), std::abs(py)});
      res_l.Add(out[0][l], px, pix);
      res_l.Add(out[1][l], py, pix);
      for (int k = 0; k < 6; ++k) jac_l.Add(out[2 + k][l], J[k], MaxAbs(J, 6));
    }
  }
  bool ok = Report("ProjectDivision4_Avx2 residual", res, 1e-12);
  ok &= Report("ProjectDivision4_Avx2 Jq", jac, 1e-12);
  // The sensitivity to the rounding of inner = 1 - 4 k r^2 grows like
  // 1 / inner, so the boundary region is reported but not judged.
  std::printf(
      "  (|1 - 4 k r^2| < %.2g, %ld points, not judged: residual %.1e, "
      "Jq %.1e)\n",
      kDivisionBoundary, near_res.count / 2, near_res.worst, near_jac.worst);
  return ok;
}

// ---------------------------------------------------------------------------
// Finite differences against the production Jacobians.
// ---------------------------------------------------------------------------
struct ModelCase {
  const char* name;
  CameraIntrinsicsModelType type;
  std::vector<double> K;
};

inline std::vector<ModelCase> ModelCases() {
  using T = CameraIntrinsicsModelType;
  const double f = 1000, a = 1.02, s = 0.7, cx = 640, cy = 480;
  return {
      {"PINHOLE", T::PINHOLE, {f, a, s, cx, cy, -0.1, 0.02}},
      {"PINHOLE_RADIAL_TANGENTIAL", T::PINHOLE_RADIAL_TANGENTIAL,
       {f, a, s, cx, cy, -0.1, 0.02, -0.004, 1e-3, -2e-3}},
      {"FISHEYE", T::FISHEYE,
       {f, a, s, cx, cy, 0.05, -0.01, 0.002, -3e-4}},
      {"DOUBLE_SPHERE", T::DOUBLE_SPHERE, {f, a, s, cx, cy, -0.2, 0.6}},
      {"EXTENDED_UNIFIED", T::EXTENDED_UNIFIED, {f, a, s, cx, cy, 0.6, 1.1}},
      {"FOV", T::FOV, {f, a, cx, cy, 0.9}},
      {"FOV (omega 5e-4)", T::FOV, {f, a, cx, cy, 5e-4}},
      {"DIVISION_UNDISTORTION", T::DIVISION_UNDISTORTION,
       {f, a, cx, cy, -2e-7}},
      {"DIVISION_UNDISTORTION (k>0)", T::DIVISION_UNDISTORTION,
       {f, a, cx, cy, 5e-8}},
      {"FULL_OPENCV", T::FULL_OPENCV,
       {f, a, cx, cy, -0.1, 0.02, 1e-3, -2e-3, -0.004, 0.03, -0.006, 1e-3}},
      {"RADIAL_FISHEYE", T::RADIAL_FISHEYE, {f, a, cx, cy, 0.05, -0.01}},
      {"THIN_PRISM_FISHEYE", T::THIN_PRISM_FISHEYE,
       {f, a, cx, cy, 0.05, -0.01, 1e-3, -2e-3, 0.002, -3e-4, 1.5e-3, -1e-3}},
      {"RAD_TAN_THIN_PRISM_FISHEYE", T::RAD_TAN_THIN_PRISM_FISHEYE,
       {f, a, cx, cy, 0.05, -0.01, 0.002, -3e-4, 1e-4, -2e-5, 1e-3, -2e-3,
        1.5e-3, -1e-3, 7e-4, -5e-4}},
  };
}

// Point regimes for the Jacobian check.
struct Regime {
  const char* name;
  double z_lo, z_hi;    // depth
  double uv_lo, uv_hi;  // |x/z|, |y/z|
};

inline bool CheckProductionJq() {
  const Regime regimes[] = {
      {"generic", 1.0, 10.0, 0.05, 0.7},
      {"near axis |x/z|~1e-3", 1.0, 10.0, 3e-4, 3e-3},
      {"r^2 < 1e-8 (|x|,|y|~3e-5)", 1.0, 1.0, 1e-5, 6e-5},
      {"wide |x/z| up to 2", 1.0, 10.0, 0.7, 2.0},
      {"negative depth", -10.0, -1.0, 0.05, 0.7},
  };
  bool ok = true;
  std::printf(" central differences, error relative to max|Jq|, tol 1e-5\n");
  for (const ModelCase& m : ModelCases()) {
    for (const Regime& r : regimes) {
      std::mt19937_64 rng(5);
      ErrStat e;
      int rejected = 0, skipped = 0;
      for (int it = 0; it < 2000; ++it) {
        const double z = Uniform(rng, r.z_lo, r.z_hi);
        double q[3];
        for (int a = 0; a < 2; ++a) {
          const double sign = (rng() & 1) ? 1.0 : -1.0;
          q[a] = sign * Uniform(rng, r.uv_lo, r.uv_hi) * std::abs(z);
        }
        q[2] = z;
        if (m.type == CameraIntrinsicsModelType::DIVISION_UNDISTORTION &&
            std::abs(DivisionInner(m.K.data(), q[0], q[1], q[2])) <
                kDivisionBoundary) {
          ++skipped;
          continue;
        }
        double px, py, J[6];
        if (!theia::ProjectGenericCamera(m.type, m.K.data(), q[0], q[1], q[2],
                                         &px, &py, J)) {
          ++rejected;
          continue;
        }
        // Step small against the distance to the optical axis.
        const double h = std::min(
            1e-6 * std::abs(z),
            0.01 * std::max(std::abs(q[0]), std::abs(q[1])));
        double num[6];
        bool valid = true;
        for (int c = 0; c < 3; ++c) {
          double qp[3] = {q[0], q[1], q[2]}, qm[3] = {q[0], q[1], q[2]};
          qp[c] += h;
          qm[c] -= h;
          double ap, bp, am, bm;
          valid &= theia::ProjectGenericCamera(m.type, m.K.data(), qp[0], qp[1],
                                               qp[2], &ap, &bp, nullptr);
          valid &= theia::ProjectGenericCamera(m.type, m.K.data(), qm[0], qm[1],
                                               qm[2], &am, &bm, nullptr);
          num[c] = (ap - am) / (qp[c] - qm[c]);
          num[3 + c] = (bp - bm) / (qp[c] - qm[c]);
        }
        if (!valid) continue;
        for (int k = 0; k < 6; ++k) e.Add(J[k], num[k], MaxAbs(num, 6));
      }
      if (e.count == 0) {
        std::printf("  %-52s all %d points rejected by the model\n",
                    (std::string(m.name) + ", " + r.name).c_str(), rejected);
        continue;
      }
      ok &= Report(std::string(m.name) + ", " + r.name, e, 1e-5);
      if (skipped > 0) {
        std::printf("    (%d points within %.2g of 1 - 4 k r^2 = 0 skipped)\n",
                    skipped, kDivisionBoundary);
      }
    }
  }
  return ok;
}

// Jp and Jc of K4 (production Jq and the transcribed process_obs lines) against
// central differences through the center and exp(d) * R.
inline bool CheckPointAndCameraJacobians() {
  bool ok = true;
  for (const ModelCase& m : ModelCases()) {
    if (m.type != CameraIntrinsicsModelType::PINHOLE &&
        m.type != CameraIntrinsicsModelType::DIVISION_UNDISTORTION) {
      continue;
    }
    ErrStat jp, jc;
    Scene s;
    MakeScene(7, 50, 200, 3000, SceneOptions(), &s);
    for (size_t i = 0; i < s.cams.size(); ++i) {
      s.cams[i].model_type = m.type;
      s.cams[i].intrinsics = m.K.data();
    }
    for (int o = 0; o < s.num_obs(); ++o) {
      Res4 r;
      JacObs(s, o, &r);
      CamData& cam = s.cams[s.obs_cam[o]];
      const int t = s.obs_pt[o];
      double* X[3] = {&s.pt_x[t], &s.pt_y[t], &s.pt_z[t]};
      double num_p[6], num_c[12];
      const double h = 1e-6;
      for (int a = 0; a < 3; ++a) {
        const double x0 = *X[a], c0 = cam.c[a];
        Res3 p, n;
        *X[a] = x0 + h;
        CostObs(s, o, &p);
        *X[a] = x0 - h;
        CostObs(s, o, &n);
        *X[a] = x0;
        num_p[a] = (p.ex - n.ex) / (2 * h);
        num_p[3 + a] = (p.ey - n.ey) / (2 * h);
        cam.c[a] = c0 + h;
        CostObs(s, o, &p);
        cam.c[a] = c0 - h;
        CostObs(s, o, &n);
        cam.c[a] = c0;
        num_c[a] = (p.ex - n.ex) / (2 * h);
        num_c[6 + a] = (p.ey - n.ey) / (2 * h);
        double R0[9], d[3] = {0, 0, 0};
        std::memcpy(R0, cam.R, sizeof(R0));
        d[a] = h;
        theia::LeftExpMulRot(d, R0, cam.R);
        CostObs(s, o, &p);
        d[a] = -h;
        theia::LeftExpMulRot(d, R0, cam.R);
        CostObs(s, o, &n);
        std::memcpy(cam.R, R0, sizeof(R0));
        num_c[3 + a] = (p.ex - n.ex) / (2 * h);
        num_c[9 + a] = (p.ey - n.ey) / (2 * h);
      }
      for (int k = 0; k < 6; ++k) jp.Add(r.jp[k], num_p[k], MaxAbs(num_p, 6));
      for (int k = 0; k < 12; ++k) jc.Add(r.jc[k], num_c[k], MaxAbs(num_c, 12));
    }
    ok &= Report(std::string(m.name) + " Jp", jp, 1e-5);
    ok &= Report(std::string(m.name) + " Jc", jc, 1e-5);
  }
  return ok;
}

// A projection must not change when the camera frame point is scaled. The
// FISHEYE model returns (x, y) instead of the distorted (x/z, y/z) when
// x^2 + y^2 < 1e-8, a threshold on unnormalized coordinates. The finite
// difference check cannot see this, so it is printed here.
inline void PrintFisheyeNearAxis() {
  const double K[9] = {1000, 1, 0, 0, 0, 0, 0, 0, 0};
  std::printf(
      " FISHEYE, f = 1000, no distortion, one viewing ray (x/z = 0.05) at "
      "several depths:\n");
  for (const double z : {10.0, 1.0, 0.01, 0.0021, 0.0019, 0.001}) {
    double u = 0, v = 0;
    theia::ProjectGenericCamera(CameraIntrinsicsModelType::FISHEYE, K,
                                0.05 * z, 0.0, z, &u, &v, nullptr);
    std::printf("   z = %-7g u = %9.4f px\n", z, u);
  }
}

}  // namespace ba_kernels

#endif  // DEV_BENCHMARKS_BA_KERNELS_BA_KERNELS_CHECKS_H_
