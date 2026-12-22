// Copyright (c) 2020, Viktor Larsson (PoseLib authors). All rights reserved.
// Copyright (C) 2024, The pyTheiaSfM authors. All rights reserved.
//
// This file is adapted from PoseLib (https://github.com/PoseLib/PoseLib),
// solvers/relpose_5pt.{h,cc} (essential-matrix-only overload), commit
// fa7280fee27f97aff31ae7f98bab7f583fac7d08, and is distributed under the
// BSD-3-Clause license. See docs/licenses/POSELIB_LICENSE.txt for the full
// PoseLib license text. Math kept as close as possible to upstream to keep
// future diffs against PoseLib reviewable; only the surrounding types
// (namespace, output-only-essential-matrix) were adapted.
//
// Reference: D. Nistér, "An Efficient Solution to the Five-Point Relative
// Pose Problem", IEEE TPAMI, 2004.

#include "theia/sfm/pose/five_point_relative_pose_sturm.h"

#include <Eigen/Dense>
#include <glog/logging.h>
#include <cmath>
#include <utility>

#include "theia/math/sturm.h"

namespace theia {
namespace {

// a, b are first order polys [x,y,z,1]
// c is degree 2 poly with order
// [ x^2, x*y, x*z, x, y^2, y*z, y, z^2, z, 1]
inline void o1(const double a[4], const double b[4], double c[10]) {
  c[0] = a[0] * b[0];
  c[1] = a[0] * b[1] + a[1] * b[0];
  c[2] = a[0] * b[2] + a[2] * b[0];
  c[3] = a[0] * b[3] + a[3] * b[0];
  c[4] = a[1] * b[1];
  c[5] = a[1] * b[2] + a[2] * b[1];
  c[6] = a[1] * b[3] + a[3] * b[1];
  c[7] = a[2] * b[2];
  c[8] = a[2] * b[3] + a[3] * b[2];
  c[9] = a[3] * b[3];
}
inline void o1p(const double a[4], const double b[4], double c[10]) {
  c[0] += a[0] * b[0];
  c[1] += a[0] * b[1] + a[1] * b[0];
  c[2] += a[0] * b[2] + a[2] * b[0];
  c[3] += a[0] * b[3] + a[3] * b[0];
  c[4] += a[1] * b[1];
  c[5] += a[1] * b[2] + a[2] * b[1];
  c[6] += a[1] * b[3] + a[3] * b[1];
  c[7] += a[2] * b[2];
  c[8] += a[2] * b[3] + a[3] * b[2];
  c[9] += a[3] * b[3];
}
inline void o1m(const double a[4], const double b[4], double c[10]) {
  c[0] -= a[0] * b[0];
  c[1] -= a[0] * b[1] + a[1] * b[0];
  c[2] -= a[0] * b[2] + a[2] * b[0];
  c[3] -= a[0] * b[3] + a[3] * b[0];
  c[4] -= a[1] * b[1];
  c[5] -= a[1] * b[2] + a[2] * b[1];
  c[6] -= a[1] * b[3] + a[3] * b[1];
  c[7] -= a[2] * b[2];
  c[8] -= a[2] * b[3] + a[3] * b[2];
  c[9] -= a[3] * b[3];
}

// a is second degree poly with order
// [ x^2, x*y, x*z, x, y^2, y*z, y, z^2, z, 1]
// b is first degree with order
// [x y z 1]
// c is third degree with order (same as nister's paper)
// [ x^3, y^3, x^2*y, x*y^2, x^2*z, x^2, y^2*z, y^2, x*y*z, x*y, x*z^2, x*z, x, y*z^2, y*z, y, z^3, z^2, z, 1]
inline void o2(const double a[10], const double b[4], double c[20]) {
  c[0] = a[0] * b[0];
  c[1] = a[4] * b[1];
  c[2] = a[0] * b[1] + a[1] * b[0];
  c[3] = a[1] * b[1] + a[4] * b[0];
  c[4] = a[0] * b[2] + a[2] * b[0];
  c[5] = a[0] * b[3] + a[3] * b[0];
  c[6] = a[4] * b[2] + a[5] * b[1];
  c[7] = a[4] * b[3] + a[6] * b[1];
  c[8] = a[1] * b[2] + a[2] * b[1] + a[5] * b[0];
  c[9] = a[1] * b[3] + a[3] * b[1] + a[6] * b[0];
  c[10] = a[2] * b[2] + a[7] * b[0];
  c[11] = a[2] * b[3] + a[3] * b[2] + a[8] * b[0];
  c[12] = a[3] * b[3] + a[9] * b[0];
  c[13] = a[5] * b[2] + a[7] * b[1];
  c[14] = a[5] * b[3] + a[6] * b[2] + a[8] * b[1];
  c[15] = a[6] * b[3] + a[9] * b[1];
  c[16] = a[7] * b[2];
  c[17] = a[7] * b[3] + a[8] * b[2];
  c[18] = a[8] * b[3] + a[9] * b[2];
  c[19] = a[9] * b[3];
}
inline void o2p(const double a[10], const double b[4], double c[20]) {
  c[0] += a[0] * b[0];
  c[1] += a[4] * b[1];
  c[2] += a[0] * b[1] + a[1] * b[0];
  c[3] += a[1] * b[1] + a[4] * b[0];
  c[4] += a[0] * b[2] + a[2] * b[0];
  c[5] += a[0] * b[3] + a[3] * b[0];
  c[6] += a[4] * b[2] + a[5] * b[1];
  c[7] += a[4] * b[3] + a[6] * b[1];
  c[8] += a[1] * b[2] + a[2] * b[1] + a[5] * b[0];
  c[9] += a[1] * b[3] + a[3] * b[1] + a[6] * b[0];
  c[10] += a[2] * b[2] + a[7] * b[0];
  c[11] += a[2] * b[3] + a[3] * b[2] + a[8] * b[0];
  c[12] += a[3] * b[3] + a[9] * b[0];
  c[13] += a[5] * b[2] + a[7] * b[1];
  c[14] += a[5] * b[3] + a[6] * b[2] + a[8] * b[1];
  c[15] += a[6] * b[3] + a[9] * b[1];
  c[16] += a[7] * b[2];
  c[17] += a[7] * b[3] + a[8] * b[2];
  c[18] += a[8] * b[3] + a[9] * b[2];
  c[19] += a[9] * b[3];
}

void compute_trace_constraints(const Eigen::Matrix<double, 4, 9>& N,
                               double coeffs[10][20]) {
  double const* N_ptr = N.data();

#define EE(i, j) N_ptr + 4 * (3 * j + i)

  double d[60];

  // Determinant constraint
  double* c_data = coeffs[9];

  o1(EE(0, 1), EE(1, 2), d);
  o1m(EE(0, 2), EE(1, 1), d);
  o2(d, EE(2, 0), c_data);

  o1(EE(0, 2), EE(1, 0), d);
  o1m(EE(0, 0), EE(1, 2), d);
  o2p(d, EE(2, 1), c_data);

  o1(EE(0, 0), EE(1, 1), d);
  o1m(EE(0, 1), EE(1, 0), d);
  o2p(d, EE(2, 2), c_data);

  double* EET[3][3] = {
      {d, d + 10, d + 20}, {d + 10, d + 40, d + 30}, {d + 20, d + 30, d + 50}};

  // Compute EE^T (equation 20 in paper)
  for (int i = 0; i < 3; ++i) {
    for (int j = i; j < 3; ++j) {
      o1(EE(i, 0), EE(j, 0), EET[i][j]);
      o1p(EE(i, 1), EE(j, 1), EET[i][j]);
      o1p(EE(i, 2), EE(j, 2), EET[i][j]);
    }
  }

  // Subtract trace (equation 22 in paper)
  for (int i = 0; i < 10; ++i) {
    double t = 0.5 * (EET[0][0][i] + EET[1][1][i] + EET[2][2][i]);
    EET[0][0][i] -= t;
    EET[1][1][i] -= t;
    EET[2][2][i] -= t;
  }

  int cnt = 0;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      double* row = coeffs[cnt++];
      o2(EET[i][0], EE(0, j), row);
      o2p(EET[i][1], EE(1, j), row);
      o2p(EET[i][2], EE(2, j), row);
    }
  }

#undef EE
}

// Computes the 4x9 orthonormal left nullspace N of the 9x5 epipolar constraint
// matrix via stack-only column-pivoted 5-column Householder QR.
// Returns false if the matrix is rank-deficient (max remaining column squared
// norm < 1e-20).
inline bool ComputeEpipolarNullspace(const Eigen::Vector3d x1h[5],
                                     const Eigen::Vector3d x2h[5],
                                     Eigen::Matrix<double, 4, 9>* N_out) {
  double M[5][9];  // M[col][row]
  for (int j = 0; j < 5; ++j) {
    const double x0 = x1h[j](0), x1 = x1h[j](1), x2 = x1h[j](2);
    const double y0 = x2h[j](0), y1 = x2h[j](1), y2 = x2h[j](2);
    M[j][0] = x0 * y0;
    M[j][1] = x0 * y1;
    M[j][2] = x0 * y2;
    M[j][3] = x1 * y0;
    M[j][4] = x1 * y1;
    M[j][5] = x1 * y2;
    M[j][6] = x2 * y0;
    M[j][7] = x2 * y1;
    M[j][8] = x2 * y2;
  }

  double tau[5];
  for (int k = 0; k < 5; ++k) {
    // Column pivoting: pick column j in [k, 4] with largest squared norm in rows [k, 8].
    int pivot = k;
    double max_norm2 = -1.0;
    for (int j = k; j < 5; ++j) {
      double norm2 = 0.0;
      for (int r = k; r < 9; ++r) {
        norm2 += M[j][r] * M[j][r];
      }
      if (norm2 > max_norm2) {
        max_norm2 = norm2;
        pivot = j;
      }
    }

    if (!(max_norm2 >= 1e-20)) {
      return false;
    }

    if (pivot != k) {
      for (int r = k; r < 9; ++r) {
        std::swap(M[k][r], M[pivot][r]);
      }
    }

    const double x0 = M[k][k];
    const double norm = std::sqrt(max_norm2);
    const double alpha = (x0 >= 0.0) ? -norm : norm;
    const double v0 = x0 - alpha;
    const double inv_v0 = 1.0 / v0;
    tau[k] = -v0 / alpha;

    // Store Householder vector tail v[k+1..8] in M[k][k+1..8] (with v[k] = 1).
    for (int r = k + 1; r < 9; ++r) {
      M[k][r] *= inv_v0;
    }

    // Apply H_k = I - tau[k] * v * v^T from the left to remaining columns j = k+1..4.
    const double tk = tau[k];
    for (int j = k + 1; j < 5; ++j) {
      double dot = M[j][k];
      for (int r = k + 1; r < 9; ++r) {
        dot += M[k][r] * M[j][r];
      }
      const double s = tk * dot;
      M[j][k] -= s;
      for (int r = k + 1; r < 9; ++r) {
        M[j][r] -= s * M[k][r];
      }
    }
  }

  // Apply Q = H_0 * H_1 * H_2 * H_3 * H_4 ONLY to the last 4 columns of I_9
  // (e_5, e_6, e_7, e_8), storing the transposed result directly into N (4x9,
  // column-major so each N.col(r) is 4 contiguous doubles).
  Eigen::Matrix<double, 4, 9>& N = *N_out;

  // k = 4: input columns are e_5..e_8 (rows 0..4 are zero, rows 5..8 are I_4).
  {
    const double t4 = tau[4];
    const Eigen::Vector4d s(t4 * M[4][5], t4 * M[4][6], t4 * M[4][7], t4 * M[4][8]);
    N.col(4) = -s;
    for (int r = 5; r < 9; ++r) {
      N.col(r) = -M[4][r] * s;
      N(r - 5, r) += 1.0;
    }
  }

  // k = 3 down to 0: row k of Q[:, 5..8] is still zero prior to H_k.
  for (int k = 3; k >= 0; --k) {
    Eigen::Vector4d dot = Eigen::Vector4d::Zero();
    for (int r = k + 1; r < 9; ++r) {
      dot += M[k][r] * N.col(r);
    }
    const Eigen::Vector4d s = tau[k] * dot;
    N.col(k) = -s;
    for (int r = k + 1; r < 9; ++r) {
      N.col(r) -= M[k][r] * s;
    }
  }

  return true;
}

#if defined(__GNUC__) || defined(__clang__)
#define THEIA_RESTRICT __restrict__
#define THEIA_NOINLINE __attribute__((noinline))
#elif defined(_MSC_VER)
#define THEIA_RESTRICT __restrict
#define THEIA_NOINLINE __declspec(noinline)
#else
#define THEIA_RESTRICT
#define THEIA_NOINLINE
#endif

// Cold fallback for the rare case where the top 2x2 block of B is near-singular
// or inconsistent with row 2. Marked noinline to keep the hot back-substitution
// loop compact.
THEIA_NOINLINE Eigen::Matrix<double, 2, 1> Solve3x2Fallback(
    const Eigen::Matrix<double, 3, 2>& B,
    const Eigen::Matrix<double, 3, 1>& b) {
  return B.colPivHouseholderQr().solve(b);
}

// Solves the 10x10 linear system coeffs[:, 0:10] * X = coeffs[:, 10:20]
// in-place using row-pointer partial-pivoting Gaussian elimination.
// Only back-substitutes rows 9 down to 4 (rows 0..3 are unused by Nistér's
// elimination), storing row i of X in R[i][10..19] for i = 4..9.
inline bool EliminateConstraintMatrix(double coeffs[10][20], double* R[10]) {
  for (int i = 0; i < 10; ++i) {
    R[i] = coeffs[i];
  }

  // Forward elimination with partial pivoting on augmented [M | B].
  for (int k = 0; k < 10; ++k) {
    int pivot = k;
    double max_val = std::abs(R[k][k]);
    for (int i = k + 1; i < 10; ++i) {
      const double v = std::abs(R[i][k]);
      if (v > max_val) {
        max_val = v;
        pivot = i;
      }
    }
    if (!(max_val > 0.0)) {
      return false;
    }
    if (pivot != k) {
      std::swap(R[k], R[pivot]);
    }

    const double* THEIA_RESTRICT Rk = R[k];
    const double inv_piv = 1.0 / Rk[k];
    for (int i = k + 1; i < 10; ++i) {
      double* THEIA_RESTRICT Ri = R[i];
      const double factor = Ri[k] * inv_piv;
      for (int j = k + 1; j < 20; ++j) {
        Ri[j] -= factor * Rk[j];
      }
    }
  }

  // Back-substitution for rows 9 down to 4 only (rows 0..3 are never read).
  for (int i = 9; i >= 4; --i) {
    double* THEIA_RESTRICT Ri = R[i];
    for (int k = i + 1; k < 10; ++k) {
      const double aik = Ri[k];
      const double* THEIA_RESTRICT Rk = R[k];
      for (int j = 10; j < 20; ++j) {
        Ri[j] -= aik * Rk[j];
      }
    }
    const double inv_diag = 1.0 / Ri[i];
    for (int j = 10; j < 20; ++j) {
      Ri[j] *= inv_diag;
    }
  }

  return true;
}

#undef THEIA_RESTRICT
#undef THEIA_NOINLINE

}  // namespace

int FivePointRelativePoseSturm(const Eigen::Vector3d x1h[5],
                               const Eigen::Vector3d x2h[5],
                               Eigen::Matrix3d essential_matrices[10]) {
  // Compute orthonormal 4x9 nullspace of epipolar constraints via stack QR.
  Eigen::Matrix<double, 4, 9> N;
  if (!ComputeEpipolarNullspace(x1h, x2h, &N)) {
    return 0;
  }

  // Compute equation coefficients for the trace constraints + determinant.
  double coeffs[10][20];
  compute_trace_constraints(N, coeffs);

  double* R[10];
  if (!EliminateConstraintMatrix(coeffs, R)) {
    return 0;
  }

  // Perform eliminations using the 6 bottom rows (rows 4..9 of X).
  Eigen::Matrix<double, 3, 13> A;
  for (int i = 0; i < 3; ++i) {
    const double* r0 = R[4 + 2 * i] + 10;
    const double* r1 = R[5 + 2 * i] + 10;
    A(i, 0) = -r1[0];
    A(i, 1) = r0[0] - r1[1];
    A(i, 2) = r0[1] - r1[2];
    A(i, 3) = r0[2];

    A(i, 4) = -r1[3];
    A(i, 5) = r0[3] - r1[4];
    A(i, 6) = r0[4] - r1[5];
    A(i, 7) = r0[5];

    A(i, 8) = -r1[6];
    A(i, 9) = r0[6] - r1[7];
    A(i, 10) = r0[7] - r1[8];
    A(i, 11) = r0[8] - r1[9];
    A(i, 12) = r0[9];
  }

  // Compute degree-10 determinant polynomial c[0] + c[1]*z + ... + c[10]*z^10
  // via 2x2 polynomial minors of columns (0..3) and (4..7) convolved with
  // column (8..12).
  // For row r, p0_r(z) = sum_{d=0}^3 A(r, 3-d)*z^d,
  //            p1_r(z) = sum_{d=0}^3 A(r, 7-d)*z^d,
  //            p2_r(z) = sum_{d=0}^4 A(r, 12-d)*z^d.
  auto minor2x2 = [&](int r1, int r2, double m[7]) {
    for (int d = 0; d < 7; ++d) m[d] = 0.0;
    for (int a = 0; a < 4; ++a) {
      const double p0_r1 = A(r1, 3 - a);
      const double p1_r1 = A(r1, 7 - a);
      for (int b = 0; b < 4; ++b) {
        m[a + b] += p0_r1 * A(r2, 7 - b) - p1_r1 * A(r2, 3 - b);
      }
    }
  };

  double m0[7], m1[7], m2[7];
  minor2x2(1, 2, m0);
  minor2x2(0, 2, m1);
  minor2x2(0, 1, m2);

  double c[11] = {0.0};
  for (int a = 0; a < 7; ++a) {
    const double m0a = m0[a];
    const double m1a = m1[a];
    const double m2a = m2[a];
    for (int b = 0; b < 5; ++b) {
      c[a + b] += m0a * A(0, 12 - b) - m1a * A(1, 12 - b) + m2a * A(2, 12 - b);
    }
  }

  // Solve for the roots using sturm bracketing
  double roots[10];
  const int n_sols = theia::sturm::bisect_sturm<10>(c, roots);

  // Back substitution to recover essential matrices
  Eigen::Matrix<double, 3, 2> B;
  Eigen::Matrix<double, 3, 1> b;
  Eigen::Matrix<double, 2, 1> xz;
  for (int i = 0; i < n_sols; ++i) {
    const double z = roots[i];

    B.col(0) = ((A.col(0) * z + A.col(1)) * z + A.col(2)) * z + A.col(3);
    B.col(1) = ((A.col(4) * z + A.col(5)) * z + A.col(6)) * z + A.col(7);
    b = (((A.col(8) * z + A.col(9)) * z + A.col(10)) * z + A.col(11)) * z +
        A.col(12);

    // Try explicit 2x2 determinant solve on top two rows; fall back to 3x2 QR
    // only if near-singular or the third-row residual exceeds tolerance.
    const double b00 = B(0, 0);
    const double b01 = B(0, 1);
    const double b10 = B(1, 0);
    const double b11 = B(1, 1);
    const double det = b00 * b11 - b01 * b10;
    bool need_qr = true;
    if (std::abs(det) >= 1e-12) {
      const double inv_det = 1.0 / det;
      xz(0) = (b11 * b(0) - b01 * b(1)) * inv_det;
      xz(1) = (-b10 * b(0) + b00 * b(1)) * inv_det;
      if (std::abs(B(2, 0) * xz(0) + B(2, 1) * xz(1) - b(2)) <= 1e-6) {
        need_qr = false;
      }
    }
    if (need_qr) {
      xz = Solve3x2Fallback(B, b);
    }

    const double x = -xz(0), y = -xz(1);
    // Since the rows of N are orthogonal unit vectors, normalize coefficients
    // directly before combining the rows of N.
    const double inv_norm = 1.0 / std::sqrt(x * x + y * y + z * z + 1.0);
    const Eigen::RowVector4d w(x * inv_norm, y * inv_norm, z * inv_norm, inv_norm);
    Eigen::Map<Eigen::Matrix<double, 1, 9>> e(essential_matrices[i].data());
    e.noalias() = w * N;
  }

  return n_sols;
}

int FivePointRelativePoseSturm(const std::vector<Eigen::Vector3d>& x1h,
                               const std::vector<Eigen::Vector3d>& x2h,
                               std::vector<Eigen::Matrix3d>* essential_matrices) {
  CHECK_EQ(x1h.size(), 5) << "FivePointRelativePoseSturm is a strictly "
                             "minimal solver and requires exactly 5 point "
                             "correspondences.";
  CHECK_EQ(x2h.size(), 5);

  Eigen::Matrix3d solutions[10];
  const int n_sols =
      FivePointRelativePoseSturm(x1h.data(), x2h.data(), solutions);
  essential_matrices->assign(solutions, solutions + n_sols);
  return n_sols;
}

}  // namespace theia
