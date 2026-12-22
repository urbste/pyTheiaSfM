// Copyright (C) 2026, Steffen Urban
// All rights reserved.

#include "theia/sfm/init_free/metric_upgrade.h"

#include <Eigen/Eigenvalues>
#include <Eigen/LU>
#include <Eigen/SVD>
#include <Eigen/Geometry>
#include <glog/logging.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <sstream>
#include <vector>

#include "theia/opt/cost_function.h"
#include "theia/opt/problem.h"
#include "theia/opt/solver.h"

namespace theia {

namespace {

// Index of the symmetric entry (i, j) in the 10-vector of unknowns.
int SymmetricIndex(int i, int j) {
  if (i > j) std::swap(i, j);
  static const int kIndex[4][4] = {
      {0, 1, 2, 3}, {1, 4, 5, 6}, {2, 5, 7, 8}, {3, 6, 8, 9}};
  return kIndex[i][j];
}

// Coefficients of (P Omega P^T)_{rs} in the 10 unknowns of Omega.
Eigen::Matrix<double, 1, 10> QuadricRow(const OseCamera& P, int r, int s) {
  Eigen::Matrix<double, 1, 10> row = Eigen::Matrix<double, 1, 10>::Zero();
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 4; ++j) {
      row[SymmetricIndex(i, j)] += P(r, i) * P(s, j);
    }
  }
  return row;
}

Eigen::Matrix4d QuadricFromVector(const Eigen::Matrix<double, 10, 1>& omega) {
  Eigen::Matrix4d Omega;
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 4; ++j) {
      Omega(i, j) = omega[SymmetricIndex(i, j)];
    }
  }
  return Omega;
}

Eigen::Matrix<double, 10, 1> SmallestRightSingularVector(
    const Eigen::MatrixXd& A) {
  Eigen::JacobiSVD<Eigen::MatrixXd> svd(A, Eigen::ComputeFullV);
  return svd.matrixV().col(9);
}

Eigen::Matrix3d ProjectToRotation(const Eigen::Matrix3d& M) {
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(
      M, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Eigen::Matrix3d R = svd.matrixU() * svd.matrixV().transpose();
  if (R.determinant() < 0) {
    Eigen::Matrix3d D = Eigen::Matrix3d::Identity();
    D(2, 2) = -1.0;
    R = svd.matrixU() * D * svd.matrixV().transpose();
  }
  return R;
}

// Rank-3 truncation: Omega ~ H diag(1, 1, 1, 0) H^T.
bool UpgradeFromQuadric(const Eigen::Matrix4d& Omega,
                        Eigen::Matrix4d* H,
                        std::string* error) {
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> eig(
      0.5 * (Omega + Omega.transpose()));
  const Eigen::Vector4d values = eig.eigenvalues();  // ascending
  const Eigen::Matrix4d vectors = eig.eigenvectors();
  if (!(values[1] > 1e-12 * values[3])) {
    *error =
        "Estimated dual quadric is not rank-3 positive semidefinite; the "
        "projective reconstruction is likely degenerate.";
    return false;
  }
  H->col(0) = vectors.col(3) * std::sqrt(values[3]);
  H->col(1) = vectors.col(2) * std::sqrt(values[2]);
  H->col(2) = vectors.col(1) * std::sqrt(values[1]);
  H->col(3) = vectors.col(0);
  return true;
}

// Focal lengths implied by Omega_3 = H diag(1,1,1,0) H^T for K = diag(f,f,1).
bool FocalLengthsFromUpgrade(const OseCameraVector& cameras,
                             const Eigen::Matrix4d& H,
                             const bool shared,
                             std::vector<double>* focal_lengths,
                             std::string* error) {
  const int n = static_cast<int>(cameras.size());
  focal_lengths->resize(n);
  for (int i = 0; i < n; ++i) {
    const Eigen::Matrix3d M = cameras[i] * H.leftCols<3>();
    const Eigen::Matrix3d w = M * M.transpose();
    const double f2 = 0.5 * (w(0, 0) + w(1, 1)) / w(2, 2);
    if (!(f2 > 0.0) || !std::isfinite(f2)) {
      *error = "Self-calibration gave no valid focal length for camera " +
               std::to_string(i) + ".";
      return false;
    }
    (*focal_lengths)[i] = std::sqrt(f2);
  }
  if (shared) {
    std::vector<double> sorted = *focal_lengths;
    std::nth_element(sorted.begin(), sorted.begin() + n / 2, sorted.end());
    std::fill(focal_lengths->begin(), focal_lengths->end(), sorted[n / 2]);
  }
  return true;
}

bool LinearQuadricCalibrated(const OseCameraVector& cameras,
                             Eigen::Matrix4d* Omega) {
  const int n = static_cast<int>(cameras.size());
  // Five equations per camera: off-diagonals zero, equal diagonal.
  Eigen::MatrixXd A(5 * n, 10);
  for (int i = 0; i < n; ++i) {
    const OseCamera P = cameras[i] / cameras[i].norm();
    const auto m00 = QuadricRow(P, 0, 0);
    A.row(5 * i + 0) = QuadricRow(P, 0, 1);
    A.row(5 * i + 1) = QuadricRow(P, 0, 2);
    A.row(5 * i + 2) = QuadricRow(P, 1, 2);
    A.row(5 * i + 3) = m00 - QuadricRow(P, 1, 1);
    A.row(5 * i + 4) = m00 - QuadricRow(P, 2, 2);
  }
  *Omega = QuadricFromVector(SmallestRightSingularVector(A));
  if (Omega->trace() < 0.0) {
    *Omega = -*Omega;
  }
  return true;
}

// Pollefeys et al., "Visual modeling with a hand-held camera", IJCV 2004:
// omega = P Omega P^T ~ diag(f^2, f^2, 1), with the equations weighted by the
// expected uncertainty of each constraint and by 1 / omega_22.
bool LinearQuadricUncalibrated(const OseCameraVector& cameras,
                               Eigen::Matrix4d* Omega) {
  const int n = static_cast<int>(cameras.size());
  std::vector<OseCamera, Eigen::aligned_allocator<OseCamera>> P(n);
  for (int i = 0; i < n; ++i) {
    P[i] = cameras[i] / cameras[i].norm();
  }
  std::vector<double> nu(n, 1.0);
  Eigen::MatrixXd A(6 * n, 10);
  for (int iteration = 0; iteration < 3; ++iteration) {
    for (int i = 0; i < n; ++i) {
      const auto w00 = QuadricRow(P[i], 0, 0);
      const auto w11 = QuadricRow(P[i], 1, 1);
      const auto w22 = QuadricRow(P[i], 2, 2);
      const double s = 1.0 / nu[i];
      A.row(6 * i + 0) = s / 9.0 * (w00 - w22);  // f ~ 1 (weak)
      A.row(6 * i + 1) = s / 9.0 * (w11 - w22);
      A.row(6 * i + 2) = s / 0.2 * (w00 - w11);  // unit aspect ratio
      A.row(6 * i + 3) = s / 0.01 * QuadricRow(P[i], 0, 1);  // zero skew
      A.row(6 * i + 4) = s / 0.1 * QuadricRow(P[i], 0, 2);   // principal
      A.row(6 * i + 5) = s / 0.1 * QuadricRow(P[i], 1, 2);   // point at 0
    }
    *Omega = QuadricFromVector(SmallestRightSingularVector(A));
    // Sign: P_3 Omega P_3^T = omega_22 > 0 for most cameras.
    int positive = 0;
    for (int i = 0; i < n; ++i) {
      positive += P[i].row(2) * *Omega * P[i].row(2).transpose() > 0.0;
    }
    if (2 * positive < n) {
      *Omega = -*Omega;
    }
    double mean_nu = 0.0;
    for (int i = 0; i < n; ++i) {
      nu[i] = std::abs(P[i].row(2) * *Omega * P[i].row(2).transpose());
      mean_nu += nu[i] / n;
    }
    if (!(mean_nu > 0.0)) {
      return false;
    }
    for (double& v : nu) {
      v = std::max(v, 1e-3 * mean_nu);
    }
  }
  return true;
}

// 3 E / trace(E) - I for E = K^-1 P B B^T P^T K^-T, K = diag(f, f, 1).
// Off-diagonal entries are scaled by sqrt(2), so the squared norm of the
// residual is the squared Frobenius norm of the 3x3 matrix.
struct DualQuadricResidual {
  explicit DualQuadricResidual(const OseCamera& P) : P_(P) {}

  template <typename T>
  bool operator()(const T* B, const T* f, T* residual) const {
    T Q[3][3];
    const T inv_f = T(1.0) / f[0];
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        T sum = T(0.0);
        for (int k = 0; k < 4; ++k) {
          sum += P_(r, k) * B[k + 4 * c];  // B is 4x3, column-major
        }
        Q[r][c] = r < 2 ? sum * inv_f : sum;
      }
    }
    T E[3][3];
    for (int a = 0; a < 3; ++a) {
      for (int b = a; b < 3; ++b) {
        E[a][b] = Q[a][0] * Q[b][0] + Q[a][1] * Q[b][1] + Q[a][2] * Q[b][2];
      }
    }
    const T s = T(3.0) / (E[0][0] + E[1][1] + E[2][2]);
    const T sqrt2 = T(std::sqrt(2.0));
    residual[0] = s * E[0][0] - T(1.0);
    residual[1] = s * E[1][1] - T(1.0);
    residual[2] = s * E[2][2] - T(1.0);
    residual[3] = sqrt2 * s * E[0][1];
    residual[4] = sqrt2 * s * E[0][2];
    residual[5] = sqrt2 * s * E[1][2];
    return true;
  }

  static theia::opt::CostFunction* Create(const OseCamera& P) {
    return new theia::opt::AutoDiffCostFunction<DualQuadricResidual, 6, 12, 1>(
        new DualQuadricResidual(P));
  }

  const OseCamera P_;
};

bool RefineQuadric(const OseCameraVector& cameras,
                   const bool estimate_focal_lengths,
                   const MetricUpgradeOptions& options,
                   Eigen::Matrix4d* H,
                   std::vector<double>* focal_lengths,
                   std::string* error) {
  const int n = static_cast<int>(cameras.size());
  Eigen::Matrix<double, 4, 3> B = H->leftCols<3>();
  B /= B.norm();
  theia::opt::Problem problem;
  const bool shared = estimate_focal_lengths && options.shared_focal_length;
  for (int i = 0; i < n; ++i) {
    double* f = shared ? &(*focal_lengths)[0] : &(*focal_lengths)[i];
    problem.AddResidualBlock(
        DualQuadricResidual::Create(cameras[i] / cameras[i].norm()),
        nullptr,
        B.data(),
        f);
    if (!estimate_focal_lengths) {
      problem.SetParameterBlockConstant(f);
    } else {
      problem.SetParameterLowerBound(f, 0, 1e-6);
    }
  }
  theia::opt::Solver::Options solver_options;
  solver_options.linear_solver_type = estimate_focal_lengths && !shared
                                          ? theia::opt::DENSE_SCHUR
                                          : theia::opt::DENSE_QR;
  solver_options.max_num_iterations = options.max_num_iterations;
  solver_options.function_tolerance = 1e-14;
  solver_options.parameter_tolerance = 1e-12;
  solver_options.logging_type = theia::opt::SILENT;
  theia::opt::Solver::Summary summary;
  theia::opt::Solve(solver_options, &problem, &summary);
  if (!summary.IsSolutionUsable() || !B.allFinite()) {
    *error = "Nonlinear metric refinement failed: " + summary.message;
    return false;
  }
  if (shared) {
    std::fill(focal_lengths->begin(), focal_lengths->end(),
              (*focal_lengths)[0]);
  }
  // Fourth column: the null vector of B^T (Omega's null space, the plane at
  // infinity). Any vector outside span(B) only changes the similarity gauge.
  Eigen::JacobiSVD<Eigen::Matrix<double, 3, 4>> svd(B.transpose(),
                                                    Eigen::ComputeFullV);
  H->leftCols<3>() = B;
  H->col(3) = svd.matrixV().col(3);
  if (std::abs(H->determinant()) < 1e-14) {
    *error = "Nonlinear metric refinement gave a rank-deficient quadric.";
    return false;
  }
  return true;
}

double MeanOrthogonalityError(const OseCameraVector& cameras,
                              const Eigen::Matrix4d& H,
                              const std::vector<double>& focal_lengths) {
  double sum = 0.0;
  for (size_t i = 0; i < cameras.size(); ++i) {
    Eigen::Matrix3d M = cameras[i] * H.leftCols<3>();
    M.topRows<2>() /= focal_lengths[i];
    const double s2 = std::pow(std::abs(M.determinant()), 2.0 / 3.0);
    sum += (M * M.transpose() / s2 - Eigen::Matrix3d::Identity()).norm();
  }
  return sum / cameras.size();
}

double FractionInFront(const OseProblem& problem,
                       const MetricUpgradeResult& result) {
  int in_front = 0;
  int total = 0;
  for (int k = 0; k < problem.NumObservations(); ++k) {
    const int j = problem.observation_point[k];
    if (!result.point_valid[j]) continue;
    const int c = problem.observation_camera[k];
    const double depth =
        (result.rotations[c] * result.points.col(j) + result.translations[c])
            .z();
    in_front += depth > 0.0;
    ++total;
  }
  return total > 0 ? static_cast<double>(in_front) / total : 0.0;
}

// Metric cameras and points from H and the focal lengths.
bool ApplyUpgrade(const OseProblem& problem,
                  const OseCameraVector& cameras,
                  const Eigen::Matrix4Xd& points,
                  const Eigen::Matrix4d& H,
                  MetricUpgradeResult* result,
                  std::string* error) {
  const int n = static_cast<int>(cameras.size());
  const Eigen::Matrix4d H_inv = H.inverse();
  result->H = H;
  result->rotations.resize(n);
  result->translations.resize(n);
  result->camera_orthogonality_errors.resize(n);
  int num_degenerate = 0;
  for (int i = 0; i < n; ++i) {
    OseCamera Q = cameras[i] * H;
    Q.topRows<2>() /= result->focal_lengths[i];
    const Eigen::Matrix3d M = Q.leftCols<3>();
    const double s = std::cbrt(M.determinant());
    if (!std::isfinite(s) || std::abs(s) < 1e-15 * M.norm()) {
      // Kept with an infinite error, so that the caller can drop it.
      result->rotations[i].setIdentity();
      result->translations[i].setZero();
      result->camera_orthogonality_errors[i] =
          std::numeric_limits<double>::infinity();
      ++num_degenerate;
      continue;
    }
    result->rotations[i] = ProjectToRotation(M / s);
    result->translations[i] = Q.col(3) / s;
    result->camera_orthogonality_errors[i] =
        (M * M.transpose() / (s * s) - Eigen::Matrix3d::Identity()).norm();
  }
  if (num_degenerate == n) {
    *error = "All upgraded cameras are degenerate.";
    return false;
  }
  result->mean_orthogonality_error =
      num_degenerate > 0
          ? std::numeric_limits<double>::infinity()
          : MeanOrthogonalityError(cameras, H, result->focal_lengths);

  result->points.resize(3, points.cols());
  result->point_valid.assign(points.cols(), 0);
  for (int j = 0; j < points.cols(); ++j) {
    const Eigen::Vector4d X = H_inv * points.col(j);
    if (std::abs(X[3]) > 1e-12 * X.head<3>().norm()) {
      result->points.col(j) = X.head<3>() / X[3];
      result->point_valid[j] = result->points.col(j).allFinite();
    } else {
      result->points.col(j).setZero();
    }
  }

  // Cheirality: (R, t, X) and (R, -t, -X) give the same projections. Pick the
  // one with most points in front of the cameras.
  result->fraction_in_front = FractionInFront(problem, *result);
  if (result->fraction_in_front < 0.5) {
    for (auto& t : result->translations) t = -t;
    result->points = -result->points;
    Eigen::Matrix4d flip = Eigen::Matrix4d::Identity();
    flip(3, 3) = -1.0;
    result->H = H * flip;
    result->fraction_in_front = FractionInFront(problem, *result);
  }
  return true;
}

// Radial cameras (RPOSE): only rows 0 and 1 of P are used.

// Rows 0 and 1 of P, normalized to unit norm, with a zero third row (so that
// QuadricRow applies).
OseCamera RadialCamera(const OseCamera& P) {
  OseCamera normalized = OseCamera::Zero();
  normalized.topRows<2>() = P.topRows<2>() / P.topRows<2>().norm();
  return normalized;
}

// P_12 Omega P_12^T ~ I_2: equal diagonal entries and zero off-diagonal entry,
// two equations per camera.
bool LinearQuadricRadial(const OseCameraVector& cameras,
                         Eigen::Matrix4d* Omega) {
  const int n = static_cast<int>(cameras.size());
  Eigen::MatrixXd A(2 * n, 10);
  for (int i = 0; i < n; ++i) {
    const OseCamera P = RadialCamera(cameras[i]);
    A.row(2 * i + 0) = QuadricRow(P, 0, 1);
    A.row(2 * i + 1) = QuadricRow(P, 0, 0) - QuadricRow(P, 1, 1);
  }
  *Omega = QuadricFromVector(SmallestRightSingularVector(A));
  // Sign: the trace of P_12 Omega P_12^T is positive for most cameras.
  double sum = 0.0;
  for (int i = 0; i < n; ++i) {
    const OseCamera P = RadialCamera(cameras[i]);
    sum += (P.row(0) * *Omega * P.row(0).transpose()).value() +
           (P.row(1) * *Omega * P.row(1).transpose()).value();
  }
  if (sum < 0.0) {
    *Omega = -*Omega;
  }
  return true;
}

// With Q = P_12 B (B is 4x3, column-major) and E = Q Q^T, the residuals are
// 2 E / trace(E) - I_2 (the off-diagonal entry is scaled by sqrt(2)). The
// residuals depend on Omega = B B^T only, so no focal length is estimated.
struct RadialQuadricResidual {
  explicit RadialQuadricResidual(const OseCamera& P) : P_(P) {}

  template <typename T>
  bool operator()(const T* B, T* residual) const {
    T Q[2][3];
    for (int r = 0; r < 2; ++r) {
      for (int c = 0; c < 3; ++c) {
        T sum = T(0.0);
        for (int k = 0; k < 4; ++k) {
          sum += P_(r, k) * B[k + 4 * c];
        }
        Q[r][c] = sum;
      }
    }
    const T E00 = Q[0][0] * Q[0][0] + Q[0][1] * Q[0][1] + Q[0][2] * Q[0][2];
    const T E11 = Q[1][0] * Q[1][0] + Q[1][1] * Q[1][1] + Q[1][2] * Q[1][2];
    const T E01 = Q[0][0] * Q[1][0] + Q[0][1] * Q[1][1] + Q[0][2] * Q[1][2];
    const T s = T(2.0) / (E00 + E11);
    residual[0] = s * E00 - T(1.0);
    residual[1] = s * E11 - T(1.0);
    residual[2] = T(std::sqrt(2.0)) * s * E01;
    return true;
  }

  static theia::opt::CostFunction* Create(const OseCamera& P) {
    return new theia::opt::AutoDiffCostFunction<RadialQuadricResidual, 3, 12>(
        new RadialQuadricResidual(P));
  }

  const OseCamera P_;
};

// Same structure as RefineQuadric, with the radial residuals.
bool RefineRadialQuadric(const OseCameraVector& cameras,
                         const MetricUpgradeOptions& options,
                         Eigen::Matrix4d* H,
                         std::string* error) {
  Eigen::Matrix<double, 4, 3> B = H->leftCols<3>();
  B /= B.norm();
  theia::opt::Problem problem;
  for (const OseCamera& P : cameras) {
    problem.AddResidualBlock(RadialQuadricResidual::Create(RadialCamera(P)),
                             nullptr,
                             B.data());
  }
  theia::opt::Solver::Options solver_options;
  solver_options.linear_solver_type = theia::opt::DENSE_QR;
  solver_options.max_num_iterations = options.max_num_iterations;
  solver_options.function_tolerance = 1e-14;
  solver_options.parameter_tolerance = 1e-12;
  solver_options.logging_type = theia::opt::SILENT;
  theia::opt::Solver::Summary summary;
  theia::opt::Solve(solver_options, &problem, &summary);
  if (!summary.IsSolutionUsable() || !B.allFinite()) {
    *error = "Nonlinear radial metric refinement failed: " + summary.message;
    return false;
  }
  Eigen::JacobiSVD<Eigen::Matrix<double, 3, 4>> svd(B.transpose(),
                                                    Eigen::ComputeFullV);
  H->leftCols<3>() = B;
  H->col(3) = svd.matrixV().col(3);
  if (std::abs(H->determinant()) < 1e-14) {
    *error = "Nonlinear radial metric refinement gave a rank-deficient quadric.";
    return false;
  }
  return true;
}

// Radial analogue of MeanOrthogonalityError: the rows of M = P_12 H (left 2x3
// block), scaled to unit average norm, should be orthonormal.
double RadialMeanOrthogonalityError(const OseCameraVector& cameras,
                                    const Eigen::Matrix4d& H) {
  double sum = 0.0;
  for (const OseCamera& P : cameras) {
    const Eigen::Matrix<double, 2, 4> Q = P.topRows<2>() * H;
    const Eigen::Matrix<double, 2, 3> M = Q.leftCols<3>();
    const double s2 = 0.5 * (M.row(0).squaredNorm() + M.row(1).squaredNorm());
    sum += (M * M.transpose() / s2 - Eigen::Matrix2d::Identity()).norm();
  }
  return sum / cameras.size();
}

// Metric radial reconstruction for the upgrade H. Returns false (and sets
// `error`) if the candidate is degenerate. `residual` is the sum of squared
// residuals |m_k (r3 . X_k + t3) - f a_k|^2 over the valid observations.
bool BuildRadialCandidate(const OseProblem& problem,
                          const OseCameraVector& cameras,
                          const Eigen::Matrix4Xd& points,
                          const Eigen::Matrix4d& H,
                          const bool calibrated,
                          MetricUpgradeResult* result,
                          double* residual,
                          std::string* error) {
  const int n = static_cast<int>(cameras.size());
  *result = MetricUpgradeResult();
  result->H = H;
  result->rotations.assign(n, Eigen::Matrix3d::Identity());
  result->translations.assign(n, Eigen::Vector3d::Zero());
  result->focal_lengths.assign(n, 1.0);
  for (int i = 0; i < n; ++i) {
    const Eigen::Matrix<double, 2, 4> Q = cameras[i].topRows<2>() * H;
    const Eigen::Matrix<double, 2, 3> M = Q.leftCols<3>();
    const double s =
        std::sqrt(0.5 * (M.row(0).squaredNorm() + M.row(1).squaredNorm()));
    if (!(s > 0.0) || !std::isfinite(s)) {
      *error = "Upgraded camera " + std::to_string(i) + " is degenerate.";
      return false;
    }
    // Nearest matrix with orthonormal rows.
    Eigen::JacobiSVD<Eigen::Matrix<double, 2, 3>> svd(
        M / s, Eigen::ComputeFullU | Eigen::ComputeFullV);
    const Eigen::Matrix<double, 2, 3> R12 =
        svd.matrixU() * svd.matrixV().leftCols<2>().transpose();
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
    R.topRows<2>() = R12;
    const Eigen::Vector3d r1 = R12.row(0).transpose();
    const Eigen::Vector3d r2 = R12.row(1).transpose();
    R.row(2) = r1.cross(r2).transpose();
    result->rotations[i] = R;
    result->translations[i] = Eigen::Vector3d(Q(0, 3) / s, Q(1, 3) / s, 0.0);
  }

  const Eigen::Matrix4d H_inv = H.inverse();
  result->points.resize(3, points.cols());
  result->point_valid.assign(points.cols(), 0);
  for (int j = 0; j < points.cols(); ++j) {
    const Eigen::Vector4d X = H_inv * points.col(j);
    if (std::abs(X[3]) > 1e-12 * X.head<3>().norm()) {
      result->points.col(j) = X.head<3>() / X[3];
      result->point_valid[j] = result->points.col(j).allFinite();
    } else {
      result->points.col(j).setZero();
    }
  }

  // Per camera: 2D directions R12 X + t12 must agree with the observations
  // (a 180 degree rotation about the optical axis flips them). Fewer than half
  // positive: flip the first two rows, which keeps r3 and the depths.
  std::vector<int> positive(n, 0);
  std::vector<int> total(n, 0);
  for (int k = 0; k < problem.NumObservations(); ++k) {
    const int j = problem.observation_point[k];
    if (!result->point_valid[j]) continue;
    const int c = problem.observation_camera[k];
    const Eigen::Vector2d a =
        result->rotations[c].topRows<2>() * result->points.col(j) +
        result->translations[c].head<2>();
    ++total[c];
    positive[c] += problem.observations.col(k).dot(a) > 0.0;
  }
  for (int c = 0; c < n; ++c) {
    if (2 * positive[c] < total[c]) {
      result->rotations[c].topRows<2>() *= -1.0;
      result->translations[c].head<2>() *= -1.0;
    }
  }

  // Forward translation t3 and focal length f from m (r3 . X + t3) = f a.
  // Calibrated: f = 1 and m t3 = a - m c, least squares over the
  // observations. PIXEL_ISOTROPIC: unknowns (t3, f); each observation gives
  // two rows [m_p, -a_p] (t3, f)^T = -m_p c for p = 0, 1.
  std::vector<double> num(n, 0.0);
  std::vector<double> den(n, 0.0);
  std::vector<Eigen::Matrix2d> normal(n, Eigen::Matrix2d::Zero());
  std::vector<Eigen::Vector2d> rhs(n, Eigen::Vector2d::Zero());
  for (int k = 0; k < problem.NumObservations(); ++k) {
    const int j = problem.observation_point[k];
    if (!result->point_valid[j]) continue;
    const int c = problem.observation_camera[k];
    const Eigen::Vector3d X = result->points.col(j);
    const Eigen::Vector3d r3 = result->rotations[c].row(2).transpose();
    const Eigen::Vector2d a =
        result->rotations[c].topRows<2>() * X + result->translations[c].head<2>();
    const Eigen::Vector2d m = problem.observations.col(k);
    const double c_k = r3.dot(X);
    if (calibrated) {
      num[c] += m.dot(a - m * c_k);
      den[c] += m.squaredNorm();
    } else {
      for (int p = 0; p < 2; ++p) {
        const Eigen::Vector2d row(m[p], -a[p]);
        normal[c] += row * row.transpose();
        rhs[c] += row * (-m[p] * c_k);
      }
    }
  }
  for (int c = 0; c < n; ++c) {
    double t3 = 0.0;
    double f = 1.0;
    if (calibrated) {
      if (!(den[c] > 0.0)) {
        *error = "Radial metric upgrade: camera " + std::to_string(c) +
                 " has no valid observations.";
        return false;
      }
      t3 = num[c] / den[c];
    } else {
      const Eigen::Matrix2d& A = normal[c];
      const double det = A(0, 0) * A(1, 1) - A(0, 1) * A(0, 1);
      if (!(det > 1e-12 * A.trace() * A.trace())) {
        *error = "Radial metric upgrade: singular focal length fit for camera " +
                 std::to_string(c) + ".";
        return false;
      }
      const Eigen::Vector2d u = A.ldlt().solve(rhs[c]);
      t3 = u[0];
      f = u[1];
      if (!(f > 0.0) || !std::isfinite(f)) {
        *error = "Radial metric upgrade: non-positive focal length for camera " +
                 std::to_string(c) + ".";
        return false;
      }
    }
    result->translations[c][2] = t3;
    result->focal_lengths[c] = f;
  }

  double sum = 0.0;
  for (int k = 0; k < problem.NumObservations(); ++k) {
    const int j = problem.observation_point[k];
    if (!result->point_valid[j]) continue;
    const int c = problem.observation_camera[k];
    const Eigen::Vector3d X = result->points.col(j);
    const Eigen::Vector3d r3 = result->rotations[c].row(2).transpose();
    const Eigen::Vector2d a =
        result->rotations[c].topRows<2>() * X + result->translations[c].head<2>();
    const Eigen::Vector2d m = problem.observations.col(k);
    const double depth = r3.dot(X) + result->translations[c][2];
    sum += (m * depth - result->focal_lengths[c] * a).squaredNorm();
  }
  *residual = sum;
  result->fraction_in_front = FractionInFront(problem, *result);
  return true;
}

// Conditioning of the self-calibration at the upgrade H (see
// MetricUpgradeResult::conditioning). J is the dense Jacobian of the residuals
// of the nonlinear refinement at the normalized B = H.leftCols<3>(), with
// respect to B and to the focal lengths that are estimated (one per camera, or
// one shared). Returns the fifth smallest singular value of J over the largest
// one (the four gauge directions are zero), or 0 if that is not computable.
double SelfCalibrationConditioning(const OseCameraVector& cameras,
                                   const Eigen::Matrix4d& H,
                                   const std::vector<double>& focal_lengths,
                                   const bool radial,
                                   const bool estimate_focal_lengths,
                                   const bool shared_focal_length) {
  const int n = static_cast<int>(cameras.size());
  Eigen::Matrix<double, 4, 3> B = H.leftCols<3>();
  B /= B.norm();
  const int rows_per_camera = radial ? 3 : 6;
  const int num_focal =
      estimate_focal_lengths ? (shared_focal_length ? 1 : n) : 0;
  const int num_cols = 12 + num_focal;
  if (!(B.norm() > 0.0) || !B.allFinite() || num_cols <= 4) {
    return 0.0;
  }
  Eigen::MatrixXd J = Eigen::MatrixXd::Zero(rows_per_camera * n, num_cols);
  for (int i = 0; i < n; ++i) {
    std::unique_ptr<theia::opt::CostFunction> cost(
        radial ? RadialQuadricResidual::Create(RadialCamera(cameras[i]))
               : DualQuadricResidual::Create(cameras[i] / cameras[i].norm()));
    // Ceres: jacobians are row-major, one matrix per parameter block.
    Eigen::Matrix<double, Eigen::Dynamic, 12, Eigen::RowMajor> J_B(
        rows_per_camera, 12);
    Eigen::VectorXd J_f(rows_per_camera);
    Eigen::VectorXd residual(rows_per_camera);
    // Not used by the radial residual (and the calibrated one has f = 1).
    const double focal =
        focal_lengths.empty() ? 1.0 : focal_lengths[shared_focal_length ? 0 : i];
    std::vector<const double*> parameters = {B.data()};
    std::vector<double*> jacobians = {J_B.data()};
    if (!radial) {
      parameters.push_back(&focal);
      jacobians.push_back(J_f.data());
    }
    if (!cost->Evaluate(parameters.data(), residual.data(), jacobians.data())) {
      return 0.0;
    }
    J.block(rows_per_camera * i, 0, rows_per_camera, 12) = J_B;
    if (num_focal > 0) {
      J.block(rows_per_camera * i,
              12 + (shared_focal_length ? 0 : i),
              rows_per_camera,
              1) = J_f;
    }
  }
  // Eigenvalues of J^T J, ascending: sigma = sqrt(lambda).
  Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eig(J.transpose() * J);
  const Eigen::VectorXd lambda = eig.eigenvalues();
  const double sigma_max = std::sqrt(std::max(lambda[num_cols - 1], 0.0));
  const double sigma_4 = std::sqrt(std::max(lambda[4], 0.0));
  if (VLOG_IS_ON(2)) {
    std::ostringstream out;
    for (int k = 0; k < num_cols; ++k) {
      out << " " << std::sqrt(std::max(lambda[k], 0.0)) / sigma_max;
    }
    VLOG(2) << "Self-calibration singular values / max:" << out.str();
  }
  if (!(sigma_max > 0.0) || !std::isfinite(sigma_4 / sigma_max)) {
    return 0.0;
  }
  return sigma_4 / sigma_max;
}

// Radial metric upgrade (UpgradeToMetric with options.radial_cameras).
bool UpgradeToMetricRadial(const OseProblem& problem,
                           const OseCameraVector& cameras,
                           const Eigen::Matrix4Xd& points,
                           const MetricUpgradeOptions& options,
                           MetricUpgradeResult* result,
                           std::string* error) {
  CHECK_NOTNULL(result);
  CHECK_NOTNULL(error);
  *result = MetricUpgradeResult();
  const int n = static_cast<int>(cameras.size());
  if (n < 5) {
    *error = "Radial metric upgrade needs at least 5 cameras (two equations "
             "each for 9 degrees of freedom), got " +
             std::to_string(n) + ".";
    return false;
  }
  if (points.cols() != problem.NumPoints() || n != problem.NumCameras()) {
    *error = "Cameras or points do not match the problem.";
    return false;
  }
  const bool calibrated =
      problem.normalization == OseObservationNormalization::CALIBRATED_RAYS;

  Eigen::Matrix4d Omega;
  LinearQuadricRadial(cameras, &Omega);
  Eigen::Matrix4d H;
  if (!UpgradeFromQuadric(Omega, &H, error)) {
    return false;
  }
  const double linear_error = RadialMeanOrthogonalityError(cameras, H);
  bool nonlinear_run = false;
  if (options.nonlinear_refinement) {
    if (!RefineRadialQuadric(cameras, options, &H, error)) {
      return false;
    }
    nonlinear_run = true;
  }
  const double final_error = RadialMeanOrthogonalityError(cameras, H);
  const double conditioning = SelfCalibrationConditioning(
      cameras, H, {}, /*radial=*/true, /*estimate_focal_lengths=*/false,
      /*shared_focal_length=*/false);

  // H diag(1, 1, -1, 1) gives the same 2D directions with all depths flipped.
  // Keep the candidate with more points in front, ties by the fit residual.
  Eigen::Matrix4d mirror = Eigen::Matrix4d::Identity();
  mirror(2, 2) = -1.0;
  const Eigen::Matrix4d candidate_H[2] = {H, H * mirror};
  MetricUpgradeResult candidates[2];
  double residuals[2] = {0.0, 0.0};
  bool valid[2] = {false, false};
  std::string errors[2];
  for (int c = 0; c < 2; ++c) {
    valid[c] = BuildRadialCandidate(problem,
                                    cameras,
                                    points,
                                    candidate_H[c],
                                    calibrated,
                                    &candidates[c],
                                    &residuals[c],
                                    &errors[c]);
  }
  int best = -1;
  for (int c = 0; c < 2; ++c) {
    if (!valid[c]) continue;
    if (best < 0 ||
        candidates[c].fraction_in_front > candidates[best].fraction_in_front ||
        (candidates[c].fraction_in_front ==
             candidates[best].fraction_in_front &&
         residuals[c] < residuals[best])) {
      best = c;
    }
  }
  if (best < 0) {
    *error = errors[0];
    return false;
  }
  *result = std::move(candidates[best]);
  result->mean_orthogonality_error = final_error;
  result->linear_mean_orthogonality_error = linear_error;
  result->conditioning = conditioning;
  result->nonlinear_refinement_run = nonlinear_run;
  return true;
}

bool UpgradeToMetricImpl(const OseProblem& problem,
                         const OseCameraVector& cameras,
                         const Eigen::Matrix4Xd& points,
                         const MetricUpgradeOptions& options,
                         const bool calibrated,
                         MetricUpgradeResult* result,
                         std::string* error) {
  CHECK_NOTNULL(result);
  CHECK_NOTNULL(error);
  *result = MetricUpgradeResult();
  const int n = static_cast<int>(cameras.size());
  const int min_cameras = calibrated ? 2 : 3;
  if (n < min_cameras) {
    *error = "Metric upgrade needs at least " + std::to_string(min_cameras) +
             " cameras.";
    return false;
  }
  if (points.cols() != problem.NumPoints() ||
      n != problem.NumCameras()) {
    *error = "Cameras or points do not match the problem.";
    return false;
  }

  // The linear estimate depends on the projective frame. After projective
  // refinement the frame can be badly scaled (points far from the origin),
  // and the linear quadric is then dominated by one eigenvalue and not rank-3
  // positive semidefinite although the reconstruction is accurate. Two
  // candidates are therefore computed: in the given frame and in a frame
  // normalized by the points (median centroid at the origin, median distance
  // one). Each is refined (if enabled) in its own frame, and the one with the
  // lower orthogonality error is used.
  const auto normalizing_transform = [&](Eigen::Matrix4d* T) {
    std::vector<Eigen::Vector3d> euclidean;
    euclidean.reserve(points.cols());
    for (int j = 0; j < points.cols(); ++j) {
      const Eigen::Vector4d X = points.col(j);
      if (std::abs(X[3]) > 1e-8 * X.norm()) {
        euclidean.push_back(X.hnormalized());
      }
    }
    if (euclidean.size() < 4) return false;
    Eigen::Vector3d center;
    std::vector<double> values(euclidean.size());
    for (int d = 0; d < 3; ++d) {
      for (size_t j = 0; j < euclidean.size(); ++j) {
        values[j] = euclidean[j][d];
      }
      std::nth_element(values.begin(), values.begin() + values.size() / 2,
                       values.end());
      center[d] = values[values.size() / 2];
    }
    for (size_t j = 0; j < euclidean.size(); ++j) {
      values[j] = (euclidean[j] - center).norm();
    }
    std::nth_element(values.begin(), values.begin() + values.size() / 2,
                     values.end());
    const double scale = values[values.size() / 2];
    if (!(scale > 0.0) || !std::isfinite(scale)) return false;
    *T = Eigen::Matrix4d::Identity();
    T->topLeftCorner<3, 3>() /= scale;
    T->topRightCorner<3, 1>() = -center / scale;
    return true;
  };

  const bool masked = !options.camera_mask.empty();
  if (masked && static_cast<int>(options.camera_mask.size()) != n) {
    *error = "camera_mask must have one entry per camera.";
    return false;
  }
  const auto use_camera = [&](const size_t i) {
    return !masked || options.camera_mask[i];
  };
  int num_masked_in = 0;
  for (int i = 0; i < n; ++i) num_masked_in += use_camera(i);
  if (num_masked_in < min_cameras) {
    *error = "Metric upgrade needs at least " + std::to_string(min_cameras) +
             " cameras in camera_mask.";
    return false;
  }

  struct Candidate {
    Eigen::Matrix4d H;
    Eigen::Matrix4d frame_H;       // H in the candidate's frame
    Eigen::Matrix4d frame_inverse;  // T^-1 of the candidate's frame
    std::vector<double> focal_lengths;
    double linear_error = 0.0;
    double final_error = 0.0;
  };
  std::vector<Candidate> candidates;
  std::string first_error;
  for (int frame = 0; frame < 2; ++frame) {
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    if (frame == 1 && !normalizing_transform(&T)) break;
    const Eigen::Matrix4d T_inverse = T.inverse();
    // Only the cameras in the mask estimate the quadric.
    OseCameraVector frame_cameras;
    frame_cameras.reserve(cameras.size());
    for (size_t i = 0; i < cameras.size(); ++i) {
      if (use_camera(i)) frame_cameras.push_back(cameras[i] * T_inverse);
    }
    const int n_used = static_cast<int>(frame_cameras.size());
    std::string candidate_error;
    Eigen::Matrix4d Omega;
    if (calibrated) {
      LinearQuadricCalibrated(frame_cameras, &Omega);
    } else if (!LinearQuadricUncalibrated(frame_cameras, &Omega)) {
      if (first_error.empty()) {
        first_error = "Linear self-calibration failed (degenerate quadric).";
      }
      continue;
    }
    Candidate candidate;
    if (!UpgradeFromQuadric(Omega, &candidate.H, &candidate_error)) {
      if (first_error.empty()) first_error = candidate_error;
      continue;
    }
    if (calibrated) {
      candidate.focal_lengths.assign(n_used, 1.0);
    } else if (!FocalLengthsFromUpgrade(frame_cameras,
                                        candidate.H,
                                        options.shared_focal_length,
                                        &candidate.focal_lengths,
                                        &candidate_error)) {
      if (first_error.empty()) first_error = candidate_error;
      continue;
    }
    candidate.linear_error = MeanOrthogonalityError(
        frame_cameras, candidate.H, candidate.focal_lengths);
    if (options.nonlinear_refinement &&
        !RefineQuadric(frame_cameras,
                       !calibrated,
                       options,
                       &candidate.H,
                       &candidate.focal_lengths,
                       &candidate_error)) {
      if (first_error.empty()) first_error = candidate_error;
      continue;
    }
    candidate.final_error = MeanOrthogonalityError(
        frame_cameras, candidate.H, candidate.focal_lengths);
    // Back to the given frame: P H = (P T^-1) H_frame, so H = T^-1 H_frame.
    candidate.frame_H = candidate.H;
    candidate.frame_inverse = T_inverse;
    candidate.H = T_inverse * candidate.H;
    VLOG(2) << "Metric upgrade frame " << frame << ": orthogonality error "
            << candidate.linear_error << " -> " << candidate.final_error;
    candidates.push_back(std::move(candidate));
  }
  if (candidates.empty()) {
    *error = first_error;
    return false;
  }
  int best = 0;
  for (int c = 1; c < static_cast<int>(candidates.size()); ++c) {
    if (candidates[c].final_error < candidates[best].final_error ||
        !std::isfinite(candidates[best].final_error)) {
      best = c;
    }
  }
  Eigen::Matrix4d H = candidates[best].H;
  const std::vector<double>& used_focal_lengths =
      candidates[best].focal_lengths;
  result->linear_mean_orthogonality_error = candidates[best].linear_error;
  result->nonlinear_refinement_run = options.nonlinear_refinement;
  // The conditioning depends on the frame; it is measured in the frame of
  // the chosen candidate, on the cameras that estimated the quadric.
  OseCameraVector best_frame_cameras;
  for (int i = 0; i < n; ++i) {
    if (use_camera(i)) {
      best_frame_cameras.push_back(cameras[i] * candidates[best].frame_inverse);
    }
  }
  result->conditioning = SelfCalibrationConditioning(
      best_frame_cameras, candidates[best].frame_H, used_focal_lengths,
      /*radial=*/false, /*estimate_focal_lengths=*/!calibrated,
      options.shared_focal_length);
  // Focal lengths of all cameras: the estimated ones for the cameras in the
  // mask; for the others the value implied by H (the median of the estimated
  // ones if that is not valid, or if the focal length is shared).
  result->focal_lengths.assign(n, 1.0);
  if (!calibrated) {
    std::vector<double> sorted = used_focal_lengths;
    std::nth_element(sorted.begin(), sorted.begin() + sorted.size() / 2,
                     sorted.end());
    const double median_focal = sorted[sorted.size() / 2];
    int k = 0;
    for (int i = 0; i < n; ++i) {
      if (use_camera(i)) {
        result->focal_lengths[i] = used_focal_lengths[k++];
        continue;
      }
      std::vector<double> single;
      std::string unused;
      result->focal_lengths[i] =
          !options.shared_focal_length &&
                  FocalLengthsFromUpgrade({cameras[i]}, H, false, &single,
                                          &unused)
              ? single[0]
              : median_focal;
    }
  }
  return ApplyUpgrade(problem, cameras, points, H, result, error);
}

}  // namespace

bool UpgradeToMetric(const OseProblem& problem,
                     const OseCameraVector& cameras,
                     const Eigen::Matrix4Xd& points,
                     const MetricUpgradeOptions& options,
                     MetricUpgradeResult* result,
                     std::string* error) {
  if (options.radial_cameras) {
    return UpgradeToMetricRadial(problem, cameras, points, options, result, error);
  }
  return UpgradeToMetricImpl(
      problem,
      cameras,
      points,
      options,
      problem.normalization == OseObservationNormalization::CALIBRATED_RAYS,
      result,
      error);
}

bool UpgradeToMetricCalibrated(const OseProblem& problem,
                               const OseCameraVector& cameras,
                               const Eigen::Matrix4Xd& points,
                               MetricUpgradeResult* result,
                               std::string* error) {
  return UpgradeToMetricImpl(problem,
                             cameras,
                             points,
                             MetricUpgradeOptions(),
                             /*calibrated=*/true,
                             result,
                             error);
}

}  // namespace theia
