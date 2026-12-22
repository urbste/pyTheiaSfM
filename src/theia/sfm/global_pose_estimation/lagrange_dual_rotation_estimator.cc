// BSD 3-Clause License

// Copyright (c) 2021, Chenyu
// All rights reserved.

// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:

// 1. Redistributions of source code must retain the above copyright notice,
// this
//    list of conditions and the following disclaimer.

// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.

// 3. Neither the name of the copyright holder nor the names of its
//    contributors may be used to endorse or promote products derived from
//    this software without specific prior written permission.

// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

// edited by Steffen Urban (urbste@googlemail.com), August 2021

#include "theia/sfm/global_pose_estimation/lagrange_dual_rotation_estimator.h"

#include <glog/logging.h>
#include <omp.h>

#include <Eigen/Eigenvalues>
#include <Eigen/QR>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>

#include "spectra/include/MatOp/SparseSymMatProd.h"
#include "spectra/include/MatOp/SparseSymShiftSolve.h"
#include "spectra/include/SymEigsShiftSolver.h"
#include "spectra/include/SymEigsSolver.h"

#include "theia/math/bcm_sdp_solver.h"
#include "theia/math/rank_restricted_sdp_solver.h"
#include "theia/math/rbr_sdp_solver.h"
#include "theia/math/riemannian_staircase.h"
#include "theia/math/rotation_utils.h"
#include "theia/sfm/global_pose_estimation/rotation_estimator_util.h"

namespace theia {
LagrangeDualRotationEstimator::LagrangeDualRotationEstimator()
    : LagrangeDualRotationEstimator(math::SDPSolverOptions()) {}

LagrangeDualRotationEstimator::LagrangeDualRotationEstimator(
    const math::SDPSolverOptions& options)
    : options_(options) {
  alpha_max_ = 0.0;
}

void LagrangeDualRotationEstimator::SetViewIdToIndex(
    const std::unordered_map<ViewId, int>& view_id_to_index) {
  view_id_to_index_ = view_id_to_index;
}

void LagrangeDualRotationEstimator::SetRAOption(
    const math::SDPSolverOptions& options) {
  options_ = options;
}

const math::Summary& LagrangeDualRotationEstimator::GetRASummary() const {
  return summary_;
}

double LagrangeDualRotationEstimator::GetErrorBound() const {
  return alpha_max_;
}

bool LagrangeDualRotationEstimator::EstimateRotations(
    const std::unordered_map<ViewIdPair, TwoViewInfo>& view_pairs,
    std::unordered_map<ViewId, Eigen::Vector3d>* global_rotations) {
  images_num_ = global_rotations->size();
  dim_ = 3;
  const int N = images_num_;

  CHECK_GT(view_pairs.size(), 0);
  CHECK_GT(N, 0);

  R_ = Eigen::SparseMatrix<double>(dim_ * N, dim_ * N);

  if (view_id_to_index_.empty()) {
    ViewIdToAscentIndex(*global_rotations, &view_id_to_index_);
  }

  // Set for R_
  std::unordered_map<size_t, std::vector<size_t>> adj_edges;
  FillinRelativeGraph(view_pairs, R_, adj_edges);

  std::unique_ptr<math::SDPSolver> solver = this->CreateSDPSolver(N, dim_);
  solver->SetCovariance(-R_);
  solver->SetAdjacentEdges(adj_edges);
  solver->Solve(summary_);
  Y_ = solver->GetSolution();

  RetrieveRotations(Y_, global_rotations);

  LOG(INFO) << "LagrangeDual converged in " << summary_.total_iterations_num
            << " iterations.";
  LOG(INFO) << "Total time [LagrangeDual]: " << summary_.TotalTime() << " ms.";

  return true;
}

void LagrangeDualRotationEstimator::ComputeErrorBound(
    const std::unordered_map<ViewIdPair, TwoViewInfo>& view_pairs) {
  const int N = images_num_;
  alpha_max_ = 0.0;
  if (N < 2 || view_pairs.empty()) {
    return;
  }

  std::vector<double> degrees(N, 0.0);
  std::vector<Eigen::Triplet<double>> l_triplets;
  l_triplets.reserve(2 * view_pairs.size() + N);

  for (const auto& view_pair : view_pairs) {
    const ViewIdPair& pair = view_pair.first;
    const int i = view_id_to_index_[pair.first];
    const int j = view_id_to_index_[pair.second];
    if (i == j) {
      continue;
    }
    degrees[i] += 1.0;
    degrees[j] += 1.0;
    l_triplets.emplace_back(i, j, -1.0);
    l_triplets.emplace_back(j, i, -1.0);
  }

  double max_degree = 0.0;
  for (int i = 0; i < N; ++i) {
    l_triplets.emplace_back(i, i, degrees[i]);
    max_degree = std::max(max_degree, degrees[i]);
  }
  if (max_degree <= 0.0) {
    return;
  }

  // Graph Laplacian L = D - A (each diagonal entry is degrees[i], not degrees[i]^2).
  Eigen::SparseMatrix<double> L(N, N);
  L.setFromTriplets(l_triplets.begin(), l_triplets.end());
  L.makeCompressed();

  // Compute the algebraic connectivity lambda_2(L) (2nd smallest eigenvalue).
  // Use dense eigensolver for small graphs; Spectra requires nev < ncv <= N.
  static constexpr int kDenseThreshold = 20;
  double lambda2 = 0.0;
  if (N < kDenseThreshold) {
    const Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eigs(
        Eigen::MatrixXd(L), Eigen::EigenvaluesOnly);
    if (eigs.info() == Eigen::Success) {
      // Eigenvalues are in increasing order: lambda_1 == 0 <= lambda_2.
      lambda2 = eigs.eigenvalues()[1];
    } else {
      LOG(WARNING) << "Computing graph Laplacian eigenvalues failed.";
    }
  } else {
    const int ncv = std::min(N, 40);
    Spectra::SparseSymMatProd<double> op(L);
    Spectra::SymEigsSolver<Spectra::SparseSymMatProd<double>> eigs(op, 2, ncv);
    eigs.init();
    eigs.compute(Spectra::SortRule::SmallestAlge, 2000, 1e-8);
    if (eigs.info() == Spectra::CompInfo::Successful) {
      const Eigen::VectorXd evals = eigs.eigenvalues();
      lambda2 = std::max(evals[0], evals[1]);
    } else {
      // Fallback to shift-invert around a small negative shift for slow-mixing graphs.
      Spectra::SparseSymShiftSolve<double> shift_op(L);
      Spectra::SymEigsShiftSolver<Spectra::SparseSymShiftSolve<double>>
          shift_eigs(shift_op, 2, std::min(N, 20), -1e-4);
      shift_eigs.init();
      shift_eigs.compute(Spectra::SortRule::LargestMagn, 1000, 1e-8);
      if (shift_eigs.info() == Spectra::CompInfo::Successful) {
        const Eigen::VectorXd evals = shift_eigs.eigenvalues();
        lambda2 = std::max(evals[0], evals[1]);
      } else {
        LOG(WARNING) << "Computing graph Laplacian eigenvalues failed.";
      }
    }
  }

  lambda2 = std::max(0.0, lambda2);
  // Eriksson et al. (CVPR 2018), Theorem 4.1:
  // alpha_max = 2 * asin(sqrt(0.25 + lambda_2 / (2 * d_max)) - 0.5).
  const double sin_half_alpha =
      std::clamp(std::sqrt(0.25 + lambda2 / (2.0 * max_degree)) - 0.5, 0.0, 1.0);
  alpha_max_ = 2.0 * std::asin(sin_half_alpha);
}

void LagrangeDualRotationEstimator::RetrieveRotations(
    const Eigen::MatrixXd& Y,
    std::unordered_map<ViewId, Eigen::Vector3d>* global_rotations) {
  for (auto orientation : *global_rotations) {
    ViewId view_id = orientation.first;
    const int i = view_id_to_index_[view_id];
    // After fixing Equ.(10)
    Eigen::Matrix3d R = Y.block(0, 3 * i, 3, 3).transpose();
    if (R.determinant() < 0) R = -R;

    // CHECK_GE(R.determinant(), 0);
    // CHECK_NEAR(R.determinant(), 1, 1e-8);

    Eigen::Vector3d angle_axis;
    theia::RotationMatrixToAngleAxis(R.data(), angle_axis.data());
    // LOG(INFO) << angle_axis.norm();
    (*global_rotations)[view_id] = angle_axis;
  }
}

void LagrangeDualRotationEstimator::FillinRelativeGraph(
    const std::unordered_map<ViewIdPair, TwoViewInfo>& view_pairs,
    Eigen::SparseMatrix<double>& R,
    std::unordered_map<size_t, std::vector<size_t>>& adj_edges) {
  std::vector<Eigen::Triplet<double>> triplets;
  for (auto it = view_pairs.begin(); it != view_pairs.end(); ++it) {
    // ViewId i = it->first.first, j = it->first.second;
    const int i = view_id_to_index_[it->first.first];
    const int j = view_id_to_index_[it->first.second];
    // CHECK_LT(i, j);
    Eigen::Matrix3d R_ij;
    theia::AngleAxisToRotationMatrix(it->second.rotation_2.data(), R_ij.data());

    // After fixing Eq.(9)
    // R.block(3 * i, 3 * j, 3, 3) = R_ij.transpose();
    // R.block(3 * j, 3 * i, 3, 3) = R_ij;
    for (int l = 0; l < 3; l++) {
      for (int r = 0; r < 3; r++) {
        triplets.push_back(
            Eigen::Triplet<double>(dim_ * i + l, dim_ * j + r, R_ij(r, l)));
        triplets.push_back(
            Eigen::Triplet<double>(dim_ * j + l, dim_ * i + r, R_ij(l, r)));
      }
    }

    adj_edges[i].push_back(j);
    adj_edges[j].push_back(i);
  }
  R.setFromTriplets(triplets.begin(), triplets.end());
  R.makeCompressed();
}

std::unique_ptr<math::SDPSolver> LagrangeDualRotationEstimator::CreateSDPSolver(
    const int n, const int dim) {
  switch (options_.solver_type) {
    case math::RBR_BCM:
      return std::unique_ptr<math::SDPSolver>(
          new theia::math::RBRSDPSolver(n, dim, options_));
      break;
    case math::RANK_DEFICIENT_BCM:
      return std::unique_ptr<math::SDPSolver>(
          new theia::math::RankRestrictedSDPSolver(n, dim, options_));
      break;
    case math::RIEMANNIAN_STAIRCASE:
      return std::unique_ptr<theia::math::SDPSolver>(
          new theia::math::RiemannianStaircase(n, dim, options_));
      break;
    default:
      LOG(WARNING) << "Solve Type is not supported!";
      return nullptr;
      break;
  }
}

// Python wrapper, Requires an initial guess of the global_orientations
void LagrangeDualRotationEstimator::EstimateRotationsWrapper(
    const std::unordered_map<ViewIdPair, TwoViewInfo>& view_pairs,
    std::unordered_map<ViewId, Eigen::Vector3d>& global_orientations) {
  EstimateRotations(view_pairs, &global_orientations);
}

}  // namespace theia
