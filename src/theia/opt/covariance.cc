// Copyright (C) 2026, Steffen Urban
// All rights reserved.
//
// BSD-style license (see LICENSE).

#include "theia/opt/covariance.h"

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/OrderingMethods>
#include <Eigen/SVD>
#include <Eigen/SparseCholesky>
#include <Eigen/SparseCore>

#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace theia {
namespace opt {

Covariance::Covariance(const Options& options) : options_(options) {}

bool Covariance::Compute(
    const std::vector<std::pair<const double*, const double*>>&
        covariance_blocks,
    Problem* problem) {
  cov_blocks_.clear();
  block_tangent_size_.clear();
  if (problem == nullptr || covariance_blocks.empty()) return false;

  // Evaluate sparse Jacobian in tangent space for all variable blocks.
  Problem::EvaluateOptions eval_opts;
  eval_opts.apply_loss_function = options_.apply_loss_function;
  eval_opts.num_threads = std::max(1, options_.num_threads);

  // Build mapping from parameter block pointer -> tangent offset & size.
  std::unordered_map<const double*, int> ptr_to_offset;
  std::unordered_map<const double*, int> ptr_to_size;
  int total_cols = 0;
  for (const auto& pb : problem->parameter_blocks()) {
    if (pb->is_constant) continue;
    const int tsz = pb->TangentSize();
    if (tsz <= 0) continue;
    ptr_to_offset[pb->values] = total_cols;
    ptr_to_size[pb->values] = tsz;
    block_tangent_size_[pb->values] = tsz;
    total_cols += tsz;
  }

  // Verify all requested blocks exist and are variable.
  std::unordered_set<const double*> unique_rhs_blocks;
  for (const auto& pair : covariance_blocks) {
    if (!ptr_to_offset.count(pair.first) || !ptr_to_offset.count(pair.second)) {
      return false;
    }
    unique_rhs_blocks.insert(pair.second);
  }

  CRSMatrix jac_crs;
  if (!problem->Evaluate(eval_opts, nullptr, nullptr, nullptr, &jac_crs)) {
    return false;
  }
  if (jac_crs.num_cols != total_cols || total_cols == 0) return false;

  // Convert CRSMatrix to Eigen::SparseMatrix<double> J.
  std::vector<Eigen::Triplet<double>> triplets;
  triplets.reserve(jac_crs.values.size());
  for (int r = 0; r < jac_crs.num_rows; ++r) {
    for (int idx = jac_crs.rows[r]; idx < jac_crs.rows[r + 1]; ++idx) {
      triplets.emplace_back(r, jac_crs.cols[idx], jac_crs.values[idx]);
    }
  }
  Eigen::SparseMatrix<double> J(jac_crs.num_rows, total_cols);
  J.setFromTriplets(triplets.begin(), triplets.end());
  J.makeCompressed();

  // Compute normal matrix H = J^T J.
  Eigen::SparseMatrix<double> H = (J.transpose() * J).pruned();

  // Solve H * X = E_B for each unique requested column block B.
  std::unordered_map<const double*, Eigen::MatrixXd> solved_cols;

  bool sparse_ok = false;
  if (options_.algorithm_type != DENSE_SVD && total_cols > 150) {
    Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>, Eigen::Lower,
                          Eigen::AMDOrdering<int>>
        ldlt;
    ldlt.compute(H);
    if (ldlt.info() == Eigen::Success) {
      // Check if H is numerically non-singular; if rank-deficient add tiny
      // regularization or fall back to dense SVD for small problems.
      const Eigen::VectorXd D = ldlt.vectorD();
      const double max_d = D.cwiseAbs().maxCoeff();
      const double min_d = D.cwiseAbs().minCoeff();
      if (max_d > 0.0 && min_d > 1e-12 * max_d) {
        for (const double* b2 : unique_rhs_blocks) {
          const int off2 = ptr_to_offset[b2];
          const int sz2 = ptr_to_size[b2];
          Eigen::MatrixXd rhs = Eigen::MatrixXd::Zero(total_cols, sz2);
          for (int k = 0; k < sz2; ++k) rhs(off2 + k, k) = 1.0;
          Eigen::MatrixXd sol = ldlt.solve(rhs);
          if (!sol.allFinite()) {
            sparse_ok = false;
            break;
          }
          solved_cols[b2] = std::move(sol);
        }
        sparse_ok = (solved_cols.size() == unique_rhs_blocks.size());
      }
    }
  }

  if (!sparse_ok) {
    if (total_cols <= 1500) {
      // Dense pseudoinverse via JacobiSVD / SelfAdjointEigenSolver (handles
      // gauge freedom / rank-deficient Jacobians like Ceres DENSE_SVD).
      Eigen::MatrixXd H_dense(H);
      Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eig(H_dense);
      if (eig.info() != Eigen::Success) return false;
      const Eigen::VectorXd& evals = eig.eigenvalues();
      const Eigen::MatrixXd& evecs = eig.eigenvectors();
      const double max_ev = evals.maxCoeff();
      if (!(max_ev > 0.0)) return false;
      const double tol = 1e-10 * max_ev;
      Eigen::VectorXd inv_evals(total_cols);
      for (int i = 0; i < total_cols; ++i) {
        inv_evals[i] = (evals[i] > tol) ? (1.0 / evals[i]) : 0.0;
      }
      for (const double* b2 : unique_rhs_blocks) {
        const int off2 = ptr_to_offset[b2];
        const int sz2 = ptr_to_size[b2];
        Eigen::MatrixXd V_sub = evecs.middleRows(off2, sz2);  // sz2 x total
        Eigen::MatrixXd sol =
            evecs * inv_evals.asDiagonal() * V_sub.transpose();
        solved_cols[b2] = std::move(sol);
      }
    } else {
      // Large rank-deficient sparse fallback: regularized SimplicialLDLT.
      Eigen::SparseMatrix<double> H_reg = H;
      for (int i = 0; i < total_cols; ++i) H_reg.coeffRef(i, i) += 1e-9;
      Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>, Eigen::Lower,
                            Eigen::AMDOrdering<int>>
          ldlt;
      ldlt.compute(H_reg);
      if (ldlt.info() != Eigen::Success) return false;
      for (const double* b2 : unique_rhs_blocks) {
        const int off2 = ptr_to_offset[b2];
        const int sz2 = ptr_to_size[b2];
        Eigen::MatrixXd rhs = Eigen::MatrixXd::Zero(total_cols, sz2);
        for (int k = 0; k < sz2; ++k) rhs(off2 + k, k) = 1.0;
        solved_cols[b2] = ldlt.solve(rhs);
      }
    }
  }

  // Extract requested (b1, b2) sub-blocks in row-major order.
  for (const auto& pair : covariance_blocks) {
    const double* b1 = pair.first;
    const double* b2 = pair.second;
    const int off1 = ptr_to_offset[b1];
    const int sz1 = ptr_to_size[b1];
    const int sz2 = ptr_to_size[b2];
    const Eigen::MatrixXd& sol = solved_cols[b2];
    std::vector<double> buf(static_cast<size_t>(sz1) * sz2);
    for (int r = 0; r < sz1; ++r) {
      for (int c = 0; c < sz2; ++c) {
        buf[r * sz2 + c] = sol(off1 + r, c);
      }
    }
    cov_blocks_[BlockKey{b1, b2}] = std::move(buf);
  }
  return true;
}

bool Covariance::GetCovarianceBlockInTangentSpace(
    const double* parameter_block1,
    const double* parameter_block2,
    double* covariance_block) const {
  auto it = cov_blocks_.find(BlockKey{parameter_block1, parameter_block2});
  if (it != cov_blocks_.end()) {
    std::copy(it->second.begin(), it->second.end(), covariance_block);
    return true;
  }
  // Check transpose if (b2, b1) was computed.
  auto it_t = cov_blocks_.find(BlockKey{parameter_block2, parameter_block1});
  if (it_t != cov_blocks_.end()) {
    const int sz1 = block_tangent_size_.at(parameter_block1);
    const int sz2 = block_tangent_size_.at(parameter_block2);
    for (int r = 0; r < sz1; ++r) {
      for (int c = 0; c < sz2; ++c) {
        covariance_block[r * sz2 + c] = it_t->second[c * sz1 + r];
      }
    }
    return true;
  }
  return false;
}

bool Covariance::GetCovarianceMatrixInTangentSpace(
    const std::vector<const double*>& parameter_blocks,
    double* covariance_matrix) const {
  if (parameter_blocks.size() == 1) {
    return GetCovarianceBlockInTangentSpace(
        parameter_blocks[0], parameter_blocks[0], covariance_matrix);
  }
  int total = 0;
  std::vector<int> offsets;
  std::vector<int> sizes;
  offsets.reserve(parameter_blocks.size());
  sizes.reserve(parameter_blocks.size());
  for (const double* b : parameter_blocks) {
    auto it = block_tangent_size_.find(b);
    if (it == block_tangent_size_.end()) return false;
    offsets.push_back(total);
    sizes.push_back(it->second);
    total += it->second;
  }
  std::vector<double> tmp;
  for (size_t i = 0; i < parameter_blocks.size(); ++i) {
    for (size_t j = 0; j < parameter_blocks.size(); ++j) {
      tmp.resize(static_cast<size_t>(sizes[i]) * sizes[j]);
      if (!GetCovarianceBlockInTangentSpace(parameter_blocks[i],
                                            parameter_blocks[j], tmp.data())) {
        return false;
      }
      for (int r = 0; r < sizes[i]; ++r) {
        for (int c = 0; c < sizes[j]; ++c) {
          covariance_matrix[(offsets[i] + r) * total + (offsets[j] + c)] =
              tmp[r * sizes[j] + c];
        }
      }
    }
  }
  return true;
}

}  // namespace opt
}  // namespace theia
