// Copyright (C) 2015 The Regents of the University of California (Regents).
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
//
// Please contact the author of this library if you have any questions.
// Author: Chris Sweeney (cmsweeney@cs.ucsb.edu)

#include "theia/sfm/global_pose_estimation/robust_rotation_estimator.h"

#include <Eigen/Core>
#include <Eigen/SparseCholesky>
#include <Eigen/SparseCore>
#include <glog/logging.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <unordered_map>
#include <vector>

#include "theia/math/rotation.h"
#include "theia/math/rotation_utils.h"
#include "theia/sfm/types.h"
#include "theia/util/hash.h"
#include "theia/util/map_util.h"
#include "theia/util/stringprintf.h"

namespace theia {

namespace {

inline double ShrinkageScalar(const double v, const double kappa) {
  return std::max(0.0, v - kappa) - std::max(0.0, -v - kappa);
}

}  // namespace

bool RobustRotationEstimator::EstimateRotations(
    const std::unordered_map<ViewIdPair, TwoViewInfo>& view_pairs,
    std::unordered_map<ViewId, Eigen::Vector3d>* global_orientations) {
  for (const auto& view_pair : view_pairs) {
    AddRelativeRotationConstraint(view_pair.first, view_pair.second.rotation_2);
  }
  return EstimateRotations(global_orientations);
}

void RobustRotationEstimator::AddRelativeRotationConstraint(
    const ViewIdPair& view_id_pair, const Eigen::Vector3d& relative_rotation) {
  // Store the relative orientation constraint.
  relative_rotations_.emplace_back(view_id_pair, relative_rotation);
}

bool RobustRotationEstimator::EstimateRotations(
    std::unordered_map<ViewId, Eigen::Vector3d>* global_orientations) {
  CHECK_GT(relative_rotations_.size(), 0)
      << "Relative rotation constraints must be added to the robust rotation "
         "solver before estimating global rotations.";
  global_orientations_ = CHECK_NOTNULL(global_orientations);
  if (global_orientations_->empty()) {
    return true;
  }

  if (fixed_view_ids_.empty()) {
    // Hold one rotation constant to remove the gauge freedom.
    fixed_view_ids_.insert(std::begin(*global_orientations_)->first);
    nr_fixed_rotations_ = 1;
  }

  // Compute a mapping of view ids to indices in the linear system. Fixed
  // rotations receive negative indices and are not added to the linear system.
  view_id_to_index_.clear();
  view_id_to_index_.reserve(global_orientations_->size());

  int index = 0;
  int fix_index = -1;
  for (const auto& orientation : *global_orientations_) {
    if (fixed_view_ids_.find(orientation.first) == fixed_view_ids_.end()) {
      view_id_to_index_[orientation.first] = index;
      ++index;
    } else {
      view_id_to_index_[orientation.first] = fix_index;
      --fix_index;
    }
  }
  num_free_views_ = index;

  // If every view is fixed, there are no free variables to optimize.
  if (num_free_views_ == 0) {
    return true;
  }

  SetupLinearSystem();
  if (!is_pattern_analyzed_) {
    LOG(ERROR) << "Cholesky symbolic analysis failed.";
    return false;
  }

  if (!SolveL1Regression()) {
    LOG(ERROR) << "Could not solve the L1 regression step.";
    return false;
  }

  if (!SolveIRLS()) {
    LOG(ERROR) << "Could not solve the least squares error step.";
    return false;
  }

  return true;
}

// Set up the N x N scalar Laplacian and compact edge incidence structures.
void RobustRotationEstimator::SetupLinearSystem() {
  const int num_edges = static_cast<int>(relative_rotations_.size());
  const int num_all_views = static_cast<int>(global_orientations_->size());

  tangent_space_step_.resize(num_free_views_, 3);
  tangent_space_residual_.resize(num_edges, 3);
  view_rot_mats_.resize(num_all_views);

  // Build dense ViewId -> all_view_orientations_ index map (free views are
  // [0, num_free_views_ - 1], fixed views are [num_free_views_, V - 1]).
  all_view_orientations_.assign(num_all_views, nullptr);
  std::unordered_map<ViewId, int> view_id_to_all_index;
  view_id_to_all_index.reserve(num_all_views);
  int next_fixed_all_idx = num_free_views_;
  for (auto& orientation : *global_orientations_) {
    const int linear_idx = FindOrDie(view_id_to_index_, orientation.first);
    const int all_idx = (linear_idx >= 0) ? linear_idx : next_fixed_all_idx++;
    all_view_orientations_[all_idx] = &orientation.second;
    view_id_to_all_index[orientation.first] = all_idx;
  }

  edges_.clear();
  edges_.resize(num_edges);

  // Build upper-triangular unweighted scalar Laplacian L = A_scalar^T A_scalar.
  // Because each edge adds -I_3 at idx1 and +I_3 at idx2 with a single scalar
  // weight shared across all 3 coordinates, the 3N x 3N normal matrix is
  // L_w \otimes I_3.
  std::vector<Eigen::Triplet<double> > triplets;
  triplets.reserve(num_edges * 3);

  for (int k = 0; k < num_edges; ++k) {
    const auto& relative_rotation = relative_rotations_[k];
    const ViewId view1 = relative_rotation.first.first;
    const ViewId view2 = relative_rotation.first.second;

    EdgeInfo& e = edges_[k];
    e.idx1 = FindOrDie(view_id_to_index_, view1);
    e.idx2 = FindOrDie(view_id_to_index_, view2);
    e.all_idx1 = FindOrDie(view_id_to_all_index, view1);
    e.all_idx2 = FindOrDie(view_id_to_all_index, view2);
    AngleAxisToRotationMatrix(relative_rotation.second.data(),
                              e.rel_rot_mat.data());

    const bool free1 = (e.idx1 >= 0);
    const bool free2 = (e.idx2 >= 0);
    if (free1 && free2 && e.idx1 != e.idx2) {
      const int lo = std::min(e.idx1, e.idx2);
      const int hi = std::max(e.idx1, e.idx2);
      triplets.emplace_back(e.idx1, e.idx1, 1.0);
      triplets.emplace_back(e.idx2, e.idx2, 1.0);
      triplets.emplace_back(lo, hi, -1.0);
    } else if (free1 && !free2) {
      triplets.emplace_back(e.idx1, e.idx1, 1.0);
    } else if (!free1 && free2) {
      triplets.emplace_back(e.idx2, e.idx2, 1.0);
    }
  }

  laplacian_.resize(num_free_views_, num_free_views_);
  laplacian_.setFromTriplets(triplets.begin(), triplets.end());
  laplacian_.makeCompressed();

  // Precompute direct offsets into laplacian_.valuePtr() so IRLS updates run
  // in O(E) with zero sparse-matrix reallocations or multiplications.
  const int* outer_ptr = laplacian_.outerIndexPtr();
  const int* inner_ptr = laplacian_.innerIndexPtr();
  auto find_offset = [outer_ptr, inner_ptr](int row, int col) -> int {
    const int start = outer_ptr[col];
    const int end = outer_ptr[col + 1];
    const int* it = std::lower_bound(inner_ptr + start, inner_ptr + end, row);
    CHECK(it != inner_ptr + end && *it == row);
    return static_cast<int>(it - inner_ptr);
  };

  for (EdgeInfo& e : edges_) {
    const bool free1 = (e.idx1 >= 0);
    const bool free2 = (e.idx2 >= 0);
    if (free1 && free2 && e.idx1 != e.idx2) {
      const int lo = std::min(e.idx1, e.idx2);
      const int hi = std::max(e.idx1, e.idx2);
      e.diag1_offset = find_offset(e.idx1, e.idx1);
      e.diag2_offset = find_offset(e.idx2, e.idx2);
      e.offdiag_offset = find_offset(lo, hi);
    } else if (free1 && !free2) {
      e.diag1_offset = find_offset(e.idx1, e.idx1);
    } else if (!free1 && free2) {
      e.diag2_offset = find_offset(e.idx2, e.idx2);
    }
  }

  // Analyze the sparsity pattern of the N x N scalar Laplacian once; both
  // SolveL1Regression() and SolveIRLS() reuse this symbolic factorization.
  linear_solver_.analyzePattern(laplacian_);
  is_pattern_analyzed_ = (linear_solver_.info() == Eigen::Success);
}

bool RobustRotationEstimator::SolveL1Regression() {
  if (options_.max_num_l1_iterations <= 0) {
    return true;
  }

  // Factorize the unweighted N x N scalar Laplacian L = A_scalar^T A_scalar
  // once for all ADMM iterations.
  linear_solver_.factorize(laplacian_);
  if (linear_solver_.info() != Eigen::Success) {
    LOG(ERROR) << "Cholesky decomposition failed in L1 regression.";
    return false;
  }

  const int num_edges = static_cast<int>(edges_.size());
  // ADMM parameters matching L1Solver<Eigen::SparseMatrix<double>>::Options.
  constexpr double kRho = 1.0;
  constexpr double kKappa = 1.0 / kRho;
  constexpr double kAbsoluteTolerance = 1e-4;
  constexpr double kRelativeTolerance = 1e-2;

  const double primal_abs_tolerance_eps =
      std::sqrt(3.0 * num_edges) * kAbsoluteTolerance;
  const double dual_abs_tolerance_eps =
      std::sqrt(3.0 * num_free_views_) * kAbsoluteTolerance;

  Eigen::Matrix<double, Eigen::Dynamic, 3> z(num_edges, 3);
  Eigen::Matrix<double, Eigen::Dynamic, 3> u(num_edges, 3);
  Eigen::Matrix<double, Eigen::Dynamic, 3> at_rhs_z_u(num_free_views_, 3);
  Eigen::Matrix<double, Eigen::Dynamic, 3> at_dz(num_free_views_, 3);
  Eigen::Matrix<double, Eigen::Dynamic, 3> at_u(num_free_views_, 3);

  tangent_space_step_.setZero();
  ComputeResiduals();

  const std::string row_format =
      "  % 4d     % 4.4e     % 4.4e     % 4.4e     % 4.4e";
  int max_admm_iterations = 5;

  for (int outer_iter = 0; outer_iter < options_.max_num_l1_iterations;
       ++outer_iter) {
    z.setZero();
    u.setZero();
    at_rhs_z_u.setZero();

    double rhs_norm_sq = 0.0;
    for (int k = 0; k < num_edges; ++k) {
      const double r0 = tangent_space_residual_(k, 0);
      const double r1 = tangent_space_residual_(k, 1);
      const double r2 = tangent_space_residual_(k, 2);
      rhs_norm_sq += r0 * r0 + r1 * r1 + r2 * r2;

      const EdgeInfo& e = edges_[k];
      if (e.diag1_offset >= 0) {
        const int u_idx = e.idx1;
        at_rhs_z_u(u_idx, 0) -= r0;
        at_rhs_z_u(u_idx, 1) -= r1;
        at_rhs_z_u(u_idx, 2) -= r2;
      }
      if (e.diag2_offset >= 0) {
        const int v_idx = e.idx2;
        at_rhs_z_u(v_idx, 0) += r0;
        at_rhs_z_u(v_idx, 1) += r1;
        at_rhs_z_u(v_idx, 2) += r2;
      }
    }
    const double rhs_norm = std::sqrt(rhs_norm_sq);

    VLOG(2) << "Iteration   R norm          S norm          Primal eps      "
               "Dual eps";

    for (int admm_iter = 0; admm_iter < max_admm_iterations; ++admm_iter) {
      // Solve L * X = A_scalar^T * (R + Z - U) for all 3 coordinates at once.
      tangent_space_step_.noalias() = linear_solver_.solve(at_rhs_z_u);
      if (linear_solver_.info() != Eigen::Success) {
        LOG(ERROR) << "L1 Minimization failed. Could not solve the sparse "
                      "linear system with Cholesky Decomposition";
        return false;
      }

      at_dz.setZero();
      at_u.setZero();
      at_rhs_z_u.setZero();

      double r_norm_sq = 0.0;
      double ax_norm_sq = 0.0;
      double z_norm_sq = 0.0;

      // Fused pass: compute A_scalar * X, apply shrinkage to Z, update U,
      // accumulate convergence norms, and form A_scalar^T * (R + Z - U) for
      // the next ADMM iteration.
      for (int k = 0; k < num_edges; ++k) {
        const EdgeInfo& e = edges_[k];
        const bool has_u = (e.diag1_offset >= 0);
        const bool has_v = (e.diag2_offset >= 0);

        double ax0 = 0.0;
        double ax1 = 0.0;
        double ax2 = 0.0;
        if (has_u) {
          const int u_idx = e.idx1;
          ax0 -= tangent_space_step_(u_idx, 0);
          ax1 -= tangent_space_step_(u_idx, 1);
          ax2 -= tangent_space_step_(u_idx, 2);
        }
        if (has_v) {
          const int v_idx = e.idx2;
          ax0 += tangent_space_step_(v_idx, 0);
          ax1 += tangent_space_step_(v_idx, 1);
          ax2 += tangent_space_step_(v_idx, 2);
        }

        const double r0 = tangent_space_residual_(k, 0);
        const double r1 = tangent_space_residual_(k, 1);
        const double r2 = tangent_space_residual_(k, 2);

        const double z_old0 = z(k, 0);
        const double z_old1 = z(k, 1);
        const double z_old2 = z(k, 2);

        const double u_old0 = u(k, 0);
        const double u_old1 = u(k, 1);
        const double u_old2 = u(k, 2);

        const double z_new0 = ShrinkageScalar(ax0 - r0 + u_old0, kKappa);
        const double z_new1 = ShrinkageScalar(ax1 - r1 + u_old1, kKappa);
        const double z_new2 = ShrinkageScalar(ax2 - r2 + u_old2, kKappa);

        z(k, 0) = z_new0;
        z(k, 1) = z_new1;
        z(k, 2) = z_new2;

        const double diff0 = ax0 - z_new0 - r0;
        const double diff1 = ax1 - z_new1 - r1;
        const double diff2 = ax2 - z_new2 - r2;

        const double u_new0 = u_old0 + diff0;
        const double u_new1 = u_old1 + diff1;
        const double u_new2 = u_old2 + diff2;

        u(k, 0) = u_new0;
        u(k, 1) = u_new1;
        u(k, 2) = u_new2;

        r_norm_sq += diff0 * diff0 + diff1 * diff1 + diff2 * diff2;
        ax_norm_sq += ax0 * ax0 + ax1 * ax1 + ax2 * ax2;
        z_norm_sq += z_new0 * z_new0 + z_new1 * z_new1 + z_new2 * z_new2;

        if (has_u || has_v) {
          const double dz0 = z_new0 - z_old0;
          const double dz1 = z_new1 - z_old1;
          const double dz2 = z_new2 - z_old2;

          const double rhs_z_u0 = r0 + z_new0 - u_new0;
          const double rhs_z_u1 = r1 + z_new1 - u_new1;
          const double rhs_z_u2 = r2 + z_new2 - u_new2;

          if (has_u) {
            const int u_idx = e.idx1;
            at_dz(u_idx, 0) -= dz0;
            at_dz(u_idx, 1) -= dz1;
            at_dz(u_idx, 2) -= dz2;
            at_u(u_idx, 0) -= u_new0;
            at_u(u_idx, 1) -= u_new1;
            at_u(u_idx, 2) -= u_new2;
            at_rhs_z_u(u_idx, 0) -= rhs_z_u0;
            at_rhs_z_u(u_idx, 1) -= rhs_z_u1;
            at_rhs_z_u(u_idx, 2) -= rhs_z_u2;
          }
          if (has_v) {
            const int v_idx = e.idx2;
            at_dz(v_idx, 0) += dz0;
            at_dz(v_idx, 1) += dz1;
            at_dz(v_idx, 2) += dz2;
            at_u(v_idx, 0) += u_new0;
            at_u(v_idx, 1) += u_new1;
            at_u(v_idx, 2) += u_new2;
            at_rhs_z_u(v_idx, 0) += rhs_z_u0;
            at_rhs_z_u(v_idx, 1) += rhs_z_u1;
            at_rhs_z_u(v_idx, 2) += rhs_z_u2;
          }
        }
      }

      const double r_norm = std::sqrt(r_norm_sq);
      const double s_norm = kRho * at_dz.norm();
      const double max_norm = std::max(
          std::max(std::sqrt(ax_norm_sq), std::sqrt(z_norm_sq)), rhs_norm);
      const double primal_eps =
          primal_abs_tolerance_eps + kRelativeTolerance * max_norm;
      const double dual_eps =
          dual_abs_tolerance_eps + kRelativeTolerance * kRho * at_u.norm();

      VLOG(2) << StringPrintf(
          row_format.c_str(), admm_iter, r_norm, s_norm, primal_eps, dual_eps);
      if (r_norm < primal_eps && s_norm < dual_eps) {
        break;
      }
    }

    UpdateGlobalRotations();
    ComputeResiduals();

    const double avg_step_size = ComputeAverageStepSize();
    if (avg_step_size <= options_.l1_step_convergence_threshold) {
      break;
    }
    max_admm_iterations *= 2;
  }
  return true;
}

bool RobustRotationEstimator::SolveIRLS() {
  if (options_.max_num_irls_iterations <= 0) {
    return true;
  }

  const int num_edges = static_cast<int>(edges_.size());
  const double sigma = options_.irls_loss_parameter_sigma;
  const double sigma_sq = sigma * sigma;

  VLOG(2) << "Iteration   SqError         Delta";
  const std::string row_format = "  % 4d     % 4.4e     % 4.4e";

  ComputeResiduals();

  double* const laplacian_vals = laplacian_.valuePtr();
  const Eigen::Index num_nonzeros = laplacian_.nonZeros();
  Eigen::Matrix<double, Eigen::Dynamic, 3> rhs(num_free_views_, 3);

  for (int i = 0; i < options_.max_num_irls_iterations; ++i) {
    // Update the upper-triangular N x N weighted Laplacian L_w and the N x 3
    // RHS B = A_scalar^T W R directly in O(E).
    std::fill(laplacian_vals, laplacian_vals + num_nonzeros, 0.0);
    rhs.setZero();

    for (int k = 0; k < num_edges; ++k) {
      const double r0 = tangent_space_residual_(k, 0);
      const double r1 = tangent_space_residual_(k, 1);
      const double r2 = tangent_space_residual_(k, 2);
      const double e_sq = r0 * r0 + r1 * r1 + r2 * r2;
      const double tmp = e_sq + sigma_sq;
      const double w = sigma / (tmp * tmp);

      const EdgeInfo& e = edges_[k];
      if (e.diag1_offset >= 0) {
        laplacian_vals[e.diag1_offset] += w;
        const int u_idx = e.idx1;
        rhs(u_idx, 0) -= w * r0;
        rhs(u_idx, 1) -= w * r1;
        rhs(u_idx, 2) -= w * r2;
      }
      if (e.diag2_offset >= 0) {
        laplacian_vals[e.diag2_offset] += w;
        const int v_idx = e.idx2;
        rhs(v_idx, 0) += w * r0;
        rhs(v_idx, 1) += w * r1;
        rhs(v_idx, 2) += w * r2;
      }
      if (e.offdiag_offset >= 0) {
        laplacian_vals[e.offdiag_offset] -= w;
      }
    }

    // Factorize the N x N weighted scalar Laplacian (reusing symbolic analysis).
    linear_solver_.factorize(laplacian_);
    if (linear_solver_.info() != Eigen::Success) {
      LOG(ERROR) << "Failed to factorize the least squares system.";
      return false;
    }

    // Solve L_w * X = B for all 3 coordinates at once.
    tangent_space_step_.noalias() = linear_solver_.solve(rhs);
    if (linear_solver_.info() != Eigen::Success) {
      LOG(ERROR) << "Failed to solve the least squares system.";
      return false;
    }

    UpdateGlobalRotations();
    ComputeResiduals();
    const double avg_step_size = ComputeAverageStepSize();

    VLOG(2) << StringPrintf(row_format.c_str(),
                            i,
                            tangent_space_residual_.squaredNorm(),
                            avg_step_size);

    if (avg_step_size < options_.irls_step_convergence_threshold) {
      VLOG(1) << "IRLS Converged in " << i + 1 << " iterations.";
      break;
    }
  }
  return true;
}

// Update the global orientations using the current value in the
// rotation_change.
void RobustRotationEstimator::UpdateGlobalRotations() {
  for (int i = 0; i < num_free_views_; ++i) {
    const Eigen::Vector3d rotation_change(tangent_space_step_(i, 0),
                                          tangent_space_step_(i, 1),
                                          tangent_space_step_(i, 2));
    *all_view_orientations_[i] =
        MultiplyRotations(*all_view_orientations_[i], rotation_change);
  }
}

// Computes the relative rotation error based on the current global
// orientation estimates.
void RobustRotationEstimator::ComputeResiduals() {
  const int num_views = static_cast<int>(all_view_orientations_.size());
  for (int i = 0; i < num_views; ++i) {
    AngleAxisToRotationMatrix(all_view_orientations_[i]->data(),
                              view_rot_mats_[i].data());
  }

  const int num_edges = static_cast<int>(edges_.size());
  for (int k = 0; k < num_edges; ++k) {
    const EdgeInfo& e = edges_[k];
    // Compute the relative rotation error as:
    //   R_err = R2^t * R_12 * R1.
    const Eigen::Matrix3d r_err =
        view_rot_mats_[e.all_idx2].transpose() *
        (e.rel_rot_mat * view_rot_mats_[e.all_idx1]);
    Eigen::Vector3d residual_aa;
    RotationMatrixToAngleAxis(r_err.data(), residual_aa.data());
    tangent_space_residual_(k, 0) = residual_aa[0];
    tangent_space_residual_(k, 1) = residual_aa[1];
    tangent_space_residual_(k, 2) = residual_aa[2];
  }
}

double RobustRotationEstimator::ComputeAverageStepSize() {
  // Compute the average step size of the update in tangent_space_step_.
  if (num_free_views_ == 0) {
    return 0.0;
  }
  double delta_v = 0.0;
  for (int k = 0; k < num_free_views_; ++k) {
    const double s0 = tangent_space_step_(k, 0);
    const double s1 = tangent_space_step_(k, 1);
    const double s2 = tangent_space_step_(k, 2);
    delta_v += std::sqrt(s0 * s0 + s1 * s1 + s2 * s2);
  }
  return delta_v / num_free_views_;
}

std::unordered_map<ViewId, Eigen::Vector3d>
RobustRotationEstimator::EstimateRotationsWrapper(
    const std::unordered_map<ViewIdPair, TwoViewInfo>& view_pairs,
    std::unordered_map<ViewId, Eigen::Vector3d>& init_global_orientations) {
  EstimateRotations(view_pairs, &init_global_orientations);
  return init_global_orientations;
}

void RobustRotationEstimator::SetFixedGlobalRotations(
    const std::set<ViewId>& fixed_views) {
  fixed_view_ids_ = fixed_views;
  nr_fixed_rotations_ = fixed_view_ids_.size();
}

}  // namespace theia
