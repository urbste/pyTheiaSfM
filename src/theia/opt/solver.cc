// Copyright (C) 2026, Steffen Urban
// All rights reserved.
//
// BSD-style license (see LICENSE).

#include "theia/opt/solver.h"

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/OrderingMethods>
#include <Eigen/SparseCholesky>
#include <Eigen/SparseCore>
#include <glog/logging.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <sstream>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

namespace theia {
namespace opt {

namespace {

using Clock = std::chrono::steady_clock;

inline double ElapsedSeconds(Clock::time_point start) {
  return std::chrono::duration<double>(Clock::now() - start).count();
}

template <typename Fn>
void ParallelForRange(int n, int num_threads, Fn&& fn) {
  if (n <= 0) return;
  const int threads = std::max(1, std::min(num_threads, n));
  if (threads == 1) {
    fn(0, 0, n);
    return;
  }
  std::vector<std::thread> workers;
  workers.reserve(threads - 1);
  for (int t = 1; t < threads; ++t) {
    const int begin = static_cast<int>((static_cast<int64_t>(n) * t) / threads);
    const int end =
        static_cast<int>((static_cast<int64_t>(n) * (t + 1)) / threads);
    workers.emplace_back([t, begin, end, &fn]() { fn(t, begin, end); });
  }
  const int end0 = static_cast<int>(static_cast<int64_t>(n) / threads);
  fn(0, 0, end0);
  for (auto& w : workers) w.join();
}

// Fast 3x3 symmetric positive definite inverse (returns false if singular).
inline bool InvertSym3x3(const double* A, double* Ainv) {
  const double a00 = A[0], a01 = A[1], a02 = A[2];
  const double a11 = A[4], a12 = A[5];
  const double a22 = A[8];
  const double c00 = a11 * a22 - a12 * a12;
  const double c01 = a02 * a12 - a01 * a22;
  const double c02 = a01 * a12 - a02 * a11;
  const double det = a00 * c00 + a01 * c01 + a02 * c02;
  // Positive leading minors: a test independent of the scale of the block.
  if (!(a00 > 0.0 && a00 * a11 - a01 * a01 > 0.0 &&
        det > std::numeric_limits<double>::min()) ||
      !std::isfinite(det)) {
    return false;
  }
  const double inv_det = 1.0 / det;
  Ainv[0] = c00 * inv_det;
  Ainv[1] = c01 * inv_det;
  Ainv[2] = c02 * inv_det;
  Ainv[3] = c01 * inv_det;
  Ainv[4] = (a00 * a22 - a02 * a02) * inv_det;
  Ainv[5] = (a01 * a02 - a00 * a12) * inv_det;
  Ainv[6] = c02 * inv_det;
  Ainv[7] = Ainv[5];
  Ainv[8] = (a00 * a11 - a01 * a01) * inv_det;
  return true;
}

inline bool InvertSymSmall(const Eigen::MatrixXd& A, Eigen::MatrixXd* Ainv) {
  const int d = static_cast<int>(A.rows());
  if (d == 1) {
    if (!(A(0, 0) > std::numeric_limits<double>::min()) ||
        !std::isfinite(A(0, 0))) {
      return false;
    }
    Ainv->resize(1, 1);
    (*Ainv)(0, 0) = 1.0 / A(0, 0);
    return true;
  }
  if (d == 3) {
    Ainv->resize(3, 3);
    // Eigen MatrixXd is column-major, symmetric so row-major == col-major.
    return InvertSym3x3(A.data(), Ainv->data());
  }
  Eigen::LLT<Eigen::MatrixXd> llt(A);
  if (llt.info() != Eigen::Success) return false;
  *Ainv = llt.solve(Eigen::MatrixXd::Identity(d, d));
  return Ainv->allFinite();
}

// Compute IRLS robust loss weights:
//   cost += 0.5 * rho[0]
//   g_i  += rho[1] * J_i^T r       (exact gradient of 0.5 * rho(||r||^2))
//   J_corr = sqrt(rho[1]) * J      (guaranteed full-rank PSD Gauss-Newton H)
// Using IRLS avoids rank-collapse along the residual direction when
// 1 + 2*s*rho''/rho' <= 0 (e.g., Huber / Cauchy outliers on 1D/2D residuals).
struct RobustLossWeights {
  double cost = 0.0;
  double rho1 = 1.0;
  double sqrt_rho1 = 1.0;
  double alpha_over_s = 0.0;
  bool zero_weight = false;
};

inline RobustLossWeights ComputeLossWeights(const LossFunction* loss,
                                            double sq_norm) {
  RobustLossWeights w;
  if (loss == nullptr) {
    w.cost = 0.5 * sq_norm;
    w.rho1 = 1.0;
    w.sqrt_rho1 = 1.0;
    w.alpha_over_s = 0.0;
    return w;
  }
  double rho[3] = {sq_norm, 1.0, 0.0};
  loss->Evaluate(sq_norm, rho);
  w.cost = 0.5 * rho[0];
  w.rho1 = rho[1];
  if (!(rho[1] > 0.0) || !std::isfinite(rho[1])) {
    w.zero_weight = true;
    w.rho1 = 0.0;
    w.sqrt_rho1 = 0.0;
    return w;
  }
  w.sqrt_rho1 = std::sqrt(rho[1]);
  w.alpha_over_s = 0.0;
  return w;
}

struct ActiveBlock {
  ParameterBlockInfo* info = nullptr;
  int ambient_size = 0;
  int tangent_size = 0;
  int offset = 0;  // offset in full tangent vector (or E/F subvector)
  bool is_e = false;
  int sub_index = -1;   // index within E or F
  int sub_offset = 0;   // tangent offset within E or F
};

// Reusable per-thread scratch space for evaluating a residual block.
struct EvalScratch {
  std::vector<const double*> param_ptrs;
  std::vector<double*> jac_ptrs;
  std::vector<double> residuals;
  std::vector<std::vector<double>> jac_ambient;
  std::vector<Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic,
                            Eigen::RowMajor>>
      jac_tangent;
  std::vector<double> plus_jac;
  std::vector<double> r_dot_j;
};

// Evaluate one residual block, projecting active block Jacobians into tangent
// space and applying Triggs robust weighting.
// Outputs:
//   - cost contribution (*out_cost)
//   - scratch.residuals (raw residuals)
//   - scratch.jac_tangent[k] (raw tangent Jacobian, nres x t_dim)
//   - Also stores Triggs-corrected tangent Jacobian in jac_corr[k] if needed,
//     or returns RobustLossWeights so caller computes:
//       g_k += w.rho1 * J_k^T * r
//       J_corr_k = w.sqrt_rho1 * (J_k - w.alpha_over_s * r * (r^T J_k))
//       H_ab += J_corr_a^T * J_corr_b
inline bool EvalResidualBlockTangent(
    const ResidualBlockInfo& rb,
    const std::vector<int>& rb_active_idx,  // -1 if constant
    const std::vector<ActiveBlock>& active_blocks,
    bool compute_jacobians,
    bool apply_loss,
    EvalScratch& sc,
    double* out_cost,
    RobustLossWeights* out_w,
    std::vector<Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic,
                              Eigen::RowMajor>>* out_j_corr) {
  const CostFunction* cf = rb.cost_function;
  const int nres = cf->num_residuals();
  const int nblk = static_cast<int>(rb.parameter_blocks.size());
  const auto& psizes = cf->parameter_block_sizes();

  sc.param_ptrs.resize(nblk);
  for (int k = 0; k < nblk; ++k) sc.param_ptrs[k] = rb.parameter_blocks[k];
  sc.residuals.resize(nres);

  if (!compute_jacobians) {
    if (!cf->Evaluate(sc.param_ptrs.data(), sc.residuals.data(), nullptr)) {
      return false;
    }
    double sq_norm = 0.0;
    for (int i = 0; i < nres; ++i) {
      if (!std::isfinite(sc.residuals[i])) return false;
      sq_norm += sc.residuals[i] * sc.residuals[i];
    }
    const RobustLossWeights w =
        ComputeLossWeights(apply_loss ? rb.loss_function : nullptr, sq_norm);
    *out_cost = w.cost;
    if (out_w) *out_w = w;
    return std::isfinite(w.cost);
  }

  sc.jac_ptrs.resize(nblk);
  if (static_cast<int>(sc.jac_ambient.size()) < nblk) {
    sc.jac_ambient.resize(nblk);
  }
  bool any_active = false;
  for (int k = 0; k < nblk; ++k) {
    if (rb_active_idx[k] >= 0) {
      sc.jac_ambient[k].resize(static_cast<size_t>(nres) * psizes[k]);
      sc.jac_ptrs[k] = sc.jac_ambient[k].data();
      any_active = true;
    } else {
      sc.jac_ptrs[k] = nullptr;
    }
  }

  if (!cf->Evaluate(sc.param_ptrs.data(), sc.residuals.data(),
                    any_active ? sc.jac_ptrs.data() : nullptr)) {
    return false;
  }

  double sq_norm = 0.0;
  for (int i = 0; i < nres; ++i) {
    if (!std::isfinite(sc.residuals[i])) return false;
    sq_norm += sc.residuals[i] * sc.residuals[i];
  }
  const RobustLossWeights w =
      ComputeLossWeights(apply_loss ? rb.loss_function : nullptr, sq_norm);
  *out_cost = w.cost;
  if (out_w) *out_w = w;
  if (!std::isfinite(w.cost)) return false;

  if (static_cast<int>(sc.jac_tangent.size()) < nblk) {
    sc.jac_tangent.resize(nblk);
  }
  if (out_j_corr && static_cast<int>(out_j_corr->size()) < nblk) {
    out_j_corr->resize(nblk);
  }

  Eigen::Map<const Eigen::VectorXd> r_vec(sc.residuals.data(), nres);

  for (int k = 0; k < nblk; ++k) {
    const int aid = rb_active_idx[k];
    if (aid < 0) continue;
    const ActiveBlock& ab = active_blocks[aid];
    const int a_dim = ab.ambient_size;
    const int t_dim = ab.tangent_size;
    Eigen::Map<const Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic,
                                   Eigen::RowMajor>>
        J_amb(sc.jac_ambient[k].data(), nres, a_dim);
    if (!J_amb.allFinite()) return false;

    if (ab.info->manifold != nullptr) {
      sc.plus_jac.resize(static_cast<size_t>(a_dim) * t_dim);
      if (!ab.info->manifold->PlusJacobian(ab.info->values,
                                           sc.plus_jac.data())) {
        return false;
      }
      Eigen::Map<const Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic,
                                     Eigen::RowMajor>>
          P_jac(sc.plus_jac.data(), a_dim, t_dim);
      sc.jac_tangent[k].noalias() = J_amb * P_jac;
    } else {
      sc.jac_tangent[k] = J_amb;
    }

    if (out_j_corr != nullptr) {
      if (w.zero_weight) {
        (*out_j_corr)[k].setZero(nres, t_dim);
      } else if (w.alpha_over_s > 0.0) {
        // J_corr = sqrt_rho1 * (J - alpha_over_s * r * (r^T * J))
        Eigen::RowVectorXd rtJ = r_vec.transpose() * sc.jac_tangent[k];
        (*out_j_corr)[k] =
            w.sqrt_rho1 *
            (sc.jac_tangent[k] - (w.alpha_over_s * r_vec) * rtJ);
      } else if (w.sqrt_rho1 != 1.0) {
        (*out_j_corr)[k] = w.sqrt_rho1 * sc.jac_tangent[k];
      } else {
        (*out_j_corr)[k] = sc.jac_tangent[k];
      }
    }
  }
  return true;
}

// Helper for sorting & merging sparse lower-triangular triplets into CSC.
void BuildLowerSparseFromTriplets(
    int dim,
    std::vector<Eigen::Triplet<double>>& triplets,
    Eigen::SparseMatrix<double>* mat) {
  mat->resize(dim, dim);
  mat->setFromTriplets(triplets.begin(), triplets.end());
  mat->makeCompressed();
}

// Preconditioned Conjugate Gradient for (H + lambda*D) x = -g using sparse H.
bool SolveSparseCGNR(const Eigen::SparseMatrix<double>& H_lower,
                     const Eigen::VectorXd& diag_damped,
                     const Eigen::VectorXd& rhs,
                     int max_iters,
                     double tol,
                     Eigen::VectorXd* x) {
  const int n = static_cast<int>(rhs.size());
  x->setZero(n);
  Eigen::VectorXd r = rhs;
  Eigen::VectorXd inv_diag = diag_damped.cwiseInverse();
  Eigen::VectorXd z = inv_diag.cwiseProduct(r);
  Eigen::VectorXd p = z;
  double rz = r.dot(z);
  const double rhs_norm = rhs.norm();
  if (rhs_norm == 0.0) return true;
  const double stop_norm = std::max(1e-14, tol * rhs_norm);

  Eigen::VectorXd Ap(n);
  for (int iter = 0; iter < max_iters; ++iter) {
    // Symmetric matvec from lower-triangular H_lower + extra diagonal shift
    // (assuming H_lower already has diag_damped on its diagonal).
    Ap = H_lower.selfadjointView<Eigen::Lower>() * p;
    const double pAp = p.dot(Ap);
    if (!(pAp > 0.0) || !std::isfinite(pAp)) break;
    const double alpha = rz / pAp;
    *x += alpha * p;
    r -= alpha * Ap;
    if (r.norm() <= stop_norm) break;
    z = inv_diag.cwiseProduct(r);
    const double rz_new = r.dot(z);
    if (rz == 0.0) break;
    const double beta = rz_new / rz;
    p = z + beta * p;
    rz = rz_new;
  }
  return x->allFinite();
}

}  // namespace

// ============================================================================
// Problem::Evaluate implementation
// ============================================================================
bool Problem::Evaluate(const EvaluateOptions& evaluate_options,
                       double* cost,
                       std::vector<double>* residuals,
                       std::vector<double>* gradient,
                       CRSMatrix* jacobian) const {
  // Determine parameter blocks to include.
  std::vector<ActiveBlock> active_blocks;
  std::unordered_map<const double*, int> ptr_to_active;
  int total_tangent = 0;

  auto register_param = [&](ParameterBlockInfo* info) {
    if (info == nullptr || info->is_constant) return;
    if (ptr_to_active.count(info->values)) return;
    ActiveBlock ab;
    ab.info = info;
    ab.ambient_size = info->AmbientSize();
    ab.tangent_size = info->TangentSize();
    ab.offset = total_tangent;
    if (ab.tangent_size <= 0) return;
    ptr_to_active[info->values] = static_cast<int>(active_blocks.size());
    active_blocks.push_back(ab);
    total_tangent += ab.tangent_size;
  };

  if (!evaluate_options.parameter_blocks.empty()) {
    for (double* ptr : evaluate_options.parameter_blocks) {
      auto it = param_map_.find(ptr);
      if (it != param_map_.end()) register_param(it->second);
    }
  } else {
    for (const auto& pb : param_blocks_) register_param(pb.get());
  }

  // Determine residual blocks to evaluate.
  std::vector<const ResidualBlockInfo*> eval_rbs;
  if (!evaluate_options.residual_blocks.empty()) {
    eval_rbs.reserve(evaluate_options.residual_blocks.size());
    for (ResidualBlockId id : evaluate_options.residual_blocks) {
      if (id != nullptr && id->active) eval_rbs.push_back(id);
    }
  } else {
    eval_rbs.reserve(active_residual_blocks_);
    for (const auto& rb : residual_blocks_) {
      if (rb->active) eval_rbs.push_back(rb.get());
    }
  }

  int total_residuals = 0;
  for (const auto* rb : eval_rbs) {
    total_residuals += rb->cost_function->num_residuals();
  }

  if (residuals) residuals->assign(total_residuals, 0.0);
  if (gradient) gradient->assign(total_tangent, 0.0);
  if (jacobian) {
    jacobian->num_rows = total_residuals;
    jacobian->num_cols = total_tangent;
    jacobian->rows.clear();
    jacobian->rows.reserve(total_residuals + 1);
    jacobian->rows.push_back(0);
    jacobian->cols.clear();
    jacobian->values.clear();
  }

  const bool need_jac = (gradient != nullptr || jacobian != nullptr);
  double total_cost = 0.0;
  EvalScratch sc;
  std::vector<int> rb_active_idx;
  int row_offset = 0;

  for (const ResidualBlockInfo* rb : eval_rbs) {
    const int nblk = static_cast<int>(rb->parameter_blocks.size());
    const int nres = rb->cost_function->num_residuals();
    rb_active_idx.resize(nblk);
    for (int k = 0; k < nblk; ++k) {
      auto it = ptr_to_active.find(rb->parameter_blocks[k]);
      rb_active_idx[k] = (it == ptr_to_active.end()) ? -1 : it->second;
    }

    double rb_cost = 0.0;
    RobustLossWeights w;
    if (!EvalResidualBlockTangent(*rb, rb_active_idx, active_blocks, need_jac,
                                  evaluate_options.apply_loss_function, sc,
                                  &rb_cost, &w, nullptr)) {
      return false;
    }
    total_cost += rb_cost;

    if (residuals) {
      const double scale =
          evaluate_options.apply_loss_function ? w.sqrt_rho1 : 1.0;
      for (int i = 0; i < nres; ++i) {
        (*residuals)[row_offset + i] = scale * sc.residuals[i];
      }
    }

    if (gradient) {
      Eigen::Map<const Eigen::VectorXd> r_vec(sc.residuals.data(), nres);
      for (int k = 0; k < nblk; ++k) {
        const int aid = rb_active_idx[k];
        if (aid < 0) continue;
        const ActiveBlock& ab = active_blocks[aid];
        Eigen::VectorXd g_k = w.rho1 * (sc.jac_tangent[k].transpose() * r_vec);
        for (int j = 0; j < ab.tangent_size; ++j) {
          (*gradient)[ab.offset + j] += g_k[j];
        }
      }
    }

    if (jacobian) {
      // Collect active blocks sorted by column offset so CRS cols are sorted.
      std::vector<std::pair<int, int>> active_k;
      active_k.reserve(nblk);
      for (int k = 0; k < nblk; ++k) {
        if (rb_active_idx[k] >= 0) {
          active_k.emplace_back(active_blocks[rb_active_idx[k]].offset, k);
        }
      }
      std::sort(active_k.begin(), active_k.end());

      const double scale =
          evaluate_options.apply_loss_function ? w.sqrt_rho1 : 1.0;
      for (int r = 0; r < nres; ++r) {
        for (const auto& [col_off, k] : active_k) {
          const int aid = rb_active_idx[k];
          const int t_dim = active_blocks[aid].tangent_size;
          for (int c = 0; c < t_dim; ++c) {
            jacobian->cols.push_back(col_off + c);
            jacobian->values.push_back(scale * sc.jac_tangent[k](r, c));
          }
        }
        jacobian->rows.push_back(static_cast<int>(jacobian->cols.size()));
      }
    }

    row_offset += nres;
  }

  if (cost) *cost = total_cost;
  return true;
}

// ============================================================================
// Solver::Summary reports
// ============================================================================
std::string Solver::Summary::BriefReport() const {
  std::ostringstream oss;
  oss << "TheiaOpt Solver Report: Iterations: " << iterations.size()
      << ", Initial cost: " << std::scientific << std::setprecision(6)
      << initial_cost << ", Final cost: " << final_cost << ", Termination: ";
  switch (termination_type) {
    case CONVERGENCE:
      oss << "CONVERGENCE";
      break;
    case NO_CONVERGENCE:
      oss << "NO_CONVERGENCE";
      break;
    case USER_SUCCESS:
      oss << "USER_SUCCESS";
      break;
    case USER_FAILURE:
      oss << "USER_FAILURE";
      break;
    case FAILURE:
    default:
      oss << "FAILURE";
      break;
  }
  oss << " (" << std::fixed << std::setprecision(4) << total_time_in_seconds
      << " s)";
  if (!message.empty()) oss << " [" << message << "]";
  return oss.str();
}

std::string Solver::Summary::FullReport() const {
  std::ostringstream oss;
  oss << "\nTheiaOpt Native Solver Report:\n"
      << "  Parameter blocks: " << num_parameter_blocks
      << " (effective params: " << num_effective_parameters << ")\n"
      << "  Residual blocks:  " << num_residual_blocks
      << " (residuals: " << num_residuals << ")\n"
      << "  Initial cost:     " << std::scientific << std::setprecision(6)
      << initial_cost << "\n"
      << "  Final cost:       " << final_cost << "\n"
      << "  Iterations:       " << iterations.size()
      << " (accepted: " << num_successful_steps
      << ", rejected: " << num_unsuccessful_steps << ")\n"
      << "  Time (s):         total=" << std::fixed << std::setprecision(4)
      << total_time_in_seconds
      << " (prep=" << preprocessor_time_in_seconds
      << ", min=" << minimizer_time_in_seconds << ")\n"
      << "  Status:           " << BriefReport() << "\n";
  return oss.str();
}

// ============================================================================
// Native Levenberg-Marquardt Solver
// ============================================================================
void Solve(const Solver::Options& options,
           Problem* problem,
           Solver::Summary* summary) {
  const auto total_start = Clock::now();
  *summary = Solver::Summary();

  if (problem == nullptr) {
    summary->termination_type = FAILURE;
    summary->message = "Null problem pointer.";
    return;
  }

  const int num_threads = std::max(1, options.num_threads);

  // 1. Collect active residual blocks and participating variable parameter
  //    blocks.
  std::vector<const ResidualBlockInfo*> active_rbs;
  active_rbs.reserve(problem->NumResidualBlocks());
  std::unordered_map<const double*, int> ptr_to_active;
  std::vector<ActiveBlock> active_blocks;

  int total_residuals = 0;
  for (const auto& rb_ptr : problem->residual_blocks()) {
    if (!rb_ptr->active) continue;
    active_rbs.push_back(rb_ptr.get());
    total_residuals += rb_ptr->cost_function->num_residuals();
    for (double* p : rb_ptr->parameter_blocks) {
      if (ptr_to_active.count(p)) continue;
      const ParameterBlockInfo* info = problem->GetParameterBlockInfo(p);
      if (info == nullptr || info->is_constant || info->TangentSize() <= 0) {
        continue;
      }
      ActiveBlock ab;
      ab.info = const_cast<ParameterBlockInfo*>(info);
      ab.ambient_size = info->AmbientSize();
      ab.tangent_size = info->TangentSize();
      ptr_to_active[p] = static_cast<int>(active_blocks.size());
      active_blocks.push_back(ab);
    }
  }

  const int num_rbs = static_cast<int>(active_rbs.size());
  const int num_active = static_cast<int>(active_blocks.size());

  // Precompute active block indices per residual block.
  std::vector<std::vector<int>> rb_active_indices(num_rbs);
  for (int r = 0; r < num_rbs; ++r) {
    const auto& pbs = active_rbs[r]->parameter_blocks;
    rb_active_indices[r].resize(pbs.size());
    for (size_t k = 0; k < pbs.size(); ++k) {
      auto it = ptr_to_active.find(pbs[k]);
      rb_active_indices[r][k] = (it == ptr_to_active.end()) ? -1 : it->second;
    }
  }

  int total_ambient = 0;
  int total_tangent = 0;
  for (int b = 0; b < num_active; ++b) {
    active_blocks[b].offset = total_tangent;
    total_ambient += active_blocks[b].ambient_size;
    total_tangent += active_blocks[b].tangent_size;
  }

  summary->num_parameter_blocks = num_active;
  summary->num_parameters = total_ambient;
  summary->num_effective_parameters = total_tangent;
  summary->num_residual_blocks = num_rbs;
  summary->num_residuals = total_residuals;

  // Helper: evaluate total cost only (parallel when large).
  auto eval_cost_only = [&](double* out_cost) -> bool {
    std::vector<double> t_costs(num_threads, 0.0);
    std::vector<uint8_t> t_ok(num_threads, 1);
    const int eff_threads = (num_rbs >= 256) ? num_threads : 1;
    ParallelForRange(num_rbs, eff_threads, [&](int tid, int begin, int end) {
      EvalScratch sc;
      double local_cost = 0.0;
      for (int r = begin; r < end; ++r) {
        double c = 0.0;
        if (!EvalResidualBlockTangent(*active_rbs[r], rb_active_indices[r],
                                      active_blocks, false, true, sc, &c,
                                      nullptr, nullptr)) {
          t_ok[tid] = 0;
          return;
        }
        local_cost += c;
      }
      t_costs[tid] = local_cost;
    });
    double total = 0.0;
    for (int t = 0; t < eff_threads; ++t) {
      if (!t_ok[t]) return false;
      total += t_costs[t];
    }
    *out_cost = total;
    return std::isfinite(total);
  };

  if (num_rbs == 0 || total_tangent == 0) {
    double c = 0.0;
    if (num_rbs > 0) eval_cost_only(&c);
    summary->initial_cost = c;
    summary->final_cost = c;
    summary->termination_type = CONVERGENCE;
    summary->message = "No active variables or residuals.";
    summary->preprocessor_time_in_seconds = ElapsedSeconds(total_start);
    summary->total_time_in_seconds = summary->preprocessor_time_in_seconds;
    return;
  }

  // 2. Determine whether Schur complement elimination applies.
  LinearSolverType solver_type = options.linear_solver_type;
  const bool wants_schur =
      (solver_type == DENSE_SCHUR || solver_type == SPARSE_SCHUR ||
       solver_type == ITERATIVE_SCHUR);

  std::vector<int> e_blocks;
  std::vector<int> f_blocks;
  std::vector<std::vector<int>> e_to_rbs;
  std::vector<int> f_only_rbs;
  int dim_e = 0;
  int dim_f = 0;
  bool use_schur = false;

  if (wants_schur) {
    // Identify Group 0 candidates from linear_solver_ordering (if provided).
    std::vector<uint8_t> is_e_cand(num_active, 0);
    if (options.linear_solver_ordering &&
        options.linear_solver_ordering->NumGroups() >= 2) {
      const int min_group =
          options.linear_solver_ordering->group_to_elements().begin()->first;
      for (int b = 0; b < num_active; ++b) {
        if (options.linear_solver_ordering->GroupId(
                active_blocks[b].info->values) == min_group) {
          is_e_cand[b] = 1;
        }
      }
    }

    // Verify Group 0 forms an independent set (at most one E-block per residual).
    bool independent = true;
    int e_count = 0;
    for (int b = 0; b < num_active; ++b) e_count += is_e_cand[b];
    if (e_count > 0 && e_count < num_active) {
      for (int r = 0; r < num_rbs; ++r) {
        int prev_e = -1;
        for (int aid : rb_active_indices[r]) {
          if (aid >= 0 && is_e_cand[aid]) {
            if (prev_e >= 0 && prev_e != aid) {
              independent = false;
              break;
            }
            prev_e = aid;
          }
        }
        if (!independent) break;
      }
    } else {
      independent = false;
    }

    if (independent) {
      use_schur = true;
      for (int b = 0; b < num_active; ++b) {
        if (is_e_cand[b]) {
          active_blocks[b].is_e = true;
          active_blocks[b].sub_index = static_cast<int>(e_blocks.size());
          active_blocks[b].sub_offset = dim_e;
          dim_e += active_blocks[b].tangent_size;
          e_blocks.push_back(b);
        } else {
          active_blocks[b].is_e = false;
          active_blocks[b].sub_index = static_cast<int>(f_blocks.size());
          active_blocks[b].sub_offset = dim_f;
          dim_f += active_blocks[b].tangent_size;
          f_blocks.push_back(b);
        }
      }
      e_to_rbs.resize(e_blocks.size());
      for (int r = 0; r < num_rbs; ++r) {
        int e_sub = -1;
        for (int aid : rb_active_indices[r]) {
          if (aid >= 0 && active_blocks[aid].is_e) {
            e_sub = active_blocks[aid].sub_index;
            break;
          }
        }
        if (e_sub >= 0) {
          e_to_rbs[e_sub].push_back(r);
        } else {
          f_only_rbs.push_back(r);
        }
      }
    } else {
      // Fallback when Schur independent set is not present.
      solver_type = (total_tangent <= 250) ? DENSE_NORMAL_CHOLESKY
                                           : SPARSE_NORMAL_CHOLESKY;
    }
  }

  // Auto-upgrade small-to-medium problems to dense for zero sparse overhead.
  if (!use_schur && solver_type == SPARSE_NORMAL_CHOLESKY &&
      total_tangent <= 200) {
    solver_type = DENSE_NORMAL_CHOLESKY;
  }
  if (use_schur && solver_type == SPARSE_SCHUR && dim_f <= 1000) {
    solver_type = DENSE_SCHUR;
  }

  // Save baseline parameter copies for step rejection rollback.
  std::vector<std::vector<double>> saved_params(num_active);
  for (int b = 0; b < num_active; ++b) {
    const int a_dim = active_blocks[b].ambient_size;
    saved_params[b].assign(active_blocks[b].info->values,
                           active_blocks[b].info->values + a_dim);
  }

  auto save_all_params = [&]() {
    for (int b = 0; b < num_active; ++b) {
      std::copy_n(active_blocks[b].info->values,
                  active_blocks[b].ambient_size, saved_params[b].data());
    }
  };
  auto restore_all_params = [&]() {
    for (int b = 0; b < num_active; ++b) {
      std::copy_n(saved_params[b].data(), active_blocks[b].ambient_size,
                  active_blocks[b].info->values);
    }
  };
  auto apply_step = [&](const Eigen::VectorXd& dx_full) -> bool {
    for (int b = 0; b < num_active; ++b) {
      const ActiveBlock& ab = active_blocks[b];
      const double* dx_b = dx_full.data() + ab.offset;
      double* x_out = ab.info->values;
      if (ab.info->manifold != nullptr) {
        if (!ab.info->manifold->Plus(saved_params[b].data(), dx_b, x_out)) {
          return false;
        }
      } else {
        for (int k = 0; k < ab.ambient_size; ++k) {
          x_out[k] = saved_params[b][k] + dx_b[k];
        }
      }
      if (ab.info->has_bounds) {
        for (int k = 0; k < ab.ambient_size; ++k) {
          x_out[k] = std::min(ab.info->upper_bounds[k],
                              std::max(ab.info->lower_bounds[k], x_out[k]));
        }
      }
    }
    return true;
  };

  summary->preprocessor_time_in_seconds = ElapsedSeconds(total_start);
  const auto min_start = Clock::now();

  // 3. Levenberg-Marquardt state.
  double mu = std::max(options.min_trust_region_radius,
                       options.initial_trust_region_radius);
  double nu = 2.0;
  double current_cost = 0.0;
  bool need_jacobian_eval = true;

  // Persistent factorization caches across iterations.
  Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>, Eigen::Lower,
                        Eigen::AMDOrdering<int>>
      sparse_ldlt;
  bool sparse_analyzed = false;
  Eigen::Index sparse_prev_nnz = -1;

  // Non-Schur linear system state.
  Eigen::MatrixXd H_dense;
  Eigen::SparseMatrix<double> H_sparse;
  Eigen::VectorXd g_full(total_tangent);
  Eigen::VectorXd diag_H(total_tangent);

  // Schur linear system state (stored compactly per E block).
  struct EBlockData {
    Eigen::MatrixXd H_ee;
    Eigen::VectorXd g_e;
    std::vector<int> f_nbrs;
    std::vector<Eigen::MatrixXd> H_ef;
  };
  std::vector<EBlockData> e_data;
  Eigen::MatrixXd H_ff_dense;
  Eigen::SparseMatrix<double> H_ff_sparse;
  Eigen::VectorXd g_f;
  Eigen::VectorXd diag_e;
  Eigen::VectorXd diag_f;

  if (use_schur) {
    e_data.resize(e_blocks.size());
    g_f.resize(dim_f);
    diag_e.resize(dim_e);
    diag_f.resize(dim_f);
  }

  // Evaluate initial cost + Jacobians on iter 0.
  auto assemble_non_schur = [&](double* out_cost) -> bool {
    g_full.setZero(total_tangent);
    const bool is_dense = (solver_type == DENSE_NORMAL_CHOLESKY ||
                           solver_type == DENSE_QR);
    const int eff_threads = (num_rbs >= 256) ? num_threads : 1;

    std::vector<double> t_costs(eff_threads, 0.0);
    std::vector<uint8_t> t_ok(eff_threads, 1);
    std::vector<Eigen::VectorXd> t_g(eff_threads,
                                     Eigen::VectorXd::Zero(total_tangent));
    std::vector<Eigen::MatrixXd> t_H_dense;
    std::vector<std::vector<Eigen::Triplet<double>>> t_triplets;
    if (is_dense) {
      t_H_dense.assign(eff_threads,
                       Eigen::MatrixXd::Zero(total_tangent, total_tangent));
    } else {
      t_triplets.resize(eff_threads);
    }

    ParallelForRange(num_rbs, eff_threads, [&](int tid, int begin, int end) {
      EvalScratch sc;
      std::vector<Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic,
                                Eigen::RowMajor>>
          j_corr;
      double local_cost = 0.0;
      auto& lg = t_g[tid];
      for (int r = begin; r < end; ++r) {
        const auto& rb = *active_rbs[r];
        const auto& ridx = rb_active_indices[r];
        double c = 0.0;
        RobustLossWeights w;
        if (!EvalResidualBlockTangent(rb, ridx, active_blocks, true, true, sc,
                                      &c, &w, &j_corr)) {
          t_ok[tid] = 0;
          return;
        }
        local_cost += c;
        if (w.zero_weight) continue;

        const int nres = rb.cost_function->num_residuals();
        const int nblk = static_cast<int>(rb.parameter_blocks.size());
        Eigen::Map<const Eigen::VectorXd> r_vec(sc.residuals.data(), nres);

        for (int a = 0; a < nblk; ++a) {
          const int aid = ridx[a];
          if (aid < 0) continue;
          const ActiveBlock& ab_a = active_blocks[aid];
          lg.segment(ab_a.offset, ab_a.tangent_size).noalias() +=
              w.rho1 * (sc.jac_tangent[a].transpose() * r_vec);

          for (int b = a; b < nblk; ++b) {
            const int bid = ridx[b];
            if (bid < 0) continue;
            const ActiveBlock& ab_b = active_blocks[bid];
            Eigen::MatrixXd block = j_corr[a].transpose() * j_corr[b];

            if (is_dense) {
              auto& lH = t_H_dense[tid];
              if (a == b) {
                lH.block(ab_a.offset, ab_a.offset, ab_a.tangent_size,
                         ab_a.tangent_size)
                    .noalias() += block;
              } else {
                lH.block(ab_a.offset, ab_b.offset, ab_a.tangent_size,
                         ab_b.tangent_size)
                    .noalias() += block;
                lH.block(ab_b.offset, ab_a.offset, ab_b.tangent_size,
                         ab_a.tangent_size)
                    .noalias() += block.transpose();
              }
            } else {
              auto& trips = t_triplets[tid];
              const int oa = ab_a.offset;
              const int ob = ab_b.offset;
              const int da = ab_a.tangent_size;
              const int db = ab_b.tangent_size;
              if (aid == bid) {
                for (int i = 0; i < da; ++i) {
                  for (int j = 0; j <= i; ++j) {
                    const double v = block(i, j);
                    if (v != 0.0) trips.emplace_back(oa + i, oa + j, v);
                  }
                }
              } else if (oa > ob) {
                for (int i = 0; i < da; ++i) {
                  for (int j = 0; j < db; ++j) {
                    const double v = block(i, j);
                    if (v != 0.0) trips.emplace_back(oa + i, ob + j, v);
                  }
                }
              } else {
                for (int i = 0; i < da; ++i) {
                  for (int j = 0; j < db; ++j) {
                    const double v = block(i, j);
                    if (v != 0.0) trips.emplace_back(ob + j, oa + i, v);
                  }
                }
              }
            }
          }
        }
      }
      t_costs[tid] = local_cost;
    });

    double total = 0.0;
    for (int t = 0; t < eff_threads; ++t) {
      if (!t_ok[t]) return false;
      total += t_costs[t];
      g_full += t_g[t];
    }
    *out_cost = total;

    if (is_dense) {
      H_dense.setZero(total_tangent, total_tangent);
      for (int t = 0; t < eff_threads; ++t) H_dense += t_H_dense[t];
      diag_H = H_dense.diagonal();
    } else {
      size_t total_t = 0;
      for (int t = 0; t < eff_threads; ++t) total_t += t_triplets[t].size();
      std::vector<Eigen::Triplet<double>> all_t;
      all_t.reserve(total_t + total_tangent);
      for (int i = 0; i < total_tangent; ++i) all_t.emplace_back(i, i, 0.0);
      for (int t = 0; t < eff_threads; ++t) {
        all_t.insert(all_t.end(), t_triplets[t].begin(), t_triplets[t].end());
      }
      BuildLowerSparseFromTriplets(total_tangent, all_t, &H_sparse);
      diag_H = H_sparse.diagonal();
    }
    return std::isfinite(total);
  };

  auto assemble_schur = [&](double* out_cost) -> bool {
    g_f.setZero(dim_f);
    diag_e.setZero(dim_e);
    const int num_e = static_cast<int>(e_blocks.size());
    const int eff_threads = (num_rbs >= 256) ? num_threads : 1;
    const bool f_is_dense = (solver_type == DENSE_SCHUR);

    std::vector<double> t_costs(eff_threads, 0.0);
    std::vector<uint8_t> t_ok(eff_threads, 1);
    std::vector<Eigen::VectorXd> t_gf(eff_threads,
                                      Eigen::VectorXd::Zero(dim_f));
    std::vector<Eigen::MatrixXd> t_Hff_dense;
    std::vector<std::vector<Eigen::Triplet<double>>> t_Hff_trips;
    if (f_is_dense) {
      t_Hff_dense.assign(eff_threads, Eigen::MatrixXd::Zero(dim_f, dim_f));
    } else {
      t_Hff_trips.resize(eff_threads);
    }

    // Parallel pass 1: evaluate all E-attached residual blocks grouped by E.
    ParallelForRange(num_e, eff_threads, [&](int tid, int begin, int end) {
      EvalScratch sc;
      std::vector<Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic,
                                Eigen::RowMajor>>
          j_corr;
      double local_cost = 0.0;
      auto& lgf = t_gf[tid];

      for (int e = begin; e < end; ++e) {
        const ActiveBlock& ab_e = active_blocks[e_blocks[e]];
        const int de = ab_e.tangent_size;
        EBlockData& ed = e_data[e];
        ed.H_ee.setZero(de, de);
        ed.g_e.setZero(de);
        ed.f_nbrs.clear();
        ed.H_ef.clear();

        for (int r : e_to_rbs[e]) {
          const auto& rb = *active_rbs[r];
          const auto& ridx = rb_active_indices[r];
          double c = 0.0;
          RobustLossWeights w;
          if (!EvalResidualBlockTangent(rb, ridx, active_blocks, true, true, sc,
                                        &c, &w, &j_corr)) {
            t_ok[tid] = 0;
            return;
          }
          local_cost += c;
          if (w.zero_weight) continue;

          const int nres = rb.cost_function->num_residuals();
          const int nblk = static_cast<int>(rb.parameter_blocks.size());
          Eigen::Map<const Eigen::VectorXd> r_vec(sc.residuals.data(), nres);

          // Find E slot(s) and F slots in this residual block.
          for (int a = 0; a < nblk; ++a) {
            const int aid = ridx[a];
            if (aid < 0) continue;
            const ActiveBlock& ab_a = active_blocks[aid];
            if (ab_a.is_e) {
              ed.g_e.noalias() +=
                  w.rho1 * (sc.jac_tangent[a].transpose() * r_vec);
              ed.H_ee.noalias() += j_corr[a].transpose() * j_corr[a];
            } else {
              lgf.segment(ab_a.sub_offset, ab_a.tangent_size).noalias() +=
                  w.rho1 * (sc.jac_tangent[a].transpose() * r_vec);
            }
          }

          // Cross terms (E-F and F-F).
          for (int a = 0; a < nblk; ++a) {
            const int aid = ridx[a];
            if (aid < 0) continue;
            const ActiveBlock& ab_a = active_blocks[aid];
            for (int b = a; b < nblk; ++b) {
              const int bid = ridx[b];
              if (bid < 0) continue;
              const ActiveBlock& ab_b = active_blocks[bid];
              if (ab_a.is_e && ab_b.is_e) {
                if (a != b) {
                  // Same E block twice in one residual (rare)
                  Eigen::MatrixXd blk = j_corr[a].transpose() * j_corr[b];
                  ed.H_ee.noalias() += blk + blk.transpose();
                }
              } else if (ab_a.is_e || ab_b.is_e) {
                const int e_slot = ab_a.is_e ? a : b;
                const int f_slot = ab_a.is_e ? b : a;
                const int f_sub = active_blocks[ridx[f_slot]].sub_index;
                const int df = active_blocks[ridx[f_slot]].tangent_size;
                Eigen::MatrixXd blk =
                    j_corr[e_slot].transpose() * j_corr[f_slot];
                // Find or append f_sub in ed.f_nbrs (small degree per point).
                int pos = -1;
                for (int idx = 0; idx < static_cast<int>(ed.f_nbrs.size());
                     ++idx) {
                  if (ed.f_nbrs[idx] == f_sub) {
                    pos = idx;
                    break;
                  }
                }
                if (pos < 0) {
                  ed.f_nbrs.push_back(f_sub);
                  ed.H_ef.push_back(std::move(blk));
                } else {
                  ed.H_ef[pos].noalias() += blk;
                }
                (void)df;
              } else {
                // F-F block
                Eigen::MatrixXd blk = j_corr[a].transpose() * j_corr[b];
                const int oa = ab_a.sub_offset;
                const int ob = ab_b.sub_offset;
                const int da = ab_a.tangent_size;
                const int db = ab_b.tangent_size;
                if (f_is_dense) {
                  auto& lH = t_Hff_dense[tid];
                  if (a == b) {
                    lH.block(oa, oa, da, da).noalias() += blk;
                  } else {
                    lH.block(oa, ob, da, db).noalias() += blk;
                    lH.block(ob, oa, db, da).noalias() += blk.transpose();
                  }
                } else {
                  auto& trips = t_Hff_trips[tid];
                  if (aid == bid) {
                    for (int i = 0; i < da; ++i)
                      for (int j = 0; j <= i; ++j)
                        if (blk(i, j) != 0.0)
                          trips.emplace_back(oa + i, oa + j, blk(i, j));
                  } else if (oa > ob) {
                    for (int i = 0; i < da; ++i)
                      for (int j = 0; j < db; ++j)
                        if (blk(i, j) != 0.0)
                          trips.emplace_back(oa + i, ob + j, blk(i, j));
                  } else {
                    for (int i = 0; i < da; ++i)
                      for (int j = 0; j < db; ++j)
                        if (blk(i, j) != 0.0)
                          trips.emplace_back(ob + j, oa + i, blk(i, j));
                  }
                }
              }
            }
          }
        }
        diag_e.segment(ab_e.sub_offset, de) = ed.H_ee.diagonal();
      }
      t_costs[tid] = local_cost;
    });

    // Pass 2: F-only residuals (priors, gravity, relative pose, etc.).
    if (!f_only_rbs.empty()) {
      const int nf_rbs = static_cast<int>(f_only_rbs.size());
      const int f_threads = (nf_rbs >= 256) ? eff_threads : 1;
      ParallelForRange(nf_rbs, f_threads, [&](int tid, int begin, int end) {
        EvalScratch sc;
        std::vector<Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic,
                                  Eigen::RowMajor>>
            j_corr;
        double local_cost = 0.0;
        auto& lgf = t_gf[tid];
        for (int idx = begin; idx < end; ++idx) {
          const int r = f_only_rbs[idx];
          const auto& rb = *active_rbs[r];
          const auto& ridx = rb_active_indices[r];
          double c = 0.0;
          RobustLossWeights w;
          if (!EvalResidualBlockTangent(rb, ridx, active_blocks, true, true, sc,
                                        &c, &w, &j_corr)) {
            t_ok[tid] = 0;
            return;
          }
          local_cost += c;
          if (w.zero_weight) continue;
          const int nres = rb.cost_function->num_residuals();
          const int nblk = static_cast<int>(rb.parameter_blocks.size());
          Eigen::Map<const Eigen::VectorXd> r_vec(sc.residuals.data(), nres);
          for (int a = 0; a < nblk; ++a) {
            const int aid = ridx[a];
            if (aid < 0) continue;
            const ActiveBlock& ab_a = active_blocks[aid];
            lgf.segment(ab_a.sub_offset, ab_a.tangent_size).noalias() +=
                w.rho1 * (sc.jac_tangent[a].transpose() * r_vec);
            for (int b = a; b < nblk; ++b) {
              const int bid = ridx[b];
              if (bid < 0) continue;
              const ActiveBlock& ab_b = active_blocks[bid];
              Eigen::MatrixXd blk = j_corr[a].transpose() * j_corr[b];
              const int oa = ab_a.sub_offset;
              const int ob = ab_b.sub_offset;
              const int da = ab_a.tangent_size;
              const int db = ab_b.tangent_size;
              if (f_is_dense) {
                auto& lH = t_Hff_dense[tid];
                if (a == b) {
                  lH.block(oa, oa, da, da).noalias() += blk;
                } else {
                  lH.block(oa, ob, da, db).noalias() += blk;
                  lH.block(ob, oa, db, da).noalias() += blk.transpose();
                }
              } else {
                auto& trips = t_Hff_trips[tid];
                if (aid == bid) {
                  for (int i = 0; i < da; ++i)
                    for (int j = 0; j <= i; ++j)
                      if (blk(i, j) != 0.0)
                        trips.emplace_back(oa + i, oa + j, blk(i, j));
                } else if (oa > ob) {
                  for (int i = 0; i < da; ++i)
                    for (int j = 0; j < db; ++j)
                      if (blk(i, j) != 0.0)
                        trips.emplace_back(oa + i, ob + j, blk(i, j));
                } else {
                  for (int i = 0; i < da; ++i)
                    for (int j = 0; j < db; ++j)
                      if (blk(i, j) != 0.0)
                        trips.emplace_back(ob + j, oa + i, blk(i, j));
                }
              }
            }
          }
        }
        t_costs[tid] += local_cost;
      });
    }

    double total = 0.0;
    for (int t = 0; t < eff_threads; ++t) {
      if (!t_ok[t]) return false;
      total += t_costs[t];
      g_f += t_gf[t];
    }
    *out_cost = total;

    if (f_is_dense) {
      H_ff_dense.setZero(dim_f, dim_f);
      for (int t = 0; t < eff_threads; ++t) H_ff_dense += t_Hff_dense[t];
      diag_f = H_ff_dense.diagonal();
    } else {
      size_t total_t = 0;
      for (int t = 0; t < eff_threads; ++t) total_t += t_Hff_trips[t].size();
      std::vector<Eigen::Triplet<double>> all_t;
      all_t.reserve(total_t + dim_f);
      for (int i = 0; i < dim_f; ++i) all_t.emplace_back(i, i, 0.0);
      for (int t = 0; t < eff_threads; ++t) {
        all_t.insert(all_t.end(), t_Hff_trips[t].begin(), t_Hff_trips[t].end());
      }
      BuildLowerSparseFromTriplets(dim_f, all_t, &H_ff_sparse);
      diag_f = H_ff_sparse.diagonal();
    }
    return std::isfinite(total);
  };

  // Initial evaluation.
  if (use_schur) {
    if (!assemble_schur(&current_cost)) {
      summary->termination_type = FAILURE;
      summary->message = "Initial Schur evaluation failed.";
      return;
    }
  } else {
    if (!assemble_non_schur(&current_cost)) {
      summary->termination_type = FAILURE;
      summary->message = "Initial evaluation failed.";
      return;
    }
  }
  summary->initial_cost = current_cost;
  summary->final_cost = current_cost;
  need_jacobian_eval = false;

  // Compute initial gradient max norm.
  auto compute_grad_max_norm = [&]() -> double {
    if (!use_schur) {
      return g_full.size() > 0 ? g_full.lpNorm<Eigen::Infinity>() : 0.0;
    }
    double m = g_f.size() > 0 ? g_f.lpNorm<Eigen::Infinity>() : 0.0;
    for (const auto& ed : e_data) {
      if (ed.g_e.size() > 0) m = std::max(m, ed.g_e.lpNorm<Eigen::Infinity>());
    }
    return m;
  };

  const double init_grad_norm = compute_grad_max_norm();
  if (init_grad_norm <= options.gradient_tolerance) {
    summary->termination_type = CONVERGENCE;
    summary->message = "Initial gradient below tolerance.";
    summary->minimizer_time_in_seconds = ElapsedSeconds(min_start);
    summary->total_time_in_seconds = ElapsedSeconds(total_start);
    return;
  }

  // Main Levenberg-Marquardt loop.
  Eigen::VectorXd dx_full(total_tangent);
  for (int iter = 0; iter < options.max_num_iterations; ++iter) {
    const auto iter_start = Clock::now();
    if (ElapsedSeconds(total_start) >= options.max_solver_time_in_seconds) {
      summary->termination_type = NO_CONVERGENCE;
      summary->message = "Maximum solver time reached.";
      break;
    }

    if (need_jacobian_eval) {
      bool ok = use_schur ? assemble_schur(&current_cost)
                          : assemble_non_schur(&current_cost);
      if (!ok) {
        summary->termination_type = FAILURE;
        summary->message = "Jacobian evaluation failed.";
        break;
      }
      need_jacobian_eval = false;
    }

    const double grad_max = compute_grad_max_norm();
    if (grad_max <= options.gradient_tolerance) {
      summary->termination_type = CONVERGENCE;
      summary->message = "Gradient tolerance reached.";
      break;
    }

    const double lambda = 1.0 / mu;
    bool linear_ok = false;
    double model_decrease = 0.0;

    if (!use_schur) {
      // Diagonal damping vector D_i = jacobi_scaling ? max(1e-6, H_ii) : 1.0.
      Eigen::VectorXd D(total_tangent);
      for (int i = 0; i < total_tangent; ++i) {
        const double h_ii = std::max(0.0, diag_H[i]);
        D[i] = options.jacobi_scaling ? std::clamp(h_ii, 1e-6, 1e32) : 1.0;
      }
      const Eigen::VectorXd damp = lambda * D;

      if (solver_type == DENSE_NORMAL_CHOLESKY || solver_type == DENSE_QR) {
        Eigen::MatrixXd H_damped = H_dense;
        H_damped.diagonal() += damp;
        Eigen::LDLT<Eigen::MatrixXd> ldlt(H_damped);
        if (ldlt.info() == Eigen::Success && ldlt.isPositive()) {
          dx_full = ldlt.solve(-g_full);
          linear_ok = dx_full.allFinite();
        }
        if (!linear_ok) {
          // Fallback to ColPivHouseholderQR / CompleteOrthogonalDecomposition
          dx_full = H_damped.completeOrthogonalDecomposition().solve(-g_full);
          linear_ok = dx_full.allFinite();
        }
      } else if (solver_type == CGNR) {
        Eigen::SparseMatrix<double> H_damped = H_sparse;
        for (int i = 0; i < total_tangent; ++i) H_damped.coeffRef(i, i) += damp[i];
        Eigen::VectorXd diag_d = diag_H + damp;
        linear_ok = SolveSparseCGNR(H_damped, diag_d, -g_full,
                                    options.max_linear_solver_iterations,
                                    options.eta, &dx_full);
      } else {
        // SPARSE_NORMAL_CHOLESKY
        Eigen::SparseMatrix<double> H_damped = H_sparse;
        for (int i = 0; i < total_tangent; ++i) H_damped.coeffRef(i, i) += damp[i];
        if (!sparse_analyzed || H_damped.nonZeros() != sparse_prev_nnz) {
          sparse_ldlt.analyzePattern(H_damped);
          sparse_analyzed = true;
          sparse_prev_nnz = H_damped.nonZeros();
        }
        sparse_ldlt.factorize(H_damped);
        if (sparse_ldlt.info() != Eigen::Success) {
          sparse_ldlt.analyzePattern(H_damped);
          sparse_ldlt.factorize(H_damped);
        }
        if (sparse_ldlt.info() == Eigen::Success) {
          dx_full = sparse_ldlt.solve(-g_full);
          linear_ok = dx_full.allFinite();
        }
      }

      if (linear_ok) {
        // model_decrease = -0.5 * dx^T * (g - damp * dx)
        model_decrease =
            -0.5 * dx_full.dot(g_full - damp.cwiseProduct(dx_full));
      }
    } else {
      // Schur complement solve: eliminate E, solve reduced system for F,
      // back-substitute E.
      const int num_e = static_cast<int>(e_blocks.size());
      Eigen::VectorXd D_e(dim_e), D_f(dim_f);
      for (int i = 0; i < dim_e; ++i) {
        D_e[i] = options.jacobi_scaling
                     ? std::clamp(std::max(0.0, diag_e[i]), 1e-6, 1e32)
                     : 1.0;
      }
      for (int i = 0; i < dim_f; ++i) {
        D_f[i] = options.jacobi_scaling
                     ? std::clamp(std::max(0.0, diag_f[i]), 1e-6, 1e32)
                     : 1.0;
      }
      const Eigen::VectorXd damp_e = lambda * D_e;
      const Eigen::VectorXd damp_f = lambda * D_f;

      std::vector<Eigen::MatrixXd> E_inv(num_e);
      std::vector<Eigen::VectorXd> E_inv_ge(num_e);

      const int eff_threads = (num_e >= 128) ? num_threads : 1;
      std::vector<uint8_t> t_ok(eff_threads, 1);
      std::vector<Eigen::VectorXd> t_bs(eff_threads,
                                        Eigen::VectorXd::Zero(dim_f));
      const bool s_is_dense = (solver_type == DENSE_SCHUR);
      const bool s_is_iter = (solver_type == ITERATIVE_SCHUR);

      std::vector<Eigen::MatrixXd> t_S_dense;
      std::vector<std::unordered_map<uint64_t, Eigen::MatrixXd>> t_S_blocks;
      if (s_is_dense) {
        t_S_dense.assign(eff_threads, Eigen::MatrixXd::Zero(dim_f, dim_f));
      } else if (!s_is_iter) {
        t_S_blocks.resize(eff_threads);
      }

      ParallelForRange(num_e, eff_threads, [&](int tid, int begin, int end) {
        auto& lbs = t_bs[tid];
        for (int e = begin; e < end; ++e) {
          const ActiveBlock& ab_e = active_blocks[e_blocks[e]];
          const int de = ab_e.tangent_size;
          Eigen::MatrixXd Ee = e_data[e].H_ee;
          Ee.diagonal() += damp_e.segment(ab_e.sub_offset, de);
          if (!InvertSymSmall(Ee, &E_inv[e])) {
            if (!Ee.allFinite()) {
              t_ok[tid] = 0;
              return;
            }
            // A singular block keeps its parameters for this step. It must not
            // make the step of all others fail.
            E_inv[e].setZero(de, de);
          }
          E_inv_ge[e].noalias() = E_inv[e] * e_data[e].g_e;

          const auto& nbrs = e_data[e].f_nbrs;
          const auto& hefs = e_data[e].H_ef;
          const int deg = static_cast<int>(nbrs.size());

          // Subtract H_ef^T * E_inv * g_e from b_S
          for (int i = 0; i < deg; ++i) {
            const ActiveBlock& ab_fi = active_blocks[f_blocks[nbrs[i]]];
            lbs.segment(ab_fi.sub_offset, ab_fi.tangent_size).noalias() -=
                hefs[i].transpose() * E_inv_ge[e];
          }

          if (!s_is_iter) {
            // Compute W_i = E_inv * H_ef[i]
            std::vector<Eigen::MatrixXd> W(deg);
            for (int i = 0; i < deg; ++i) {
              W[i].noalias() = E_inv[e] * hefs[i];
            }
            for (int i = 0; i < deg; ++i) {
              const ActiveBlock& ab_fi = active_blocks[f_blocks[nbrs[i]]];
              const int oi = ab_fi.sub_offset;
              const int di = ab_fi.tangent_size;
              for (int j = i; j < deg; ++j) {
                const ActiveBlock& ab_fj = active_blocks[f_blocks[nbrs[j]]];
                const int oj = ab_fj.sub_offset;
                const int dj = ab_fj.tangent_size;
                Eigen::MatrixXd sub = hefs[i].transpose() * W[j];
                if (s_is_dense) {
                  auto& lS = t_S_dense[tid];
                  if (i == j) {
                    lS.block(oi, oi, di, di).noalias() -= sub;
                  } else {
                    lS.block(oi, oj, di, dj).noalias() -= sub;
                    lS.block(oj, oi, dj, di).noalias() -= sub.transpose();
                  }
                } else {
                  // Accumulate into per-thread block map keyed by (hi_f, lo_f)
                  // to avoid generating millions of duplicate scalar triplets!
                  auto& bmap = t_S_blocks[tid];
                  const int fi = nbrs[i];
                  const int fj = nbrs[j];
                  if (oi >= oj) {
                    const uint64_t key =
                        (static_cast<uint64_t>(fi) << 32) |
                        static_cast<uint32_t>(fj);
                    auto it = bmap.find(key);
                    if (it == bmap.end()) {
                      bmap.emplace(key, -sub);
                    } else {
                      it->second.noalias() -= sub;
                    }
                  } else {
                    const uint64_t key =
                        (static_cast<uint64_t>(fj) << 32) |
                        static_cast<uint32_t>(fi);
                    auto it = bmap.find(key);
                    if (it == bmap.end()) {
                      bmap.emplace(key, -sub.transpose());
                    } else {
                      it->second.noalias() -= sub.transpose();
                    }
                  }
                }
              }
            }
          }
        }
      });

      bool e_ok = true;
      for (int t = 0; t < eff_threads; ++t) {
        if (!t_ok[t]) e_ok = false;
      }

      Eigen::VectorXd dx_f(dim_f);
      if (e_ok) {
        Eigen::VectorXd b_S = g_f;
        for (int t = 0; t < eff_threads; ++t) b_S += t_bs[t];

        if (s_is_dense) {
          Eigen::MatrixXd S = H_ff_dense;
          S.diagonal() += damp_f;
          for (int t = 0; t < eff_threads; ++t) S += t_S_dense[t];
          Eigen::LDLT<Eigen::MatrixXd> ldlt(S);
          if (ldlt.info() == Eigen::Success && ldlt.isPositive()) {
            dx_f = ldlt.solve(-b_S);
            linear_ok = dx_f.allFinite();
          }
        } else if (s_is_iter) {
          // Matrix-free Schur-Jacobi PCG: S*v = (H_ff + damp_f)*v - sum_e H_ef^T E_inv H_ef v
          Eigen::SparseMatrix<double> Hff_d = H_ff_sparse;
          for (int i = 0; i < dim_f; ++i) Hff_d.coeffRef(i, i) += damp_f[i];
          // Build block-diagonal preconditioner (H_ff diag + damp_f)
          Eigen::VectorXd inv_diag = (diag_f + damp_f).cwiseInverse();
          auto apply_S = [&](const Eigen::VectorXd& v, Eigen::VectorXd* out) {
            *out = Hff_d.selfadjointView<Eigen::Lower>() * v;
            std::vector<Eigen::VectorXd> t_out(eff_threads,
                                               Eigen::VectorXd::Zero(dim_f));
            ParallelForRange(num_e, eff_threads,
                             [&](int tid, int begin, int end) {
                               auto& lo = t_out[tid];
                               for (int e = begin; e < end; ++e) {
                                 const auto& nbrs = e_data[e].f_nbrs;
                                 const auto& hefs = e_data[e].H_ef;
                                 const int de =
                                     static_cast<int>(e_data[e].g_e.size());
                                 Eigen::VectorXd tmp = Eigen::VectorXd::Zero(de);
                                 for (size_t i = 0; i < nbrs.size(); ++i) {
                                   const ActiveBlock& ab_fi =
                                       active_blocks[f_blocks[nbrs[i]]];
                                   tmp.noalias() +=
                                       hefs[i] *
                                       v.segment(ab_fi.sub_offset,
                                                 ab_fi.tangent_size);
                                 }
                                 Eigen::VectorXd w = E_inv[e] * tmp;
                                 for (size_t i = 0; i < nbrs.size(); ++i) {
                                   const ActiveBlock& ab_fi =
                                       active_blocks[f_blocks[nbrs[i]]];
                                   lo.segment(ab_fi.sub_offset,
                                              ab_fi.tangent_size)
                                       .noalias() -= hefs[i].transpose() * w;
                                 }
                               }
                             });
            for (int t = 0; t < eff_threads; ++t) *out += t_out[t];
          };

          dx_f.setZero(dim_f);
          Eigen::VectorXd r = -b_S;
          Eigen::VectorXd z = inv_diag.cwiseProduct(r);
          Eigen::VectorXd p = z;
          double rz = r.dot(z);
          const double rhs_norm = b_S.norm();
          const double stop_norm = std::max(1e-14, options.eta * rhs_norm);
          Eigen::VectorXd Sp(dim_f);
          for (int cg = 0; cg < options.max_linear_solver_iterations; ++cg) {
            apply_S(p, &Sp);
            const double pSp = p.dot(Sp);
            if (!(pSp > 0.0) || !std::isfinite(pSp)) break;
            const double alpha = rz / pSp;
            dx_f += alpha * p;
            r -= alpha * Sp;
            if (r.norm() <= stop_norm) break;
            z = inv_diag.cwiseProduct(r);
            const double rz_new = r.dot(z);
            if (rz == 0.0) break;
            p = z + (rz_new / rz) * p;
            rz = rz_new;
          }
          linear_ok = dx_f.allFinite();
        } else {
          // SPARSE_SCHUR: merge per-thread block maps, then emit compact triplets.
          auto& merged = t_S_blocks[0];
          for (int t = 1; t < eff_threads; ++t) {
            for (const auto& [key, mat] : t_S_blocks[t]) {
              auto it = merged.find(key);
              if (it == merged.end()) {
                merged.emplace(key, mat);
              } else {
                it->second.noalias() += mat;
              }
            }
          }
          std::vector<Eigen::Triplet<double>> all_t;
          all_t.reserve(static_cast<size_t>(H_ff_sparse.nonZeros()) + dim_f +
                        merged.size() * 36);
          for (int col = 0; col < H_ff_sparse.outerSize(); ++col) {
            for (Eigen::SparseMatrix<double>::InnerIterator it(H_ff_sparse,
                                                               col);
                 it; ++it) {
              all_t.emplace_back(it.row(), it.col(), it.value());
            }
          }
          for (int i = 0; i < dim_f; ++i) {
            all_t.emplace_back(i, i, damp_f[i]);
          }
          for (const auto& [key, mat] : merged) {
            const int hi = static_cast<int>(key >> 32);
            const int lo = static_cast<int>(key & 0xffffffffu);
            const ActiveBlock& ab_hi = active_blocks[f_blocks[hi]];
            const ActiveBlock& ab_lo = active_blocks[f_blocks[lo]];
            const int ohi = ab_hi.sub_offset;
            const int olo = ab_lo.sub_offset;
            const int dhi = ab_hi.tangent_size;
            const int dlo = ab_lo.tangent_size;
            if (hi == lo) {
              for (int r = 0; r < dhi; ++r) {
                for (int c = 0; c <= r; ++c) {
                  all_t.emplace_back(ohi + r, ohi + c, mat(r, c));
                }
              }
            } else {
              for (int r = 0; r < dhi; ++r) {
                for (int c = 0; c < dlo; ++c) {
                  all_t.emplace_back(ohi + r, olo + c, mat(r, c));
                }
              }
            }
          }
          Eigen::SparseMatrix<double> S_sparse;
          BuildLowerSparseFromTriplets(dim_f, all_t, &S_sparse);
          if (!sparse_analyzed || S_sparse.nonZeros() != sparse_prev_nnz) {
            sparse_ldlt.analyzePattern(S_sparse);
            sparse_analyzed = true;
            sparse_prev_nnz = S_sparse.nonZeros();
          }
          sparse_ldlt.factorize(S_sparse);
          if (sparse_ldlt.info() != Eigen::Success) {
            sparse_ldlt.analyzePattern(S_sparse);
            sparse_ldlt.factorize(S_sparse);
          }
          if (sparse_ldlt.info() == Eigen::Success) {
            dx_f = sparse_ldlt.solve(-b_S);
            linear_ok = dx_f.allFinite();
          }
        }
      }

      if (linear_ok) {
        // Back-substitute dx_e and assemble dx_full + model_decrease.
        dx_full.setZero(total_tangent);
        for (size_t fi = 0; fi < f_blocks.size(); ++fi) {
          const ActiveBlock& ab_f = active_blocks[f_blocks[fi]];
          dx_full.segment(ab_f.offset, ab_f.tangent_size) =
              dx_f.segment(ab_f.sub_offset, ab_f.tangent_size);
        }
        double md_f = -0.5 * dx_f.dot(g_f - damp_f.cwiseProduct(dx_f));
        double md_e = 0.0;
        for (int e = 0; e < num_e; ++e) {
          const ActiveBlock& ab_e = active_blocks[e_blocks[e]];
          const int de = ab_e.tangent_size;
          Eigen::VectorXd rhs_e = e_data[e].g_e;
          for (size_t i = 0; i < e_data[e].f_nbrs.size(); ++i) {
            const ActiveBlock& ab_fi =
                active_blocks[f_blocks[e_data[e].f_nbrs[i]]];
            rhs_e.noalias() +=
                e_data[e].H_ef[i] *
                dx_f.segment(ab_fi.sub_offset, ab_fi.tangent_size);
          }
          Eigen::VectorXd dx_e = -(E_inv[e] * rhs_e);
          if (!dx_e.allFinite()) {
            linear_ok = false;
            break;
          }
          dx_full.segment(ab_e.offset, de) = dx_e;
          md_e +=
              -0.5 *
              dx_e.dot(e_data[e].g_e -
                       damp_e.segment(ab_e.sub_offset, de).cwiseProduct(dx_e));
        }
        model_decrease = md_f + md_e;
      }
    }

    IterationSummary isum;
    isum.iteration = iter;
    isum.gradient_max_norm = grad_max;
    isum.trust_region_radius = mu;

    bool accepted = false;
    double trial_cost = current_cost;
    const double step_norm = linear_ok ? dx_full.norm() : 0.0;
    isum.step_norm = step_norm;

    if (linear_ok && model_decrease > 0.0) {
      isum.step_is_valid = true;
      if (apply_step(dx_full) && eval_cost_only(&trial_cost)) {
        const double actual_decrease = current_cost - trial_cost;
        const double rho_tr = actual_decrease / model_decrease;
        if (actual_decrease > 0.0 && rho_tr > options.min_relative_decrease) {
          accepted = true;
          isum.step_is_successful = true;
          isum.cost = trial_cost;
          isum.cost_change = actual_decrease;
          current_cost = trial_cost;
          save_all_params();
          need_jacobian_eval = true;
          ++summary->num_successful_steps;

          // Nielsen smooth trust-region radius update.
          const double t = 2.0 * rho_tr - 1.0;
          const double scale = std::max(1.0 / 3.0, 1.0 - t * t * t);
          mu = std::min(options.max_trust_region_radius, mu / scale);
          nu = 2.0;
        }
      }
    }

    if (!accepted) {
      restore_all_params();
      isum.cost = current_cost;
      isum.cost_change = 0.0;
      ++summary->num_unsuccessful_steps;
      mu = mu / nu;
      nu = std::min(nu * 2.0, 1e12);
    }

    isum.iteration_time_in_seconds = ElapsedSeconds(iter_start);
    summary->iterations.push_back(isum);

    if (options.minimizer_progress_to_stdout) {
      std::cout << "iter " << std::setw(3) << iter
                << " cost=" << std::scientific << std::setprecision(6)
                << current_cost << " dc=" << isum.cost_change
                << " |g|=" << grad_max << " |dx|=" << step_norm
                << " tr=" << mu << (accepted ? " ACC" : " REJ") << "\n";
    }

    // Check convergence criteria.
    if (accepted) {
      if (current_cost == 0.0 ||
          std::abs(isum.cost_change) <=
              options.function_tolerance * current_cost) {
        summary->termination_type = CONVERGENCE;
        summary->message = "Function tolerance reached.";
        break;
      }
      double x_norm = 0.0;
      for (int b = 0; b < num_active; ++b) {
        for (double v : saved_params[b]) x_norm += v * v;
      }
      x_norm = std::sqrt(x_norm);
      if (step_norm <=
          options.parameter_tolerance * (x_norm + options.parameter_tolerance)) {
        summary->termination_type = CONVERGENCE;
        summary->message = "Parameter tolerance reached.";
        break;
      }
    } else if (mu < options.min_trust_region_radius) {
      summary->termination_type = CONVERGENCE;
      summary->message = "Trust region radius reached minimum.";
      break;
    }
  }

  if (summary->termination_type == FAILURE && !summary->iterations.empty()) {
    summary->termination_type = NO_CONVERGENCE;
    summary->message = "Maximum number of iterations reached.";
  }

  summary->final_cost = current_cost;
  summary->minimizer_time_in_seconds = ElapsedSeconds(min_start);
  summary->total_time_in_seconds = ElapsedSeconds(total_start);
}

}  // namespace opt
}  // namespace theia
