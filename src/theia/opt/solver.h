// Copyright (C) 2026, Steffen Urban
// All rights reserved.
//
// BSD-style license (see LICENSE).

#ifndef THEIA_OPT_SOLVER_H_
#define THEIA_OPT_SOLVER_H_

#include <memory>
#include <string>
#include <vector>

#include "theia/opt/problem.h"
#include "theia/opt/solver_types.h"

namespace theia {
namespace opt {

struct IterationSummary {
  int iteration = 0;
  bool step_is_valid = false;
  bool step_is_successful = false;
  double cost = 0.0;
  double cost_change = 0.0;
  double gradient_max_norm = 0.0;
  double step_norm = 0.0;
  double trust_region_radius = 0.0;
  double iteration_time_in_seconds = 0.0;
};

class Solver {
 public:
  struct Options {
    MinimizerType minimizer_type = TRUST_REGION;
    TrustRegionStrategyType trust_region_strategy_type = LEVENBERG_MARQUARDT;
    LinearSolverType linear_solver_type = SPARSE_NORMAL_CHOLESKY;
    // Accepted but ignored.
    PreconditionerType preconditioner_type = JACOBI;
    VisibilityClusteringType visibility_clustering_type = CANONICAL_VIEWS;
    DenseLinearAlgebraLibraryType dense_linear_algebra_library_type = EIGEN;
    SparseLinearAlgebraLibraryType sparse_linear_algebra_library_type =
        EIGEN_SPARSE;

    int max_num_iterations = 50;
    double max_solver_time_in_seconds = 1e9;
    int num_threads = 1;

    double initial_trust_region_radius = 1e4;
    double max_trust_region_radius = 1e16;
    double min_trust_region_radius = 1e-32;
    double min_relative_decrease = 1e-4;

    double function_tolerance = 1e-6;
    double gradient_tolerance = 1e-10;
    double parameter_tolerance = 1e-8;

    int max_linear_solver_iterations = 500;
    int min_linear_solver_iterations = 0;
    double eta = 1e-1;

    bool jacobi_scaling = true;
    // The next three are accepted but ignored.
    bool use_inner_iterations = false;
    bool use_mixed_precision_solves = false;
    int max_num_refinement_iterations = 0;
    bool use_nonmonotonic_steps = false;
    bool check_gradients = false;

    LoggingType logging_type = PER_MINIMIZER_ITERATION;
    bool minimizer_progress_to_stdout = false;
    bool update_state_every_iteration = false;

    std::shared_ptr<ParameterBlockOrdering> linear_solver_ordering;
  };

  struct Summary {
    TerminationType termination_type = FAILURE;
    std::string message;
    double initial_cost = 0.0;
    double final_cost = 0.0;
    double fixed_cost = 0.0;

    int num_successful_steps = 0;
    int num_unsuccessful_steps = 0;
    int num_parameter_blocks = 0;
    int num_parameters = 0;
    int num_effective_parameters = 0;
    int num_residual_blocks = 0;
    int num_residuals = 0;

    double preprocessor_time_in_seconds = 0.0;
    double minimizer_time_in_seconds = 0.0;
    double postprocessor_time_in_seconds = 0.0;
    double total_time_in_seconds = 0.0;

    std::vector<IterationSummary> iterations;

    bool IsSolutionUsable() const {
      return termination_type == CONVERGENCE ||
             termination_type == NO_CONVERGENCE ||
             termination_type == USER_SUCCESS;
    }

    std::string BriefReport() const;
    std::string FullReport() const;
  };
};

// Solve the nonlinear least-squares problem in-place.
void Solve(const Solver::Options& options,
           Problem* problem,
           Solver::Summary* summary);

}  // namespace opt
}  // namespace theia

#endif  // THEIA_OPT_SOLVER_H_
