// Copyright (C) 2026, Steffen Urban
// All rights reserved.
//
// BSD-style license (see LICENSE).

#ifndef THEIA_OPT_SOLVER_TYPES_H_
#define THEIA_OPT_SOLVER_TYPES_H_

namespace theia {
namespace opt {

constexpr int kDynamic = -1;
constexpr int DYNAMIC = kDynamic;

enum Ownership {
  DO_NOT_TAKE_OWNERSHIP = 0,
  TAKE_OWNERSHIP = 1,
};

enum LinearSolverType {
  DENSE_NORMAL_CHOLESKY = 0,
  DENSE_QR = 1,
  SPARSE_NORMAL_CHOLESKY = 2,
  DENSE_SCHUR = 3,
  SPARSE_SCHUR = 4,
  ITERATIVE_SCHUR = 5,
  CGNR = 6,
};

enum PreconditionerType {
  IDENTITY = 0,
  JACOBI = 1,
  SCHUR_JACOBI = 2,
  CLUSTER_JACOBI = 3,
  CLUSTER_TRIDIAGONAL = 4,
  SUBSET = 5,
  SCHUR_POWER_SERIES_EXPANSION = 6,
};

enum VisibilityClusteringType {
  CANONICAL_VIEWS = 0,
  SINGLE_LINKAGE = 1,
};

enum DenseLinearAlgebraLibraryType {
  EIGEN = 0,
  LAPACK = 1,
  CUDA = 2,
};

enum SparseLinearAlgebraLibraryType {
  SUITE_SPARSE = 0,
  EIGEN_SPARSE = 1,
  ACCELERATE_SPARSE = 2,
  CUDA_SPARSE = 3,
  NO_SPARSE = 4,
};

enum MinimizerType {
  LINE_SEARCH = 0,
  TRUST_REGION = 1,
};

enum TrustRegionStrategyType {
  LEVENBERG_MARQUARDT = 0,
  DOGLEG = 1,
};

enum LoggingType {
  SILENT = 0,
  PER_MINIMIZER_ITERATION = 1,
};

enum TerminationType {
  CONVERGENCE = 0,
  NO_CONVERGENCE = 1,
  FAILURE = 2,
  USER_SUCCESS = 3,
  USER_FAILURE = 4,
};

}  // namespace opt

// Bring solver enum types into namespace theia for clean API ergonomics.
using opt::DenseLinearAlgebraLibraryType;
using opt::LinearSolverType;
using opt::PreconditionerType;
using opt::SparseLinearAlgebraLibraryType;
using opt::VisibilityClusteringType;

}  // namespace theia

#endif  // THEIA_OPT_SOLVER_TYPES_H_
