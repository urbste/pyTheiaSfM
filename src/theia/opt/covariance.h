// Copyright (C) 2026, Steffen Urban
// All rights reserved.
//
// BSD-style license (see LICENSE).

#ifndef THEIA_OPT_COVARIANCE_H_
#define THEIA_OPT_COVARIANCE_H_

#include <unordered_map>
#include <utility>
#include <vector>

#include "theia/opt/problem.h"
#include "theia/opt/solver_types.h"

namespace theia {
namespace opt {

enum CovarianceAlgorithmType {
  DENSE_SVD = 0,
  // Despite the name no QR: sparse LDL^T of J^T J, with a dense fallback.
  SPARSE_QR = 1,
};

// Tangent-space covariance estimator for Problem solutions:
// computes blocks of (J^T J)^{-1} via sparse/dense factorization.
class Covariance {
 public:
  struct Options {
    CovarianceAlgorithmType algorithm_type = SPARSE_QR;
    SparseLinearAlgebraLibraryType sparse_linear_algebra_library_type =
        EIGEN_SPARSE;
    int num_threads = 1;
    int min_reciprocal_condition_number = 0;  // unused compat placeholder
    double null_space_rank = 0;
    bool apply_loss_function = true;
  };

  explicit Covariance(const Options& options);
  Covariance() : Covariance(Options()) {}

  // Compute covariance blocks for the requested (param_block_1, param_block_2)
  // pairs.
  bool Compute(
      const std::vector<std::pair<const double*, const double*>>&
          covariance_blocks,
      Problem* problem);

  // Extract the covariance matrix in tangent space for a single block or list
  // of blocks into row-major buffer `covariance_matrix`.
  bool GetCovarianceMatrixInTangentSpace(
      const std::vector<const double*>& parameter_blocks,
      double* covariance_matrix) const;

  bool GetCovarianceBlockInTangentSpace(const double* parameter_block1,
                                        const double* parameter_block2,
                                        double* covariance_block) const;

 private:
  struct BlockKey {
    const double* a;
    const double* b;
    bool operator==(const BlockKey& o) const { return a == o.a && b == o.b; }
  };
  struct BlockKeyHash {
    size_t operator()(const BlockKey& k) const {
      size_t h1 = std::hash<const double*>{}(k.a);
      size_t h2 = std::hash<const double*>{}(k.b);
      return h1 ^ (h2 * 0x9e3779b97f4a7c15ULL + (h1 << 6) + (h1 >> 2));
    }
  };

  Options options_;
  std::unordered_map<const double*, int> block_tangent_size_;
  std::unordered_map<BlockKey, std::vector<double>, BlockKeyHash> cov_blocks_;
};

}  // namespace opt
}  // namespace theia

#endif  // THEIA_OPT_COVARIANCE_H_
