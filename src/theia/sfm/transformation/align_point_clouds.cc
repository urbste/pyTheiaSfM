// Copyright (C) 2013 The Regents of the University of California (Regents).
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

#include "theia/sfm/transformation/align_point_clouds.h"

#include <Eigen/Dense>
#include <glog/logging.h>
#include <limits>
#include <Sophus/sophus/sim3.hpp>

#include "theia/opt/cost_function.h"
#include "theia/opt/loss_function.h"
#include "theia/opt/problem.h"
#include "theia/opt/solver.h"
#include "theia/sfm/transformation/alignment_error.h"

namespace theia {
namespace {

// Ratio of the second to the first singular value of the cross correlation below
// which points count as collinear (a width of about 1e-5 of the length).
constexpr double kMinSingularValueRatio = 1e-10;

// False if the points coincide up to the rounding errors of their coordinates.
// |mean_squared_spread| is the mean squared distance to the centroid.
template <typename Points>
bool HasExtent(const Points& points, const double mean_squared_spread) {
  const double rounding = 1000.0 * std::numeric_limits<double>::epsilon() *
                          points.cwiseAbs().maxCoeff();
  return mean_squared_spread > rounding * rounding;
}

}  // namespace

bool AlignPointCloudsUmeyama(const std::vector<Eigen::Vector3d>& left,
                             const std::vector<Eigen::Vector3d>& right,
                             Eigen::Matrix3d* rotation,
                             Eigen::Vector3d* translation,
                             double* scale) {
  std::vector<double> weights(left.size(), 1.0);
  return AlignPointCloudsUmeyamaWithWeights(
      left, right, weights, rotation, translation, scale);
}

bool AlignPointCloudsUmeyamaWithWeights(
    const std::vector<Eigen::Vector3d>& left,
    const std::vector<Eigen::Vector3d>& right,
    const std::vector<double>& weights,
    Eigen::Matrix3d* rotation,
    Eigen::Vector3d* translation,
    double* scale) {
  CHECK_EQ(left.size(), right.size());
  CHECK_EQ(left.size(), weights.size());
  CHECK_NOTNULL(rotation);
  CHECK_NOTNULL(translation);
  CHECK_NOTNULL(scale);

  // Fill outputs (useful when it fails)
  *scale = 1.0;
  *translation = Eigen::Vector3d::Zero();
  *rotation = Eigen::Matrix3d::Identity();

  const size_t num_points = left.size();
  if (num_points == 0 || right.size() != num_points ||
      weights.size() != num_points) {
    LOG(WARNING) << "Point cloud alignment needs two non-empty point sets and "
                    "one weight per point pair.";
    return false;
  }
  Eigen::Map<const Eigen::Matrix<double, 3, Eigen::Dynamic> > left_points(
      left[0].data(), 3, num_points);
  Eigen::Map<const Eigen::Matrix<double, 3, Eigen::Dynamic> > right_points(
      right[0].data(), 3, num_points);

  // The centroids are summed relative to the first point, which keeps them
  // accurate for points far from the origin (e.g. UTM coordinates).
  Eigen::Vector3d left_centroid, right_centroid;
  left_centroid.setZero();
  right_centroid.setZero();
  double weights_sum = 0.0;
  for (size_t i = 0; i < num_points; i++) {
    CHECK_GE(weights[i], 0)
        << "The point weight must be greater or equal to zero.";
    weights_sum += weights[i];
    left_centroid += (left[i] - left[0]) * weights[i];
    right_centroid += (right[i] - right[0]) * weights[i];
  }
  // Check if the sum is valid
  CHECK_GT(weights_sum, 0) << "The sum of weights must be greater than zero.";

  left_centroid = left[0] + left_centroid / weights_sum;
  right_centroid = right[0] + right_centroid / weights_sum;

  double sigma = 0.0;
  for (size_t i = 0; i < num_points; i++) {
    sigma += (left[i] - left_centroid).squaredNorm() * weights[i];
  }
  sigma /= weights_sum;

  // Calculate cross correlation matrix based on the points shifted about the
  // centroid.
  Eigen::Matrix3d cross_correlation = Eigen::Matrix3d::Zero();
  for (int i = 0; i < num_points; i++) {
    cross_correlation += weights[i] * (left_points.col(i) - left_centroid) *
                         (right_points.col(i) - right_centroid).transpose();
  }
  cross_correlation /= weights_sum;

  // Compute SVD decomposition of the cross correlation.
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(
      cross_correlation.transpose(), Eigen::ComputeFullU | Eigen::ComputeFullV);

  const Eigen::Matrix3d& umatrix = svd.matrixU();
  const Eigen::Matrix3d& vtmatrix = svd.matrixV().transpose();
  const Eigen::Vector3d& singular_values = svd.singularValues();

  // The rotation is determined if the cross correlation has at least rank 2,
  // which includes coplanar points. It is not for collinear or coincident
  // points. Both tests are independent of the unit of the coordinates.
  double right_sigma = 0.0;
  for (size_t i = 0; i < num_points; i++) {
    right_sigma += (right[i] - right_centroid).squaredNorm() * weights[i];
  }
  right_sigma /= weights_sum;
  if (!HasExtent(left_points, sigma) || !HasExtent(right_points, right_sigma) ||
      !(singular_values(1) > kMinSingularValueRatio * singular_values(0))) {
    LOG(WARNING) << "Degenerate point clouds (collinear or coincident points). "
                    "Returning the identity transformation.";
    return false;
  }

  const double det = umatrix.determinant() * vtmatrix.determinant();
  Eigen::Matrix3d s = Eigen::Matrix3d::Identity();
  s(2, 2) = det > 0 ? 1 : -1;

  *scale =
      (singular_values(0) + singular_values(1) + s(2, 2) * singular_values(2)) /
      sigma;
  *rotation = umatrix * s * vtmatrix;
  *translation = right_centroid - (*scale) * (*rotation) * left_centroid;
  return true;
}

// SIM3 Alignment with Initial Umeyama + Ceres Optimization
// 
// This approach uses a two-stage alignment:
// 1. Initial alignment using robust Umeyama algorithm for coarse alignment
// 2. Fine optimization using Ceres Solver for precise alignment
// 
// This is more robust than using Ceres alone, especially for large transformations
// or when the initial guess is poor.

Sim3AlignmentSummary OptimizeAlignmentSim3(
    const std::vector<Eigen::Vector3d>& source_points,
    const std::vector<Eigen::Vector3d>& target_points,
    const Sim3AlignmentOptions& options) {
  
  Sim3AlignmentSummary summary;
  
  if (source_points.size() != target_points.size()) {
    LOG(ERROR) << "Source and target point clouds must have the same size.";
    return summary;
  }
  if (source_points.size() == 0) {
    LOG(ERROR) << "Point clouds cannot be empty.";
    return summary;
  }
  
  // SIM3 parameters in Sophus tangent space (log of the transformation). The
  // optimization below starts from this initial guess.
  Sophus::Vector7d sim3_params;

  // If initial guess is provided, use it
  if (options.initial_sim3_params) {
    sim3_params = *options.initial_sim3_params;
  } else {
    // Use robust Umeyama for initial alignment
    Eigen::Matrix3d rotation;
    Eigen::Vector3d translation;
    double scale;
    
    // Use weighted Umeyama with robust weights
    std::vector<double> weights(source_points.size(), 1.0);
    AlignPointCloudsUmeyamaWithWeights(source_points, target_points, weights, 
                                      &rotation, &translation, &scale);
    
    // Convert to SIM3 tangent-space parameters.
    sim3_params = Sim3FromRotationTranslationScale(rotation, translation, scale);
  }
  summary.sim3_params = sim3_params;
  summary.success = true;
  
  if (options.perform_optimization) {
    // Create optimization problem
    theia::opt::Problem problem;
    
    // Add point-to-point residuals
    for (size_t i = 0; i < source_points.size(); ++i) {
      theia::opt::CostFunction* cost_function = nullptr;
      double point_weight = 1.0;  // Default weight
      
      // Use individual point weights if provided (higher weight = higher confidence)
      if (options.point_weights && i < options.point_weights->size()) {
        point_weight = (*options.point_weights)[i];
      } else {
        // Fall back to global point weight if no individual weights provided
        point_weight = options.point_weight;
      }
      
      switch (options.alignment_type) {
        case Sim3AlignmentType::POINT_TO_POINT:
          cost_function = Sim3PointToPointError::Create(
              source_points[i], target_points[i], point_weight);
          break;
          
        case Sim3AlignmentType::ROBUST_POINT_TO_POINT:
          cost_function = Sim3PointToPointError::Create(
              source_points[i], target_points[i], point_weight);
          break;
          
        case Sim3AlignmentType::POINT_TO_PLANE:
          if (options.target_normals && i < options.target_normals->size()) {
            cost_function = Sim3PointToPlaneError::Create(
                source_points[i], target_points[i], 
                (*options.target_normals)[i], point_weight);
          } else {
            LOG(WARNING) << "Target normals not provided for point-to-plane alignment. "
                        << "Falling back to point-to-point.";
            cost_function = Sim3PointToPointError::Create(
                source_points[i], target_points[i], point_weight);
          }
          break;
          
        default:
          LOG(FATAL) << "Unknown alignment type.";
          break;
      }
      
      if (cost_function) {
        // Use Huber loss function for robust alignment
        theia::opt::LossFunction* loss_function = nullptr;
        if (options.alignment_type == Sim3AlignmentType::ROBUST_POINT_TO_POINT) {
          loss_function = new theia::opt::HuberLoss(options.huber_threshold);
        }
        
        problem.AddResidualBlock(cost_function, loss_function, sim3_params.data());
      }
    }
      
    // Set up solver options
    theia::opt::Solver::Options solver_options;
    solver_options.linear_solver_type = options.linear_solver_type;
    solver_options.minimizer_type = options.minimizer_type;
    solver_options.max_num_iterations = options.max_iterations;
    solver_options.minimizer_progress_to_stdout = options.verbose;
    
    // Solve the problem
    theia::opt::Solver::Summary solver_summary;
    theia::opt::Solve(solver_options, &problem, &solver_summary);
    
    // Fill summary
    summary.success =
        solver_summary.termination_type == theia::opt::CONVERGENCE;
    summary.final_cost = solver_summary.final_cost;
    summary.num_iterations = solver_summary.iterations.size();
    summary.sim3_params = sim3_params;
    
    // Compute final alignment error
    Sophus::Sim3d final_transformation = Sophus::Sim3d::exp(sim3_params);
    double total_error = 0.0;
    for (size_t i = 0; i < source_points.size(); ++i) {
      Eigen::Vector3d transformed_point = final_transformation * source_points[i];
      total_error += (transformed_point - target_points[i]).norm();
    }
    summary.alignment_error = total_error / source_points.size();
  }
  return summary;
}

// Utility functions for converting between different representations

Sophus::Vector7d Sim3FromRotationTranslationScale(
    const Eigen::Matrix3d& rotation,
    const Eigen::Vector3d& translation,
    double scale) {
  
  // Create SIM3 using the correct constructor
  Sophus::Sim3d sim3(Sophus::RxSO3d(scale, rotation), translation);
  
  // Return the 7-parameter representation
  return sim3.log();
}

void Sim3ToRotationTranslationScale(
    const Sophus::Vector7d& sim3_params,
    Eigen::Matrix3d* rotation,
    Eigen::Vector3d* translation,
    double* scale) {
  
  CHECK_NOTNULL(rotation);
  CHECK_NOTNULL(translation);
  CHECK_NOTNULL(scale);
  
  // Create SIM3 from the 7-parameter representation
  Sophus::Sim3d sim3 = Sophus::Sim3d::exp(sim3_params);
  
  // Extract components
  *rotation = sim3.rotationMatrix();
  *translation = sim3.translation();
  *scale = sim3.scale();
}
}  // namespace theia
