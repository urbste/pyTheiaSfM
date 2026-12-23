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

#include "theia/sfm/bundle_adjustment/optimize_relative_position_with_known_rotation.h"

#include <Eigen/Core>
#include <algorithm>
#include <glog/logging.h>
#include <limits>
#include <vector>

#include "theia/math/rotation_utils.h"

#include "theia/matching/feature_correspondence.h"
#include "theia/math/util.h"
#include "theia/sfm/triangulation/triangulation.h"

namespace theia {
namespace {

// Creates the constraint matrix such that ||A * t|| is minimized, where A is
// R_i * f_i x R_j * f_j. Given known rotations, we can solve for the
// relative translation from this constraint matrix.
void CreateConstraintMatrix(
    const std::vector<FeatureCorrespondence>& correspondences,
    const Eigen::Vector3d& rotation1,
    const Eigen::Vector3d& rotation2,
    Eigen::MatrixXd* constraint_matrix) {
  constraint_matrix->resize(3, correspondences.size());

  Eigen::Matrix3d rotation_matrix1;
  theia::AngleAxisToRotationMatrix(
      rotation1.data(), theia::ColumnMajorAdapter3x3(rotation_matrix1.data()));
  Eigen::Matrix3d rotation_matrix2;
  theia::AngleAxisToRotationMatrix(
      rotation2.data(), theia::ColumnMajorAdapter3x3(rotation_matrix2.data()));

  // Unit bearing vectors, so that every correspondence has the same leverage
  // regardless of where it lies in the image.
  for (int i = 0; i < correspondences.size(); i++) {
    const Eigen::Vector3d rotated_feature1 =
        rotation_matrix1.transpose() *
        correspondences[i].feature1.point_.homogeneous().normalized();
    const Eigen::Vector3d rotated_feature2 =
        rotation_matrix2.transpose() *
        correspondences[i].feature2.point_.homogeneous().normalized();

    constraint_matrix->col(i) =
        rotated_feature2.cross(rotated_feature1).transpose() *
        rotation_matrix1.transpose();
  }
}

// Determines if the majority of the points are in front of the cameras. This is
// useful for determining the sign of the relative position. Returns true if
// more than 50% of correspondences are in front of both cameras and false
// otherwise.
bool MajorityOfPointsInFrontOfCameras(
    const std::vector<FeatureCorrespondence>& correspondences,
    const Eigen::Vector3d& rotation1,
    const Eigen::Vector3d& rotation2,
    const Eigen::Vector3d& relative_position) {
  // Compose the relative rotation.
  Eigen::Matrix3d rotation_matrix1, rotation_matrix2;
  theia::AngleAxisToRotationMatrix(
      rotation1.data(), theia::ColumnMajorAdapter3x3(rotation_matrix1.data()));
  theia::AngleAxisToRotationMatrix(
      rotation2.data(), theia::ColumnMajorAdapter3x3(rotation_matrix2.data()));
  const Eigen::Matrix3d relative_rotation_matrix =
      rotation_matrix2 * rotation_matrix1.transpose();

  // Tests all points for cheirality.
  int num_points_in_front_of_cameras = 0;
  for (const FeatureCorrespondence& match : correspondences) {
    if (IsTriangulatedPointInFrontOfCameras(
            match, relative_rotation_matrix, relative_position)) {
      ++num_points_in_front_of_cameras;
    }
  }

  return num_points_in_front_of_cameras > (correspondences.size() / 2);
}

// Residuals larger than this multiple of the median residual are treated as
// outliers (about 3.4 standard deviations for Gaussian noise).
constexpr double kOutlierResidualRatio = 5.0;

double MedianResidual(const Eigen::VectorXd& residuals) {
  std::vector<double> values(residuals.data(),
                             residuals.data() + residuals.size());
  std::nth_element(
      values.begin(), values.begin() + values.size() / 2, values.end());
  return values[values.size() / 2];
}

// Returns the unit vector t that minimizes the sum of weights * (a_i * t)^2.
Eigen::Vector3d WeightedNullVector(const Eigen::Matrix3Xd& constraint_matrix,
                                   const Eigen::VectorXd& weights) {
  const Eigen::Matrix3d lhs = constraint_matrix * weights.asDiagonal() *
                              constraint_matrix.transpose();
  return lhs.jacobiSvd<Eigen::ComputeFullU>().matrixU().rightCols<1>();
}

// Trimmed L1 minimization of |a_i * t| with IRLS, starting from the given
// direction. Gross outliers get no weight.
Eigen::Vector3d RefineDirection(const Eigen::Matrix3Xd& constraint_matrix,
                                const Eigen::Vector3d& initial_direction) {
  static const int kMaxIterations = 100;
  static const double kMinResidual = 1e-7;
  static const double kConvergence = 1e-12;

  Eigen::Vector3d direction = initial_direction;
  Eigen::VectorXd weights(constraint_matrix.cols());
  for (int i = 0; i < kMaxIterations; i++) {
    const Eigen::VectorXd residuals =
        (constraint_matrix.transpose() * direction).cwiseAbs();
    const double max_residual = std::max(
        kOutlierResidualRatio * MedianResidual(residuals), kMinResidual);
    for (int j = 0; j < weights.size(); j++) {
      weights[j] = residuals[j] > max_residual
                       ? 0.0
                       : 1.0 / std::max(residuals[j], kMinResidual);
    }
    const Eigen::Vector3d new_direction =
        WeightedNullVector(constraint_matrix, weights);
    const double change = 1.0 - std::abs(new_direction.dot(direction));
    direction = new_direction;
    if (change < kConvergence) {
      break;
    }
  }
  return direction;
}

}  // namespace

// Given known camera rotations and feature correspondences, this method solves
// for the relative translation that optimizes the epipolar error
// f_i * E * f_j^t = 0.
//
// The correspondences may contain outliers, e.g. when they are collected from
// tracks, and the cost has local minima. IRLS is therefore started both from the
// least squares solution and from the incoming estimate in relative_position
// (ignored if zero or not finite), and the solution with the smaller truncated
// L1 cost is kept.
bool OptimizeRelativePositionWithKnownRotation(
    const std::vector<FeatureCorrespondence>& correspondences,
    const Eigen::Vector3d& rotation1,
    const Eigen::Vector3d& rotation2,
    Eigen::Vector3d* relative_position) {
  CHECK_NOTNULL(relative_position);
  if (correspondences.empty()) {
    return false;
  }

  // Create the constraint matrix from the known correspondences and rotations.
  Eigen::MatrixXd dynamic_constraint_matrix;
  CreateConstraintMatrix(
      correspondences, rotation1, rotation2, &dynamic_constraint_matrix);
  const Eigen::Matrix3Xd constraint_matrix = dynamic_constraint_matrix;

  std::vector<Eigen::Vector3d> candidates;
  candidates.push_back(RefineDirection(
      constraint_matrix,
      WeightedNullVector(constraint_matrix,
                         Eigen::VectorXd::Ones(constraint_matrix.cols()))));
  if (relative_position->allFinite() && relative_position->norm() > 1e-12) {
    candidates.push_back(RefineDirection(constraint_matrix,
                                         relative_position->normalized()));
  }

  // Compare the candidates with a common truncation threshold.
  double min_median = std::numeric_limits<double>::max();
  for (const Eigen::Vector3d& candidate : candidates) {
    min_median = std::min(
        min_median,
        MedianResidual(
            (constraint_matrix.transpose() * candidate).cwiseAbs()));
  }
  const double max_residual = kOutlierResidualRatio * min_median;
  double best_cost = std::numeric_limits<double>::max();
  for (const Eigen::Vector3d& candidate : candidates) {
    const double cost = (constraint_matrix.transpose() * candidate)
                            .cwiseAbs()
                            .cwiseMin(max_residual)
                            .sum();
    if (cost < best_cost) {
      best_cost = cost;
      *relative_position = candidate;
    }
  }

  // The position solver above does not consider the sign of the relative
  // position. We can determine the sign by choosing the sign that puts the most
  // points in front of the camera.
  if (!MajorityOfPointsInFrontOfCameras(
          correspondences, rotation1, rotation2, *relative_position)) {
    *relative_position *= -1.0;
  }

  return true;
}

}  // namespace theia
