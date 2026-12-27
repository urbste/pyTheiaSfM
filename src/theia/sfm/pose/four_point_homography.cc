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

#include "theia/sfm/pose/four_point_homography.h"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/LU>
#include <Eigen/QR>
#include <Eigen/SVD>
#include <cmath>
#include <glog/logging.h>
#include <vector>

#include "theia/sfm/pose/util.h"

namespace theia {
using Eigen::Map;
using Eigen::Matrix;
using Eigen::Matrix3d;
using Eigen::Vector2d;
using Eigen::Vector3d;

namespace {

inline Matrix<double, 2, 9> CreateActionConstraint(const Vector2d& img1_point,
                                                   const Vector2d& img2_point) {
  Matrix<double, 2, 9> constraint;
  constraint << Eigen::RowVector3d::Zero(), -img1_point.transpose(), -1.0,
      img1_point.transpose() * img2_point.y(), img2_point.y(),
      img1_point.transpose(), 1.0, Eigen::RowVector3d::Zero(),
      -img1_point.transpose() * img2_point.x(), -img2_point.x();

  return constraint;
}

bool NormalizeFourPoints(const std::vector<Vector2d>& image_points,
                         Vector2d normalized_points[4],
                         Matrix3d* normalization_matrix,
                         Matrix3d* inv_normalization_matrix) {
  const Vector2d centroid =
      0.25 * (image_points[0] + image_points[1] + image_points[2] +
              image_points[3]);
  double sum_sq = 0.0;
  for (int i = 0; i < 4; ++i) {
    normalized_points[i] = image_points[i] - centroid;
    sum_sq += normalized_points[i].squaredNorm();
  }
  if (sum_sq <= 0.0) {
    return false;
  }

  const double rms_mean_dist = std::sqrt(0.25 * sum_sq);
  const double scale = std::sqrt(2.0) / rms_mean_dist;
  for (int i = 0; i < 4; ++i) {
    normalized_points[i] *= scale;
  }

  if (normalization_matrix != nullptr) {
    *normalization_matrix << scale, 0.0, -scale * centroid.x(), 0.0, scale,
        -scale * centroid.y(), 0.0, 0.0, 1.0;
  }
  if (inv_normalization_matrix != nullptr) {
    const double inv_scale = 1.0 / scale;
    *inv_normalization_matrix << inv_scale, 0.0, centroid.x(), 0.0, inv_scale,
        centroid.y(), 0.0, 0.0, 1.0;
  }
  return true;
}

}  // namespace

// Normalized DLT method to compute the homography H that maps image points in
// image_1 to image_2 via x' = Hx (where x is in image 1 and x' is in image
// 2). The DLT algorithm implemented is from Algorithm 4.2 in Hartley and
// Zisserman (page 109).
bool FourPointHomography(const std::vector<Vector2d>& image_1_points,
                         const std::vector<Vector2d>& image_2_points,
                         Matrix3d* homography) {
  CHECK_GE(image_1_points.size(), 4);
  CHECK_EQ(image_1_points.size(), image_2_points.size());

  // Fast zero-heap-allocation path for the minimal 4-point RANSAC case.
  if (image_1_points.size() == 4) {
    Vector2d norm_image_1_points[4];
    Vector2d norm_image_2_points[4];
    Matrix3d norm_image_1_mat;
    Matrix3d inv_norm_image_2_mat;
    if (!NormalizeFourPoints(image_1_points,
                             norm_image_1_points,
                             &norm_image_1_mat,
                             nullptr) ||
        !NormalizeFourPoints(image_2_points,
                             norm_image_2_points,
                             nullptr,
                             &inv_norm_image_2_mat)) {
      return false;
    }

    // Build A^T (9x8) directly so HouseholderQR extracts the exact unit-norm
    // right nullvector of A (column 8 of Q) without squaring condition number,
    // without assuming H(2,2) != 0, and without JacobiSVD or heap allocations.
    Matrix<double, 9, 8> action_matrix_t;
    for (int i = 0; i < 4; ++i) {
      const double x1 = norm_image_1_points[i].x();
      const double y1 = norm_image_1_points[i].y();
      const double x2 = norm_image_2_points[i].x();
      const double y2 = norm_image_2_points[i].y();
      action_matrix_t.col(2 * i) << 0.0, 0.0, 0.0, -x1, -y1, -1.0, x1 * y2,
          y1 * y2, y2;
      action_matrix_t.col(2 * i + 1) << x1, y1, 1.0, 0.0, 0.0, 0.0, -x1 * x2,
          -y1 * x2, -x2;
    }

    const Eigen::HouseholderQR<Matrix<double, 9, 8>> qr(action_matrix_t);
    if (qr.matrixQR().topRows<8>().diagonal().cwiseAbs().minCoeff() < 1e-12) {
      return false;
    }

    Matrix<double, 9, 1> e8 = Matrix<double, 9, 1>::Zero();
    e8(8) = 1.0;
    const Matrix<double, 9, 1> null_vector = qr.householderQ() * e8;

    *homography = inv_norm_image_2_mat *
                  Eigen::Map<const Matrix3d>(null_vector.data()).transpose() *
                  norm_image_1_mat;
    return true;
  }

  // General overdetermined (> 4 points) path.
  std::vector<Vector2d> norm_image_1_points, norm_image_2_points;
  Matrix3d norm_image_1_mat, norm_image_2_mat;
  NormalizeImagePoints(image_1_points, &norm_image_1_points, &norm_image_1_mat);
  NormalizeImagePoints(image_2_points, &norm_image_2_points, &norm_image_2_mat);

  // Create the constraint matrix based on x' = Hx (Eq. 4.1 in Hartley and
  // Zisserman).
  Matrix<double, Eigen::Dynamic, 9> action_matrix(2 * image_1_points.size(), 9);
  for (int i = 0; i < image_1_points.size(); i++) {
    action_matrix.block<2, 9>(2 * i, 0) =
        CreateActionConstraint(norm_image_1_points[i], norm_image_2_points[i]);
  }

  const Matrix<double, 9, 1> null_vector =
      (action_matrix.transpose() * action_matrix)
          .jacobiSvd<Eigen::ComputeFullV>()
          .matrixV()
          .rightCols<1>();

  *homography = norm_image_2_mat.inverse() *
                Eigen::Map<const Matrix3d>(null_vector.data()).transpose() *
                norm_image_1_mat;
  return true;
}

}  // namespace theia
