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

#include "theia/sfm/pose/seven_point_fundamental_matrix.h"

#include <Eigen/Core>
#include <Eigen/LU>
#include <algorithm>
#include <cmath>
#include <glog/logging.h>
#include <vector>

#include "theia/sfm/pose/util.h"

namespace theia {

using Eigen::Matrix;

namespace {

constexpr double kPi = 3.14159265358979323846;

bool NormalizeSevenPoints(const std::vector<Eigen::Vector2d>& image_points,
                          Eigen::Vector2d normalized_points[7],
                          Eigen::Matrix3d* normalization_matrix) {
  Eigen::Vector2d centroid = Eigen::Vector2d::Zero();
  for (int i = 0; i < 7; ++i) {
    centroid += image_points[i];
  }
  centroid /= 7.0;

  double sum_sq = 0.0;
  for (int i = 0; i < 7; ++i) {
    normalized_points[i] = image_points[i] - centroid;
    sum_sq += normalized_points[i].squaredNorm();
  }
  if (sum_sq <= 0.0) {
    return false;
  }

  const double rms_mean_dist = std::sqrt(sum_sq / 7.0);
  const double norm_factor = std::sqrt(2.0) / rms_mean_dist;
  *normalization_matrix << norm_factor, 0.0, -norm_factor * centroid.x(), 0.0,
      norm_factor, -norm_factor * centroid.y(), 0.0, 0.0, 1.0;

  for (int i = 0; i < 7; ++i) {
    normalized_points[i] *= norm_factor;
  }
  return true;
}

int SolveQuadraticReal(const double a,
                       const double b,
                       const double c,
                       double roots[2]) {
  const double scale = std::max({std::abs(a), std::abs(b), std::abs(c)});
  if (!std::isfinite(scale) || scale == 0.0) {
    return 0;
  }
  if (std::abs(a) <= 1e-15 * scale) {
    if (std::abs(b) <= 1e-15 * scale) {
      return 0;
    }
    roots[0] = -c / b;
    return 1;
  }
  const double disc = b * b - 4.0 * a * c;
  if (disc < -1e-12 * scale * scale) {
    return 0;
  }
  if (disc <= 0.0) {
    roots[0] = -0.5 * b / a;
    return 1;
  }
  const double sqrt_disc = std::sqrt(disc);
  const double q = -0.5 * (b + (b >= 0.0 ? sqrt_disc : -sqrt_disc));
  if (q == 0.0) {
    roots[0] = 0.0;
    return 1;
  }
  roots[0] = q / a;
  roots[1] = c / q;
  return 2;
}

double PolishCubicRoot(const double b,
                       const double c,
                       const double d,
                       double x) {
  double f = ((x + b) * x + c) * x + d;
  for (int iter = 0; iter < 4; ++iter) {
    const double df = (3.0 * x + 2.0 * b) * x + c;
    if (std::abs(df) < 1e-15) {
      break;
    }
    const double dx = f / df;
    const double x_new = x - dx;
    const double f_new = ((x_new + b) * x_new + c) * x_new + d;
    if (!std::isfinite(f_new) || std::abs(f_new) >= std::abs(f)) {
      break;
    }
    x = x_new;
    f = f_new;
    if (std::abs(dx) <= 1e-14 * std::max(1.0, std::abs(x))) {
      break;
    }
  }
  return x;
}

// Solves a*x^3 + b*x^2 + c*x + d = 0 for real roots using Cardano/Viete with
// Newton-Raphson polishing. Returns the number of real roots (0..3).
int SolveCubicReal(const double a,
                   const double b,
                   const double c,
                   const double d,
                   double roots[3]) {
  const double scale =
      std::max({std::abs(a), std::abs(b), std::abs(c), std::abs(d)});
  if (!std::isfinite(scale) || scale == 0.0) {
    return 0;
  }
  if (std::abs(a) <= 1e-15 * scale) {
    return SolveQuadraticReal(b, c, d, roots);
  }

  const double inv_a = 1.0 / a;
  const double b1 = b * inv_a;
  const double c1 = c * inv_a;
  const double d1 = d * inv_a;

  const double Q = (b1 * b1 - 3.0 * c1) / 9.0;
  const double R =
      (2.0 * b1 * b1 * b1 - 9.0 * b1 * c1 + 27.0 * d1) / 54.0;
  const double Q3 = Q * Q * Q;
  const double R2 = R * R;
  const double b1_div_3 = b1 / 3.0;

  if (R2 < Q3) {
    const double sqrt_Q = std::sqrt(Q);
    const double arg =
        std::max(-1.0, std::min(1.0, R / (sqrt_Q * Q)));
    const double theta = std::acos(arg);
    const double minus_two_sqrt_Q = -2.0 * sqrt_Q;
    roots[0] = PolishCubicRoot(
        b1, c1, d1, minus_two_sqrt_Q * std::cos(theta / 3.0) - b1_div_3);
    roots[1] = PolishCubicRoot(
        b1,
        c1,
        d1,
        minus_two_sqrt_Q * std::cos((theta + 2.0 * kPi) / 3.0) - b1_div_3);
    roots[2] = PolishCubicRoot(
        b1,
        c1,
        d1,
        minus_two_sqrt_Q * std::cos((theta - 2.0 * kPi) / 3.0) - b1_div_3);
    return 3;
  }

  const double sqrt_diff = std::sqrt(std::max(0.0, R2 - Q3));
  const double A =
      -std::copysign(1.0, R) * std::cbrt(std::abs(R) + sqrt_diff);
  const double B = (A != 0.0) ? (Q / A) : 0.0;
  const double x0 = PolishCubicRoot(b1, c1, d1, (A + B) - b1_div_3);
  roots[0] = x0;

  // Deflate by (x - x0) to recover any repeated or near-double real roots.
  const double u = b1 + x0;
  const double v = c1 + x0 * u;
  const double disc2 = u * u - 4.0 * v;
  const double tol2 = 1e-12 * std::max(1.0, u * u + std::abs(v));
  if (disc2 >= -tol2) {
    const double sd = std::sqrt(std::max(0.0, disc2));
    roots[1] = PolishCubicRoot(b1, c1, d1, 0.5 * (-u + sd));
    if (sd > 0.0) {
      roots[2] = PolishCubicRoot(b1, c1, d1, 0.5 * (-u - sd));
      return 3;
    }
    return 2;
  }
  return 1;
}

// Sets up the constraint y^t * F * x = 0 such that M * F_v = 0 where M is a 7x9
// matrix and F_v is the vector containing the entries of F.
Matrix<double, 7, 9> SetupEpipolarConstraint(
    const Eigen::Vector2d image1_points[7],
    const Eigen::Vector2d image2_points[7]) {
  Matrix<double, 7, 9> epipolar_constraint;
  for (int i = 0; i < 7; i++) {
    // Fill matrix with the epipolar constraint from q'_t*E*q = 0. Where q is
    // from the first image, and q' is from the second.
    epipolar_constraint.row(i) << image2_points[i].x() * image1_points[i].x(),
        image2_points[i].y() * image1_points[i].x(), image1_points[i].x(),
        image2_points[i].x() * image1_points[i].y(),
        image2_points[i].y() * image1_points[i].y(), image1_points[i].y(),
        image2_points[i].x(), image2_points[i].y(), 1.0;
  }

  return epipolar_constraint;
}

}  // namespace

bool SevenPointFundamentalMatrix(
    const std::vector<Eigen::Vector2d>& image1_points,
    const std::vector<Eigen::Vector2d>& image2_points,
    std::vector<Eigen::Matrix3d>* fundamental_matrices) {
  CHECK_EQ(image1_points.size(), 7);
  CHECK_EQ(image2_points.size(), 7);
  CHECK_NOTNULL(fundamental_matrices)->clear();

  // Normalize the image points on the stack.
  Eigen::Vector2d norm_img1_points[7];
  Eigen::Vector2d norm_img2_points[7];
  Eigen::Matrix3d img1_norm_mat, img2_norm_mat;
  if (!NormalizeSevenPoints(image1_points, norm_img1_points, &img1_norm_mat) ||
      !NormalizeSevenPoints(image2_points, norm_img2_points, &img2_norm_mat)) {
    return false;
  }

  const Matrix<double, 7, 9> epipolar_constraint =
      SetupEpipolarConstraint(norm_img1_points, norm_img2_points);

  const Eigen::FullPivLU<Matrix<double, 7, 9> > lu(epipolar_constraint);
  if (lu.dimensionOfKernel() != 2) {
    return false;
  }

  // Represent F in terms of its null space such that F = x * F1' + (1 - x) * F2
  // where F1 and F2 are vectors in the null space of F. Note that this can also
  // be parameterized such that:
  //   F = x * F1' + (1 - x) * F2 = x * (F1' - F2) + F2 = x * F1 + F2.
  const Matrix<double, 9, 2>& null_space = lu.kernel();
  const Matrix<double, 9, 1> F1_vec = null_space.col(0) - null_space.col(1);
  const Eigen::Map<const Eigen::Matrix3d> F1(F1_vec.data());
  const Eigen::Map<const Eigen::Matrix3d> F2(null_space.col(1).data());

  // Cubic equation resulting from det(x * F1 + F2) = c3*x^3 + c2*x^2 + c1*x + c0 = 0.
  const double c0 =
      -(F2(1, 2) * F2(2, 1) - F2(1, 1) * F2(2, 2)) * F2(0, 0) +
      (F2(0, 2) * F2(2, 1) - F2(0, 1) * F2(2, 2)) * F2(1, 0) -
      (F2(0, 2) * F2(1, 1) - F2(0, 1) * F2(1, 2)) * F2(2, 0);
  const double c1 =
      -(F2(1, 2) * F2(2, 1) - F2(1, 1) * F2(2, 2)) * F1(0, 0) +
      (F2(0, 2) * F2(2, 1) - F2(0, 1) * F2(2, 2)) * F1(1, 0) -
      (F2(0, 2) * F2(1, 1) - F2(0, 1) * F2(1, 2)) * F1(2, 0) +
      (F1(2, 2) * F2(1, 1) - F1(2, 1) * F2(1, 2) - F1(1, 2) * F2(2, 1) +
       F1(1, 1) * F2(2, 2)) *
          F2(0, 0) -
      (F1(2, 2) * F2(0, 1) - F1(2, 1) * F2(0, 2) - F1(0, 2) * F2(2, 1) +
       F1(0, 1) * F2(2, 2)) *
          F2(1, 0) +
      (F1(1, 2) * F2(0, 1) - F1(1, 1) * F2(0, 2) - F1(0, 2) * F2(1, 1) +
       F1(0, 1) * F2(1, 2)) *
          F2(2, 0);
  const double c2 =
      (F1(2, 2) * F2(1, 1) - F1(2, 1) * F2(1, 2) - F1(1, 2) * F2(2, 1) +
       F1(1, 1) * F2(2, 2)) *
          F1(0, 0) -
      (F1(2, 2) * F2(0, 1) - F1(2, 1) * F2(0, 2) - F1(0, 2) * F2(2, 1) +
       F1(0, 1) * F2(2, 2)) *
          F1(1, 0) +
      (F1(1, 2) * F2(0, 1) - F1(1, 1) * F2(0, 2) - F1(0, 2) * F2(1, 1) +
       F1(0, 1) * F2(1, 2)) *
          F1(2, 0) -
      (F1(1, 2) * F1(2, 1) - F1(1, 1) * F1(2, 2)) * F2(0, 0) +
      (F1(0, 2) * F1(2, 1) - F1(0, 1) * F1(2, 2)) * F2(1, 0) -
      (F1(0, 2) * F1(1, 1) - F1(0, 1) * F1(1, 2)) * F2(2, 0);
  const double c3 =
      -(F1(1, 2) * F1(2, 1) - F1(1, 1) * F1(2, 2)) * F1(0, 0) +
      (F1(0, 2) * F1(2, 1) - F1(0, 1) * F1(2, 2)) * F1(1, 0) -
      (F1(0, 2) * F1(1, 1) - F1(0, 1) * F1(1, 2)) * F1(2, 0);

  // Solve the cubic equation for real roots x on the stack.
  double roots[3];
  const int num_roots = SolveCubicReal(c3, c2, c1, c0, roots);

  fundamental_matrices->reserve(num_roots);
  for (int i = 0; i < num_roots; ++i) {
    // Compose the fundamental matrix solution from the null space and
    // determinant constraint: F = x * F1 + F2;
    fundamental_matrices->emplace_back(img2_norm_mat.transpose() *
                                       (roots[i] * F1 + F2) * img1_norm_mat);
  }
  return !fundamental_matrices->empty();
}

}  // namespace theia
