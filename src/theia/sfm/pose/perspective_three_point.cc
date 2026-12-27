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

#include "theia/sfm/pose/perspective_three_point.h"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <glog/logging.h>

#include "theia/sfm/pose/util.h"

namespace theia {
using Eigen::Map;
using Eigen::Matrix3d;
using Eigen::Vector2d;
using Eigen::Vector3d;

namespace {

constexpr double kPi = 3.14159265358979323846;

// Solves a*x^2 + b*x + c = 0 for real roots. Returns the number of real roots.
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

// Polishes a root of the monic cubic x^3 + b*x^2 + c*x + d = 0 with up to 4
// guarded Newton-Raphson iterations.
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

// Polishes a root of the monic quartic x^4 + b*x^3 + c*x^2 + d*x + e = 0 with
// up to 4 guarded Newton-Raphson iterations.
double PolishQuarticRoot(const double b,
                         const double c,
                         const double d,
                         const double e,
                         double x) {
  double f = (((x + b) * x + c) * x + d) * x + e;
  for (int iter = 0; iter < 4; ++iter) {
    const double df = ((4.0 * x + 3.0 * b) * x + 2.0 * c) * x + d;
    if (std::abs(df) < 1e-15) {
      break;
    }
    const double dx = f / df;
    const double x_new = x - dx;
    const double f_new = (((x_new + b) * x_new + c) * x_new + d) * x_new + e;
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

// Solves a4*x^4 + a3*x^3 + a2*x^2 + a1*x + a0 = 0 for real roots using
// Ferrari's method via a real resolvent cubic, followed by Newton-Raphson
// polishing. Returns the number of real roots (0..4).
int SolveQuarticReal(const double a4,
                     const double a3,
                     const double a2,
                     const double a1,
                     const double a0,
                     double roots[4]) {
  const double scale = std::max(
      {std::abs(a4), std::abs(a3), std::abs(a2), std::abs(a1), std::abs(a0)});
  if (!std::isfinite(scale) || scale == 0.0) {
    return 0;
  }
  if (std::abs(a4) <= 1e-15 * scale) {
    return SolveCubicReal(a3, a2, a1, a0, roots);
  }

  const double inv_a4 = 1.0 / a4;
  const double b = a3 * inv_a4;
  const double c = a2 * inv_a4;
  const double d = a1 * inv_a4;
  const double e = a0 * inv_a4;

  // Depress via x = y - b / 4 -> y^4 + p*y^2 + q*y + r = 0.
  const double b2 = b * b;
  const double p = c - 0.375 * b2;
  const double q = 0.125 * b2 * b - 0.5 * b * c + d;
  const double r =
      -0.01171875 * b2 * b2 + 0.0625 * b2 * c - 0.25 * b * d + e;
  const double shift = -0.25 * b;

  int num_roots = 0;
  const double pq_scale = 1.0 + std::abs(p) + std::abs(r);
  if (std::abs(q) <= 1e-14 * pq_scale) {
    // Biquadratic: y^4 + p*y^2 + r = 0.
    double z_roots[2];
    const int num_z = SolveQuadraticReal(1.0, p, r, z_roots);
    for (int i = 0; i < num_z; ++i) {
      if (z_roots[i] >= 0.0) {
        const double sy = std::sqrt(z_roots[i]);
        roots[num_roots++] = sy + shift;
        if (sy > 0.0) {
          roots[num_roots++] = -sy + shift;
        }
      } else if (z_roots[i] >= -1e-12 * pq_scale) {
        roots[num_roots++] = shift;
      }
    }
  } else {
    // Resolvent cubic: z^3 + 2*p*z^2 + (p^2 - 4*r)*z - q^2 = 0.
    // Since g(0) = -q^2 < 0 and g(+inf) = +inf, the largest real root z is
    // strictly positive.
    const double p2_4r = p * p - 4.0 * r;
    const double q2 = q * q;
    double z_roots[3];
    const int num_z = SolveCubicReal(1.0, 2.0 * p, p2_4r, -q2, z_roots);
    double z = (num_z > 0) ? z_roots[0] : 0.0;
    for (int i = 1; i < num_z; ++i) {
      if (z_roots[i] > z) {
        z = z_roots[i];
      }
    }
    if (z <= 0.0) {
      if (p2_4r > 0.0) {
        z = q2 / p2_4r;
      } else if (p > 0.0) {
        z = std::abs(q) / std::sqrt(2.0 * p);
      } else {
        z = std::cbrt(q2);
      }
      z = PolishCubicRoot(2.0 * p, p2_4r, -q2, z);
    }

    if (z > 0.0) {
      // Factor y^4 + p*y^2 + q*y + r = (y^2 + s*y + u)(y^2 - s*y + v).
      const double s = std::sqrt(z);
      const double q_div_s = q / s;
      const double u = 0.5 * (p + z - q_div_s);
      const double v = 0.5 * (p + z + q_div_s);

      const double disc1 = z - 4.0 * u;
      const double tol1 = 1e-12 * std::max(1.0, z + std::abs(u));
      if (disc1 >= -tol1) {
        const double sd1 = std::sqrt(std::max(0.0, disc1));
        roots[num_roots++] = 0.5 * (-s + sd1) + shift;
        if (sd1 > 0.0) {
          roots[num_roots++] = 0.5 * (-s - sd1) + shift;
        }
      }

      const double disc2 = z - 4.0 * v;
      const double tol2 = 1e-12 * std::max(1.0, z + std::abs(v));
      if (disc2 >= -tol2) {
        const double sd2 = std::sqrt(std::max(0.0, disc2));
        roots[num_roots++] = 0.5 * (s + sd2) + shift;
        if (sd2 > 0.0) {
          roots[num_roots++] = 0.5 * (s - sd2) + shift;
        }
      }
    }
  }

  for (int i = 0; i < num_roots; ++i) {
    roots[i] = PolishQuarticRoot(b, c, d, e, roots[i]);
  }
  return num_roots;
}

// Solves for cos(theta) that will describe the rotation of the plane from
// intermediate world frame to intermediate camera frame. The method returns the
// roots of a quartic (i.e. solutions to cos(alpha) ) and several factors that
// are needed for back-substitution.
int SolvePlaneRotation(const Vector3d normalized_image_points[3],
                       const Vector3d& intermediate_image_point,
                       const Vector3d& intermediate_world_point,
                       const double d_12,
                       double cos_theta[4],
                       double cot_alphas[4],
                       double* b) {
  // Calculate these parameters ahead of time for reuse and
  // readability. Notation for these variables is consistent with the notation
  // from the paper.
  const double f_1 = intermediate_image_point[0] / intermediate_image_point[2];
  const double f_2 = intermediate_image_point[1] / intermediate_image_point[2];
  const double p_1 = intermediate_world_point[0];
  const double p_2 = intermediate_world_point[1];
  const double cos_beta =
      normalized_image_points[0].dot(normalized_image_points[1]);
  *b = 1.0 / (1.0 - cos_beta * cos_beta) - 1.0;

  if (cos_beta < 0) {
    *b = -std::sqrt(*b);
  } else {
    *b = std::sqrt(*b);
  }

  // Definition of temporary variables for readability in the coefficients
  // calculation.
  const double f_1_pw2 = f_1 * f_1;
  const double f_2_pw2 = f_2 * f_2;
  const double p_1_pw2 = p_1 * p_1;
  const double p_1_pw3 = p_1_pw2 * p_1;
  const double p_1_pw4 = p_1_pw3 * p_1;
  const double p_2_pw2 = p_2 * p_2;
  const double p_2_pw3 = p_2_pw2 * p_2;
  const double p_2_pw4 = p_2_pw3 * p_2;
  const double d_12_pw2 = d_12 * d_12;
  const double b_pw2 = (*b) * (*b);

  // Computation of coefficients of 4th degree polynomial.
  const double c4 = -f_2_pw2 * p_2_pw4 - p_2_pw4 * f_1_pw2 - p_2_pw4;
  const double c3 = 2.0 * p_2_pw3 * d_12 * (*b) +
                    2.0 * f_2_pw2 * p_2_pw3 * d_12 * (*b) -
                    2.0 * f_2 * p_2_pw3 * f_1 * d_12;
  const double c2 =
      -f_2_pw2 * p_2_pw2 * p_1_pw2 - f_2_pw2 * p_2_pw2 * d_12_pw2 * b_pw2 -
      f_2_pw2 * p_2_pw2 * d_12_pw2 + f_2_pw2 * p_2_pw4 + p_2_pw4 * f_1_pw2 +
      2.0 * p_1 * p_2_pw2 * d_12 +
      2.0 * f_1 * f_2 * p_1 * p_2_pw2 * d_12 * (*b) -
      p_2_pw2 * p_1_pw2 * f_1_pw2 + 2.0 * p_1 * p_2_pw2 * f_2_pw2 * d_12 -
      p_2_pw2 * d_12_pw2 * b_pw2 - 2.0 * p_1_pw2 * p_2_pw2;
  const double c1 =
      2.0 * p_1_pw2 * p_2 * d_12 * (*b) + 2.0 * f_2 * p_2_pw3 * f_1 * d_12 -
      2.0 * f_2_pw2 * p_2_pw3 * d_12 * (*b) - 2.0 * p_1 * p_2 * d_12_pw2 * (*b);
  const double c0 = -2 * f_2 * p_2_pw2 * f_1 * p_1 * d_12 * (*b) +
                    f_2_pw2 * p_2_pw2 * d_12_pw2 + 2.0 * p_1_pw3 * d_12 -
                    p_1_pw2 * d_12_pw2 + f_2_pw2 * p_2_pw2 * p_1_pw2 - p_1_pw4 -
                    2.0 * f_2_pw2 * p_2_pw2 * p_1 * d_12 +
                    p_2_pw2 * f_1_pw2 * p_1_pw2 +
                    f_2_pw2 * p_2_pw2 * d_12_pw2 * b_pw2;

  // Stack-only closed-form real root solver.
  double roots[4];
  const int num_roots = SolveQuarticReal(c4, c3, c2, c1, c0, roots);

  // Calculate cot(alpha) needed for back-substitution.
  int num_solutions = 0;
  for (int i = 0; i < num_roots; ++i) {
    if (!std::isfinite(roots[i]) || std::abs(roots[i]) > 1.0 + 1e-7) {
      continue;
    }
    const double ct = std::max(-1.0, std::min(1.0, roots[i]));
    const double cot_alpha =
        (-f_1 * p_1 / f_2 - ct * p_2 + d_12 * (*b)) /
        (-f_1 * ct * p_2 / f_2 + p_1 - d_12);
    if (!std::isfinite(cot_alpha)) {
      continue;
    }
    cos_theta[num_solutions] = ct;
    cot_alphas[num_solutions] = cot_alpha;
    ++num_solutions;
  }

  return num_solutions;
}

// Given the complete transformation between intermediate world and camera
// frames (parameterized by cos_theta and cot_alpha), back-substitute the
// solution and get an absolute camera pose.
void Backsubstitute(const Matrix3d& intermediate_world_frame,
                    const Matrix3d& intermediate_camera_frame,
                    const Vector3d& world_point_0,
                    const double cos_theta,
                    const double cot_alpha,
                    const double d_12,
                    const double b,
                    Vector3d* translation,
                    Matrix3d* rotation) {
  const double sin_theta = std::sqrt(std::max(0.0, 1.0 - cos_theta * cos_theta));
  const double sin_alpha = std::sqrt(1.0 / (cot_alpha * cot_alpha + 1.0));
  double cos_alpha = std::sqrt(std::max(0.0, 1.0 - sin_alpha * sin_alpha));

  if (cot_alpha < 0) {
    cos_alpha = -cos_alpha;
  }

  // Get the camera position in the intermediate world frame
  // coordinates. (Eq. 5 from the paper).
  const Vector3d c_nu(
      d_12 * cos_alpha * (sin_alpha * b + cos_alpha),
      cos_theta * d_12 * sin_alpha * (sin_alpha * b + cos_alpha),
      sin_theta * d_12 * sin_alpha * (sin_alpha * b + cos_alpha));

  // Transform c_nu into world coordinates. Use a Map to put the solution
  // directly into the output.
  *translation = world_point_0 + intermediate_world_frame.transpose() * c_nu;

  // Construct the transformation from the intermediate world frame to the
  // intermediate camera frame.
  Matrix3d intermediate_world_to_camera_rotation;
  intermediate_world_to_camera_rotation << -cos_alpha, -sin_alpha * cos_theta,
      -sin_alpha * sin_theta, sin_alpha, -cos_alpha * cos_theta,
      -cos_alpha * sin_theta, 0, -sin_theta, cos_theta;

  // Construct the rotation matrix.
  *rotation = (intermediate_world_frame.transpose() *
               intermediate_world_to_camera_rotation.transpose() *
               intermediate_camera_frame)
                  .transpose();

  // Adjust translation to account for rotation.
  *translation = -(*rotation) * (*translation);
}

}  // namespace

bool PoseFromThreePoints(const std::vector<Vector2d>& feature_point,
                         const std::vector<Vector3d>& points_3d,
                         std::vector<Matrix3d>* solution_rotations,
                         std::vector<Vector3d>* solution_translations) {
  Vector3d normalized_image_points[3];
  // Store points_3d in world_points for ease of use. NOTE: we cannot use a
  // const ref or a Map because the world_points entries may be swapped later.
  Vector3d world_points[3];
  for (int i = 0; i < 3; ++i) {
    normalized_image_points[i] = feature_point[i].homogeneous().normalized();
    world_points[i] = points_3d[i];
  }

  // If the points are collinear, there are no possible solutions.
  double kTolerance = 1e-6;
  Vector3d world_1_0 = world_points[1] - world_points[0];
  Vector3d world_2_0 = world_points[2] - world_points[0];
  if (world_1_0.cross(world_2_0).squaredNorm() < kTolerance) {
    VLOG(2) << "The 3 world points are collinear! No solution for absolute "
               "pose exits.";
    return false;
  }

  // Create intermediate camera frame such that the x axis is in the direction
  // of one of the normalized image points, and the origin is the same as the
  // absolute camera frame. This is a rotation defined as the transformation:
  // T = [tx, ty, tz] where tx = f0, tz = (f0 x f1) / ||f0 x f1||, and
  // ty = tx x tz and f0, f1, f2 are the normalized image points.
  Matrix3d intermediate_camera_frame;
  intermediate_camera_frame.row(0) = normalized_image_points[0];
  intermediate_camera_frame.row(2) =
      normalized_image_points[0].cross(normalized_image_points[1]).normalized();
  intermediate_camera_frame.row(1) =
      intermediate_camera_frame.row(2).cross(intermediate_camera_frame.row(0));

  // Project the third world point into the intermediate camera frame.
  Vector3d intermediate_image_point =
      intermediate_camera_frame * normalized_image_points[2];

  // Enforce that the intermediate_image_point is in front of the intermediate
  // camera frame. If the point is behind the camera frame, recalculate the
  // intermediate camera frame by swapping which feature we align the x axis to.
  if (intermediate_image_point[2] > 0) {
    std::swap(normalized_image_points[0], normalized_image_points[1]);

    intermediate_camera_frame.row(0) = normalized_image_points[0];
    intermediate_camera_frame.row(2) = normalized_image_points[0]
                                           .cross(normalized_image_points[1])
                                           .normalized();
    intermediate_camera_frame.row(1) = intermediate_camera_frame.row(2).cross(
        intermediate_camera_frame.row(0));

    intermediate_image_point =
        intermediate_camera_frame * normalized_image_points[2];

    std::swap(world_points[0], world_points[1]);
    world_1_0 = world_points[1] - world_points[0];
    world_2_0 = world_points[2] - world_points[0];
  }

  // Create the intermediate world frame transformation that has the
  // origin at world_points[0] and the x-axis in the direction of
  // world_points[1]. This is defined by the transformation: N = [nx, ny, nz]
  // where nx = (p1 - p0) / ||p1 - p0||
  // nz = nx x (p2 - p0) / || nx x (p2 -p0) || and ny = nz x nx
  // Where p0, p1, p2 are the world points.
  Matrix3d intermediate_world_frame;
  intermediate_world_frame.row(0) = world_1_0.normalized();
  intermediate_world_frame.row(2) =
      intermediate_world_frame.row(0).cross(world_2_0).normalized();
  intermediate_world_frame.row(1) =
      intermediate_world_frame.row(2).cross(intermediate_world_frame.row(0));

  // Transform world_point[2] to the intermediate world frame coordinates.
  Vector3d intermediate_world_point = intermediate_world_frame * world_2_0;

  // Distance from world_points[1] to the intermediate world frame origin.
  double d_12 = world_1_0.norm();

  // Solve for the cos(theta) that will give us the transformation from
  // intermediate world frame to intermediate camera frame. We also get the
  // cot(alpha) for each solution necessary for back-substitution.
  double cos_theta[4];
  double cot_alphas[4];
  double b;
  const int num_solutions = SolvePlaneRotation(normalized_image_points,
                                               intermediate_image_point,
                                               intermediate_world_point,
                                               d_12,
                                               cos_theta,
                                               cot_alphas,
                                               &b);

  // Backsubstitution of each solution
  solution_translations->resize(num_solutions);
  solution_rotations->resize(num_solutions);
  for (int i = 0; i < num_solutions; i++) {
    Backsubstitute(intermediate_world_frame,
                   intermediate_camera_frame,
                   world_points[0],
                   cos_theta[i],
                   cot_alphas[i],
                   d_12,
                   b,
                   &solution_translations->at(i),
                   &solution_rotations->at(i));
  }

  return num_solutions > 0;
}

}  // namespace theia
