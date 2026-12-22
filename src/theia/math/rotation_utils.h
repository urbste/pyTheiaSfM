// Copyright (C) 2026, Steffen Urban
// All rights reserved.
//
// BSD-style license (see LICENSE).

#ifndef THEIA_MATH_ROTATION_UTILS_H_
#define THEIA_MATH_ROTATION_UTILS_H_

#include <cmath>
#include <limits>

#include "theia/math/jet.h"

namespace theia {

template <typename T, int row_stride, int col_stride>
struct MatrixAdapter {
  T* pointer_;
  explicit MatrixAdapter(T* pointer) : pointer_(pointer) {}
  T& operator()(int r, int c) const {
    return pointer_[r * row_stride + c * col_stride];
  }
};

template <typename T>
inline MatrixAdapter<T, 1, 3> ColumnMajorAdapter3x3(T* pointer) {
  return MatrixAdapter<T, 1, 3>(pointer);
}

template <typename T>
inline MatrixAdapter<const T, 1, 3> ColumnMajorAdapter3x3(const T* pointer) {
  return MatrixAdapter<const T, 1, 3>(pointer);
}

template <typename T>
inline MatrixAdapter<T, 3, 1> RowMajorAdapter3x3(T* pointer) {
  return MatrixAdapter<T, 3, 1>(pointer);
}

template <typename T>
inline MatrixAdapter<const T, 3, 1> RowMajorAdapter3x3(const T* pointer) {
  return MatrixAdapter<const T, 3, 1>(pointer);
}

// Convert angle-axis vector to 3x3 rotation matrix via Rodrigues formula.
template <typename T, int row_stride, int col_stride>
inline void AngleAxisToRotationMatrix(
    const T* angle_axis,
    const MatrixAdapter<T, row_stride, col_stride>& R) {
  using theia::cos;
  using theia::sin;
  using theia::sqrt;
  static const T kOne = T(1.0);
  const T theta2 = angle_axis[0] * angle_axis[0] +
                   angle_axis[1] * angle_axis[1] +
                   angle_axis[2] * angle_axis[2];
  if (theta2 > T(std::numeric_limits<double>::epsilon())) {
    const T theta = sqrt(theta2);
    const T wx = angle_axis[0] / theta;
    const T wy = angle_axis[1] / theta;
    const T wz = angle_axis[2] / theta;
    const T costheta = cos(theta);
    const T sintheta = sin(theta);
    const T omc = kOne - costheta;

    R(0, 0) = costheta + wx * wx * omc;
    R(1, 0) = wz * sintheta + wx * wy * omc;
    R(2, 0) = -wy * sintheta + wx * wz * omc;
    R(0, 1) = wx * wy * omc - wz * sintheta;
    R(1, 1) = costheta + wy * wy * omc;
    R(2, 1) = wx * sintheta + wy * wz * omc;
    R(0, 2) = wy * sintheta + wx * wz * omc;
    R(1, 2) = -wx * sintheta + wy * wz * omc;
    R(2, 2) = costheta + wz * wz * omc;
  } else {
    R(0, 0) = kOne;
    R(1, 0) = angle_axis[2];
    R(2, 0) = -angle_axis[1];
    R(0, 1) = -angle_axis[2];
    R(1, 1) = kOne;
    R(2, 1) = angle_axis[0];
    R(0, 2) = angle_axis[1];
    R(1, 2) = -angle_axis[0];
    R(2, 2) = kOne;
  }
}

template <typename T>
inline void AngleAxisToRotationMatrix(const T* angle_axis, T* R) {
  AngleAxisToRotationMatrix(angle_axis, ColumnMajorAdapter3x3(R));
}

// Convert 3x3 rotation matrix to angle-axis vector (singularity-safe).
template <typename T, int row_stride, int col_stride>
inline void RotationMatrixToAngleAxis(
    const MatrixAdapter<const T, row_stride, col_stride>& R,
    T* angle_axis) {
  using theia::abs;
  using theia::atan2;
  using theia::sqrt;

  // Compute quaternion first (Shepperd's method), then quaternion -> angle-axis
  // for full numerical stability near theta = 0 and theta = pi.
  T q[4];
  const T trace = R(0, 0) + R(1, 1) + R(2, 2);
  if (trace >= T(0.0)) {
    T t = sqrt(trace + T(1.0));
    q[0] = T(0.5) * t;
    t = T(0.5) / t;
    q[1] = (R(2, 1) - R(1, 2)) * t;
    q[2] = (R(0, 2) - R(2, 0)) * t;
    q[3] = (R(1, 0) - R(0, 1)) * t;
  } else {
    int i = 0;
    if (R(1, 1) > R(0, 0)) i = 1;
    if (R(2, 2) > R(i, i)) i = 2;
    const int j = (i + 1) % 3;
    const int k = (j + 1) % 3;
    T t = sqrt(R(i, i) - R(j, j) - R(k, k) + T(1.0));
    q[i + 1] = T(0.5) * t;
    t = T(0.5) / t;
    q[0] = (R(k, j) - R(j, k)) * t;
    q[j + 1] = (R(j, i) + R(i, j)) * t;
    q[k + 1] = (R(k, i) + R(i, k)) * t;
  }

  const T q1 = q[1], q2 = q[2], q3 = q[3];
  const T sin_sq = q1 * q1 + q2 * q2 + q3 * q3;
  if (sin_sq > T(0.0)) {
    const T sin_th = sqrt(sin_sq);
    const T cos_th = q[0];
    const T two_th =
        T(2.0) * (cos_th < T(0.0) ? atan2(-sin_th, -cos_th)
                                  : atan2(sin_th, cos_th));
    const T k = two_th / sin_th;
    angle_axis[0] = q1 * k;
    angle_axis[1] = q2 * k;
    angle_axis[2] = q3 * k;
  } else {
    const T k = T(2.0);
    angle_axis[0] = q1 * k;
    angle_axis[1] = q2 * k;
    angle_axis[2] = q3 * k;
  }
}

template <typename T, int row_stride, int col_stride>
inline void RotationMatrixToAngleAxis(
    const MatrixAdapter<T, row_stride, col_stride>& R,
    T* angle_axis) {
  RotationMatrixToAngleAxis(
      MatrixAdapter<const T, row_stride, col_stride>(R.pointer_), angle_axis);
}

template <typename T>
inline void RotationMatrixToAngleAxis(const T* R, T* angle_axis) {
  RotationMatrixToAngleAxis(ColumnMajorAdapter3x3(R), angle_axis);
}

// Rotate a 3D point by an angle-axis vector.
template <typename T>
inline void AngleAxisRotatePoint(const T angle_axis[3],
                                 const T pt[3],
                                 T result[3]) {
  using theia::cos;
  using theia::sin;
  using theia::sqrt;
  const T theta2 = angle_axis[0] * angle_axis[0] +
                   angle_axis[1] * angle_axis[1] +
                   angle_axis[2] * angle_axis[2];
  if (theta2 > T(std::numeric_limits<double>::epsilon())) {
    const T theta = sqrt(theta2);
    const T costheta = cos(theta);
    const T sintheta = sin(theta);
    const T theta_inv = T(1.0) / theta;
    const T w[3] = {angle_axis[0] * theta_inv, angle_axis[1] * theta_inv,
                    angle_axis[2] * theta_inv};
    const T w_cross_pt[3] = {w[1] * pt[2] - w[2] * pt[1],
                             w[2] * pt[0] - w[0] * pt[2],
                             w[0] * pt[1] - w[1] * pt[0]};
    const T tmp =
        (w[0] * pt[0] + w[1] * pt[1] + w[2] * pt[2]) * (T(1.0) - costheta);
    result[0] = pt[0] * costheta + w_cross_pt[0] * sintheta + w[0] * tmp;
    result[1] = pt[1] * costheta + w_cross_pt[1] * sintheta + w[1] * tmp;
    result[2] = pt[2] * costheta + w_cross_pt[2] * sintheta + w[2] * tmp;
  } else {
    const T w_cross_pt[3] = {angle_axis[1] * pt[2] - angle_axis[2] * pt[1],
                             angle_axis[2] * pt[0] - angle_axis[0] * pt[2],
                             angle_axis[0] * pt[1] - angle_axis[1] * pt[0]};
    result[0] = pt[0] + w_cross_pt[0];
    result[1] = pt[1] + w_cross_pt[1];
    result[2] = pt[2] + w_cross_pt[2];
  }
}

template <typename T>
inline void AngleAxisToQuaternion(const T* angle_axis, T* quaternion) {
  using theia::cos;
  using theia::sin;
  using theia::sqrt;
  const T a0 = angle_axis[0], a1 = angle_axis[1], a2 = angle_axis[2];
  const T theta2 = a0 * a0 + a1 * a1 + a2 * a2;
  if (theta2 > T(0.0)) {
    const T theta = sqrt(theta2);
    const T half_theta = theta * T(0.5);
    const T k = sin(half_theta) / theta;
    quaternion[0] = cos(half_theta);
    quaternion[1] = a0 * k;
    quaternion[2] = a1 * k;
    quaternion[3] = a2 * k;
  } else {
    const T k = T(0.5);
    quaternion[0] = T(1.0);
    quaternion[1] = a0 * k;
    quaternion[2] = a1 * k;
    quaternion[3] = a2 * k;
  }
}

template <typename T>
inline void QuaternionToAngleAxis(const T* quaternion, T* angle_axis) {
  using theia::atan2;
  using theia::sqrt;
  const T q1 = quaternion[1], q2 = quaternion[2], q3 = quaternion[3];
  const T sin_sq = q1 * q1 + q2 * q2 + q3 * q3;
  if (sin_sq > T(0.0)) {
    const T sin_th = sqrt(sin_sq);
    const T cos_th = quaternion[0];
    const T two_th =
        T(2.0) * (cos_th < T(0.0) ? atan2(-sin_th, -cos_th)
                                  : atan2(sin_th, cos_th));
    const T k = two_th / sin_th;
    angle_axis[0] = q1 * k;
    angle_axis[1] = q2 * k;
    angle_axis[2] = q3 * k;
  } else {
    angle_axis[0] = q1 * T(2.0);
    angle_axis[1] = q2 * T(2.0);
    angle_axis[2] = q3 * T(2.0);
  }
}

}  // namespace theia

#endif  // THEIA_MATH_ROTATION_UTILS_H_
