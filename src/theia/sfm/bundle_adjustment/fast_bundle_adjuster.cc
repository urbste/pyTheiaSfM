// Copyright (C) 2026, Steffen Urban
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are
// met:
//
//     * Redistributions of source code must retain the above copyright
//       notice, this list of conditions and the following disclaimer.
//
//     * Redistributions in binary form must reproduce the above copyright
//       notice, this list of conditions and the following disclaimer in the
//       documentation and/or other materials provided with the distribution.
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

#include "theia/sfm/bundle_adjustment/fast_bundle_adjuster.h"
#include "theia/sfm/bundle_adjustment/fast_lm_termination.h"

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Sophus/sophus/se3.hpp>
#include <glog/logging.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <queue>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

#include "theia/opt/block_sparse_cholesky.h"
#include "theia/sfm/bundle_adjustment/analytic_reprojection_error.h"
#include "theia/sfm/bundle_adjustment/camera_projection_avx2.h"
#include "theia/sfm/bundle_adjustment/fast_bundle_adjuster_intrinsics.h"
#include "theia/sfm/bundle_adjustment/reprojection_batch_avx2.h"
#include "theia/sfm/bundle_adjustment/simd_math_avx2.h"
#include "theia/sfm/camera/camera.h"
#include "theia/sfm/camera/camera_intrinsics_model.h"
#include "theia/sfm/camera/camera_intrinsics_model_type.h"
#include "theia/sfm/camera/pinhole_camera_model.h"
#include "theia/sfm/feature.h"
#include "theia/sfm/init_free/parallel_for.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/track.h"
#include "theia/sfm/view.h"
#include "theia/util/timer.h"

#if (defined(__x86_64__) || defined(_M_X64)) && \
    (defined(__GNUC__) || defined(__clang__))
#define THEIA_FAST_BA_X86_AVX2_DISPATCH 1
#include <immintrin.h>
#else
#define THEIA_FAST_BA_X86_AVX2_DISPATCH 0
#endif

#if defined(__aarch64__) || defined(_M_ARM64)
#define THEIA_FAST_BA_ARM64_NEON 1
#include <arm_neon.h>
#else
#define THEIA_FAST_BA_ARM64_NEON 0
#endif

namespace theia {
namespace {

// ============================================================================
// Portable 64-byte aligned buffer (padded for 256-bit AVX2 loads/stores).
// ============================================================================
template <typename T>
struct AlignedBuffer {
  T* ptr = nullptr;
  size_t count = 0;

  void Resize(const size_t n) {
    Free();
    if (n == 0) return;
    count = n;
    const size_t raw_bytes = n * sizeof(T);
    const size_t bytes = ((raw_bytes + 63) / 64) * 64;
#ifdef _MSC_VER
    ptr = static_cast<T*>(_aligned_malloc(bytes, 64));
#else
    ptr = static_cast<T*>(std::aligned_alloc(64, bytes));
#endif
    CHECK(ptr != nullptr) << "AlignedBuffer allocation failed (" << bytes
                          << " bytes)";
    std::memset(ptr, 0, bytes);
  }

  void Zero() {
    if (ptr != nullptr && count > 0) {
      std::memset(ptr, 0, count * sizeof(T));
    }
  }

  void Free() {
    if (ptr != nullptr) {
#ifdef _MSC_VER
      _aligned_free(ptr);
#else
      std::free(ptr);
#endif
      ptr = nullptr;
      count = 0;
    }
  }

  AlignedBuffer() = default;
  ~AlignedBuffer() { Free(); }
  AlignedBuffer(const AlignedBuffer&) = delete;
  AlignedBuffer& operator=(const AlignedBuffer&) = delete;
  AlignedBuffer(AlignedBuffer&& o) noexcept : ptr(o.ptr), count(o.count) {
    o.ptr = nullptr;
    o.count = 0;
  }
  AlignedBuffer& operator=(AlignedBuffer&& o) noexcept {
    if (this != &o) {
      Free();
      ptr = o.ptr;
      count = o.count;
      o.ptr = nullptr;
      o.count = 0;
    }
    return *this;
  }
};

// ============================================================================
// Runtime CPU feature check (works even when built with BUILD_MARCH_NATIVE=0).
// ============================================================================
inline bool UseAvx2() {
#if THEIA_FAST_BA_X86_AVX2_DISPATCH
  return avx2::KernelsEnabled();
#else
  return false;
#endif
}

// Whether the batched SIMD loops are used: AVX2 on x86, NEON on aarch64.
inline bool UseKernels() {
#ifdef THEIA_SIMD_MATH
  return avx2::KernelsEnabled();
#else
  return false;
#endif
}
#ifdef THEIA_SIMD_MATH_ARM64_NEON
constexpr const char* kKernelName = ", NEON";
#else
constexpr const char* kKernelName = ", AVX2+FMA";
#endif

inline bool UseAvx512() {
#if THEIA_FAST_BA_X86_AVX2_DISPATCH
  static const bool supported = __builtin_cpu_supports("avx512f");
  return supported && UseAvx2();
#else
  return false;
#endif
}

// ============================================================================
// SO(3) helpers (row-major 3x3 rotation matrix, left-perturbation tangent).
// ============================================================================
inline void AngleAxisToRotRowMajor(const double aa[3], double R[9]) {
  const double th2 = aa[0] * aa[0] + aa[1] * aa[1] + aa[2] * aa[2];
  if (th2 < 1e-16) {
    R[0] = 1.0;
    R[1] = -aa[2];
    R[2] = aa[1];
    R[3] = aa[2];
    R[4] = 1.0;
    R[5] = -aa[0];
    R[6] = -aa[1];
    R[7] = aa[0];
    R[8] = 1.0;
    return;
  }
  const double th = std::sqrt(th2);
  const double inv_th = 1.0 / th;
  const double wx = aa[0] * inv_th;
  const double wy = aa[1] * inv_th;
  const double wz = aa[2] * inv_th;
  const double c = std::cos(th);
  const double s = std::sin(th);
  const double omc = 1.0 - c;
  R[0] = c + wx * wx * omc;
  R[1] = wx * wy * omc - wz * s;
  R[2] = wx * wz * omc + wy * s;
  R[3] = wy * wx * omc + wz * s;
  R[4] = c + wy * wy * omc;
  R[5] = wy * wz * omc - wx * s;
  R[6] = wz * wx * omc - wy * s;
  R[7] = wz * wy * omc + wx * s;
  R[8] = c + wz * wz * omc;
}

inline void RotRowMajorToAngleAxis(const double R[9], double aa[3]) {
  Eigen::Matrix3d Rm;
  Rm << R[0], R[1], R[2], R[3], R[4], R[5], R[6], R[7], R[8];
  const Eigen::AngleAxisd ax(Rm);
  const Eigen::Vector3d v = ax.angle() * ax.axis();
  if (v.allFinite()) {
    aa[0] = v[0];
    aa[1] = v[1];
    aa[2] = v[2];
  } else {
    aa[0] = aa[1] = aa[2] = 0.0;
  }
}

inline void LeftExpMulRot(const double dth[3],
                          const double R[9],
                          double Rout[9]) {
  double dR[9];
  AngleAxisToRotRowMajor(dth, dR);
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      Rout[3 * i + j] = dR[3 * i + 0] * R[0 + j] + dR[3 * i + 1] * R[3 + j] +
                        dR[3 * i + 2] * R[6 + j];
    }
  }
}

// Inverse left Jacobian of SO(3): log(exp(delta) * exp(phi)) ~= phi + Jl_inv(phi) * delta.
inline Eigen::Matrix3d InvLeftJacobianSO3(const Eigen::Vector3d& phi) {
  const double th2 = phi.squaredNorm();
  Eigen::Matrix3d W;
  W << 0.0, -phi[2], phi[1], phi[2], 0.0, -phi[0], -phi[1], phi[0], 0.0;
  if (th2 < 1e-8) {
    return Eigen::Matrix3d::Identity() - 0.5 * W + (1.0 / 12.0) * (W * W);
  }
  const double th = std::sqrt(th2);
  const double half_th = 0.5 * th;
  const double cot_half = std::cos(half_th) / std::sin(half_th);
  const double coeff = (1.0 - half_th * cot_half) / th2;
  return Eigen::Matrix3d::Identity() - 0.5 * W + coeff * (W * W);
}

// ============================================================================
// Robust loss functions matching create_loss_function.cc (rho(s) and sqrt(rho'(s))).
// ============================================================================
struct LossEval {
  double rho;
  double sqrt_weight;
};

inline LossEval EvaluateLoss(const LossFunctionType type,
                             const double a,
                             const double s) {
  if (type == LossFunctionType::TRIVIAL || a <= 0.0) {
    return {s, 1.0};
  }
  const double a2 = a * a;
  switch (type) {
    case LossFunctionType::HUBER: {
      if (s <= a2) return {s, 1.0};
      const double r = std::sqrt(s);
      return {2.0 * a * r - a2, std::sqrt(a / r)};
    }
    case LossFunctionType::SOFTLONE: {
      const double sum = 1.0 + s / a2;
      const double sq = std::sqrt(sum);
      return {2.0 * a2 * (sq - 1.0), 1.0 / std::sqrt(sq)};
    }
    case LossFunctionType::CAUCHY: {
      const double inv_a2 = 1.0 / a2;
      const double sum = 1.0 + s * inv_a2;
      return {a2 * std::log(sum), 1.0 / std::sqrt(sum)};
    }
    case LossFunctionType::ARCTAN: {
      const double inv_a2 = 1.0 / a2;
      const double s_scaled = s * inv_a2;
      return {a * std::atan(s / a),
              1.0 / std::sqrt(1.0 + s * s * inv_a2)};
    }
    case LossFunctionType::TUKEY: {
      if (s <= a2) {
        const double w = 1.0 - s / a2;
        return {(a2 / 3.0) * (1.0 - w * w * w), w};
      }
      return {a2 / 3.0, 0.0};
    }
    case LossFunctionType::TRUNCATED: {
      if (s < a2) return {s, 1.0};
      return {a2, 0.0};
    }
    default:
      return {s, 1.0};
  }
}

// ============================================================================
// Camera model projection dispatcher (analytic Jq = d pix / d q_cam).
// ============================================================================
inline bool ProjectDivisionScalar(const double* K,
                                  const double qx,
                                  const double qy,
                                  const double qz,
                                  double* px,
                                  double* py,
                                  double Jq[6]) {
  if (std::abs(qz) < 1e-12) return false;
  const double f = K[0], a = K[1], cx = K[2], cy = K[3], k = K[4];
  const double fy = f * a;
  const double inv_z = 1.0 / qz;
  const double nx = qx * inv_z;
  const double ny = qy * inv_z;
  const double ux = f * nx;
  const double uy = fy * ny;
  const double r2 = ux * ux + uy * uy;
  const double inner = 1.0 - 4.0 * k * r2;

  double s = 1.0;
  double c_d = 0.0;
  if (inner > 0.0) {
    const double Sq = std::sqrt(inner);
    s = 2.0 / (1.0 + Sq);
    c_d = 2.0 * k * s * s / Sq;
  }
  *px = s * ux + cx;
  *py = s * uy + cy;
  if (Jq != nullptr) {
    const double d00 = s + c_d * ux * ux;
    const double d01 = c_d * ux * uy;
    const double d11 = s + c_d * uy * uy;
    const double fz = f * inv_z;
    const double fyz = fy * inv_z;
    Jq[0] = d00 * fz;
    Jq[1] = d01 * fyz;
    Jq[2] = -(Jq[0] * nx + Jq[1] * ny);
    Jq[3] = d01 * fz;
    Jq[4] = d11 * fyz;
    Jq[5] = -(Jq[3] * nx + Jq[4] * ny);
  }
  return true;
}

// Inline PINHOLE projection. It gives the same results as
// analytic::AnalyticModel<PinholeCameraModel> without computing the intrinsics
// Jacobian, which this solver does not need.
inline bool ProjectPinholeScalar(const double* K,
                                 const double qx,
                                 const double qy,
                                 const double qz,
                                 double* px,
                                 double* py,
                                 double Jq[6]) {
  const double f = K[PinholeCameraModel::FOCAL_LENGTH];
  const double fy = f * K[PinholeCameraModel::ASPECT_RATIO];
  const double skew = K[PinholeCameraModel::SKEW];
  const double k1 = K[PinholeCameraModel::RADIAL_DISTORTION_1];
  const double k2 = K[PinholeCameraModel::RADIAL_DISTORTION_2];
  const double inv_z = 1.0 / qz;
  const double u = qx * inv_z;
  const double v = qy * inv_z;
  const double r2 = u * u + v * v;
  const double d = 1.0 + r2 * (k1 + k2 * r2);
  const double du = u * d;
  const double dv = v * d;
  *px = f * du + skew * dv + K[PinholeCameraModel::PRINCIPAL_POINT_X];
  *py = fy * dv + K[PinholeCameraModel::PRINCIPAL_POINT_Y];
  if (Jq != nullptr) {
    // d(distorted) / d(normalized), then the calibration matrix.
    const double dr = k1 + 2.0 * k2 * r2;
    const double d00 = d + 2.0 * u * u * dr;
    const double d01 = 2.0 * u * v * dr;
    const double d11 = d + 2.0 * v * v * dr;
    const double a00 = f * d00 + skew * d01;
    const double a01 = f * d01 + skew * d11;
    const double a10 = fy * d01;
    const double a11 = fy * d11;
    Jq[0] = a00 * inv_z;
    Jq[1] = a01 * inv_z;
    Jq[2] = -(a00 * u + a01 * v) * inv_z;
    Jq[3] = a10 * inv_z;
    Jq[4] = a11 * inv_z;
    Jq[5] = -(a10 * u + a11 * v) * inv_z;
  }
  return true;
}

inline bool ProjectGenericCamera(const CameraIntrinsicsModelType model_type,
                                 const double* K,
                                 const double qx,
                                 const double qy,
                                 const double qz,
                                 double* px,
                                 double* py,
                                 double Jq_out[6]) {
  if (model_type == CameraIntrinsicsModelType::DIVISION_UNDISTORTION) {
    return ProjectDivisionScalar(K, qx, qy, qz, px, py, Jq_out);
  }

  if (model_type == CameraIntrinsicsModelType::PINHOLE) {
    return ProjectPinholeScalar(K, qx, qy, qz, px, py, Jq_out);
  }

  const double q[3] = {qx, qy, qz};
  double pix[2];
  analytic::Mat23 Jq;
  bool ok = false;

  auto dispatch = [&](auto tag) {
    using Model = decltype(tag);
    analytic::Mat2N<Model::kIntrinsicsSize> JK;
    ok = analytic::AnalyticModel<Model>::Project(
        K, q, pix, Jq_out ? &Jq : nullptr, Jq_out ? &JK : nullptr);
  };

  switch (model_type) {
    case CameraIntrinsicsModelType::PINHOLE_RADIAL_TANGENTIAL:
      dispatch(PinholeRadialTangentialCameraModel{});
      break;
    case CameraIntrinsicsModelType::FISHEYE:
      dispatch(FisheyeCameraModel{});
      break;
    case CameraIntrinsicsModelType::DOUBLE_SPHERE:
      dispatch(DoubleSphereCameraModel{});
      break;
    case CameraIntrinsicsModelType::EXTENDED_UNIFIED:
      dispatch(ExtendedUnifiedCameraModel{});
      break;
    case CameraIntrinsicsModelType::FOV:
      dispatch(FOVCameraModel{});
      break;
    case CameraIntrinsicsModelType::FULL_OPENCV:
      dispatch(FullOpenCVCameraModel{});
      break;
    case CameraIntrinsicsModelType::RADIAL_FISHEYE:
      dispatch(RadialFisheyeCameraModel{});
      break;
    case CameraIntrinsicsModelType::THIN_PRISM_FISHEYE:
      dispatch(ThinPrismFisheyeCameraModel{});
      break;
    case CameraIntrinsicsModelType::RAD_TAN_THIN_PRISM_FISHEYE:
      dispatch(RadTanThinPrismFisheyeCameraModel{});
      break;
    default:
      return false;
  }
  if (!ok) return false;
  *px = pix[0];
  *py = pix[1];
  if (Jq_out != nullptr) {
    Jq_out[0] = Jq(0, 0);
    Jq_out[1] = Jq(0, 1);
    Jq_out[2] = Jq(0, 2);
    Jq_out[3] = Jq(1, 0);
    Jq_out[4] = Jq(1, 1);
    Jq_out[5] = Jq(1, 2);
  }
  return true;
}

// ============================================================================
// Packed flat problem representation (track-sorted SoA).
// ============================================================================
struct CamData {
  ViewId view_id = kInvalidViewId;
  double c[3] = {0, 0, 0};
  double R[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};  // row-major world->cam
  bool fixed = false;
  CameraIntrinsicsModelType model_type = CameraIntrinsicsModelType::PINHOLE;
  const double* intrinsics = nullptr;

  bool has_grav = false;
  double g_prior[3] = {0, 0, 0};
  double g_si[9] = {0};  // col-major Eigen 3x3

  bool has_pos_prior = false;
  double pos_prior[3] = {0, 0, 0};
  double pos_si[9] = {0};  // col-major Eigen 3x3

  bool has_ori_prior = false;
  Eigen::Matrix3d R_prior = Eigen::Matrix3d::Identity();
  double ori_si[9] = {0};  // col-major Eigen 3x3
};

struct RelPoseEdge {
  int cam_i = -1;
  int cam_j = -1;
  Sophus::SE3d measured_i_to_j;
  Eigen::Matrix<double, 6, 6> sqrt_info;
  bool scale_invariant = false;
  double rot_w = 1.0;
  double dir_w = 1.0;
  double mag_w = 0.0;
};

inline Eigen::Matrix<double, 7, 1> EvalScaledRelEdgeResidual(
    const RelPoseEdge& edge,
    const Eigen::Matrix3d& Ri,
    const Eigen::Vector3d& pi,
    const Eigen::Matrix3d& Rj,
    const Eigen::Vector3d& pj) {
  const Sophus::SE3d gi(Sophus::SO3d(Ri), -(Ri * pi));
  const Sophus::SE3d gj(Sophus::SO3d(Rj), -(Rj * pj));
  const Sophus::SE3d pred = gj * gi.inverse();
  const Eigen::Matrix<double, 6, 1> log_err =
      (pred * edge.measured_i_to_j.inverse()).log();
  Eigen::Matrix<double, 7, 1> r = Eigen::Matrix<double, 7, 1>::Zero();
  r.head<3>() = edge.rot_w * log_err.tail<3>();
  const Eigen::Vector3d t_pred = pred.translation();
  const Eigen::Vector3d t_meas = edge.measured_i_to_j.translation();
  const double pn = t_pred.norm(), mn = t_meas.norm();
  if (pn > 1e-8 && mn > 1e-8) {
    r.segment<3>(3) = edge.dir_w * (t_pred / pn).cross(t_meas / mn);
    r(6) = edge.mag_w * std::log(pn / mn);
  }
  return r;
}

struct FastProblem {
  int num_cams = 0;          // total cameras (free + fixed that observe tracks)
  int num_free_cams = 0;     // indices [0, num_free_cams) are free; [num_free_cams, num_cams) fixed!
  int num_var_tracks = 0;    // tracks eliminated via Schur
  int num_const_tracks = 0;  // control points (added directly to B_cc)
  int num_obs = 0;

  bool all_division_shared = false;
  bool all_identity_cov = true;
  bool has_any_depth_prior = false;
  bool has_any_point_prior = false;
  double shared_K[5] = {0};

  std::vector<CamData> cams;
  // Track ranges of the parallel residual loops, set by the solver.
  std::vector<int> residual_bounds;

  // Variable tracks (sorted by min free camera index)
  std::vector<TrackId> var_track_ids;
  std::vector<double> pt_x, pt_y, pt_z;
  std::vector<uint8_t> pt_has_prior;
  std::vector<double> pt_prior_xyz;   // 3 * num_var_tracks
  std::vector<double> pt_prior_si;    // 9 * num_var_tracks (col-major)
  std::vector<int32_t> track_obs_off;  // size num_var_tracks + 1

  // Observations of variable tracks (SoA)
  std::vector<int32_t> obs_cam;
  std::vector<double> obs_u, obs_v;
  std::vector<double> obs_si;          // 4 * num_obs if !all_identity_cov
  std::vector<double> obs_depth;       // num_obs if has_any_depth_prior
  std::vector<double> obs_depth_sqrt_info;

  // Observations of constant tracks (directly constrain cameras)
  struct ConstObs {
    int32_t cam_idx;
    double X, Y, Z;
    double u, v;
    double si00, si01, si10, si11;
    double depth_prior;
    double depth_sqrt_info;
  };
  std::vector<ConstObs> const_obs;

  // Relative pose constraints (SE3)
  std::vector<RelPoseEdge> rel_edges;
};

// ============================================================================
// Block-6x6 Skyline matrix stored with 6x8 padded rows (48 scalars / block).
// Upper triangular U such that S = U^T U.
// Only free cameras [0, N) live in the skyline!
// ============================================================================
template <typename Scalar>
struct BlockSkylinePadded {
  int N = 0;
  std::vector<int> col_top;
  std::vector<int> col_off;
  int num_blocks = 0;
  AlignedBuffer<Scalar> data;

  void InitStructure(const int num_free_cams,
                     const std::vector<int>& top_per_col) {
    N = num_free_cams;
    col_top = top_per_col;
    col_off.resize(N + 1);
    int off = 0;
    for (int j = 0; j < N; ++j) {
      col_off[j] = off;
      off += (j - col_top[j] + 1);
    }
    col_off[N] = off;
    num_blocks = off;
    data.Resize(static_cast<size_t>(num_blocks) * 48);
  }

  inline Scalar* Block(const int i, const int j) {
    return data.ptr + static_cast<size_t>(col_off[j] + (i - col_top[j])) * 48;
  }
  inline const Scalar* Block(const int i, const int j) const {
    return data.ptr + static_cast<size_t>(col_off[j] + (i - col_top[j])) * 48;
  }
};

// ============================================================================
// Scalar fallback block microkernels (6x8 padded blocks).
// ============================================================================
template <typename Scalar>
inline void SubMat6x6T_Scalar(Scalar* __restrict__ C,
                              const Scalar* __restrict__ A,
                              const Scalar* __restrict__ B) {
  for (int p = 0; p < 6; ++p) {
    const Scalar* ap = A + 8 * p;
    const Scalar* bp = B + 8 * p;
    for (int r = 0; r < 6; ++r) {
      const Scalar apr = ap[r];
      Scalar* cr = C + 8 * r;
      for (int c = 0; c < 6; ++c) {
        cr[c] -= apr * bp[c];
      }
    }
  }
}

template <typename Scalar>
inline void SubMat6x3_Scalar(Scalar* __restrict__ C,
                             const Scalar* __restrict__ W,
                             const Scalar* __restrict__ Et) {
  for (int r = 0; r < 6; ++r) {
    const Scalar w0 = W[4 * r + 0];
    const Scalar w1 = W[4 * r + 1];
    const Scalar w2 = W[4 * r + 2];
    Scalar* cr = C + 8 * r;
    for (int c = 0; c < 6; ++c) {
      cr[c] -= w0 * Et[c] + w1 * Et[8 + c] + w2 * Et[16 + c];
    }
  }
}

template <typename Scalar>
inline void AddOuter2x6_Scalar(Scalar* __restrict__ Bcc,
                               const Scalar jc0[8],
                               const Scalar jc1[8]) {
  for (int r = 0; r < 6; ++r) {
    const Scalar a0 = jc0[r], a1 = jc1[r];
    Scalar* cr = Bcc + 8 * r;
    for (int c = 0; c < 6; ++c) {
      cr[c] += a0 * jc0[c] + a1 * jc1[c];
    }
  }
}

template <typename Scalar>
inline void TrsmLeftUpperT6x8_Scalar(const Scalar* __restrict__ U,
                                     Scalar* __restrict__ X) {
  for (int i = 0; i < 6; ++i) {
    const Scalar inv_d = Scalar(1.0) / U[8 * i + i];
    Scalar* xi = X + 8 * i;
    for (int k = 0; k < i; ++k) {
      const Scalar uki = U[8 * k + i];
      const Scalar* xk = X + 8 * k;
      for (int c = 0; c < 6; ++c) xi[c] -= uki * xk[c];
    }
    for (int c = 0; c < 6; ++c) xi[c] *= inv_d;
  }
}

template <typename Scalar>
inline bool Chol6x6UpperPadded(Scalar* U) {
  for (int i = 0; i < 6; ++i) {
    double s = static_cast<double>(U[8 * i + i]);
    for (int k = 0; k < i; ++k) {
      const double uki = static_cast<double>(U[8 * k + i]);
      s -= uki * uki;
    }
    if (s <= 1e-18 || !std::isfinite(s)) return false;
    const double d = std::sqrt(s);
    const double inv_d = 1.0 / d;
    U[8 * i + i] = static_cast<Scalar>(d);
    for (int j = i + 1; j < 6; ++j) {
      double t = static_cast<double>(U[8 * i + j]);
      for (int k = 0; k < i; ++k) {
        t -= static_cast<double>(U[8 * k + i]) *
             static_cast<double>(U[8 * k + j]);
      }
      U[8 * i + j] = static_cast<Scalar>(t * inv_d);
    }
    for (int j = 0; j < i; ++j) U[8 * i + j] = Scalar(0);
    U[8 * i + 6] = Scalar(0);
    U[8 * i + 7] = Scalar(0);
  }
  return true;
}

// ============================================================================
// Runtime-dispatched AVX2+FMA microkernels (compiled with target("avx2,fma")
// so portable BUILD_MARCH_NATIVE=0 wheels STILL get full AVX2+FMA!).
// ============================================================================
#if THEIA_FAST_BA_X86_AVX2_DISPATCH

__attribute__((target("avx2,fma"))) inline void SubMat6x6T_Fp32_Avx2(
    float* __restrict__ C,
    const float* __restrict__ A,
    const float* __restrict__ B) {
  __m256 c0 = _mm256_load_ps(C + 0);
  __m256 c1 = _mm256_load_ps(C + 8);
  __m256 c2 = _mm256_load_ps(C + 16);
  __m256 c3 = _mm256_load_ps(C + 24);
  __m256 c4 = _mm256_load_ps(C + 32);
  __m256 c5 = _mm256_load_ps(C + 40);
  for (int p = 0; p < 6; ++p) {
    const __m256 bp = _mm256_load_ps(B + 8 * p);
    c0 = _mm256_fnmadd_ps(_mm256_set1_ps(A[8 * p + 0]), bp, c0);
    c1 = _mm256_fnmadd_ps(_mm256_set1_ps(A[8 * p + 1]), bp, c1);
    c2 = _mm256_fnmadd_ps(_mm256_set1_ps(A[8 * p + 2]), bp, c2);
    c3 = _mm256_fnmadd_ps(_mm256_set1_ps(A[8 * p + 3]), bp, c3);
    c4 = _mm256_fnmadd_ps(_mm256_set1_ps(A[8 * p + 4]), bp, c4);
    c5 = _mm256_fnmadd_ps(_mm256_set1_ps(A[8 * p + 5]), bp, c5);
  }
  _mm256_store_ps(C + 0, c0);
  _mm256_store_ps(C + 8, c1);
  _mm256_store_ps(C + 16, c2);
  _mm256_store_ps(C + 24, c3);
  _mm256_store_ps(C + 32, c4);
  _mm256_store_ps(C + 40, c5);
}

__attribute__((target("avx2,fma"))) inline void SubMat6x3_Fp32_Avx2(
    float* __restrict__ C,
    const float* __restrict__ W,
    const float* __restrict__ Et) {
  const __m256 e0 = _mm256_load_ps(Et + 0);
  const __m256 e1 = _mm256_load_ps(Et + 8);
  const __m256 e2 = _mm256_load_ps(Et + 16);
  for (int r = 0; r < 6; ++r) {
    __m256 c = _mm256_load_ps(C + 8 * r);
    c = _mm256_fnmadd_ps(_mm256_set1_ps(W[4 * r + 0]), e0, c);
    c = _mm256_fnmadd_ps(_mm256_set1_ps(W[4 * r + 1]), e1, c);
    c = _mm256_fnmadd_ps(_mm256_set1_ps(W[4 * r + 2]), e2, c);
    _mm256_store_ps(C + 8 * r, c);
  }
}

__attribute__((target("avx2,fma"))) inline void AddOuter2x6_Fp32_Avx2(
    float* __restrict__ Bcc,
    const float jc0[8],
    const float jc1[8]) {
  const __m256 v0 = _mm256_load_ps(jc0);
  const __m256 v1 = _mm256_load_ps(jc1);
  for (int r = 0; r < 6; ++r) {
    __m256 c = _mm256_load_ps(Bcc + 8 * r);
    c = _mm256_fmadd_ps(_mm256_set1_ps(jc0[r]), v0, c);
    c = _mm256_fmadd_ps(_mm256_set1_ps(jc1[r]), v1, c);
    _mm256_store_ps(Bcc + 8 * r, c);
  }
}

__attribute__((target("avx2,fma"))) inline void TrsmLeftUpperT6x8_Fp32_Avx2(
    const float* __restrict__ U,
    float* __restrict__ X) {
  __m256 x0 = _mm256_mul_ps(_mm256_load_ps(X + 0), _mm256_set1_ps(1.0f / U[0]));
  _mm256_store_ps(X + 0, x0);

  __m256 x1 = _mm256_fnmadd_ps(_mm256_set1_ps(U[1]), x0, _mm256_load_ps(X + 8));
  x1 = _mm256_mul_ps(x1, _mm256_set1_ps(1.0f / U[9]));
  _mm256_store_ps(X + 8, x1);

  __m256 x2 = _mm256_load_ps(X + 16);
  x2 = _mm256_fnmadd_ps(_mm256_set1_ps(U[2]), x0, x2);
  x2 = _mm256_fnmadd_ps(_mm256_set1_ps(U[10]), x1, x2);
  x2 = _mm256_mul_ps(x2, _mm256_set1_ps(1.0f / U[18]));
  _mm256_store_ps(X + 16, x2);

  __m256 x3 = _mm256_load_ps(X + 24);
  x3 = _mm256_fnmadd_ps(_mm256_set1_ps(U[3]), x0, x3);
  x3 = _mm256_fnmadd_ps(_mm256_set1_ps(U[11]), x1, x3);
  x3 = _mm256_fnmadd_ps(_mm256_set1_ps(U[19]), x2, x3);
  x3 = _mm256_mul_ps(x3, _mm256_set1_ps(1.0f / U[27]));
  _mm256_store_ps(X + 24, x3);

  __m256 x4 = _mm256_load_ps(X + 32);
  x4 = _mm256_fnmadd_ps(_mm256_set1_ps(U[4]), x0, x4);
  x4 = _mm256_fnmadd_ps(_mm256_set1_ps(U[12]), x1, x4);
  x4 = _mm256_fnmadd_ps(_mm256_set1_ps(U[20]), x2, x4);
  x4 = _mm256_fnmadd_ps(_mm256_set1_ps(U[28]), x3, x4);
  x4 = _mm256_mul_ps(x4, _mm256_set1_ps(1.0f / U[36]));
  _mm256_store_ps(X + 32, x4);

  __m256 x5 = _mm256_load_ps(X + 40);
  x5 = _mm256_fnmadd_ps(_mm256_set1_ps(U[5]), x0, x5);
  x5 = _mm256_fnmadd_ps(_mm256_set1_ps(U[13]), x1, x5);
  x5 = _mm256_fnmadd_ps(_mm256_set1_ps(U[21]), x2, x5);
  x5 = _mm256_fnmadd_ps(_mm256_set1_ps(U[29]), x3, x5);
  x5 = _mm256_fnmadd_ps(_mm256_set1_ps(U[37]), x4, x5);
  x5 = _mm256_mul_ps(x5, _mm256_set1_ps(1.0f / U[45]));
  _mm256_store_ps(X + 40, x5);
}

__attribute__((target("avx2,fma"))) inline void SubMat6x6T_Fp64_Avx2(
    double* __restrict__ C,
    const double* __restrict__ A,
    const double* __restrict__ B) {
  for (int r = 0; r < 6; ++r) {
    __m256d c0 = _mm256_load_pd(C + 8 * r + 0);
    __m256d c1 = _mm256_load_pd(C + 8 * r + 4);
    for (int p = 0; p < 6; ++p) {
      const __m256d a = _mm256_set1_pd(A[8 * p + r]);
      c0 = _mm256_fnmadd_pd(a, _mm256_load_pd(B + 8 * p + 0), c0);
      c1 = _mm256_fnmadd_pd(a, _mm256_load_pd(B + 8 * p + 4), c1);
    }
    _mm256_store_pd(C + 8 * r + 0, c0);
    _mm256_store_pd(C + 8 * r + 4, c1);
  }
}

__attribute__((target("avx2,fma"))) inline void SubMat6x3_Fp64_Avx2(
    double* __restrict__ C,
    const double* __restrict__ W,
    const double* __restrict__ Et) {
  const __m256d e00 = _mm256_load_pd(Et + 0);
  const __m256d e01 = _mm256_load_pd(Et + 4);
  const __m256d e10 = _mm256_load_pd(Et + 8);
  const __m256d e11 = _mm256_load_pd(Et + 12);
  const __m256d e20 = _mm256_load_pd(Et + 16);
  const __m256d e21 = _mm256_load_pd(Et + 20);
  for (int r = 0; r < 6; ++r) {
    __m256d c0 = _mm256_load_pd(C + 8 * r + 0);
    __m256d c1 = _mm256_load_pd(C + 8 * r + 4);
    const __m256d w0 = _mm256_set1_pd(W[4 * r + 0]);
    const __m256d w1 = _mm256_set1_pd(W[4 * r + 1]);
    const __m256d w2 = _mm256_set1_pd(W[4 * r + 2]);
    c0 = _mm256_fnmadd_pd(w0, e00, c0);
    c1 = _mm256_fnmadd_pd(w0, e01, c1);
    c0 = _mm256_fnmadd_pd(w1, e10, c0);
    c1 = _mm256_fnmadd_pd(w1, e11, c1);
    c0 = _mm256_fnmadd_pd(w2, e20, c0);
    c1 = _mm256_fnmadd_pd(w2, e21, c1);
    _mm256_store_pd(C + 8 * r + 0, c0);
    _mm256_store_pd(C + 8 * r + 4, c1);
  }
}

__attribute__((target("avx2,fma"))) inline void AddOuter2x6_Fp64_Avx2(
    double* __restrict__ Bcc,
    const double jc0[8],
    const double jc1[8]) {
  const __m256d v00 = _mm256_load_pd(jc0 + 0);
  const __m256d v01 = _mm256_load_pd(jc0 + 4);
  const __m256d v10 = _mm256_load_pd(jc1 + 0);
  const __m256d v11 = _mm256_load_pd(jc1 + 4);
  for (int r = 0; r < 6; ++r) {
    __m256d c0 = _mm256_load_pd(Bcc + 8 * r + 0);
    __m256d c1 = _mm256_load_pd(Bcc + 8 * r + 4);
    const __m256d a0 = _mm256_set1_pd(jc0[r]);
    const __m256d a1 = _mm256_set1_pd(jc1[r]);
    c0 = _mm256_fmadd_pd(a0, v00, c0);
    c1 = _mm256_fmadd_pd(a0, v01, c1);
    c0 = _mm256_fmadd_pd(a1, v10, c0);
    c1 = _mm256_fmadd_pd(a1, v11, c1);
    _mm256_store_pd(Bcc + 8 * r + 0, c0);
    _mm256_store_pd(Bcc + 8 * r + 4, c1);
  }
}

__attribute__((target("avx2,fma"))) inline void TrsmLeftUpperT6x8_Fp64_Avx2(
    const double* __restrict__ U,
    double* __restrict__ X) {
  for (int i = 0; i < 6; ++i) {
    __m256d x0 = _mm256_load_pd(X + 8 * i + 0);
    __m256d x1 = _mm256_load_pd(X + 8 * i + 4);
    for (int k = 0; k < i; ++k) {
      const __m256d u = _mm256_set1_pd(U[8 * k + i]);
      x0 = _mm256_fnmadd_pd(u, _mm256_load_pd(X + 8 * k + 0), x0);
      x1 = _mm256_fnmadd_pd(u, _mm256_load_pd(X + 8 * k + 4), x1);
    }
    const __m256d inv_d = _mm256_set1_pd(1.0 / U[8 * i + i]);
    _mm256_store_pd(X + 8 * i + 0, _mm256_mul_pd(x0, inv_d));
    _mm256_store_pd(X + 8 * i + 4, _mm256_mul_pd(x1, inv_d));
  }
}

__attribute__((target("avx2,fma"))) bool FactorizeSkylineFp32_Avx2(
    BlockSkylinePadded<float>& S) {
  const int N = S.N;
  for (int j = 0; j < N; ++j) {
    const int top_j = S.col_top[j];
    for (int i = top_j; i < j; ++i) {
      float* Uij = S.Block(i, j);
      const int k0 = std::max(S.col_top[i], top_j);
      for (int k = k0; k < i; ++k) {
        SubMat6x6T_Fp32_Avx2(Uij, S.Block(k, i), S.Block(k, j));
      }
      TrsmLeftUpperT6x8_Fp32_Avx2(S.Block(i, i), Uij);
    }
    float* Ujj = S.Block(j, j);
    for (int k = top_j; k < j; ++k) {
      const float* Ukj = S.Block(k, j);
      SubMat6x6T_Fp32_Avx2(Ujj, Ukj, Ukj);
    }
    if (!Chol6x6UpperPadded(Ujj)) return false;
  }
  return true;
}

__attribute__((target("avx2,fma"))) bool FactorizeSkylineFp64_Avx2(
    BlockSkylinePadded<double>& S) {
  const int N = S.N;
  for (int j = 0; j < N; ++j) {
    const int top_j = S.col_top[j];
    for (int i = top_j; i < j; ++i) {
      double* Uij = S.Block(i, j);
      const int k0 = std::max(S.col_top[i], top_j);
      for (int k = k0; k < i; ++k) {
        SubMat6x6T_Fp64_Avx2(Uij, S.Block(k, i), S.Block(k, j));
      }
      TrsmLeftUpperT6x8_Fp64_Avx2(S.Block(i, i), Uij);
    }
    double* Ujj = S.Block(j, j);
    for (int k = top_j; k < j; ++k) {
      const double* Ukj = S.Block(k, j);
      SubMat6x6T_Fp64_Avx2(Ujj, Ukj, Ukj);
    }
    if (!Chol6x6UpperPadded(Ujj)) return false;
  }
  return true;
}

__attribute__((target("avx512f"))) inline void SubMat6x6T_Fp64_Avx512(
    double* __restrict__ C,
    const double* __restrict__ A,
    const double* __restrict__ B) {
  for (int r = 0; r < 6; ++r) {
    __m512d c = _mm512_load_pd(C + 8 * r);
    for (int p = 0; p < 6; ++p) {
      c = _mm512_fnmadd_pd(_mm512_set1_pd(A[8 * p + r]),
                           _mm512_load_pd(B + 8 * p), c);
    }
    _mm512_store_pd(C + 8 * r, c);
  }
}

__attribute__((target("avx512f"))) inline void TrsmLeftUpperT6x8_Fp64_Avx512(
    const double* __restrict__ U,
    double* __restrict__ X) {
  for (int i = 0; i < 6; ++i) {
    __m512d x = _mm512_load_pd(X + 8 * i);
    for (int k = 0; k < i; ++k) {
      x = _mm512_fnmadd_pd(_mm512_set1_pd(U[8 * k + i]),
                           _mm512_load_pd(X + 8 * k), x);
    }
    _mm512_store_pd(X + 8 * i, _mm512_mul_pd(x, _mm512_set1_pd(1.0 / U[8 * i + i])));
  }
}

__attribute__((target("avx512f"))) bool FactorizeSkylineFp64_Avx512(
    BlockSkylinePadded<double>& S) {
  const int N = S.N;
  for (int j = 0; j < N; ++j) {
    const int top_j = S.col_top[j];
    for (int i = top_j; i < j; ++i) {
      double* Uij = S.Block(i, j);
      const int k0 = std::max(S.col_top[i], top_j);
      for (int k = k0; k < i; ++k) {
        SubMat6x6T_Fp64_Avx512(Uij, S.Block(k, i), S.Block(k, j));
      }
      TrsmLeftUpperT6x8_Fp64_Avx512(S.Block(i, i), Uij);
    }
    double* Ujj = S.Block(j, j);
    for (int k = top_j; k < j; ++k) {
      const double* Ukj = S.Block(k, j);
      SubMat6x6T_Fp64_Avx512(Ujj, Ukj, Ukj);
    }
    if (!Chol6x6UpperPadded(Ujj)) return false;
  }
  return true;
}

#endif  // THEIA_FAST_BA_X86_AVX2_DISPATCH

// ============================================================================
// ARM64 NEON FMA microkernels (standard ARMv8-A, always available on aarch64:
// Apple Silicon M1-M4, NVIDIA Jetson Orin, AWS Graviton, Raspberry Pi 5).
// ============================================================================
#if THEIA_FAST_BA_ARM64_NEON

// E^T of one observation, held in registers for the blocks of a column.
struct Et6x3Fp32 {
  float32x4_t e00, e01, e10, e11, e20, e21;
};

inline Et6x3Fp32 LoadEt6x3_Neon(const float* __restrict__ Et) {
  return {vld1q_f32(Et + 0),  vld1q_f32(Et + 4),  vld1q_f32(Et + 8),
          vld1q_f32(Et + 12), vld1q_f32(Et + 16), vld1q_f32(Et + 20)};
}

inline void SubMat6x3_Fp32_Neon(float* __restrict__ C,
                                const float* __restrict__ W,
                                const Et6x3Fp32& e) {
  for (int r = 0; r < 6; ++r) {
    const float32x4_t w = vld1q_f32(W + 4 * r);
    float32x4_t c0 = vld1q_f32(C + 8 * r + 0);
    float32x4_t c1 = vld1q_f32(C + 8 * r + 4);
    c0 = vfmsq_laneq_f32(c0, e.e00, w, 0);
    c1 = vfmsq_laneq_f32(c1, e.e01, w, 0);
    c0 = vfmsq_laneq_f32(c0, e.e10, w, 1);
    c1 = vfmsq_laneq_f32(c1, e.e11, w, 1);
    c0 = vfmsq_laneq_f32(c0, e.e20, w, 2);
    c1 = vfmsq_laneq_f32(c1, e.e21, w, 2);
    vst1q_f32(C + 8 * r + 0, c0);
    vst1q_f32(C + 8 * r + 4, c1);
  }
}

inline void SubMat6x3_Fp32_Neon(float* __restrict__ C,
                                const float* __restrict__ W,
                                const float* __restrict__ Et) {
  SubMat6x3_Fp32_Neon(C, W, LoadEt6x3_Neon(Et));
}

inline void AddOuter2x6_Fp32_Neon(float* __restrict__ Bcc,
                                  const float jc0[8],
                                  const float jc1[8]) {
  const float32x4_t v00 = vld1q_f32(jc0 + 0), v01 = vld1q_f32(jc0 + 4);
  const float32x4_t v10 = vld1q_f32(jc1 + 0), v11 = vld1q_f32(jc1 + 4);
  for (int r = 0; r < 6; ++r) {
    float32x4_t c0 = vld1q_f32(Bcc + 8 * r + 0);
    float32x4_t c1 = vld1q_f32(Bcc + 8 * r + 4);
    c0 = vfmaq_n_f32(c0, v00, jc0[r]);
    c1 = vfmaq_n_f32(c1, v01, jc0[r]);
    c0 = vfmaq_n_f32(c0, v10, jc1[r]);
    c1 = vfmaq_n_f32(c1, v11, jc1[r]);
    vst1q_f32(Bcc + 8 * r + 0, c0);
    vst1q_f32(Bcc + 8 * r + 4, c1);
  }
}

struct Et6x3Fp64 {
  float64x2_t e00, e01, e02, e10, e11, e12, e20, e21, e22;
};

inline Et6x3Fp64 LoadEt6x3_Neon(const double* __restrict__ Et) {
  return {vld1q_f64(Et + 0),  vld1q_f64(Et + 2),  vld1q_f64(Et + 4),
          vld1q_f64(Et + 8),  vld1q_f64(Et + 10), vld1q_f64(Et + 12),
          vld1q_f64(Et + 16), vld1q_f64(Et + 18), vld1q_f64(Et + 20)};
}

inline void SubMat6x3_Fp64_Neon(double* __restrict__ C,
                                const double* __restrict__ W,
                                const Et6x3Fp64& e) {
  for (int r = 0; r < 6; ++r) {
    const float64x2_t w01 = vld1q_f64(W + 4 * r);
    const float64x2_t w23 = vld1q_f64(W + 4 * r + 2);
    float64x2_t c0 = vld1q_f64(C + 8 * r + 0);
    float64x2_t c1 = vld1q_f64(C + 8 * r + 2);
    float64x2_t c2 = vld1q_f64(C + 8 * r + 4);
    c0 = vfmsq_laneq_f64(c0, e.e00, w01, 0);
    c1 = vfmsq_laneq_f64(c1, e.e01, w01, 0);
    c2 = vfmsq_laneq_f64(c2, e.e02, w01, 0);
    c0 = vfmsq_laneq_f64(c0, e.e10, w01, 1);
    c1 = vfmsq_laneq_f64(c1, e.e11, w01, 1);
    c2 = vfmsq_laneq_f64(c2, e.e12, w01, 1);
    c0 = vfmsq_laneq_f64(c0, e.e20, w23, 0);
    c1 = vfmsq_laneq_f64(c1, e.e21, w23, 0);
    c2 = vfmsq_laneq_f64(c2, e.e22, w23, 0);
    vst1q_f64(C + 8 * r + 0, c0);
    vst1q_f64(C + 8 * r + 2, c1);
    vst1q_f64(C + 8 * r + 4, c2);
  }
}

inline void SubMat6x3_Fp64_Neon(double* __restrict__ C,
                                const double* __restrict__ W,
                                const double* __restrict__ Et) {
  SubMat6x3_Fp64_Neon(C, W, LoadEt6x3_Neon(Et));
}

inline void AddOuter2x6_Fp64_Neon(double* __restrict__ Bcc,
                                  const double jc0[8],
                                  const double jc1[8]) {
  const float64x2_t v00 = vld1q_f64(jc0 + 0), v01 = vld1q_f64(jc0 + 2), v02 = vld1q_f64(jc0 + 4);
  const float64x2_t v10 = vld1q_f64(jc1 + 0), v11 = vld1q_f64(jc1 + 2), v12 = vld1q_f64(jc1 + 4);
  for (int r = 0; r < 6; ++r) {
    float64x2_t c0 = vld1q_f64(Bcc + 8 * r + 0);
    float64x2_t c1 = vld1q_f64(Bcc + 8 * r + 2);
    float64x2_t c2 = vld1q_f64(Bcc + 8 * r + 4);
    c0 = vfmaq_n_f64(c0, v00, jc0[r]);
    c1 = vfmaq_n_f64(c1, v01, jc0[r]);
    c2 = vfmaq_n_f64(c2, v02, jc0[r]);
    c0 = vfmaq_n_f64(c0, v10, jc1[r]);
    c1 = vfmaq_n_f64(c1, v11, jc1[r]);
    c2 = vfmaq_n_f64(c2, v12, jc1[r]);
    vst1q_f64(Bcc + 8 * r + 0, c0);
    vst1q_f64(Bcc + 8 * r + 2, c1);
    vst1q_f64(Bcc + 8 * r + 4, c2);
  }
}

// A 6x8 block in registers. The fp64 one leaves out the two padding columns.
template <typename Scalar>
struct NeonRows;

template <>
struct NeonRows<float> {
  static constexpr int kLanes = 4, kRegs = 2;
  using Vec = float32x4_t;
  static Vec Load(const float* p) { return vld1q_f32(p); }
  static void Store(float* p, const Vec v) { vst1q_f32(p, v); }
  static Vec Fms(const Vec c, const Vec b, const float a) {
    return vfmsq_n_f32(c, b, a);
  }
  static Vec Scale(const Vec v, const float s) { return vmulq_n_f32(v, s); }
  Vec r[6][kRegs];
};

template <>
struct NeonRows<double> {
  static constexpr int kLanes = 2, kRegs = 3;
  using Vec = float64x2_t;
  static Vec Load(const double* p) { return vld1q_f64(p); }
  static void Store(double* p, const Vec v) { vst1q_f64(p, v); }
  static Vec Fms(const Vec c, const Vec b, const double a) {
    return vfmsq_n_f64(c, b, a);
  }
  static Vec Scale(const Vec v, const double s) { return vmulq_n_f64(v, s); }
  Vec r[6][kRegs];
};

template <typename Scalar>
inline void LoadRows_Neon(const Scalar* C, NeonRows<Scalar>& x) {
  using V = NeonRows<Scalar>;
  for (int r = 0; r < 6; ++r) {
    for (int i = 0; i < V::kRegs; ++i) {
      x.r[r][i] = V::Load(C + 8 * r + V::kLanes * i);
    }
  }
}

template <typename Scalar>
inline void StoreRows_Neon(const NeonRows<Scalar>& x, Scalar* C) {
  using V = NeonRows<Scalar>;
  for (int r = 0; r < 6; ++r) {
    for (int i = 0; i < V::kRegs; ++i) {
      V::Store(C + 8 * r + V::kLanes * i, x.r[r][i]);
    }
  }
}

// C -= A^T B. With kUpper, registers entirely left of the diagonal are skipped.
template <bool kUpper, typename Scalar>
inline void SubMat6x6T_Neon(NeonRows<Scalar>& C,
                            const Scalar* __restrict__ A,
                            const Scalar* __restrict__ B) {
  using V = NeonRows<Scalar>;
  for (int p = 0; p < 6; ++p) {
    typename V::Vec b[V::kRegs];
    for (int i = 0; i < V::kRegs; ++i) b[i] = V::Load(B + 8 * p + V::kLanes * i);
    for (int r = 0; r < 6; ++r) {
      const Scalar a = A[8 * p + r];
      for (int i = kUpper ? r / V::kLanes : 0; i < V::kRegs; ++i) {
        C.r[r][i] = V::Fms(C.r[r][i], b[i], a);
      }
    }
  }
}

// X = U^-T X.
template <typename Scalar>
inline void TrsmLeftUpperT6x8_Neon(const Scalar* __restrict__ U,
                                   NeonRows<Scalar>& X) {
  using V = NeonRows<Scalar>;
  for (int i = 0; i < 6; ++i) {
    for (int k = 0; k < i; ++k) {
      const Scalar u = U[8 * k + i];
      for (int c = 0; c < V::kRegs; ++c) {
        X.r[i][c] = V::Fms(X.r[i][c], X.r[k][c], u);
      }
    }
    const Scalar inv_d = Scalar(1) / U[8 * i + i];
    for (int c = 0; c < V::kRegs; ++c) X.r[i][c] = V::Scale(X.r[i][c], inv_d);
  }
}

template <typename Scalar>
bool FactorizeSkylineNeon(BlockSkylinePadded<Scalar>& S) {
  const int N = S.N;
  NeonRows<Scalar> x;
  for (int j = 0; j < N; ++j) {
    const int top_j = S.col_top[j];
    for (int i = top_j; i < j; ++i) {
      Scalar* Uij = S.Block(i, j);
      const int k0 = std::max(S.col_top[i], top_j);
      LoadRows_Neon(Uij, x);
      for (int k = k0; k < i; ++k) {
        SubMat6x6T_Neon<false>(x, S.Block(k, i), S.Block(k, j));
      }
      TrsmLeftUpperT6x8_Neon(S.Block(i, i), x);
      StoreRows_Neon(x, Uij);
    }
    Scalar* Ujj = S.Block(j, j);
    LoadRows_Neon(Ujj, x);
    for (int k = top_j; k < j; ++k) {
      const Scalar* Ukj = S.Block(k, j);
      SubMat6x6T_Neon<true>(x, Ukj, Ukj);
    }
    StoreRows_Neon(x, Ujj);
    if (!Chol6x6UpperPadded(Ujj)) return false;
  }
  return true;
}

#endif  // THEIA_FAST_BA_ARM64_NEON

template <typename Scalar>
bool FactorizeSkylineScalar(BlockSkylinePadded<Scalar>& S) {
  const int N = S.N;
  for (int j = 0; j < N; ++j) {
    const int top_j = S.col_top[j];
    for (int i = top_j; i < j; ++i) {
      Scalar* Uij = S.Block(i, j);
      const int k0 = std::max(S.col_top[i], top_j);
      for (int k = k0; k < i; ++k) {
        SubMat6x6T_Scalar(Uij, S.Block(k, i), S.Block(k, j));
      }
      TrsmLeftUpperT6x8_Scalar(S.Block(i, i), Uij);
    }
    Scalar* Ujj = S.Block(j, j);
    for (int k = top_j; k < j; ++k) {
      const Scalar* Ukj = S.Block(k, j);
      SubMat6x6T_Scalar(Ujj, Ukj, Ukj);
    }
    if (!Chol6x6UpperPadded(Ujj)) return false;
  }
  return true;
}

template <typename Scalar>
bool FactorizeSkyline(BlockSkylinePadded<Scalar>& S) {
#if THEIA_FAST_BA_X86_AVX2_DISPATCH
  if constexpr (std::is_same_v<Scalar, double>) {
    if (UseAvx512()) return FactorizeSkylineFp64_Avx512(S);
  }
  if (UseAvx2()) {
    if constexpr (std::is_same_v<Scalar, float>) {
      return FactorizeSkylineFp32_Avx2(S);
    } else {
      return FactorizeSkylineFp64_Avx2(S);
    }
  }
#elif THEIA_FAST_BA_ARM64_NEON
  return FactorizeSkylineNeon(S);
#endif
  return FactorizeSkylineScalar(S);
}

// y -= U^T x and y -= U x for one 6x8 block of the factor, in double.
#if THEIA_FAST_BA_ARM64_NEON
// Row r of a block: its six values in three registers.
inline void LoadRow6_Neon(const float* row, float64x2_t v[3]) {
  const float32x4_t head = vld1q_f32(row);
  v[0] = vcvt_f64_f32(vget_low_f32(head));
  v[1] = vcvt_high_f64_f32(head);
  v[2] = vcvt_f64_f32(vld1_f32(row + 4));
}
inline void LoadRow6_Neon(const double* row, float64x2_t v[3]) {
  v[0] = vld1q_f64(row);
  v[1] = vld1q_f64(row + 2);
  v[2] = vld1q_f64(row + 4);
}

// The order of the fused operations per element is that of the scalar code.
template <typename Scalar>
inline void SubBlockTransVec(const Scalar* U, const double* x, double* y) {
  float64x2_t y01 = vld1q_f64(y), y23 = vld1q_f64(y + 2),
              y45 = vld1q_f64(y + 4);
  for (int r = 0; r < 6; ++r) {
    float64x2_t row[3];
    LoadRow6_Neon(U + 8 * r, row);
    y01 = vfmsq_n_f64(y01, row[0], x[r]);
    y23 = vfmsq_n_f64(y23, row[1], x[r]);
    y45 = vfmsq_n_f64(y45, row[2], x[r]);
  }
  vst1q_f64(y, y01);
  vst1q_f64(y + 2, y23);
  vst1q_f64(y + 4, y45);
}

template <typename Scalar>
inline void SubBlockVec(const Scalar* U, const double* x, double* y) {
  for (int r = 0; r < 6; r += 2) {
    float64x2_t a[3], b[3];
    LoadRow6_Neon(U + 8 * r, a);
    LoadRow6_Neon(U + 8 * r + 8, b);
    // Two rows at once: column c of both of them per register.
    float64x2_t acc = vmulq_n_f64(vzip2q_f64(a[0], b[0]), x[1]);
    acc = vfmaq_n_f64(acc, vzip1q_f64(a[0], b[0]), x[0]);
    acc = vfmaq_n_f64(acc, vzip1q_f64(a[1], b[1]), x[2]);
    acc = vfmaq_n_f64(acc, vzip2q_f64(a[1], b[1]), x[3]);
    acc = vfmaq_n_f64(acc, vzip1q_f64(a[2], b[2]), x[4]);
    acc = vfmaq_n_f64(acc, vzip2q_f64(a[2], b[2]), x[5]);
    vst1q_f64(y + r, vsubq_f64(vld1q_f64(y + r), acc));
  }
}
#else
template <typename Scalar>
inline void SubBlockTransVec(const Scalar* U, const double* x, double* y) {
  for (int r = 0; r < 6; ++r) {
    const double xr = x[r];
    const Scalar* row = U + 8 * r;
    for (int c = 0; c < 6; ++c) {
      y[c] -= static_cast<double>(row[c]) * xr;
    }
  }
}

template <typename Scalar>
inline void SubBlockVec(const Scalar* U, const double* x, double* y) {
  for (int r = 0; r < 6; ++r) {
    const Scalar* row = U + 8 * r;
    const double acc =
        static_cast<double>(row[0]) * x[0] +
        static_cast<double>(row[1]) * x[1] +
        static_cast<double>(row[2]) * x[2] +
        static_cast<double>(row[3]) * x[3] +
        static_cast<double>(row[4]) * x[4] +
        static_cast<double>(row[5]) * x[5];
    y[r] -= acc;
  }
}
#endif

template <typename Scalar>
void SolveSkyline(const BlockSkylinePadded<Scalar>& U,
                  const double* rhs,
                  double* x) {
  const int N = U.N;
  std::memcpy(x, rhs, sizeof(double) * 6 * N);

  // Forward solve: U^T y = rhs
  for (int j = 0; j < N; ++j) {
    double y[6] = {x[6 * j + 0], x[6 * j + 1], x[6 * j + 2],
                   x[6 * j + 3], x[6 * j + 4], x[6 * j + 5]};
    for (int i = U.col_top[j]; i < j; ++i) {
      SubBlockTransVec(U.Block(i, j), x + 6 * i, y);
    }
    const Scalar* Ujj = U.Block(j, j);
    for (int r = 0; r < 6; ++r) {
      double s = y[r];
      for (int k = 0; k < r; ++k) {
        s -= static_cast<double>(Ujj[8 * k + r]) * y[k];
      }
      y[r] = s / static_cast<double>(Ujj[8 * r + r]);
    }
    for (int r = 0; r < 6; ++r) x[6 * j + r] = y[r];
  }

  // Backward solve: U x = y
  for (int j = N - 1; j >= 0; --j) {
    double xj[6] = {x[6 * j + 0], x[6 * j + 1], x[6 * j + 2],
                    x[6 * j + 3], x[6 * j + 4], x[6 * j + 5]};
    const Scalar* Ujj = U.Block(j, j);
    for (int r = 5; r >= 0; --r) {
      double s = xj[r];
      for (int c = r + 1; c < 6; ++c) {
        s -= static_cast<double>(Ujj[8 * r + c]) * xj[c];
      }
      xj[r] = s / static_cast<double>(Ujj[8 * r + r]);
    }
    for (int r = 0; r < 6; ++r) x[6 * j + r] = xj[r];
    for (int i = U.col_top[j]; i < j; ++i) {
      SubBlockVec(U.Block(i, j), xj, x + 6 * i);
    }
  }
}

inline bool InvSym3x3(const double H[6], double inv[6]) {
  const double a = H[0], b = H[1], c = H[2];
  const double d = H[3], e = H[4], f = H[5];
  const double c00 = d * f - e * e;
  const double c01 = c * e - b * f;
  const double c02 = b * e - c * d;
  const double det = a * c00 + b * c01 + c * c02;
  if (!(det > std::numeric_limits<double>::min()) || !std::isfinite(det)) {
    return false;
  }
  const double id = 1.0 / det;
  inv[0] = c00 * id;
  inv[1] = c01 * id;
  inv[2] = c02 * id;
  inv[3] = (a * f - c * c) * id;
  inv[4] = (b * c - a * e) * id;
  inv[5] = (a * d - b * b) * id;
  // With det > 0: positive leading minors, a test independent of the scale of
  // the block. Tested on the result, so that the rounding of the inverse does
  // not change with FMA.
  return a > 0.0 && inv[5] > 0.0;
}

// ============================================================================
// Reverse Cuthill-McKee (RCM) ordering on free camera co-visibility graph.
// ============================================================================
std::vector<int> ComputeRcmOrder(const int N,
                                 const std::vector<std::vector<int>>& adj) {
  std::vector<int> order;
  order.reserve(N);
  std::vector<uint8_t> visited(N, 0);
  std::vector<int> deg(N);
  for (int i = 0; i < N; ++i) deg[i] = static_cast<int>(adj[i].size());

  std::vector<int> nbrs;
  for (int start_cand = 0; start_cand < N; ++start_cand) {
    if (visited[start_cand]) continue;
    // Find lowest-degree unvisited node in this connected component.
    int best = start_cand;
    // Quick 2-step pseudo-peripheral finder for tight band.
    auto bfs_farthest = [&](int src) {
      std::queue<int> q;
      std::vector<int> dist(N, -1);
      q.push(src);
      dist[src] = 0;
      int far = src;
      while (!q.empty()) {
        int u = q.front();
        q.pop();
        far = u;
        for (int v : adj[u]) {
          if (!visited[v] && dist[v] < 0) {
            dist[v] = dist[u] + 1;
            q.push(v);
          }
        }
      }
      return far;
    };
    best = bfs_farthest(bfs_farthest(start_cand));

    std::queue<int> q;
    visited[best] = 1;
    q.push(best);
    while (!q.empty()) {
      const int u = q.front();
      q.pop();
      order.push_back(u);
      nbrs.clear();
      for (int v : adj[u]) {
        if (!visited[v]) nbrs.push_back(v);
      }
      std::sort(nbrs.begin(), nbrs.end(),
                [&](int a, int b) { return deg[a] < deg[b]; });
      for (int v : nbrs) {
        if (!visited[v]) {
          visited[v] = 1;
          q.push(v);
        }
      }
    }
  }
  std::reverse(order.begin(), order.end());
  return order;
}

struct CachedObsJ {
  float j00, j01, j02;
  float j10, j11, j12;
  float qx, qy, qz;
  float depth_w;  // weighted depth-prior sqrt_info (0 if none)
};

// The cameras as the AVX2 loops use them; a null pointer selects the scalar
// loops.
struct BatchCameras;

// 0.5 * rho of the point prior of track t at (X, Y, Z), 0 without one.
inline double PointPriorCost(const FastProblem& P,
                             const int t,
                             const double X,
                             const double Y,
                             const double Z,
                             const LossFunctionType loss_type,
                             const double pt_loss_w) {
  if (!P.pt_has_prior[t]) return 0.0;
  const double* pr = P.pt_prior_xyz.data() + 3 * t;
  const double* si = P.pt_prior_si.data() + 9 * t;
  const double d0 = X - pr[0], d1 = Y - pr[1], d2 = Z - pr[2];
  const double r0 = si[0] * d0 + si[3] * d1 + si[6] * d2;
  const double r1 = si[1] * d0 + si[4] * d1 + si[7] * d2;
  const double r2 = si[2] * d0 + si[5] * d1 + si[8] * d2;
  const double sq = r0 * r0 + r1 * r1 + r2 * r2;
  return 0.5 * (pt_loss_w > 0.0 ? EvaluateLoss(loss_type, pt_loss_w, sq).rho
                                : sq);
}

// Adds the point prior of track t to its point block (Hpp, gp), damps it,
// inverts it and stores what the back-substitution needs. Returns false for a
// singular block.
inline bool FinishPointBlock(const FastProblem& P,
                             const int t,
                             const LossFunctionType loss_type,
                             const double pt_loss_w,
                             const double lambda,
                             double Hpp[6],
                             double gp[3],
                             std::vector<double>& Hpp_inv_all,
                             std::vector<double>& gp_all,
                             std::vector<double>& pt_diag,
                             double Hinv[6]) {
  if (P.has_any_point_prior && P.pt_has_prior[t]) {
    const double X = P.pt_x[t], Y = P.pt_y[t], Z = P.pt_z[t];
    const double* pr = P.pt_prior_xyz.data() + 3 * t;
    const double* si = P.pt_prior_si.data() + 9 * t;
    const double d0 = X - pr[0], d1 = Y - pr[1], d2 = Z - pr[2];
    const double r0 = si[0] * d0 + si[3] * d1 + si[6] * d2;
    const double r1 = si[1] * d0 + si[4] * d1 + si[7] * d2;
    const double r2 = si[2] * d0 + si[5] * d1 + si[8] * d2;
    const double w =
        pt_loss_w > 0.0
            ? EvaluateLoss(loss_type, pt_loss_w, r0 * r0 + r1 * r1 + r2 * r2)
                  .sqrt_weight
            : 1.0;
    const double w2 = w * w;
    Hpp[0] += w2 * (si[0] * si[0] + si[1] * si[1] + si[2] * si[2]);
    Hpp[1] += w2 * (si[0] * si[3] + si[1] * si[4] + si[2] * si[5]);
    Hpp[2] += w2 * (si[0] * si[6] + si[1] * si[7] + si[2] * si[8]);
    Hpp[3] += w2 * (si[3] * si[3] + si[4] * si[4] + si[5] * si[5]);
    Hpp[4] += w2 * (si[3] * si[6] + si[4] * si[7] + si[5] * si[8]);
    Hpp[5] += w2 * (si[6] * si[6] + si[7] * si[7] + si[8] * si[8]);
    gp[0] -= w2 * (si[0] * r0 + si[1] * r1 + si[2] * r2);
    gp[1] -= w2 * (si[3] * r0 + si[4] * r1 + si[5] * r2);
    gp[2] -= w2 * (si[6] * r0 + si[7] * r1 + si[8] * r2);
  }

  const double dp0 = std::max(Hpp[0], 1e-6);
  const double dp1 = std::max(Hpp[3], 1e-6);
  const double dp2 = std::max(Hpp[5], 1e-6);
  pt_diag[3 * t + 0] = dp0;
  pt_diag[3 * t + 1] = dp1;
  pt_diag[3 * t + 2] = dp2;
  Hpp[0] += lambda * dp0 + 1e-9;
  Hpp[3] += lambda * dp1 + 1e-9;
  Hpp[5] += lambda * dp2 + 1e-9;

  if (!InvSym3x3(Hpp, Hinv)) {
    std::memset(Hpp_inv_all.data() + 6 * t, 0, sizeof(double) * 6);
    gp_all[3 * t + 0] = gp_all[3 * t + 1] = gp_all[3 * t + 2] = 0.0;
    return false;
  }
  std::memcpy(Hpp_inv_all.data() + 6 * t, Hinv, sizeof(double) * 6);
  gp_all[3 * t + 0] = gp[0];
  gp_all[3 * t + 1] = gp[1];
  gp_all[3 * t + 2] = gp[2];
  return true;
}

#ifdef THEIA_SIMD_MATH
// The block kernels of the batched loops: the AVX2 ones on x86, the NEON ones
// on ARM.
#if defined(THEIA_SIMD_MATH_X86_AVX2)
THEIA_AVX2 inline void AddOuter2x6_Block(float* __restrict__ Bcc, const float* jc0, const float* jc1) {
  AddOuter2x6_Fp32_Avx2(Bcc, jc0, jc1);
}
THEIA_AVX2 inline void AddOuter2x6_Block(double* __restrict__ Bcc, const double* jc0, const double* jc1) {
  AddOuter2x6_Fp64_Avx2(Bcc, jc0, jc1);
}
THEIA_AVX2 inline void SubMat6x3_Block(float* __restrict__ C, const float* W, const float* Et) {
  SubMat6x3_Fp32_Avx2(C, W, Et);
}
THEIA_AVX2 inline void SubMat6x3_Block(double* __restrict__ C, const double* W, const double* Et) {
  SubMat6x3_Fp64_Avx2(C, W, Et);
}
template <typename T>
inline const T* LoadEt_Block(const T* Et) {
  return Et;
}
#elif defined(THEIA_SIMD_MATH_ARM64_NEON)
inline void AddOuter2x6_Block(float* __restrict__ Bcc, const float* jc0, const float* jc1) {
  AddOuter2x6_Fp32_Neon(Bcc, jc0, jc1);
}
inline void AddOuter2x6_Block(double* __restrict__ Bcc, const double* jc0, const double* jc1) {
  AddOuter2x6_Fp64_Neon(Bcc, jc0, jc1);
}
inline Et6x3Fp32 LoadEt_Block(const float* Et) { return LoadEt6x3_Neon(Et); }
inline Et6x3Fp64 LoadEt_Block(const double* Et) { return LoadEt6x3_Neon(Et); }
inline void SubMat6x3_Block(float* __restrict__ C, const float* W, const Et6x3Fp32& Et) {
  SubMat6x3_Fp32_Neon(C, W, Et);
}
inline void SubMat6x3_Block(double* __restrict__ C, const double* W, const Et6x3Fp64& Et) {
  SubMat6x3_Fp64_Neon(C, W, Et);
}
#endif

// ============================================================================
// Residual loops with AVX2, four observations at once, for all camera models.
//
// Tracks are short (often 2 to 4 observations), so the observations are batched
// across tracks: a block of consecutive tracks is projected first and then
// accumulated track by track. Only the projection is instantiated per camera
// model. The scalar loops above and below remain the reference.
// ============================================================================

// Observations per block; small enough for the buffers to stay in the L1 cache.
constexpr int kBlockObs = 64;

// End of the block of tracks starting at t0.
inline int NextBlockEnd(const std::vector<int32_t>& track_obs_off,
                        const int t0,
                        const int te) {
  int t1 = t0 + 1;
  while (t1 < te && track_obs_off[t1 + 1] - track_obs_off[t0] <= kBlockObs) {
    ++t1;
  }
  return t1;
}

// What the loops need of a camera; CamData is several times as large.
struct alignas(64) HotCamera {
  double pose[12];  // R row major, then c
  const double* intrinsics;
  double tan_half_omega;  // FOV only
  CameraIntrinsicsModelType model_type;
};

// Observations [0, n) of a block. X, Y and Z hold the point of each observation
// and are padded to a multiple of four.
struct ObsBlock {
  const HotCamera* cams;
  const int32_t* obs_cam;
  const double* u;
  const double* v;
  const double* X;
  const double* Y;
  const double* Z;
  const double* shared_intrinsics;  // nullptr if the cameras differ
  const int32_t* index;  // observations to project, if not all of them
  int n;                 // their number
};

// Projection of four observations.
struct alignas(32) ProjectionGroup {
  double ex[4], ey[4];  // pixel residual
  double jq[6][4];
  double q[3][4];  // only q[2] without Jacobians
  double R[9][4];
  int valid;  // lane bits
};

// Projects a block into (n + 3) / 4 groups. With an index, the results of
// observation index[i] go to its own lane and the lane bits are only added.
using ProjectGroupsFn = void (*)(const ObsBlock&, ProjectionGroup*);

template <class Model, bool kJacobian, bool kIndexed>
THEIA_AVX2 __attribute__((flatten)) void ProjectGroups(
    const ObsBlock& block, ProjectionGroup* groups) {
  constexpr avx2::ProjectionOutput kOutput =
      kJacobian ? avx2::ProjectionOutput::kPixelJq
                : avx2::ProjectionOutput::kPixel;
  avx2::IntrinsicsAvx2<Model> K{};
  if (block.shared_intrinsics != nullptr) {
    avx2::BroadcastIntrinsics(block.shared_intrinsics, &K);
  }
  avx2::ProjectionAvx2<Model::kIntrinsicsSize> proj;
  for (int k = 0; k < block.n; k += 4) {
    const int lanes = std::min(4, block.n - k);
    // A short last group repeats the last observation.
    int obs[4];
    for (int l = 0; l < 4; ++l) {
      const int i = k + std::min(l, lanes - 1);
      obs[l] = kIndexed ? block.index[i] : i;
    }
    const HotCamera* cam[4];
    const double* pose[4];
    for (int l = 0; l < 4; ++l) {
      cam[l] = block.cams + block.obs_cam[obs[l]];
      pose[l] = cam[l]->pose;
    }
    if (block.shared_intrinsics == nullptr) {
      const double* intrinsics[4];
      alignas(32) double tan_half_omega[4];
      for (int l = 0; l < 4; ++l) {
        intrinsics[l] = cam[l]->intrinsics;
        tan_half_omega[l] = cam[l]->tan_half_omega;
      }
      avx2::LoadIntrinsics(intrinsics, &K, tan_half_omega);
    }
    avx2::Poses4 poses;
    avx2::LoadPoses(pose, &poses);
    __m256d q[3];
    __m256d X, Y, Z;
    if constexpr (kIndexed) {
      X = _mm256_setr_pd(
          block.X[obs[0]], block.X[obs[1]], block.X[obs[2]], block.X[obs[3]]);
      Y = _mm256_setr_pd(
          block.Y[obs[0]], block.Y[obs[1]], block.Y[obs[2]], block.Y[obs[3]]);
      Z = _mm256_setr_pd(
          block.Z[obs[0]], block.Z[obs[1]], block.Z[obs[2]], block.Z[obs[3]]);
    } else {
      X = _mm256_load_pd(block.X + k);
      Y = _mm256_load_pd(block.Y + k);
      Z = _mm256_load_pd(block.Z + k);
    }
    avx2::WorldToCamera(poses, X, Y, Z, q);
    const int valid = avx2::ProjectAvx2<
        kOutput,
        avx2::ProjectionGuard::kFastBundleAdjuster>(K, q[0], q[1], q[2], &proj);

    __m256d u, v;
    if (!kIndexed && lanes == 4) {
      u = _mm256_loadu_pd(block.u + k);
      v = _mm256_loadu_pd(block.v + k);
    } else {
      u = _mm256_setr_pd(
          block.u[obs[0]], block.u[obs[1]], block.u[obs[2]], block.u[obs[3]]);
      v = _mm256_setr_pd(
          block.v[obs[0]], block.v[obs[1]], block.v[obs[2]], block.v[obs[3]]);
    }
    ProjectionGroup scattered;
    ProjectionGroup* out = kIndexed ? &scattered : groups + k / 4;
    _mm256_store_pd(out->ex, proj.px - u);
    _mm256_store_pd(out->ey, proj.py - v);
    _mm256_store_pd(out->q[2], q[2]);
    if constexpr (kJacobian) {
      for (int i = 0; i < 6; ++i) {
        _mm256_store_pd(out->jq[i], proj.jq[i / 3][i % 3]);
      }
      _mm256_store_pd(out->q[0], q[0]);
      _mm256_store_pd(out->q[1], q[1]);
      for (int i = 0; i < 9; ++i) _mm256_store_pd(out->R[i], poses.R[i]);
    }
    if constexpr (kIndexed) {
      for (int l = 0; l < lanes; ++l) {
        ProjectionGroup& group = groups[obs[l] / 4];
        const int lane = obs[l] % 4;
        group.ex[lane] = scattered.ex[l];
        group.ey[lane] = scattered.ey[l];
        group.q[2][lane] = scattered.q[2][l];
        if constexpr (kJacobian) {
          for (int i = 0; i < 6; ++i) group.jq[i][lane] = scattered.jq[i][l];
          group.q[0][lane] = scattered.q[0][l];
          group.q[1][lane] = scattered.q[1][l];
          for (int i = 0; i < 9; ++i) group.R[i][lane] = scattered.R[i][l];
        }
        group.valid |= ((valid >> l) & 1) << lane;
      }
    } else {
      out->valid = valid & ((1 << lanes) - 1);
    }
  }
}

template <bool kJacobian>
ProjectGroupsFn IndexedProjectGroups(const CameraIntrinsicsModelType type) {
  ProjectGroupsFn fn = nullptr;
  avx2::DispatchCameraModel(type, [&](auto tag) {
    fn = &ProjectGroups<typename decltype(tag)::type, kJacobian, true>;
  });
  return fn;
}

// For problems with several camera models. Neighbouring observations often
// differ in model, so the observations of a block are collected per model.
template <bool kJacobian>
void ProjectMixedGroups(const ObsBlock& block, ProjectionGroup* groups) {
  // Only a single long track exceeds kBlockObs observations.
  for (int base = 0; base < block.n; base += kBlockObs) {
    const int count = std::min(kBlockObs, block.n - base);
    // Lanes without an observation or a kernel stay zero and invalid. Models
    // without a kernel (ORTHOGRAPHIC) are rejected by TryFastBundleAdjust.
    std::memset(groups + base / 4, 0,
                sizeof(ProjectionGroup) * ((count + 3) / 4));
    CameraIntrinsicsModelType models[kBlockObs];
    for (int k = 0; k < count; ++k) {
      models[k] = block.cams[block.obs_cam[base + k]].model_type;
    }
    bool done[kBlockObs] = {false};
    for (int first = 0; first < count; ++first) {
      if (done[first]) continue;
      int32_t index[kBlockObs];
      int n = 0;
      for (int k = first; k < count; ++k) {
        if (done[k] || models[k] != models[first]) continue;
        done[k] = true;
        index[n++] = base + k;
      }
      const ProjectGroupsFn kernel =
          IndexedProjectGroups<kJacobian>(models[first]);
      if (kernel == nullptr) continue;
      ObsBlock subset = block;
      subset.index = index;
      subset.n = n;
      kernel(subset, groups);
    }
  }
}

// The cameras of the problem as the AVX2 loops use them.
struct BatchCameras {
  std::vector<HotCamera> cams;
  ProjectGroupsFn jacobians = &ProjectMixedGroups<true>;
  ProjectGroupsFn residuals = &ProjectMixedGroups<false>;
  const double* shared_intrinsics = nullptr;

  // Selects the projection from the models and intrinsics, which are constant
  // in this solver.
  void Init(const std::vector<CamData>& problem_cams) {
    if (problem_cams.empty()) return;
    const CamData& first = problem_cams.front();
    for (const CamData& cam : problem_cams) {
      if (cam.model_type != first.model_type) return;
    }
    avx2::DispatchCameraModel(first.model_type, [&](auto tag) {
      using Model = typename decltype(tag)::type;
      jacobians = &ProjectGroups<Model, true, false>;
      residuals = &ProjectGroups<Model, false, false>;
      for (const CamData& cam : problem_cams) {
        if (!std::equal(first.intrinsics,
                        first.intrinsics + Model::kIntrinsicsSize,
                        cam.intrinsics)) {
          return;
        }
      }
      shared_intrinsics = first.intrinsics;
    });
  }

  // Takes over the poses; to be called whenever they change.
  void Update(const std::vector<CamData>& problem_cams) {
    cams.resize(problem_cams.size());
    for (size_t i = 0; i < problem_cams.size(); ++i) {
      const CamData& cam = problem_cams[i];
      HotCamera& hot = cams[i];
      std::copy(cam.R, cam.R + 9, hot.pose);
      std::copy(cam.c, cam.c + 3, hot.pose + 9);
      hot.intrinsics = cam.intrinsics;
      hot.tan_half_omega =
          cam.model_type == CameraIntrinsicsModelType::FOV
              ? std::tan(cam.intrinsics[analytic::FovPolicy::kExtra] / 2.0)
              : 0.0;
      hot.model_type = cam.model_type;
    }
  }
};

// Point coordinates of the observations of a block, one entry per observation.
struct PointBuffer {
  AlignedBuffer<double> X, Y, Z;
  size_t capacity = 0;

  void Fill(const FastProblem& P,
            const std::vector<double>& px,
            const std::vector<double>& py,
            const std::vector<double>& pz,
            const int t0,
            const int t1) {
    const int o0 = P.track_obs_off[t0];
    const int n = P.track_obs_off[t1] - o0;
    if (static_cast<size_t>(n) + 4 > capacity) {
      capacity = std::max(n, kBlockObs) + 4;
      X.Resize(capacity);
      Y.Resize(capacity);
      Z.Resize(capacity);
    }
    for (int t = t0; t < t1; ++t) {
      for (int k = P.track_obs_off[t] - o0; k < P.track_obs_off[t + 1] - o0;
           ++k) {
        X.ptr[k] = px[t];
        Y.ptr[k] = py[t];
        Z.ptr[k] = pz[t];
      }
    }
    for (int k = n; k % 4 != 0; ++k) {
      X.ptr[k] = X.ptr[n - 1];
      Y.ptr[k] = Y.ptr[n - 1];
      Z.ptr[k] = Z.ptr[n - 1];
    }
  }

  ObsBlock Block(const FastProblem& P,
                 const BatchCameras& batch,
                 const int t0,
                 const int t1) const {
    const int o0 = P.track_obs_off[t0];
    return {batch.cams.data(),
            P.obs_cam.data() + o0,
            P.obs_u.data() + o0,
            P.obs_v.data() + o0,
            X.ptr,
            Y.ptr,
            Z.ptr,
            batch.shared_intrinsics,
            nullptr,
            P.track_obs_off[t1] - o0};
  }
};

// sqrt information of observations [o0 + k, o0 + min(k + 4, n)).
THEIA_AVX2_INLINE void LoadObsSqrtInformation(const FastProblem& P,
                                              const int o0,
                                              const int k,
                                              const int n,
                                              __m256d si[4]) {
  const double* p[4];
  for (int l = 0; l < 4; ++l) {
    p[l] = P.obs_si.data() + 4 * (o0 + std::min(k + l, n - 1));
  }
  avx2::LoadTransposed<4>(p, si);
}

// Cost of the variable tracks [tb, te). Adds the number of observations which
// cannot be projected to *invalid.
THEIA_AVX2 __attribute__((flatten)) double CostChunk_Avx2(
    const FastProblem& P,
    const BatchCameras& batch,
    const LossFunctionType loss_type,
    const double loss_w,
    const double depth_loss_w,
    const double pt_loss_w,
    const std::vector<double>& px,
    const std::vector<double>& py,
    const std::vector<double>& pz,
    const int tb,
    const int te,
    int* invalid) {
  PointBuffer points;
  std::vector<ProjectionGroup> groups;
  double cost = 0.0;
  int num_valid = 0;
  __m256d rho_sum = _mm256_setzero_pd();
  for (int t0 = tb, t1; t0 < te; t0 = t1) {
    t1 = NextBlockEnd(P.track_obs_off, t0, te);
    const int o0 = P.track_obs_off[t0];
    const int n = P.track_obs_off[t1] - o0;
    if (n > 0) {
      points.Fill(P, px, py, pz, t0, t1);
      groups.resize((n + 3) / 4);
      batch.residuals(points.Block(P, batch, t0, t1), groups.data());
    }
    for (int k = 0; k < n; k += 4) {
      const ProjectionGroup& group = groups[k / 4];
      __m256d r0 = _mm256_load_pd(group.ex);
      __m256d r1 = _mm256_load_pd(group.ey);
      if (!P.all_identity_cov) {
        __m256d si[4];
        LoadObsSqrtInformation(P, o0, k, n, si);
        const __m256d e0 = r0, e1 = r1;
        r0 = si[0] * e0 + si[1] * e1;
        r1 = si[2] * e0 + si[3] * e1;
      }
      const __m256d rho =
          avx2::LossRho4(loss_type, loss_w, avx2::SquaredNorm2(r0, r1));
      rho_sum += avx2::And(avx2::LaneMask(group.valid), rho);
      num_valid += __builtin_popcount(group.valid);
      if (P.has_any_depth_prior) {
        for (int l = 0; l < 4; ++l) {
          const int o = o0 + k + l;
          if (((group.valid >> l) & 1) == 0 || P.obs_depth[o] == 0.0) continue;
          const double rd =
              P.obs_depth_sqrt_info[o] * (group.q[2][l] - P.obs_depth[o]);
          cost += 0.5 * EvaluateLoss(loss_type, depth_loss_w, rd * rd).rho;
        }
      }
    }
    if (P.has_any_point_prior) {
      for (int t = t0; t < t1; ++t) {
        cost += PointPriorCost(P, t, px[t], py[t], pz[t], loss_type, pt_loss_w);
      }
    }
  }
  *invalid += P.track_obs_off[te] - P.track_obs_off[tb] - num_valid;
  alignas(32) double s[4];
  _mm256_store_pd(s, rho_sum);
  return cost + 0.5 * (s[0] + s[1] + s[2] + s[3]);
}

// The lanes of x selected by mask, as floats.
THEIA_AVX2_INLINE __m128 MaskedToFloat(const __m256d mask, const __m256d x) {
  return _mm256_cvtpd_ps(_mm256_and_pd(mask, x));
}

// One observation: the rows of Jp, each followed by its residual.
struct alignas(32) PointRows {
  double v0[4];
  double v1[4];
};

// Adds the depth prior of observation o to the point block, the camera block
// and E^T of its track, as in the scalar loop.
template <typename SchurScalar>
inline void AddDepthPrior(const FastProblem& P,
                          const int o,
                          const double* R,
                          const double qx,
                          const double qy,
                          const double qz,
                          const LossFunctionType loss_type,
                          const double depth_loss_w,
                          const bool fix_pos,
                          const bool fix_ori,
                          double Hpp[6],
                          double gp[3],
                          SchurScalar* Bcc,  // nullptr for a fixed camera
                          double* gc,
                          SchurScalar* Et,
                          CachedObsJ* cached) {
  const double rd = P.obs_depth_sqrt_info[o] * (qz - P.obs_depth[o]);
  const double lw =
      EvaluateLoss(loss_type, depth_loss_w, rd * rd).sqrt_weight;
  const double d_w = P.obs_depth_sqrt_info[o] * lw;
  const double rd_w = rd * lw;
  cached->depth_w = static_cast<float>(d_w);
  const double jdp[3] = {d_w * R[6], d_w * R[7], d_w * R[8]};
  Hpp[0] += jdp[0] * jdp[0];
  Hpp[1] += jdp[0] * jdp[1];
  Hpp[2] += jdp[0] * jdp[2];
  Hpp[3] += jdp[1] * jdp[1];
  Hpp[4] += jdp[1] * jdp[2];
  Hpp[5] += jdp[2] * jdp[2];
  for (int i = 0; i < 3; ++i) gp[i] -= jdp[i] * rd_w;
  if (Bcc == nullptr || d_w == 0.0) return;

  double jdc[6] = {0, 0, 0, 0, 0, 0};
  if (!fix_pos) {
    for (int i = 0; i < 3; ++i) jdc[i] = -jdp[i];
  }
  if (!fix_ori) {
    jdc[3] = d_w * qy;
    jdc[4] = -d_w * qx;
  }
  for (int a = 0; a < 6; ++a) {
    gc[a] -= jdc[a] * rd_w;
    for (int b = 0; b < 6; ++b) {
      Bcc[8 * a + b] += static_cast<SchurScalar>(jdc[a] * jdc[b]);
    }
    for (int i = 0; i < 3; ++i) {
      Et[8 * i + a] += static_cast<SchurScalar>(jdp[i] * jdc[a]);
    }
  }
}

// W = E H^-1 of one camera of a track, and g_c -= E H^-1 g_p.
template <typename Scalar>
THEIA_AVX2_INLINE void ComputeW_Avx2(const Scalar* __restrict__ Et,
                                     const double Hinv[6],
                                     const double gp[3],
                                     Scalar* __restrict__ Wa,
                                     double* __restrict__ gc) {
  // Columns of the symmetric H^-1.
  const __m256d h0 = _mm256_setr_pd(Hinv[0], Hinv[1], Hinv[2], 0.0);
  const __m256d h1 = _mm256_setr_pd(Hinv[1], Hinv[3], Hinv[4], 0.0);
  const __m256d h2 = _mm256_setr_pd(Hinv[2], Hinv[4], Hinv[5], 0.0);
  for (int r = 0; r < 6; ++r) {
    __m256d w = _mm256_mul_pd(avx2::Set1(Et[r]), h0);
    w = _mm256_fmadd_pd(avx2::Set1(Et[8 + r]), h1, w);
    w = _mm256_fmadd_pd(avx2::Set1(Et[16 + r]), h2, w);
    avx2::StoreRow4<Scalar>(Wa + 4 * r, w);
  }
  alignas(32) double t[4];
  _mm256_store_pd(t, h0 * gp[0] + h1 * gp[1] + h2 * gp[2]);
  const __m256d t0 = avx2::Set1(t[0]);
  const __m256d t1 = avx2::Set1(t[1]);
  const __m256d t2 = avx2::Set1(t[2]);
  __m256d s = _mm256_mul_pd(avx2::LoadRow4<Scalar>(Et), t0);
  s = _mm256_fmadd_pd(avx2::LoadRow4<Scalar>(Et + 8), t1, s);
  s = _mm256_fmadd_pd(avx2::LoadRow4<Scalar>(Et + 16), t2, s);
  _mm256_storeu_pd(gc, _mm256_loadu_pd(gc) - s);
  __m256d s45 = _mm256_mul_pd(avx2::LoadRow4<Scalar>(Et + 4), t0);
  s45 = _mm256_fmadd_pd(avx2::LoadRow4<Scalar>(Et + 12), t1, s45);
  s45 = _mm256_fmadd_pd(avx2::LoadRow4<Scalar>(Et + 20), t2, s45);
  _mm_storeu_pd(gc + 4,
                _mm_sub_pd(_mm_loadu_pd(gc + 4), _mm256_castpd256_pd128(s45)));
}

// The AVX2 version of AccumulateSchurChunkImpl.
template <typename SchurScalar, typename Accessor>
THEIA_AVX2 __attribute__((flatten)) void AccumulateSchurChunk_Avx2(
    const FastProblem& P,
    const BatchCameras& batch,
    const int N,
    const int tb,
    const int te,
    const LossFunctionType loss_type,
    const double loss_w,
    const double depth_loss_w,
    const double pt_loss_w,
    const bool fix_pos,
    const bool fix_ori,
    const double lambda,
    Accessor& acc,
    std::vector<double>& Hpp_inv_all,
    std::vector<double>& gp_all,
    std::vector<double>& pt_diag,
    std::vector<CachedObsJ>& obs_j) {
  acc.Reset();

  PointBuffer points;
  std::vector<ProjectionGroup> groups;
  // Per observation of a block: Jp and residual, jc0[8] and jc1[8], E^T and W.
  size_t capacity = 0;
  AlignedBuffer<PointRows> rows;
  AlignedBuffer<SchurScalar> Jc_buf;
  AlignedBuffer<SchurScalar> Et_buf;
  AlignedBuffer<SchurScalar> W_buf;
  std::vector<int> cams_t;  // free cameras of a track
  std::vector<int> obs_t;   // and their observations in the block

  const __m256d all = avx2::Eq(avx2::Zero(), avx2::Zero());
  const __m256d pos_mask = fix_pos ? avx2::Zero() : all;
  const __m256d ori_mask = fix_ori ? avx2::Zero() : all;

  for (int t0 = tb, t1; t0 < te; t0 = t1) {
    t1 = NextBlockEnd(P.track_obs_off, t0, te);
    const int o0 = P.track_obs_off[t0];
    const int n = P.track_obs_off[t1] - o0;
    if (static_cast<size_t>(n) + 4 > capacity) {
      capacity = std::max(n, kBlockObs) + 4;
      groups.resize(capacity / 4 + 1);
      rows.Resize(capacity);
      Jc_buf.Resize(capacity * 16);
      Et_buf.Resize(capacity * 24);
      W_buf.Resize(capacity * 24);
      cams_t.reserve(capacity);
      obs_t.reserve(capacity);
    }
    if (n > 0) {
      points.Fill(P, P.pt_x, P.pt_y, P.pt_z, t0, t1);
      batch.jacobians(points.Block(P, batch, t0, t1), groups.data());
    }

    // Residuals, Jacobians and E^T, four observations at a time.
    for (int k = 0; k < n; k += 4) {
      const ProjectionGroup& group = groups[k / 4];
      __m256d r0 = _mm256_load_pd(group.ex);
      __m256d r1 = _mm256_load_pd(group.ey);
      __m256d jq[2][3], q[3], R[9];
      for (int i = 0; i < 6; ++i) {
        jq[i / 3][i % 3] = _mm256_load_pd(group.jq[i]);
      }
      for (int i = 0; i < 3; ++i) q[i] = _mm256_load_pd(group.q[i]);
      for (int i = 0; i < 9; ++i) R[i] = _mm256_load_pd(group.R[i]);
      if (!P.all_identity_cov) {
        __m256d si[4];
        LoadObsSqrtInformation(P, o0, k, n, si);
        avx2::ApplySqrtInformation(si, &r0, &r1, jq);
      }
      const __m256d w = avx2::SqrtLossWeight4(
          loss_type, loss_w, avx2::SquaredNorm2(r0, r1));
      r0 *= w;
      r1 *= w;
      for (int i = 0; i < 3; ++i) {
        jq[0][i] *= w;
        jq[1][i] *= w;
      }

      __m256d jp[2][3], jc[2][6], e[3][6];
      avx2::PointJacobian(jq, R, jp);
      avx2::PoseJacobian(jq, jp, q, jc);
      for (int r = 0; r < 2; ++r) {
        for (int a = 0; a < 6; ++a) {
          jc[r][a] = avx2::And(a < 3 ? pos_mask : ori_mask, jc[r][a]);
          if constexpr (std::is_same_v<SchurScalar, float>) {
            jc[r][a] = _mm256_cvtps_pd(_mm256_cvtpd_ps(jc[r][a]));
          }
        }
      }
      avx2::PointPoseProduct(jp, jc, e);
      for (int r = 0; r < 2; ++r) {
        avx2::StoreTransposed6(Jc_buf.ptr + 16 * k + 8 * r, 16, jc[r]);
      }
      for (int i = 0; i < 3; ++i) {
        avx2::StoreTransposed6(Et_buf.ptr + 24 * k + 8 * i, 24, e[i]);
      }
      constexpr int kRowStride = sizeof(PointRows) / sizeof(double);
      avx2::StoreTransposed4(
          rows.ptr[k].v0, kRowStride, jp[0][0], jp[0][1], jp[0][2], r0);
      avx2::StoreTransposed4(
          rows.ptr[k].v1, kRowStride, jp[1][0], jp[1][1], jp[1][2], r1);

      // Cache J_q and q for the back-substitution; zero for invalid ones.
      const __m256d valid = avx2::LaneMask(group.valid);
      __m128 a = MaskedToFloat(valid, jq[0][0]);
      __m128 b = MaskedToFloat(valid, jq[0][1]);
      __m128 c = MaskedToFloat(valid, jq[0][2]);
      __m128 d = MaskedToFloat(valid, jq[1][0]);
      __m128 f = MaskedToFloat(valid, jq[1][1]);
      __m128 g = MaskedToFloat(valid, jq[1][2]);
      __m128 h = MaskedToFloat(valid, q[0]);
      __m128 i = MaskedToFloat(valid, q[1]);
      __m128 j = MaskedToFloat(valid, q[2]), z0 = _mm_setzero_ps();
      __m128 z1 = _mm_setzero_ps(), z2 = _mm_setzero_ps();
      _MM_TRANSPOSE4_PS(a, b, c, d);
      _MM_TRANSPOSE4_PS(f, g, h, i);
      _MM_TRANSPOSE4_PS(j, z0, z1, z2);
      const __m128 head[4] = {a, b, c, d}, mid[4] = {f, g, h, i};
      const __m128 tail[4] = {j, z0, z1, z2};
      static_assert(sizeof(CachedObsJ) == 10 * sizeof(float), "layout");
      for (int l = 0; l < std::min(4, n - k); ++l) {
        float* dst = &obs_j[o0 + k + l].j00;
        _mm_storeu_ps(dst, head[l]);
        _mm_storeu_ps(dst + 4, mid[l]);
        _mm_storel_pi(reinterpret_cast<__m64*>(dst + 8), tail[l]);
      }
    }

    // Schur elimination, track by track.
    for (int t = t0; t < t1; ++t) {
      cams_t.clear();
      obs_t.clear();
      // Row i: (H_pp(i, 0..2), -g_p(i)).
      __m256d h0 = _mm256_setzero_pd();
      __m256d h1 = _mm256_setzero_pd();
      __m256d h2 = _mm256_setzero_pd();
      double depth_Hpp[6] = {0, 0, 0, 0, 0, 0};
      double depth_gp[3] = {0, 0, 0};
      for (int k = P.track_obs_off[t] - o0; k < P.track_obs_off[t + 1] - o0;
           ++k) {
        const ProjectionGroup& group = groups[k / 4];
        const int lane = k % 4;
        if (((group.valid >> lane) & 1) == 0) continue;
        const PointRows& row = rows.ptr[k];
        const __m256d v0 = _mm256_load_pd(row.v0);
        const __m256d v1 = _mm256_load_pd(row.v1);
        h0 = _mm256_fmadd_pd(_mm256_broadcast_sd(row.v0 + 0), v0, h0);
        h0 = _mm256_fmadd_pd(_mm256_broadcast_sd(row.v1 + 0), v1, h0);
        h1 = _mm256_fmadd_pd(_mm256_broadcast_sd(row.v0 + 1), v0, h1);
        h1 = _mm256_fmadd_pd(_mm256_broadcast_sd(row.v1 + 1), v1, h1);
        h2 = _mm256_fmadd_pd(_mm256_broadcast_sd(row.v0 + 2), v0, h2);
        h2 = _mm256_fmadd_pd(_mm256_broadcast_sd(row.v1 + 2), v1, h2);

        const int o = o0 + k;
        const int cid = P.obs_cam[o];
        SchurScalar* Bcc = nullptr;
        double* gc = nullptr;
        SchurScalar* Et = Et_buf.ptr + 24 * k;
        if (cid < N) {
          const SchurScalar* jc0 = Jc_buf.ptr + 16 * k;
          const SchurScalar* jc1 = jc0 + 8;
          Bcc = acc.GetBccDiag(cid);
          AddOuter2x6_Block(Bcc, jc0, jc1);
          gc = acc.GetG(cid);
          const __m256d r0 = _mm256_broadcast_sd(row.v0 + 3);
          const __m256d r1 = _mm256_broadcast_sd(row.v1 + 3);
          const __m256d g03 =
              _mm256_fmadd_pd(avx2::LoadRow4<SchurScalar>(jc0),
                              r0,
                              avx2::LoadRow4<SchurScalar>(jc1) * r1);
          _mm256_storeu_pd(gc, _mm256_loadu_pd(gc) - g03);
          const __m256d g45 =
              _mm256_fmadd_pd(avx2::LoadRow4<SchurScalar>(jc0 + 4),
                              r0,
                              avx2::LoadRow4<SchurScalar>(jc1 + 4) * r1);
          _mm_storeu_pd(
              gc + 4,
              _mm_sub_pd(_mm_loadu_pd(gc + 4), _mm256_castpd256_pd128(g45)));
          cams_t.push_back(cid);
          obs_t.push_back(k);
        }
        if (P.has_any_depth_prior && P.obs_depth[o] != 0.0) {
          AddDepthPrior(P, o, batch.cams[cid].pose, group.q[0][lane],
                        group.q[1][lane], group.q[2][lane], loss_type,
                        depth_loss_w, fix_pos, fix_ori, depth_Hpp, depth_gp,
                        Bcc, gc, Et, &obs_j[o]);
        }
      }

      alignas(32) double a0[4], a1[4], a2[4];
      _mm256_store_pd(a0, h0);
      _mm256_store_pd(a1, h1);
      _mm256_store_pd(a2, h2);
      double Hpp[6] = {a0[0], a0[1], a0[2], a1[1], a1[2], a2[2]};
      double gp[3] = {-a0[3], -a1[3], -a2[3]};
      if (P.has_any_depth_prior) {
        for (int i = 0; i < 6; ++i) Hpp[i] += depth_Hpp[i];
        for (int i = 0; i < 3; ++i) gp[i] += depth_gp[i];
      }
      double Hinv[6];
      if (!FinishPointBlock(P, t, loss_type, pt_loss_w, lambda, Hpp, gp,
                            Hpp_inv_all, gp_all, pt_diag, Hinv)) {
        continue;
      }

      const int nf = static_cast<int>(cams_t.size());
      for (int a = 0; a < nf; ++a) {
        ComputeW_Avx2(Et_buf.ptr + 24 * obs_t[a], Hinv, gp,
                      W_buf.ptr + 24 * a, acc.GetG(cams_t[a]));
      }
      // Column by column: S is stored by column, so the blocks of one column
      // lie close together. The cameras are distinct and ascending.
      for (int b = 0; b < nf; ++b) {
        const auto column = acc.GetColumn(cams_t[b]);
        const auto Etb = LoadEt_Block(Et_buf.ptr + 24 * obs_t[b]);
        for (int a = Accessor::kDiagOnly ? b : 0; a <= b; ++a) {
          SubMat6x3_Block(column.Block(cams_t[a]), W_buf.ptr + 24 * a, Etb);
        }
      }
    }
  }
}

// Per observation part of the back-substitution for observations
// [o0, o0 + n): out receives R^T J_q^T J_q dq, four doubles per observation,
// and needs room for n rounded up to a multiple of four.
THEIA_AVX2 __attribute__((flatten)) void BackSubstituteObs_Avx2(
    const FastProblem& P,
    const BatchCameras& batch,
    const int N,
    const std::vector<double>& dx_cam,
    const std::vector<CachedObsJ>& obs_j,
    const int o0,
    const int n,
    double* out) {
  static const double kZero[6] = {0};
  for (int k = 0; k < n; k += 4) {
    const double* pose[4];
    const double* dx[4];
    const float* J[4];
    for (int l = 0; l < 4; ++l) {
      const int o = o0 + std::min(k + l, n - 1);
      const int cid = P.obs_cam[o];
      pose[l] = batch.cams[cid].pose;
      dx[l] = cid < N ? dx_cam.data() + 6 * cid : kZero;
      J[l] = &obs_j[o].j00;
    }
    __m256d R[9], d0[4], d2[4];
    avx2::LoadTransposed<9>(pose, R);
    avx2::Transpose4(_mm256_loadu_pd(dx[0]), _mm256_loadu_pd(dx[1]),
                     _mm256_loadu_pd(dx[2]), _mm256_loadu_pd(dx[3]), d0);
    avx2::Transpose4(_mm256_loadu_pd(dx[0] + 2), _mm256_loadu_pd(dx[1] + 2),
                     _mm256_loadu_pd(dx[2] + 2), _mm256_loadu_pd(dx[3] + 2),
                     d2);
    // The cached floats: j00 j01 j02 j10 | j11 j12 qx qy | qz depth_w.
    __m128 a[4], b[4];
    for (int l = 0; l < 4; ++l) {
      a[l] = _mm_loadu_ps(J[l]);
      b[l] = _mm_loadu_ps(J[l] + 4);
    }
    _MM_TRANSPOSE4_PS(a[0], a[1], a[2], a[3]);
    _MM_TRANSPOSE4_PS(b[0], b[1], b[2], b[3]);
    const __m256d j00 = _mm256_cvtps_pd(a[0]), j01 = _mm256_cvtps_pd(a[1]);
    const __m256d j02 = _mm256_cvtps_pd(a[2]), j10 = _mm256_cvtps_pd(a[3]);
    const __m256d j11 = _mm256_cvtps_pd(b[0]), j12 = _mm256_cvtps_pd(b[1]);
    const __m256d qx = _mm256_cvtps_pd(b[2]), qy = _mm256_cvtps_pd(b[3]);
    const __m256d qz = _mm256_cvtps_pd(
        _mm_setr_ps(J[0][8], J[1][8], J[2][8], J[3][8]));
    const __m256d depth_w = _mm256_cvtps_pd(
        _mm_setr_ps(J[0][9], J[1][9], J[2][9], J[3][9]));

    // dq = -R dc + dtheta x q
    __m256d t[3];
    for (int r = 0; r < 3; ++r) {
      t[r] = _mm256_fmadd_pd(
          R[3 * r + 2], d0[2],
          _mm256_fmadd_pd(R[3 * r + 1], d0[1],
                          _mm256_mul_pd(R[3 * r], d0[0])));
    }
    const __m256d dtx = d0[3], dty = d2[2], dtz = d2[3];
    const __m256d dqx = _mm256_fmsub_pd(dty, qz, dtz * qy) - t[0];
    const __m256d dqy = _mm256_fmsub_pd(dtz, qx, dtx * qz) - t[1];
    const __m256d dqz = _mm256_fmsub_pd(dtx, qy, dty * qx) - t[2];
    const __m256d dr0 = _mm256_fmadd_pd(
        j02, dqz, _mm256_fmadd_pd(j01, dqy, j00 * dqx));
    const __m256d dr1 = _mm256_fmadd_pd(
        j12, dqz, _mm256_fmadd_pd(j11, dqy, j10 * dqx));
    const __m256d v0 = _mm256_fmadd_pd(j00, dr0, j10 * dr1);
    const __m256d v1 = _mm256_fmadd_pd(j01, dr0, j11 * dr1);
    __m256d v2 = _mm256_fmadd_pd(j02, dr0, j12 * dr1);
    v2 = _mm256_fmadd_pd(depth_w, depth_w * dqz, v2);
    __m256d u[3];
    for (int r = 0; r < 3; ++r) {
      u[r] = _mm256_fmadd_pd(R[6 + r], v2,
                             _mm256_fmadd_pd(R[3 + r], v1, R[r] * v0));
    }
    __m256d lane[4];
    avx2::Transpose4(u[0], u[1], u[2], avx2::Zero(), lane);
    for (int l = 0; l < 4; ++l) _mm256_storeu_pd(out + 4 * (k + l), lane[l]);
  }
}
#endif  // THEIA_SIMD_MATH

// ============================================================================
// Cost evaluation (exact Ceres cost = 0.5 * sum rho(||r||^2)).
// Observations which cannot be projected add nothing and are counted in
// invalid_obs_count, as the linearization skips them too.
// ============================================================================
double EvaluateCost(const FastProblem& P,
                    const BundleAdjustmentOptions& opts,
                    const std::vector<CamData>& cams,
                    const std::vector<double>& px,
                    const std::vector<double>& py,
                    const std::vector<double>& pz,
                    BatchCameras* batch,  // nullptr: scalar loops
                    const int num_threads,
                    int* invalid_obs_count) {
  const LossFunctionType loss_type = opts.loss_function_type;
  const double loss_w = opts.robust_loss_width;
  const double depth_loss_w = opts.robust_loss_width_depth_prior;
  const double pt_loss_w = opts.robust_loss_width_point_prior;

  const int num_chunks = static_cast<int>(P.residual_bounds.size()) - 1;
  std::vector<double> chunk_costs(num_chunks, 0.0);
  std::vector<int> chunk_invalid(num_chunks, 0);

#ifdef THEIA_SIMD_MATH
  if (batch != nullptr) batch->Update(cams);
#endif

  if (P.num_var_tracks > 0) {
    ParallelFor(
        num_threads, num_chunks, 1,
        [&](const int first_chunk, const int end_chunk, const int) {
          for (int chunk = first_chunk; chunk < end_chunk; ++chunk) {
          const int begin = P.residual_bounds[chunk];
          const int end = P.residual_bounds[chunk + 1];
#ifdef THEIA_SIMD_MATH
          if (batch != nullptr) {
            chunk_costs[chunk] = CostChunk_Avx2(P, *batch, loss_type, loss_w,
                                                depth_loss_w, pt_loss_w, px, py,
                                                pz, begin, end,
                                                &chunk_invalid[chunk]);
            continue;
          }
#endif
          double local_cost = 0.0;
          int local_invalid = 0;
          const bool div_shared = P.all_division_shared;
          const bool id_cov = P.all_identity_cov;
          const bool use_depth = P.has_any_depth_prior;
          const double f = P.shared_K[0];
          const double fy = P.shared_K[0] * P.shared_K[1];
          const double cx = P.shared_K[2];
          const double cy = P.shared_K[3];
          const double k_dist = P.shared_K[4];

          for (int t = begin; t < end; ++t) {
            const double X = px[t], Y = py[t], Z = pz[t];
            const int oa = P.track_obs_off[t];
            const int ob = P.track_obs_off[t + 1];
            for (int o = oa; o < ob; ++o) {
              const CamData& cam = cams[P.obs_cam[o]];
              const double dx = X - cam.c[0];
              const double dy = Y - cam.c[1];
              const double dz = Z - cam.c[2];
              const double qx = cam.R[0] * dx + cam.R[1] * dy + cam.R[2] * dz;
              const double qy = cam.R[3] * dx + cam.R[4] * dy + cam.R[5] * dz;
              const double qz = cam.R[6] * dx + cam.R[7] * dy + cam.R[8] * dz;
              double u_pred = 0.0, v_pred = 0.0;
              if (div_shared) {
                if (std::abs(qz) < 1e-12) {
                  ++local_invalid;
                  continue;
                }
                const double inv_z = 1.0 / qz;
                const double ux = f * qx * inv_z;
                const double uy = fy * qy * inv_z;
                const double r2 = ux * ux + uy * uy;
                const double inner = 1.0 - 4.0 * k_dist * r2;
                const double s =
                    (inner > 0.0) ? (2.0 / (1.0 + std::sqrt(inner))) : 1.0;
                u_pred = s * ux + cx;
                v_pred = s * uy + cy;
              } else {
                if (!ProjectGenericCamera(cam.model_type, cam.intrinsics, qx,
                                          qy, qz, &u_pred, &v_pred, nullptr)) {
                  ++local_invalid;
                  continue;
                }
              }
              const double ex = u_pred - P.obs_u[o];
              const double ey = v_pred - P.obs_v[o];
              double r0 = ex, r1 = ey;
              if (!id_cov) {
                const double* si = P.obs_si.data() + 4 * o;
                r0 = si[0] * ex + si[1] * ey;
                r1 = si[2] * ex + si[3] * ey;
              }
              const double sq = r0 * r0 + r1 * r1;
              local_cost += 0.5 * EvaluateLoss(loss_type, loss_w, sq).rho;

              if (use_depth && P.obs_depth[o] != 0.0) {
                const double rd =
                    P.obs_depth_sqrt_info[o] * (qz - P.obs_depth[o]);
                local_cost +=
                    0.5 * EvaluateLoss(loss_type, depth_loss_w, rd * rd).rho;
              }
            }
            if (P.has_any_point_prior) {
              local_cost +=
                  PointPriorCost(P, t, X, Y, Z, loss_type, pt_loss_w);
            }
          }
          chunk_costs[chunk] = local_cost;
          chunk_invalid[chunk] = local_invalid;
          }
        });
  }

  double total_cost = 0.0;
  int total_invalid = 0;
  for (double c : chunk_costs) total_cost += c;
  for (int inv : chunk_invalid) total_invalid += inv;

  // Constant track observations
  for (const auto& co : P.const_obs) {
    const CamData& cam = cams[co.cam_idx];
    const double dx = co.X - cam.c[0];
    const double dy = co.Y - cam.c[1];
    const double dz = co.Z - cam.c[2];
    const double qx = cam.R[0] * dx + cam.R[1] * dy + cam.R[2] * dz;
    const double qy = cam.R[3] * dx + cam.R[4] * dy + cam.R[5] * dz;
    const double qz = cam.R[6] * dx + cam.R[7] * dy + cam.R[8] * dz;
    double u_pred = 0.0, v_pred = 0.0;
    if (!ProjectGenericCamera(cam.model_type, cam.intrinsics, qx, qy, qz,
                              &u_pred, &v_pred, nullptr)) {
      ++total_invalid;
      continue;
    }
    const double ex = u_pred - co.u;
    const double ey = v_pred - co.v;
    const double r0 = co.si00 * ex + co.si01 * ey;
    const double r1 = co.si10 * ex + co.si11 * ey;
    total_cost +=
        0.5 * EvaluateLoss(loss_type, loss_w, r0 * r0 + r1 * r1).rho;
    if (co.depth_prior != 0.0) {
      const double rd = co.depth_sqrt_info * (qz - co.depth_prior);
      total_cost +=
          0.5 * EvaluateLoss(loss_type, depth_loss_w, rd * rd).rho;
    }
  }

  // Camera priors (only on variable/optimized cameras, matching BundleAdjuster)
  const Eigen::Vector3d g_w = opts.gravity_world_direction;
  const Eigen::Vector3d g_w_unit =
      (g_w.norm() > 1e-12) ? g_w.normalized() : Eigen::Vector3d(0, 0, -1);

  for (int i = 0; i < P.num_cams; ++i) {
    const CamData& cam = cams[i];
    if (cam.fixed) continue;
    if (opts.use_gravity_priors && cam.has_grav) {
      const double* R = cam.R;
      if (opts.gravity_prior_error_type ==
          GravityPriorErrorType::DIRECTION_CROSS) {
        const double gx = R[0] * g_w_unit[0] + R[1] * g_w_unit[1] + R[2] * g_w_unit[2];
        const double gy = R[3] * g_w_unit[0] + R[4] * g_w_unit[1] + R[5] * g_w_unit[2];
        const double gz = R[6] * g_w_unit[0] + R[7] * g_w_unit[1] + R[8] * g_w_unit[2];
        const double* gp = cam.g_prior;
        const double c0 = gp[1] * gz - gp[2] * gy;
        const double c1 = gp[2] * gx - gp[0] * gz;
        const double c2 = gp[0] * gy - gp[1] * gx;
        const double* si = cam.g_si;
        const double r0 = si[0] * c0 + si[3] * c1 + si[6] * c2;
        const double r1 = si[1] * c0 + si[4] * c1 + si[7] * c2;
        const double r2 = si[2] * c0 + si[5] * c1 + si[8] * c2;
        total_cost += 0.5 * (r0 * r0 + r1 * r1 + r2 * r2);
      } else {
        const double gx = R[0] * g_w[0] + R[1] * g_w[1] + R[2] * g_w[2] - cam.g_prior[0];
        const double gy = R[3] * g_w[0] + R[4] * g_w[1] + R[5] * g_w[2] - cam.g_prior[1];
        const double gz = R[6] * g_w[0] + R[7] * g_w[1] + R[8] * g_w[2] - cam.g_prior[2];
        const double* si = cam.g_si;
        const double r0 = si[0] * gx + si[3] * gy + si[6] * gz;
        const double r1 = si[1] * gx + si[4] * gy + si[7] * gz;
        const double r2 = si[2] * gx + si[5] * gy + si[8] * gz;
        total_cost += 0.5 * (r0 * r0 + r1 * r1 + r2 * r2);
      }
    }
    if (opts.use_position_priors && cam.has_pos_prior) {
      const double d0 = cam.pos_prior[0] - cam.c[0];
      const double d1 = cam.pos_prior[1] - cam.c[1];
      const double d2 = cam.pos_prior[2] - cam.c[2];
      const double* si = cam.pos_si;
      const double r0 = si[0] * d0 + si[3] * d1 + si[6] * d2;
      const double r1 = si[1] * d0 + si[4] * d1 + si[7] * d2;
      const double r2 = si[2] * d0 + si[5] * d1 + si[8] * d2;
      total_cost += 0.5 * (r0 * r0 + r1 * r1 + r2 * r2);
    }
    if (opts.use_orientation_priors && cam.has_ori_prior) {
      Eigen::Matrix3d Rm;
      Rm << cam.R[0], cam.R[1], cam.R[2], cam.R[3], cam.R[4], cam.R[5],
          cam.R[6], cam.R[7], cam.R[8];
      const Sophus::SO3d err(Rm * cam.R_prior.transpose());
      const Eigen::Vector3d log_err = err.log();
      const Eigen::Map<const Eigen::Matrix3d> si(cam.ori_si);
      const Eigen::Vector3d r = si * log_err;
      total_cost += 0.5 * r.squaredNorm();
    }
  }

  // Relative pose edges
  for (const auto& edge : P.rel_edges) {
    const CamData& ci = cams[edge.cam_i];
    const CamData& cj = cams[edge.cam_j];
    Eigen::Matrix3d Ri, Rj;
    Ri << ci.R[0], ci.R[1], ci.R[2], ci.R[3], ci.R[4], ci.R[5], ci.R[6],
        ci.R[7], ci.R[8];
    Rj << cj.R[0], cj.R[1], cj.R[2], cj.R[3], cj.R[4], cj.R[5], cj.R[6],
        cj.R[7], cj.R[8];
    const Eigen::Vector3d pi(ci.c[0], ci.c[1], ci.c[2]);
    const Eigen::Vector3d pj(cj.c[0], cj.c[1], cj.c[2]);
    if (edge.scale_invariant) {
      const Eigen::Matrix<double, 7, 1> r =
          EvalScaledRelEdgeResidual(edge, Ri, pi, Rj, pj);
      total_cost += 0.5 * r.squaredNorm();
    } else {
      const Sophus::SE3d gi(Sophus::SO3d(Ri), -(Ri * pi));
      const Sophus::SE3d gj(Sophus::SO3d(Rj), -(Rj * pj));
      const Sophus::SE3d err = (gj * gi.inverse()) * edge.measured_i_to_j.inverse();
      const Eigen::Matrix<double, 6, 1> r = edge.sqrt_info * err.log();
      total_cost += 0.5 * r.squaredNorm();
    }
  }

  *invalid_obs_count = total_invalid;
  return total_cost;
}

// Boundaries of num_chunks contiguous ranges of tracks with about the same
// work, where the work of a track with m observations is
// linear * m + pairs * m * (m + 1) / 2. Ranges of equal track counts are badly
// unbalanced here because the tracks are sorted by their first camera and those
// of the first cameras are the longest.
std::vector<int> BalancedTrackBounds(const std::vector<int32_t>& track_obs_off,
                                     const int num_tracks,
                                     const int num_chunks,
                                     const double linear,
                                     const double pairs) {
  std::vector<double> work(num_tracks + 1, 0.0);
  for (int t = 0; t < num_tracks; ++t) {
    const double m = track_obs_off[t + 1] - track_obs_off[t];
    work[t + 1] = work[t] + linear * m + pairs * 0.5 * m * (m + 1.0);
  }
  std::vector<int> bounds(num_chunks + 1, num_tracks);
  bounds[0] = 0;
  for (int ch = 1; ch < num_chunks; ++ch) {
    const double target = work[num_tracks] * ch / num_chunks;
    bounds[ch] = static_cast<int>(
        std::lower_bound(work.begin(), work.end(), target) - work.begin());
    bounds[ch] = std::clamp(bounds[ch], bounds[ch - 1], num_tracks);
  }
  return bounds;
}

// ============================================================================
// Templated LM solver (SchurScalar = float for mixed precision, double for fp64).
// ============================================================================
inline bool IsIdentityCov2x2(const Eigen::Matrix2d& cov) {
  return std::abs(cov(0, 0) - 1.0) <= 1e-12 &&
         std::abs(cov(1, 1) - 1.0) <= 1e-12 &&
         std::abs(cov(0, 1)) <= 1e-12 &&
         std::abs(cov(1, 0)) <= 1e-12;
}

template <typename SchurScalar>
struct HaloBuf {
  int col_start = 0;
  int col_end = 0;
  std::vector<int> col_off;
  AlignedBuffer<SchurScalar> data;
  std::vector<double> g_cam;
};

// Thread-local sparse Schur accumulator for general (non-banded / loop-closure)
// graphs using 64-byte aligned 6x8 padded blocks for full AVX2 compatibility.
template <typename Scalar>
struct SparseChunkAccum {
  AlignedBuffer<Scalar> diag;       // N * 48
  std::vector<double> g_cam;        // N * 6
  AlignedBuffer<Scalar> off_pool;   // cap * 48 (64-byte aligned)
  std::vector<uint64_t> off_keys;   // (uint64_t(ca) << 32) | cb, ca < cb
  std::unordered_map<uint64_t, int> off_map;
  int num_off = 0;
  int cap_off = 0;

  void Init(int N) {
    diag.Resize(static_cast<size_t>(N) * 48);
    g_cam.assign(static_cast<size_t>(N) * 6, 0.0);
    cap_off = std::max(64, N * 4);
    off_pool.Resize(static_cast<size_t>(cap_off) * 48);
    off_keys.reserve(cap_off);
    off_map.reserve(cap_off * 2);
  }

  void Reset() {
    diag.Zero();
    std::fill(g_cam.begin(), g_cam.end(), 0.0);
    if (num_off > 0) {
      std::memset(off_pool.ptr, 0,
                  sizeof(Scalar) * static_cast<size_t>(num_off) * 48);
    }
  }

  Scalar* GetBlock(int i, int j) {
    if (i == j) return diag.ptr + static_cast<size_t>(i) * 48;
    const uint64_t key =
        (static_cast<uint64_t>(i) << 32) | static_cast<uint32_t>(j);
    auto it = off_map.find(key);
    if (it != off_map.end()) {
      return off_pool.ptr + static_cast<size_t>(it->second) * 48;
    }
    if (num_off >= cap_off) {
      const int new_cap = cap_off * 2;
      AlignedBuffer<Scalar> next_pool;
      next_pool.Resize(static_cast<size_t>(new_cap) * 48);
      if (num_off > 0) {
        std::memcpy(next_pool.ptr, off_pool.ptr,
                    sizeof(Scalar) * static_cast<size_t>(num_off) * 48);
      }
      off_pool = std::move(next_pool);
      cap_off = new_cap;
    }
    const int idx = num_off++;
    std::memset(off_pool.ptr + static_cast<size_t>(idx) * 48, 0,
                sizeof(Scalar) * 48);
    off_keys.push_back(key);
    off_map.emplace(key, idx);
    return off_pool.ptr + static_cast<size_t>(idx) * 48;
  }
};

enum class FastLinearSolverMode {
  kSkyline = 0,
  kBlockSparse = 1,
  kIterativePcg = 2,
};

template <typename Scalar>
struct DiagOnlyChunkAccum {
  AlignedBuffer<Scalar> bcc_diag;  // N * 48 (B_cc before Schur subtraction)
  AlignedBuffer<Scalar> s_diag;    // N * 48 (Schur-Jacobi diag delta = -E^T C^-1 E)
  std::vector<double> g_cam;       // N * 6

  void Init(int N) {
    bcc_diag.Resize(static_cast<size_t>(N) * 48);
    s_diag.Resize(static_cast<size_t>(N) * 48);
    g_cam.assign(static_cast<size_t>(N) * 6, 0.0);
  }
  void Reset() {
    bcc_diag.Zero();
    s_diag.Zero();
    std::fill(g_cam.begin(), g_cam.end(), 0.0);
  }
};

template <typename Scalar>
struct DiagOnlyAccessor {
  DiagOnlyChunkAccum<Scalar>& buf;
  static constexpr bool kDiagOnly = true;
  void Reset() { buf.Reset(); }
  Scalar* GetBccDiag(int i) const {
    return buf.bcc_diag.ptr + static_cast<size_t>(i) * 48;
  }
  Scalar* GetS(int i, int j) const {
    (void)j;
    return buf.s_diag.ptr + static_cast<size_t>(i) * 48;
  }
  // Only the diagonal blocks (j, j) exist here.
  struct Column {
    Scalar* block;
    Scalar* Block(int) const { return block; }
  };
  Column GetColumn(int j) const { return {GetS(j, j)}; }
  double* GetG(int c) const { return buf.g_cam.data() + 6 * c; }
};

template <typename Scalar>
struct SkylineAccessor {
  BlockSkylinePadded<Scalar>& S;
  HaloBuf<Scalar>& halo;
  std::vector<double>& g_cam;
  int my_col_end;
  static constexpr bool kDiagOnly = false;

  void Reset() {
    if (halo.data.ptr != nullptr) {
      halo.data.Zero();
      std::fill(halo.g_cam.begin(), halo.g_cam.end(), 0.0);
    }
  }
  Scalar* GetBccDiag(int i) const { return GetS(i, i); }
  Scalar* GetS(int i, int j) const {
    if (j < my_col_end) return S.Block(i, j);
    return halo.data.ptr +
           static_cast<size_t>(halo.col_off[j - halo.col_start] +
                               (i - S.col_top[j])) *
               48;
  }
  // Column j of S or of the halo: block (i, j) is base + (i - top) * 48.
  struct Column {
    Scalar* base;
    int top;
    Scalar* Block(int i) const {
      return base + static_cast<size_t>(i - top) * 48;
    }
  };
  Column GetColumn(int j) const {
    return {GetS(S.col_top[j], j), S.col_top[j]};
  }
  double* GetG(int c) const {
    if (c < my_col_end) return g_cam.data() + 6 * c;
    return halo.g_cam.data() + 6 * (c - halo.col_start);
  }
};

template <typename Scalar>
struct SparseAccessor {
  SparseChunkAccum<Scalar>& buf;
  static constexpr bool kDiagOnly = false;
  void Reset() { buf.Reset(); }
  Scalar* GetBccDiag(int i) const { return buf.GetBlock(i, i); }
  Scalar* GetS(int i, int j) const { return buf.GetBlock(i, j); }
  struct Column {
    SparseChunkAccum<Scalar>& buf;
    int j;
    Scalar* Block(int i) const { return buf.GetBlock(i, j); }
  };
  Column GetColumn(int j) const { return {buf, j}; }
  double* GetG(int c) const { return buf.g_cam.data() + 6 * c; }
};

template <typename SchurScalar, typename Accessor>
inline void AccumulateSchurChunkImpl(
    const FastProblem& P,
    const int N,
    const int tb,
    const int te,
    const LossFunctionType loss_type,
    const double loss_w,
    const double depth_loss_w,
    const double pt_loss_w,
    const bool fix_pos,
    const bool fix_ori,
    const double lambda,
    Accessor& acc,
    std::vector<double>& Hpp_inv_all,
    std::vector<double>& gp_all,
    std::vector<double>& pt_diag,
    std::vector<CachedObsJ>& obs_j) {
  acc.Reset();
  auto get_g = [&](const int c) -> double* { return acc.GetG(c); };

  std::vector<int> cams_t;
  AlignedBuffer<SchurScalar> Et_buf;
  AlignedBuffer<SchurScalar> W_buf;
  size_t cap_m = 32;
  cams_t.reserve(cap_m);
  Et_buf.Resize(cap_m * 24);
  W_buf.Resize(cap_m * 24);
  alignas(32) SchurScalar jc0[8] = {0};
  alignas(32) SchurScalar jc1[8] = {0};

  const bool id_cov = P.all_identity_cov;
  const bool use_depth = P.has_any_depth_prior;

  for (int t = tb; t < te; ++t) {
    const int oa = P.track_obs_off[t];
    const int ob = P.track_obs_off[t + 1];
    const int m = ob - oa;
    if (static_cast<size_t>(m) > cap_m) {
      cap_m = static_cast<size_t>(m) * 2;
      cams_t.reserve(cap_m);
      Et_buf.Resize(cap_m * 24);
      W_buf.Resize(cap_m * 24);
    }
    const double X = P.pt_x[t], Y = P.pt_y[t], Z = P.pt_z[t];

    double Hpp[6] = {0, 0, 0, 0, 0, 0};
    double gp[3] = {0, 0, 0};
    cams_t.clear();
    int nf = 0;

    auto process_obs = [&](const int o,
                           const double qx,
                           const double qy,
                           const double qz,
                           const double ex,
                           const double ey,
                           const double Jq[6]) {
      const int cid = P.obs_cam[o];
      const CamData& cam = P.cams[cid];
      double r0 = ex, r1 = ey;
      double j00 = Jq[0], j01 = Jq[1], j02 = Jq[2];
      double j10 = Jq[3], j11 = Jq[4], j12 = Jq[5];
      if (!id_cov) {
        const double* si = P.obs_si.data() + 4 * o;
        r0 = si[0] * ex + si[1] * ey;
        r1 = si[2] * ex + si[3] * ey;
        const double nj00 = si[0] * j00 + si[1] * j10;
        const double nj01 = si[0] * j01 + si[1] * j11;
        const double nj02 = si[0] * j02 + si[1] * j12;
        const double nj10 = si[2] * j00 + si[3] * j10;
        const double nj11 = si[2] * j01 + si[3] * j11;
        const double nj12 = si[2] * j02 + si[3] * j12;
        j00 = nj00; j01 = nj01; j02 = nj02;
        j10 = nj10; j11 = nj11; j12 = nj12;
      }
      const double w_sqrt =
          EvaluateLoss(loss_type, loss_w, r0 * r0 + r1 * r1).sqrt_weight;
      r0 *= w_sqrt; r1 *= w_sqrt;
      j00 *= w_sqrt; j01 *= w_sqrt; j02 *= w_sqrt;
      j10 *= w_sqrt; j11 *= w_sqrt; j12 *= w_sqrt;

      float depth_w_cached = 0.0f;
      const double* R = cam.R;
      const double jp00 = j00 * R[0] + j01 * R[3] + j02 * R[6];
      const double jp01 = j00 * R[1] + j01 * R[4] + j02 * R[7];
      const double jp02 = j00 * R[2] + j01 * R[5] + j02 * R[8];
      const double jp10 = j10 * R[0] + j11 * R[3] + j12 * R[6];
      const double jp11 = j10 * R[1] + j11 * R[4] + j12 * R[7];
      const double jp12 = j10 * R[2] + j11 * R[5] + j12 * R[8];

      Hpp[0] += jp00 * jp00 + jp10 * jp10;
      Hpp[1] += jp00 * jp01 + jp10 * jp11;
      Hpp[2] += jp00 * jp02 + jp10 * jp12;
      Hpp[3] += jp01 * jp01 + jp11 * jp11;
      Hpp[4] += jp01 * jp02 + jp11 * jp12;
      Hpp[5] += jp02 * jp02 + jp12 * jp12;
      gp[0] -= jp00 * r0 + jp10 * r1;
      gp[1] -= jp01 * r0 + jp11 * r1;
      gp[2] -= jp02 * r0 + jp12 * r1;

      double rd_w = 0.0;
      double d_w = 0.0;
      if (use_depth && P.obs_depth[o] != 0.0) {
        const double rd = P.obs_depth_sqrt_info[o] * (qz - P.obs_depth[o]);
        const double lw =
            EvaluateLoss(loss_type, depth_loss_w, rd * rd).sqrt_weight;
        d_w = P.obs_depth_sqrt_info[o] * lw;
        rd_w = rd * lw;
        depth_w_cached = static_cast<float>(d_w);
        const double jdp0 = d_w * R[6];
        const double jdp1 = d_w * R[7];
        const double jdp2 = d_w * R[8];
        Hpp[0] += jdp0 * jdp0;
        Hpp[1] += jdp0 * jdp1;
        Hpp[2] += jdp0 * jdp2;
        Hpp[3] += jdp1 * jdp1;
        Hpp[4] += jdp1 * jdp2;
        Hpp[5] += jdp2 * jdp2;
        gp[0] -= jdp0 * rd_w;
        gp[1] -= jdp1 * rd_w;
        gp[2] -= jdp2 * rd_w;
      }

      obs_j[o] = {static_cast<float>(j00), static_cast<float>(j01),
                  static_cast<float>(j02), static_cast<float>(j10),
                  static_cast<float>(j11), static_cast<float>(j12),
                  static_cast<float>(qx),  static_cast<float>(qy),
                  static_cast<float>(qz),  depth_w_cached};

      if (cid < N) {
        if (!fix_pos) {
          jc0[0] = static_cast<SchurScalar>(-jp00);
          jc0[1] = static_cast<SchurScalar>(-jp01);
          jc0[2] = static_cast<SchurScalar>(-jp02);
          jc1[0] = static_cast<SchurScalar>(-jp10);
          jc1[1] = static_cast<SchurScalar>(-jp11);
          jc1[2] = static_cast<SchurScalar>(-jp12);
        } else {
          jc0[0] = jc0[1] = jc0[2] = SchurScalar(0);
          jc1[0] = jc1[1] = jc1[2] = SchurScalar(0);
        }
        if (!fix_ori) {
          jc0[3] = static_cast<SchurScalar>(-j01 * qz + j02 * qy);
          jc0[4] = static_cast<SchurScalar>(j00 * qz - j02 * qx);
          jc0[5] = static_cast<SchurScalar>(-j00 * qy + j01 * qx);
          jc1[3] = static_cast<SchurScalar>(-j11 * qz + j12 * qy);
          jc1[4] = static_cast<SchurScalar>(j10 * qz - j12 * qx);
          jc1[5] = static_cast<SchurScalar>(-j10 * qy + j11 * qx);
        } else {
          jc0[3] = jc0[4] = jc0[5] = SchurScalar(0);
          jc1[3] = jc1[4] = jc1[5] = SchurScalar(0);
        }
        jc0[6] = jc0[7] = SchurScalar(0);
        jc1[6] = jc1[7] = SchurScalar(0);

        SchurScalar* Bcc = acc.GetBccDiag(cid);
#if THEIA_FAST_BA_ARM64_NEON
        if constexpr (std::is_same_v<SchurScalar, float>) {
          AddOuter2x6_Fp32_Neon(Bcc, jc0, jc1);
        } else {
          AddOuter2x6_Fp64_Neon(Bcc, jc0, jc1);
        }
#else
        AddOuter2x6_Scalar(Bcc, jc0, jc1);
#endif
        double* gc = get_g(cid);
        for (int a = 0; a < 6; ++a) {
          gc[a] -= static_cast<double>(jc0[a]) * r0 +
                   static_cast<double>(jc1[a]) * r1;
        }

        SchurScalar* Et = Et_buf.ptr + 24 * nf;
        for (int a = 0; a < 6; ++a) {
          Et[0 + a] = static_cast<SchurScalar>(
              jp00 * static_cast<double>(jc0[a]) +
              jp10 * static_cast<double>(jc1[a]));
          Et[8 + a] = static_cast<SchurScalar>(
              jp01 * static_cast<double>(jc0[a]) +
              jp11 * static_cast<double>(jc1[a]));
          Et[16 + a] = static_cast<SchurScalar>(
              jp02 * static_cast<double>(jc0[a]) +
              jp12 * static_cast<double>(jc1[a]));
        }
        Et[6] = Et[7] = Et[14] = Et[15] = Et[22] = Et[23] = SchurScalar(0);

        if (d_w != 0.0) {
          double jdc[6] = {0, 0, 0, 0, 0, 0};
          if (!fix_pos) {
            jdc[0] = -d_w * R[6];
            jdc[1] = -d_w * R[7];
            jdc[2] = -d_w * R[8];
          }
          if (!fix_ori) {
            jdc[3] = d_w * qy;
            jdc[4] = -d_w * qx;
            jdc[5] = 0.0;
          }
          const double jdp[3] = {d_w * R[6], d_w * R[7], d_w * R[8]};
          for (int a = 0; a < 6; ++a) {
            gc[a] -= jdc[a] * rd_w;
            for (int b = 0; b < 6; ++b) {
              Bcc[8 * a + b] += static_cast<SchurScalar>(jdc[a] * jdc[b]);
            }
            Et[0 + a] += static_cast<SchurScalar>(jdp[0] * jdc[a]);
            Et[8 + a] += static_cast<SchurScalar>(jdp[1] * jdc[a]);
            Et[16 + a] += static_cast<SchurScalar>(jdp[2] * jdc[a]);
          }
        }

        cams_t.push_back(cid);
        nf++;
      }
    };

    for (int o = oa; o < ob; ++o) {
      const CamData& cam = P.cams[P.obs_cam[o]];
      const double dx = X - cam.c[0];
      const double dy = Y - cam.c[1];
      const double dz = Z - cam.c[2];
      const double qx = cam.R[0] * dx + cam.R[1] * dy + cam.R[2] * dz;
      const double qy = cam.R[3] * dx + cam.R[4] * dy + cam.R[5] * dz;
      const double qz = cam.R[6] * dx + cam.R[7] * dy + cam.R[8] * dz;
      double u_pred = 0.0, v_pred = 0.0;
      double Jq[6];
      if (!ProjectGenericCamera(cam.model_type, cam.intrinsics, qx, qy, qz,
                                &u_pred, &v_pred, Jq)) {
        obs_j[o] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
        continue;
      }
      process_obs(o, qx, qy, qz, u_pred - P.obs_u[o], v_pred - P.obs_v[o], Jq);
    }

    double Hinv[6];
    if (!FinishPointBlock(P, t, loss_type, pt_loss_w, lambda, Hpp, gp,
                          Hpp_inv_all, gp_all, pt_diag, Hinv)) {
      continue;
    }

    for (int a = 0; a < nf; ++a) {
      const SchurScalar* Eta = Et_buf.ptr + 24 * a;
      SchurScalar* Wa = W_buf.ptr + 24 * a;
      double* gc = get_g(cams_t[a]);
      for (int r = 0; r < 6; ++r) {
        const double e0 = static_cast<double>(Eta[r]);
        const double e1 = static_cast<double>(Eta[8 + r]);
        const double e2 = static_cast<double>(Eta[16 + r]);
        const double w0 = e0 * Hinv[0] + e1 * Hinv[1] + e2 * Hinv[2];
        const double w1 = e0 * Hinv[1] + e1 * Hinv[3] + e2 * Hinv[4];
        const double w2 = e0 * Hinv[2] + e1 * Hinv[4] + e2 * Hinv[5];
        Wa[4 * r + 0] = static_cast<SchurScalar>(w0);
        Wa[4 * r + 1] = static_cast<SchurScalar>(w1);
        Wa[4 * r + 2] = static_cast<SchurScalar>(w2);
        Wa[4 * r + 3] = SchurScalar(0);
        gc[r] -= w0 * gp[0] + w1 * gp[1] + w2 * gp[2];
      }
    }

    for (int b = 0; b < nf; ++b) {
      const auto column = acc.GetColumn(cams_t[b]);
      const SchurScalar* Etb = Et_buf.ptr + 24 * b;
      for (int a = Accessor::kDiagOnly ? b : 0; a <= b; ++a) {
        SchurScalar* Sab = column.Block(cams_t[a]);
        const SchurScalar* Wa = W_buf.ptr + 24 * a;
#if THEIA_FAST_BA_ARM64_NEON
        if constexpr (std::is_same_v<SchurScalar, float>) {
          SubMat6x3_Fp32_Neon(Sab, Wa, Etb);
        } else {
          SubMat6x3_Fp64_Neon(Sab, Wa, Etb);
        }
#else
        SubMat6x3_Scalar(Sab, Wa, Etb);
#endif
      }
    }
  }
}

// Matrix-free parallel Schur-Jacobi PCG solver for large / dense-hub graphs:
// Solves S * x = rhs where
//   S * v = (Bcc_diag + damp + RelEdges) * v - sum_t E_t^T * Hpp_inv_t * (E_t * v)
// using exact 6x6 Block Schur-Jacobi preconditioner M = diag(S_ii).
template <typename SchurScalar>
bool SolveIterativeSchurPcg(
    const FastProblem& P,
    const int N,
    const int T,
    const int num_threads,
    const bool fix_pos,
    const bool fix_ori,
    const AlignedBuffer<SchurScalar>& bcc_diag,
    const AlignedBuffer<SchurScalar>& s_diag,
    const std::vector<std::tuple<int, int, Eigen::Matrix<double, 6, 6>>>&
        rel_off,
    const std::vector<double>& Hpp_inv_all,
    const std::vector<CachedObsJ>& obs_j,
    const std::vector<double>& rhs,
    const int max_cg_iters,
    const double eta,
    const bool use_ic0_precond,
    std::vector<double>& x) {
  if (N == 0) return true;
  const int dim = 6 * N;
  std::fill(x.begin(), x.end(), 0.0);

  // Optional Incomplete Block-6x6 Cholesky IC(0) preconditioner over nearest
  // temporal/co-visibility neighbors (|cb - ca| <= 4 + rel_off edges): O(N)
  // memory & factorization, strictly stronger than Block-Jacobi on chains/hubs.
  theia::opt::BlockSparseCholesky<double, 6> ic0;
  bool ic0_ready = false;
  if (use_ic0_precond && N >= 2) {
    constexpr int kIc0Window = 4;
    std::vector<std::pair<int, int>> ic0_edges;
    ic0_edges.reserve(static_cast<size_t>(N) * kIc0Window + rel_off.size());
    for (int i = 0; i < N; ++i) {
      for (int j = i + 1; j < std::min(N, i + 1 + kIc0Window); ++j) {
        ic0_edges.emplace_back(i, j);
      }
    }
    for (const auto& [a, b, Hab] : rel_off) {
      (void)Hab;
      if (a != b) ic0_edges.emplace_back(std::min(a, b), std::max(a, b));
    }
    ic0.AnalyzePatternIC0(N, ic0_edges);
    ic0.ZeroValues();
    for (int i = 0; i < N; ++i) {
      Eigen::Matrix<double, 6, 6, Eigen::RowMajor> M;
      const SchurScalar* p = s_diag.ptr + static_cast<size_t>(i) * 48;
      for (int r = 0; r < 6; ++r)
        for (int c = 0; c < 6; ++c) M(r, c) = static_cast<double>(p[8 * r + c]);
      M = 0.5 * (M + M.transpose());
      ic0.AddDiagonalBlock(i, M);
    }
    for (const auto& [a, b, Hab] : rel_off) {
      ic0.AddBlock(a, b, Eigen::Matrix<double, 6, 6, Eigen::RowMajor>(Hab));
    }
    // Accumulate off-diagonal Schur blocks for |cb - ca| <= kIc0Window.
    std::unordered_map<uint64_t, Eigen::Matrix<double, 6, 6, Eigen::RowMajor>>
        ic0_off;
    ic0_off.reserve(static_cast<size_t>(N) * kIc0Window);
    for (int t = 0; t < T; ++t) {
      const double* Hinv = Hpp_inv_all.data() + 6 * t;
      const int oa = P.track_obs_off[t], ob = P.track_obs_off[t + 1];
      for (int i = oa; i < ob && P.obs_cam[i] < N; ++i) {
        const int ca = P.obs_cam[i];
        int j_end = i + 1;
        while (j_end < ob && P.obs_cam[j_end] < N &&
               P.obs_cam[j_end] - ca <= kIc0Window) {
          ++j_end;
        }
        if (j_end == i + 1) continue;
        const auto compute_Et = [&](int o_idx, double Et[18]) {
          const int cid = P.obs_cam[o_idx];
          const double* R = P.cams[cid].R;
          const CachedObsJ& J = obs_j[o_idx];
          const double jp00 = J.j00 * R[0] + J.j01 * R[3] + J.j02 * R[6];
          const double jp01 = J.j00 * R[1] + J.j01 * R[4] + J.j02 * R[7];
          const double jp02 = J.j00 * R[2] + J.j01 * R[5] + J.j02 * R[8];
          const double jp10 = J.j10 * R[0] + J.j11 * R[3] + J.j12 * R[6];
          const double jp11 = J.j10 * R[1] + J.j11 * R[4] + J.j12 * R[7];
          const double jp12 = J.j10 * R[2] + J.j11 * R[5] + J.j12 * R[8];
          double jc0[6] = {0}, jc1[6] = {0};
          if (!fix_pos) {
            jc0[0] = -jp00; jc0[1] = -jp01; jc0[2] = -jp02;
            jc1[0] = -jp10; jc1[1] = -jp11; jc1[2] = -jp12;
          }
          if (!fix_ori) {
            jc0[3] = -J.j01 * J.qz + J.j02 * J.qy;
            jc0[4] =  J.j00 * J.qz - J.j02 * J.qx;
            jc0[5] = -J.j00 * J.qy + J.j01 * J.qx;
            jc1[3] = -J.j11 * J.qz + J.j12 * J.qy;
            jc1[4] =  J.j10 * J.qz - J.j12 * J.qx;
            jc1[5] = -J.j10 * J.qy + J.j11 * J.qx;
          }
          for (int a = 0; a < 6; ++a) {
            Et[0 + a]  = jp00 * jc0[a] + jp10 * jc1[a];
            Et[6 + a]  = jp01 * jc0[a] + jp11 * jc1[a];
            Et[12 + a] = jp02 * jc0[a] + jp12 * jc1[a];
          }
        };
        double Eta[18], Wa[18];
        compute_Et(i, Eta);
        for (int r = 0; r < 6; ++r) {
          Wa[3 * r + 0] = Eta[r] * Hinv[0] + Eta[6 + r] * Hinv[1] + Eta[12 + r] * Hinv[2];
          Wa[3 * r + 1] = Eta[r] * Hinv[1] + Eta[6 + r] * Hinv[3] + Eta[12 + r] * Hinv[4];
          Wa[3 * r + 2] = Eta[r] * Hinv[2] + Eta[6 + r] * Hinv[4] + Eta[12 + r] * Hinv[5];
        }
        for (int j = i + 1; j < j_end; ++j) {
          const int cb = P.obs_cam[j];
          double Etb[18];
          compute_Et(j, Etb);
          const uint64_t key = (static_cast<uint64_t>(ca) << 32) | static_cast<uint32_t>(cb);
          auto it = ic0_off.find(key);
          if (it == ic0_off.end()) {
            it = ic0_off.emplace(key, Eigen::Matrix<double, 6, 6, Eigen::RowMajor>::Zero()).first;
          }
          auto& blk = it->second;
          for (int r = 0; r < 6; ++r)
            for (int c = 0; c < 6; ++c)
              blk(r, c) -= Wa[3 * r] * Etb[c] + Wa[3 * r + 1] * Etb[6 + c] + Wa[3 * r + 2] * Etb[12 + c];
        }
      }
    }
    for (const auto& kv : ic0_off) {
      ic0.AddBlock(static_cast<int>(kv.first >> 32),
                   static_cast<int>(kv.first & 0xffffffffu), kv.second);
    }
    ic0_ready = ic0.FactorizeIC0();
  }

  // Invert N independent 6x6 Schur-Jacobi diagonal blocks M_i = S_ii (fallback/default).
  std::vector<Eigen::Matrix<double, 6, 6>> M_inv;
  if (!ic0_ready) {
    M_inv.resize(N);
    for (int i = 0; i < N; ++i) {
      Eigen::Matrix<double, 6, 6> M;
      const SchurScalar* p = s_diag.ptr + static_cast<size_t>(i) * 48;
      for (int r = 0; r < 6; ++r) {
        for (int c = 0; c < 6; ++c) M(r, c) = static_cast<double>(p[8 * r + c]);
      }
      M = 0.5 * (M + M.transpose());
      Eigen::LDLT<Eigen::Matrix<double, 6, 6>> ldlt(M);
      if (ldlt.info() == Eigen::Success && ldlt.isPositive()) {
        M_inv[i] = ldlt.solve(Eigen::Matrix<double, 6, 6>::Identity());
      } else {
        M_inv[i].setZero();
        for (int d = 0; d < 6; ++d) {
          M_inv[i](d, d) = (M(d, d) > 1e-12) ? (1.0 / M(d, d)) : 1.0;
        }
      }
    }
  }

  auto apply_precond = [&](const std::vector<double>& r,
                           std::vector<double>& z) {
    if (ic0_ready) {
      ic0.Solve(r.data(), z.data());
      if (fix_pos || fix_ori) {
        for (int i = 0; i < N; ++i) {
          if (fix_pos) { z[6 * i] = z[6 * i + 1] = z[6 * i + 2] = 0.0; }
          if (fix_ori) { z[6 * i + 3] = z[6 * i + 4] = z[6 * i + 5] = 0.0; }
        }
      }
      return;
    }
    for (int i = 0; i < N; ++i) {
      const Eigen::Map<const Eigen::Matrix<double, 6, 1>> ri(r.data() + 6 * i);
      Eigen::Map<Eigen::Matrix<double, 6, 1>> zi(z.data() + 6 * i);
      zi.noalias() = M_inv[i] * ri;
      if (fix_pos) zi[0] = zi[1] = zi[2] = 0.0;
      if (fix_ori) zi[3] = zi[4] = zi[5] = 0.0;
    }
  };

  const int n_chunks =
      (T > 0) ? NumParallelChunks(num_threads, T, 512) : 1;
  std::vector<std::vector<double>> t_y(n_chunks, std::vector<double>(dim, 0.0));

  auto apply_S = [&](const std::vector<double>& v, std::vector<double>& y) {
    for (int i = 0; i < N; ++i) {
      const SchurScalar* B = bcc_diag.ptr + static_cast<size_t>(i) * 48;
      const double* vi = v.data() + 6 * i;
      double* yi = y.data() + 6 * i;
      for (int r = 0; r < 6; ++r) {
        const SchurScalar* row = B + 8 * r;
        yi[r] = static_cast<double>(row[0]) * vi[0] +
                static_cast<double>(row[1]) * vi[1] +
                static_cast<double>(row[2]) * vi[2] +
                static_cast<double>(row[3]) * vi[3] +
                static_cast<double>(row[4]) * vi[4] +
                static_cast<double>(row[5]) * vi[5];
      }
    }
    for (const auto& [a, b, Hab] : rel_off) {
      const Eigen::Map<const Eigen::Matrix<double, 6, 1>> va(v.data() + 6 * a);
      const Eigen::Map<const Eigen::Matrix<double, 6, 1>> vb(v.data() + 6 * b);
      Eigen::Map<Eigen::Matrix<double, 6, 1>> ya(y.data() + 6 * a);
      Eigen::Map<Eigen::Matrix<double, 6, 1>> yb(y.data() + 6 * b);
      ya.noalias() += Hab * vb;
      yb.noalias() += Hab.transpose() * va;
    }
    if (T > 0) {
      ParallelFor(
          num_threads, T, 512,
          [&](const int begin, const int end, const int chunk) {
            auto& ly = t_y[chunk];
            std::fill(ly.begin(), ly.end(), 0.0);
            for (int t = begin; t < end; ++t) {
              const double* Hinv = Hpp_inv_all.data() + 6 * t;
              const int oa = P.track_obs_off[t];
              const int ob = P.track_obs_off[t + 1];
              double u0 = 0.0, u1 = 0.0, u2 = 0.0;
              for (int o = oa; o < ob; ++o) {
                const int cid = P.obs_cam[o];
                if (cid >= N) continue;
                const double* R = P.cams[cid].R;
                const double* vc = v.data() + 6 * cid;
                const CachedObsJ& J = obs_j[o];
                const double dqx =
                    (fix_pos ? 0.0
                             : -(R[0] * vc[0] + R[1] * vc[1] + R[2] * vc[2])) +
                    (fix_ori ? 0.0 : (vc[4] * J.qz - vc[5] * J.qy));
                const double dqy =
                    (fix_pos ? 0.0
                             : -(R[3] * vc[0] + R[4] * vc[1] + R[5] * vc[2])) +
                    (fix_ori ? 0.0 : (vc[5] * J.qx - vc[3] * J.qz));
                const double dqz =
                    (fix_pos ? 0.0
                             : -(R[6] * vc[0] + R[7] * vc[1] + R[8] * vc[2])) +
                    (fix_ori ? 0.0 : (vc[3] * J.qy - vc[4] * J.qx));
                const double dr0 = J.j00 * dqx + J.j01 * dqy + J.j02 * dqz;
                const double dr1 = J.j10 * dqx + J.j11 * dqy + J.j12 * dqz;
                const double v0 = J.j00 * dr0 + J.j10 * dr1;
                const double v1 = J.j01 * dr0 + J.j11 * dr1;
                const double v2 = J.j02 * dr0 + J.j12 * dr1;
                u0 += R[0] * v0 + R[3] * v1 + R[6] * v2;
                u1 += R[1] * v0 + R[4] * v1 + R[7] * v2;
                u2 += R[2] * v0 + R[5] * v1 + R[8] * v2;
                if (J.depth_w != 0.0f) {
                  const double wd = static_cast<double>(J.depth_w);
                  const double vd = wd * wd * dqz;
                  u0 += R[6] * vd;
                  u1 += R[7] * vd;
                  u2 += R[8] * vd;
                }
              }
              const double w0 = Hinv[0] * u0 + Hinv[1] * u1 + Hinv[2] * u2;
              const double w1 = Hinv[1] * u0 + Hinv[3] * u1 + Hinv[4] * u2;
              const double w2 = Hinv[2] * u0 + Hinv[4] * u1 + Hinv[5] * u2;
              for (int o = oa; o < ob; ++o) {
                const int cid = P.obs_cam[o];
                if (cid >= N) continue;
                const double* R = P.cams[cid].R;
                const CachedObsJ& J = obs_j[o];
                const double dqw_x = R[0] * w0 + R[1] * w1 + R[2] * w2;
                const double dqw_y = R[3] * w0 + R[4] * w1 + R[5] * w2;
                const double dqw_z = R[6] * w0 + R[7] * w1 + R[8] * w2;
                const double dr0 = J.j00 * dqw_x + J.j01 * dqw_y + J.j02 * dqw_z;
                const double dr1 = J.j10 * dqw_x + J.j11 * dqw_y + J.j12 * dqw_z;
                const double q0 = J.j00 * dr0 + J.j10 * dr1;
                const double q1 = J.j01 * dr0 + J.j11 * dr1;
                const double q2 = J.j02 * dr0 + J.j12 * dr1;
                double* yc = ly.data() + 6 * cid;
                if (!fix_pos) {
                  yc[0] += -(R[0] * q0 + R[3] * q1 + R[6] * q2);
                  yc[1] += -(R[1] * q0 + R[4] * q1 + R[7] * q2);
                  yc[2] += -(R[2] * q0 + R[5] * q1 + R[8] * q2);
                }
                if (!fix_ori) {
                  yc[3] += -q1 * J.qz + q2 * J.qy;
                  yc[4] += q0 * J.qz - q2 * J.qx;
                  yc[5] += -q0 * J.qy + q1 * J.qx;
                }
                if (J.depth_w != 0.0f) {
                  const double wd = static_cast<double>(J.depth_w);
                  const double vd = wd * wd * dqw_z;
                  if (!fix_pos) {
                    yc[0] += -R[6] * vd;
                    yc[1] += -R[7] * vd;
                    yc[2] += -R[8] * vd;
                  }
                  if (!fix_ori) {
                    yc[3] += vd * J.qy;
                    yc[4] += -vd * J.qx;
                  }
                }
              }
            }
          });
      for (int ch = 0; ch < n_chunks; ++ch) {
        const auto& ly = t_y[ch];
        for (int i = 0; i < dim; ++i) y[i] -= ly[i];
      }
    }
    if (fix_pos || fix_ori) {
      for (int i = 0; i < N; ++i) {
        if (fix_pos) {
          y[6 * i + 0] = v[6 * i + 0];
          y[6 * i + 1] = v[6 * i + 1];
          y[6 * i + 2] = v[6 * i + 2];
        }
        if (fix_ori) {
          y[6 * i + 3] = v[6 * i + 3];
          y[6 * i + 4] = v[6 * i + 4];
          y[6 * i + 5] = v[6 * i + 5];
        }
      }
    }
  };

  std::vector<double> r = rhs;
  std::vector<double> z(dim, 0.0), p(dim, 0.0), Ap(dim, 0.0);
  double rhs_norm2 = 0.0;
  for (int i = 0; i < dim; ++i) rhs_norm2 += r[i] * r[i];
  const double rhs_norm = std::sqrt(rhs_norm2);
  if (rhs_norm == 0.0) return true;
  const double stop_norm = std::max(1e-12, eta * rhs_norm);

  apply_precond(r, z);
  p = z;
  double rz = 0.0;
  for (int i = 0; i < dim; ++i) rz += r[i] * z[i];
  if (!(rz > 0.0) || !std::isfinite(rz)) return false;

  for (int cg = 0; cg < max_cg_iters; ++cg) {
    apply_S(p, Ap);
    double pAp = 0.0;
    for (int i = 0; i < dim; ++i) pAp += p[i] * Ap[i];
    if (!(pAp > 0.0) || !std::isfinite(pAp)) break;
    const double alpha = rz / pAp;
    double r_norm2 = 0.0;
    for (int i = 0; i < dim; ++i) {
      x[i] += alpha * p[i];
      r[i] -= alpha * Ap[i];
      r_norm2 += r[i] * r[i];
    }
    if (std::sqrt(r_norm2) <= stop_norm) break;
    apply_precond(r, z);
    double rz_new = 0.0;
    for (int i = 0; i < dim; ++i) rz_new += r[i] * z[i];
    if (!(rz_new > 0.0) || !std::isfinite(rz_new)) break;
    const double beta = rz_new / rz;
    for (int i = 0; i < dim; ++i) p[i] = z[i] + beta * p[i];
    rz = rz_new;
  }
  for (int i = 0; i < dim; ++i) {
    if (!std::isfinite(x[i])) return false;
  }
  return true;
}

template <typename SchurScalar>
void RunLevenbergMarquardt(
    FastProblem& P,
    const BundleAdjustmentOptions& opts,
    const std::vector<int>& col_top,
    const int max_halo_width,
    FastLinearSolverMode solver_mode,
    const std::vector<std::pair<int, int>>& sparse_edges,
    const double setup_time_s,
    BundleAdjustmentSummary* summary) {
  Timer solve_timer;
  const int N = P.num_free_cams;
  const int T = P.num_var_tracks;
  const int num_threads = std::max(1, opts.num_threads);
  const bool use_kernels = UseKernels();

  const LossFunctionType loss_type = opts.loss_function_type;
  const double loss_w = opts.robust_loss_width;
  const double depth_loss_w = opts.robust_loss_width_depth_prior;
  const double pt_loss_w = opts.robust_loss_width_point_prior;

  const bool fix_pos = opts.constant_camera_position;
  const bool fix_ori = opts.constant_camera_orientation;

  BlockSkylinePadded<SchurScalar> S;
  theia::opt::BlockSparseCholesky<SchurScalar, 6> bsc;
  AlignedBuffer<SchurScalar> sparse_diag;
  AlignedBuffer<SchurScalar> pcg_s_diag;

  if (solver_mode == FastLinearSolverMode::kSkyline) {
    S.InitStructure(N, col_top);
  } else if (solver_mode == FastLinearSolverMode::kBlockSparse) {
    bsc.AnalyzePattern(N, sparse_edges);
    if (bsc.NumNonZeroBlocks() > 60000) {
      solver_mode = FastLinearSolverMode::kIterativePcg;
    } else {
      sparse_diag.Resize(static_cast<size_t>(N) * 48);
    }
  }
  if (solver_mode == FastLinearSolverMode::kIterativePcg) {
    sparse_diag.Resize(static_cast<size_t>(N) * 48);
    pcg_s_diag.Resize(static_cast<size_t>(N) * 48);
  }

  std::vector<double> Hpp_inv_all(static_cast<size_t>(T) * 6, 0.0);
  std::vector<double> gp_all(static_cast<size_t>(T) * 3, 0.0);
  std::vector<CachedObsJ> obs_j(P.num_obs);
  std::vector<double> g_cam(static_cast<size_t>(N) * 6, 0.0);
  std::vector<double> dx_cam(static_cast<size_t>(N) * 6, 0.0);
  std::vector<double> cam_diag(static_cast<size_t>(N) * 6, 0.0);
  std::vector<double> pt_diag(static_cast<size_t>(T) * 3, 0.0);

  const int num_chunks =
      (N > 0 && T > 0) ? NumParallelChunks(num_threads, T, 512) : 1;
  std::vector<int> c_beg(num_chunks + 1, 0);
  std::vector<int> t_beg(num_chunks + 1, 0);
  std::vector<HaloBuf<SchurScalar>> halos;
  std::vector<SparseChunkAccum<SchurScalar>> sparse_chunks;
  std::vector<DiagOnlyChunkAccum<SchurScalar>> diag_chunks;

  // Cost of the Schur outer products relative to the projection and the camera
  // block of one observation.
  constexpr double kLinearWork = 3.0;
  constexpr double kPairWork = 1.0;
  if (num_chunks > 1) {
    t_beg = BalancedTrackBounds(P.track_obs_off, T, num_chunks, kLinearWork,
                                kPairWork);
  } else {
    t_beg = {0, T};
  }

  if (solver_mode == FastLinearSolverMode::kSkyline) {
    // A chunk writes the columns below the first camera of the next chunk
    // directly into S, the others into its halo buffer. Every block a later
    // chunk touches has both cameras at or above that camera, so no two chunks
    // write the same block.
    for (int ch = 1; ch < num_chunks; ++ch) {
      const int t = t_beg[ch];
      c_beg[ch] = (t < T && P.track_obs_off[t] < P.track_obs_off[t + 1])
                      ? std::min(N, static_cast<int>(
                                        P.obs_cam[P.track_obs_off[t]]))
                      : N;
    }
    c_beg[num_chunks] = N;

    halos.resize(num_chunks);
    for (int ch = 0; ch < num_chunks; ++ch) {
      const int cs = c_beg[ch + 1];
      int max_c = cs - 1;
      for (int t = t_beg[ch]; t < t_beg[ch + 1]; ++t) {
        for (int o = P.track_obs_off[t]; o < P.track_obs_off[t + 1]; ++o) {
          const int c = P.obs_cam[o];
          if (c < N && c > max_c) max_c = c;
        }
      }
      const int ce = std::min(N, max_c + 1);
      halos[ch].col_start = cs;
      halos[ch].col_end = ce;
      if (cs < ce) {
        halos[ch].col_off.resize(ce - cs + 1);
        int off = 0;
        for (int j = cs; j < ce; ++j) {
          halos[ch].col_off[j - cs] = off;
          off += (j - S.col_top[j] + 1);
        }
        halos[ch].col_off[ce - cs] = off;
        halos[ch].data.Resize(static_cast<size_t>(off) * 48);
        halos[ch].g_cam.resize(static_cast<size_t>(ce - cs) * 6);
      }
    }
  } else if (solver_mode == FastLinearSolverMode::kBlockSparse) {
    sparse_chunks.resize(num_chunks);
    for (int ch = 0; ch < num_chunks; ++ch) {
      sparse_chunks[ch].Init(N);
    }
  } else {
    diag_chunks.resize(num_chunks);
    for (int ch = 0; ch < num_chunks; ++ch) {
      diag_chunks[ch].Init(N);
    }
  }
  (void)max_halo_width;

  auto get_diag_block = [&](int i) -> SchurScalar* {
    return (solver_mode == FastLinearSolverMode::kSkyline)
               ? S.Block(i, i)
               : (sparse_diag.ptr + static_cast<size_t>(i) * 48);
  };

  std::vector<std::tuple<int, int, Eigen::Matrix<double, 6, 6>>> pcg_rel_off;
  // For the residual loops, whose work is linear in the observations.
  P.residual_bounds = BalancedTrackBounds(
      P.track_obs_off, T, std::max(1, NumParallelChunks(num_threads, T, 512)),
      1.0, 0.0);

  std::vector<CamData> trial_cams(P.num_cams);
  std::vector<double> trial_px(T), trial_py(T), trial_pz(T);

  BatchCameras* batch = nullptr;
#ifdef THEIA_SIMD_MATH
  BatchCameras batch_cameras;
  if (use_kernels) {
    batch_cameras.Init(P.cams);
    batch = &batch_cameras;
  }
#endif

  int cur_invalid = 0;
  double cur_cost = EvaluateCost(P, opts, P.cams, P.pt_x, P.pt_y, P.pt_z,
                                 batch, num_threads, &cur_invalid);
  summary->initial_cost = cur_cost;

  double lambda = 1e-4;
  double nu = 2.0;
  double prev_g_norm = 0.0;

  const Eigen::Vector3d g_w = opts.gravity_world_direction;
  const Eigen::Vector3d g_w_unit =
      (g_w.norm() > 1e-12) ? g_w.normalized() : Eigen::Vector3d(0, 0, -1);

  for (int iter = 0; iter < opts.max_num_iterations; ++iter) {
    if (solve_timer.ElapsedTimeInSeconds() > opts.max_solver_time_in_seconds) {
      break;
    }
    summary->num_iterations = iter + 1;

    if (solver_mode == FastLinearSolverMode::kSkyline) {
      S.data.Zero();
    } else if (solver_mode == FastLinearSolverMode::kBlockSparse) {
      bsc.ZeroValues();
      sparse_diag.Zero();
    } else {
      sparse_diag.Zero();
      pcg_s_diag.Zero();
      pcg_rel_off.clear();
    }
    std::fill(g_cam.begin(), g_cam.end(), 0.0);

    // ------------------------------------------------------------------
    // 1. Unary camera priors (gravity, position, orientation)
    // ------------------------------------------------------------------
    for (int i = 0; i < N; ++i) {
      const CamData& cam = P.cams[i];
      SchurScalar* Sii = get_diag_block(i);
      double* gi = g_cam.data() + 6 * i;

      if (opts.use_gravity_priors && cam.has_grav && !fix_ori) {
        const double* R = cam.R;
        const double* si = cam.g_si;
        double r[3];
        double Jg[9];  // 3x3 row-major d r / d dth
        if (opts.gravity_prior_error_type ==
            GravityPriorErrorType::DIRECTION_CROSS) {
          const double gx = R[0] * g_w_unit[0] + R[1] * g_w_unit[1] + R[2] * g_w_unit[2];
          const double gy = R[3] * g_w_unit[0] + R[4] * g_w_unit[1] + R[5] * g_w_unit[2];
          const double gz = R[6] * g_w_unit[0] + R[7] * g_w_unit[1] + R[8] * g_w_unit[2];
          const double* gp = cam.g_prior;
          const double c0 = gp[1] * gz - gp[2] * gy;
          const double c1 = gp[2] * gx - gp[0] * gz;
          const double c2 = gp[0] * gy - gp[1] * gx;
          r[0] = si[0] * c0 + si[3] * c1 + si[6] * c2;
          r[1] = si[1] * c0 + si[4] * c1 + si[7] * c2;
          r[2] = si[2] * c0 + si[5] * c1 + si[8] * c2;
          const double dot = gp[0] * gx + gp[1] * gy + gp[2] * gz;
          const double M[9] = {dot - gx * gp[0], -gx * gp[1], -gx * gp[2],
                               -gy * gp[0], dot - gy * gp[1], -gy * gp[2],
                               -gz * gp[0], -gz * gp[1], dot - gz * gp[2]};
          for (int row = 0; row < 3; ++row) {
            for (int col = 0; col < 3; ++col) {
              Jg[3 * row + col] = si[row + 0] * M[0 + col] +
                                  si[row + 3] * M[3 + col] +
                                  si[row + 6] * M[6 + col];
            }
          }
        } else {
          // VECTOR_DIFF: r = si * (R * g_w - g_prior), d(R g_w)/d(dth) = -[g_pred]x
          const double gx = R[0] * g_w[0] + R[1] * g_w[1] + R[2] * g_w[2];
          const double gy = R[3] * g_w[0] + R[4] * g_w[1] + R[5] * g_w[2];
          const double gz = R[6] * g_w[0] + R[7] * g_w[1] + R[8] * g_w[2];
          const double e0 = gx - cam.g_prior[0];
          const double e1 = gy - cam.g_prior[1];
          const double e2 = gz - cam.g_prior[2];
          r[0] = si[0] * e0 + si[3] * e1 + si[6] * e2;
          r[1] = si[1] * e0 + si[4] * e1 + si[7] * e2;
          r[2] = si[2] * e0 + si[5] * e1 + si[8] * e2;
          // -[g_pred]x = [[0, gz, -gy], [-gz, 0, gx], [gy, -gx, 0]]
          const double M[9] = {0.0, gz, -gy, -gz, 0.0, gx, gy, -gx, 0.0};
          for (int row = 0; row < 3; ++row) {
            for (int col = 0; col < 3; ++col) {
              Jg[3 * row + col] = si[row + 0] * M[0 + col] +
                                  si[row + 3] * M[3 + col] +
                                  si[row + 6] * M[6 + col];
            }
          }
        }
        for (int a = 0; a < 3; ++a) {
          gi[3 + a] -= Jg[0 + a] * r[0] + Jg[3 + a] * r[1] + Jg[6 + a] * r[2];
          for (int b = 0; b < 3; ++b) {
            const double v = Jg[0 + a] * Jg[0 + b] + Jg[3 + a] * Jg[3 + b] +
                             Jg[6 + a] * Jg[6 + b];
            Sii[8 * (3 + a) + (3 + b)] += static_cast<SchurScalar>(v);
          }
        }
      }

      if (opts.use_position_priors && cam.has_pos_prior && !fix_pos) {
        // r = si * (prior - c), J_c = -si
        const double* si = cam.pos_si;  // col-major
        const double d0 = cam.pos_prior[0] - cam.c[0];
        const double d1 = cam.pos_prior[1] - cam.c[1];
        const double d2 = cam.pos_prior[2] - cam.c[2];
        const double r[3] = {si[0] * d0 + si[3] * d1 + si[6] * d2,
                             si[1] * d0 + si[4] * d1 + si[7] * d2,
                             si[2] * d0 + si[5] * d1 + si[8] * d2};
        for (int a = 0; a < 3; ++a) {
          // -J_c^T r = +si^T r
          gi[a] += si[3 * a + 0] * r[0] + si[3 * a + 1] * r[1] +
                   si[3 * a + 2] * r[2];
          for (int b = 0; b < 3; ++b) {
            const double v = si[3 * a + 0] * si[3 * b + 0] +
                             si[3 * a + 1] * si[3 * b + 1] +
                             si[3 * a + 2] * si[3 * b + 2];
            Sii[8 * a + b] += static_cast<SchurScalar>(v);
          }
        }
      }

      if (opts.use_orientation_priors && cam.has_ori_prior && !fix_ori) {
        Eigen::Matrix3d Rm;
        Rm << cam.R[0], cam.R[1], cam.R[2], cam.R[3], cam.R[4], cam.R[5],
            cam.R[6], cam.R[7], cam.R[8];
        const Eigen::Vector3d phi =
            Sophus::SO3d(Rm * cam.R_prior.transpose()).log();
        const Eigen::Map<const Eigen::Matrix3d> si(cam.ori_si);
        const Eigen::Vector3d r = si * phi;
        const Eigen::Matrix3d J = si * InvLeftJacobianSO3(phi);
        const Eigen::Vector3d grad = -(J.transpose() * r);
        const Eigen::Matrix3d H = J.transpose() * J;
        for (int a = 0; a < 3; ++a) {
          gi[3 + a] += grad[a];
          for (int b = 0; b < 3; ++b) {
            Sii[8 * (3 + a) + (3 + b)] += static_cast<SchurScalar>(H(a, b));
          }
        }
      }
    }

    // ------------------------------------------------------------------
    // 2. Relative SE3 pose edges (added directly into S and g_cam)
    // ------------------------------------------------------------------
    for (const auto& edge : P.rel_edges) {
      const int ci_idx = edge.cam_i;
      const int cj_idx = edge.cam_j;
      const bool i_free = (ci_idx < N);
      const bool j_free = (cj_idx < N);
      if (!i_free && !j_free) continue;

      const CamData& ci = P.cams[ci_idx];
      const CamData& cj = P.cams[cj_idx];
      Eigen::Matrix3d Ri, Rj;
      Ri << ci.R[0], ci.R[1], ci.R[2], ci.R[3], ci.R[4], ci.R[5], ci.R[6],
          ci.R[7], ci.R[8];
      Rj << cj.R[0], cj.R[1], cj.R[2], cj.R[3], cj.R[4], cj.R[5], cj.R[6],
          cj.R[7], cj.R[8];
      const Eigen::Vector3d pi(ci.c[0], ci.c[1], ci.c[2]);
      const Eigen::Vector3d pj(cj.c[0], cj.c[1], cj.c[2]);

      Eigen::Matrix<double, 6, 6> Hii = Eigen::Matrix<double, 6, 6>::Zero();
      Eigen::Matrix<double, 6, 6> Hjj = Eigen::Matrix<double, 6, 6>::Zero();
      Eigen::Matrix<double, 6, 6> Hij = Eigen::Matrix<double, 6, 6>::Zero();
      Eigen::Matrix<double, 6, 1> gi_v = Eigen::Matrix<double, 6, 1>::Zero();
      Eigen::Matrix<double, 6, 1> gj_v = Eigen::Matrix<double, 6, 1>::Zero();
      constexpr double eps = 1e-7;

      if (edge.scale_invariant) {
        const Eigen::Matrix<double, 7, 1> r =
            EvalScaledRelEdgeResidual(edge, Ri, pi, Rj, pj);
        Eigen::Matrix<double, 7, 6> Ji = Eigen::Matrix<double, 7, 6>::Zero();
        Eigen::Matrix<double, 7, 6> Jj = Eigen::Matrix<double, 7, 6>::Zero();
        if (i_free) {
          for (int k = 0; k < 3; ++k) {
            if (!fix_pos) {
              Eigen::Vector3d dp = Eigen::Vector3d::Zero();
              dp[k] = eps;
              Ji.col(k) = (EvalScaledRelEdgeResidual(edge, Ri, pi + dp, Rj, pj) - r) / eps;
            }
            if (!fix_ori) {
              Eigen::Vector3d dth = Eigen::Vector3d::Zero();
              dth[k] = eps;
              Ji.col(3 + k) =
                  (EvalScaledRelEdgeResidual(edge, Sophus::SO3d::exp(dth).matrix() * Ri, pi, Rj, pj) - r) / eps;
            }
          }
        }
        if (j_free) {
          for (int k = 0; k < 3; ++k) {
            if (!fix_pos) {
              Eigen::Vector3d dp = Eigen::Vector3d::Zero();
              dp[k] = eps;
              Jj.col(k) = (EvalScaledRelEdgeResidual(edge, Ri, pi, Rj, pj + dp) - r) / eps;
            }
            if (!fix_ori) {
              Eigen::Vector3d dth = Eigen::Vector3d::Zero();
              dth[k] = eps;
              Jj.col(3 + k) =
                  (EvalScaledRelEdgeResidual(edge, Ri, pi, Sophus::SO3d::exp(dth).matrix() * Rj, pj) - r) / eps;
            }
          }
        }
        if (i_free) { Hii = Ji.transpose() * Ji; gi_v = -(Ji.transpose() * r); }
        if (j_free) { Hjj = Jj.transpose() * Jj; gj_v = -(Jj.transpose() * r); }
        if (i_free && j_free) {
          Hij = (ci_idx < cj_idx) ? (Ji.transpose() * Jj) : (Jj.transpose() * Ji);
        }
      } else {
        const Sophus::SE3d gi(Sophus::SO3d(Ri), -(Ri * pi));
        const Sophus::SE3d gj(Sophus::SO3d(Rj), -(Rj * pj));
        const Sophus::SE3d err = (gj * gi.inverse()) * edge.measured_i_to_j.inverse();
        const Eigen::Matrix<double, 6, 1> log_err = err.log();
        const Eigen::Matrix<double, 6, 1> r = edge.sqrt_info * log_err;
        auto eval_log = [&](const Eigen::Matrix3d& R_i,
                            const Eigen::Vector3d& p_i,
                            const Eigen::Matrix3d& R_j,
                            const Eigen::Vector3d& p_j) {
          const Sophus::SE3d g1(Sophus::SO3d(R_i), -(R_i * p_i));
          const Sophus::SE3d g2(Sophus::SO3d(R_j), -(R_j * p_j));
          return (g2 * g1.inverse() * edge.measured_i_to_j.inverse()).log();
        };
        Eigen::Matrix<double, 6, 6> Ji = Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 6> Jj = Eigen::Matrix<double, 6, 6>::Zero();
        if (i_free) {
          for (int k = 0; k < 3; ++k) {
            if (!fix_pos) {
              Eigen::Vector3d dp = Eigen::Vector3d::Zero();
              dp[k] = eps;
              Ji.col(k) = edge.sqrt_info *
                          ((eval_log(Ri, pi + dp, Rj, pj) - log_err) / eps);
            }
            if (!fix_ori) {
              Eigen::Vector3d dth = Eigen::Vector3d::Zero();
              dth[k] = eps;
              Ji.col(3 + k) =
                  edge.sqrt_info *
                  ((eval_log(Sophus::SO3d::exp(dth).matrix() * Ri, pi, Rj, pj) -
                    log_err) /
                   eps);
            }
          }
        }
        if (j_free) {
          for (int k = 0; k < 3; ++k) {
            if (!fix_pos) {
              Eigen::Vector3d dp = Eigen::Vector3d::Zero();
              dp[k] = eps;
              Jj.col(k) = edge.sqrt_info *
                          ((eval_log(Ri, pi, Rj, pj + dp) - log_err) / eps);
            }
            if (!fix_ori) {
              Eigen::Vector3d dth = Eigen::Vector3d::Zero();
              dth[k] = eps;
              Jj.col(3 + k) =
                  edge.sqrt_info *
                  ((eval_log(Ri, pi, Sophus::SO3d::exp(dth).matrix() * Rj, pj) -
                    log_err) /
                   eps);
            }
          }
        }
        if (i_free) { Hii = Ji.transpose() * Ji; gi_v = -(Ji.transpose() * r); }
        if (j_free) { Hjj = Jj.transpose() * Jj; gj_v = -(Jj.transpose() * r); }
        if (i_free && j_free) {
          Hij = (ci_idx < cj_idx) ? (Ji.transpose() * Jj) : (Jj.transpose() * Ji);
        }
      }

      if (i_free) {
        SchurScalar* Sii = get_diag_block(ci_idx);
        for (int a = 0; a < 6; ++a) {
          g_cam[6 * ci_idx + a] += gi_v[a];
          for (int b = 0; b < 6; ++b) {
            Sii[8 * a + b] += static_cast<SchurScalar>(Hii(a, b));
          }
        }
      }
      if (j_free) {
        SchurScalar* Sjj = get_diag_block(cj_idx);
        for (int a = 0; a < 6; ++a) {
          g_cam[6 * cj_idx + a] += gj_v[a];
          for (int b = 0; b < 6; ++b) {
            Sjj[8 * a + b] += static_cast<SchurScalar>(Hjj(a, b));
          }
        }
      }
      if (i_free && j_free) {
        const int a_idx = std::min(ci_idx, cj_idx);
        const int b_idx = std::max(ci_idx, cj_idx);
        const Eigen::Matrix<double, 6, 6>& Hab = Hij;
        if (solver_mode == FastLinearSolverMode::kSkyline) {
          SchurScalar* Sab = S.Block(a_idx, b_idx);
          for (int a = 0; a < 6; ++a) {
            for (int b = 0; b < 6; ++b) {
              Sab[8 * a + b] += static_cast<SchurScalar>(Hab(a, b));
            }
          }
        } else if (solver_mode == FastLinearSolverMode::kBlockSparse) {
          Eigen::Matrix<SchurScalar, 6, 6, Eigen::RowMajor> blk =
              Hab.template cast<SchurScalar>();
          bsc.AddBlock(a_idx, b_idx, blk);
        } else {
          pcg_rel_off.emplace_back(a_idx, b_idx, Hab);
        }
      }
    }

    // ------------------------------------------------------------------
    // 3. Constant-track observations (directly constrain cameras)
    // ------------------------------------------------------------------
    for (const auto& co : P.const_obs) {
      if (co.cam_idx >= N) continue;
      const CamData& cam = P.cams[co.cam_idx];
      const double dx = co.X - cam.c[0];
      const double dy = co.Y - cam.c[1];
      const double dz = co.Z - cam.c[2];
      const double qx = cam.R[0] * dx + cam.R[1] * dy + cam.R[2] * dz;
      const double qy = cam.R[3] * dx + cam.R[4] * dy + cam.R[5] * dz;
      const double qz = cam.R[6] * dx + cam.R[7] * dy + cam.R[8] * dz;
      double u_pred = 0.0, v_pred = 0.0;
      double Jq[6];
      if (!ProjectGenericCamera(cam.model_type, cam.intrinsics, qx, qy, qz,
                                &u_pred, &v_pred, Jq)) {
        continue;
      }
      const double ex = u_pred - co.u;
      const double ey = v_pred - co.v;
      double r0 = co.si00 * ex + co.si01 * ey;
      double r1 = co.si10 * ex + co.si11 * ey;
      const double w_sqrt = EvaluateLoss(loss_type, loss_w, r0 * r0 + r1 * r1).sqrt_weight;
      r0 *= w_sqrt;
      r1 *= w_sqrt;
      const double j00 = (co.si00 * Jq[0] + co.si01 * Jq[3]) * w_sqrt;
      const double j01 = (co.si00 * Jq[1] + co.si01 * Jq[4]) * w_sqrt;
      const double j02 = (co.si00 * Jq[2] + co.si01 * Jq[5]) * w_sqrt;
      const double j10 = (co.si10 * Jq[0] + co.si11 * Jq[3]) * w_sqrt;
      const double j11 = (co.si10 * Jq[1] + co.si11 * Jq[4]) * w_sqrt;
      const double j12 = (co.si10 * Jq[2] + co.si11 * Jq[5]) * w_sqrt;
      const double* R = cam.R;
      const double jp00 = j00 * R[0] + j01 * R[3] + j02 * R[6];
      const double jp01 = j00 * R[1] + j01 * R[4] + j02 * R[7];
      const double jp02 = j00 * R[2] + j01 * R[5] + j02 * R[8];
      const double jp10 = j10 * R[0] + j11 * R[3] + j12 * R[6];
      const double jp11 = j10 * R[1] + j11 * R[4] + j12 * R[7];
      const double jp12 = j10 * R[2] + j11 * R[5] + j12 * R[8];
      alignas(32) SchurScalar jc0[8] = {0}, jc1[8] = {0};
      if (!fix_pos) {
        jc0[0] = static_cast<SchurScalar>(-jp00);
        jc0[1] = static_cast<SchurScalar>(-jp01);
        jc0[2] = static_cast<SchurScalar>(-jp02);
        jc1[0] = static_cast<SchurScalar>(-jp10);
        jc1[1] = static_cast<SchurScalar>(-jp11);
        jc1[2] = static_cast<SchurScalar>(-jp12);
      }
      if (!fix_ori) {
        jc0[3] = static_cast<SchurScalar>(-j01 * qz + j02 * qy);
        jc0[4] = static_cast<SchurScalar>(j00 * qz - j02 * qx);
        jc0[5] = static_cast<SchurScalar>(-j00 * qy + j01 * qx);
        jc1[3] = static_cast<SchurScalar>(-j11 * qz + j12 * qy);
        jc1[4] = static_cast<SchurScalar>(j10 * qz - j12 * qx);
        jc1[5] = static_cast<SchurScalar>(-j10 * qy + j11 * qx);
      }
      SchurScalar* Sii = get_diag_block(co.cam_idx);
      AddOuter2x6_Scalar(Sii, jc0, jc1);
      double* gc = g_cam.data() + 6 * co.cam_idx;
      for (int a = 0; a < 6; ++a) {
        gc[a] -= static_cast<double>(jc0[a]) * r0 +
                 static_cast<double>(jc1[a]) * r1;
      }
      if (co.depth_prior != 0.0) {
        const double rd = co.depth_sqrt_info * (qz - co.depth_prior);
        const double lw =
            EvaluateLoss(loss_type, depth_loss_w, rd * rd).sqrt_weight;
        const double d_w = co.depth_sqrt_info * lw;
        double jdc[6] = {0, 0, 0, 0, 0, 0};
        if (!fix_pos) {
          for (int i = 0; i < 3; ++i) jdc[i] = -d_w * R[6 + i];
        }
        if (!fix_ori) {
          jdc[3] = d_w * qy;
          jdc[4] = -d_w * qx;
        }
        for (int a = 0; a < 6; ++a) {
          gc[a] -= jdc[a] * rd * lw;
          for (int b = 0; b < 6; ++b) {
            Sii[8 * a + b] += static_cast<SchurScalar>(jdc[a] * jdc[b]);
          }
        }
      }
    }

#ifdef THEIA_SIMD_MATH
    if (batch != nullptr) batch->Update(P.cams);
#endif

    // ------------------------------------------------------------------
    // 4. Parallel Fused Projection + Analytic Jacobian + Schur Elimination!
    // ------------------------------------------------------------------
    if (T > 0) {
      const auto accumulate = [&](const int ch, auto& acc) {
#ifdef THEIA_SIMD_MATH
        if (batch != nullptr) {
          AccumulateSchurChunk_Avx2<SchurScalar>(
              P, *batch, N, t_beg[ch], t_beg[ch + 1], loss_type, loss_w,
              depth_loss_w, pt_loss_w, fix_pos, fix_ori, lambda, acc,
              Hpp_inv_all, gp_all, pt_diag, obs_j);
          return;
        }
#endif
        AccumulateSchurChunkImpl<SchurScalar>(
            P, N, t_beg[ch], t_beg[ch + 1], loss_type, loss_w, depth_loss_w,
            pt_loss_w, fix_pos, fix_ori, lambda, acc, Hpp_inv_all, gp_all,
            pt_diag, obs_j);
      };

      if (solver_mode == FastLinearSolverMode::kSkyline) {
        ParallelFor(
            num_chunks, num_chunks, 1,
            [&](const int ch_begin, const int ch_end, const int) {
              for (int ch = ch_begin; ch < ch_end; ++ch) {
                SkylineAccessor<SchurScalar> acc{S, halos[ch], g_cam,
                                                 c_beg[ch + 1]};
                accumulate(ch, acc);
              }
            });

        for (int ch = 0; ch < num_chunks; ++ch) {
          const HaloBuf<SchurScalar>& halo = halos[ch];
          if (halo.data.ptr == nullptr) continue;
          for (int j = halo.col_start; j < halo.col_end; ++j) {
            double* dst_g = g_cam.data() + 6 * j;
            const double* src_g = halo.g_cam.data() + 6 * (j - halo.col_start);
            for (int r = 0; r < 6; ++r) dst_g[r] += src_g[r];
            const int n_el = (j - S.col_top[j] + 1) * 48;
            SchurScalar* dst = S.Block(S.col_top[j], j);
            const SchurScalar* src =
                halo.data.ptr +
                static_cast<size_t>(halo.col_off[j - halo.col_start]) * 48;
            for (int e = 0; e < n_el; ++e) dst[e] += src[e];
          }
        }
      } else if (solver_mode == FastLinearSolverMode::kBlockSparse) {
        ParallelFor(
            num_chunks, num_chunks, 1,
            [&](const int ch_begin, const int ch_end, const int) {
              for (int ch = ch_begin; ch < ch_end; ++ch) {
                SparseAccessor<SchurScalar> acc{sparse_chunks[ch]};
                accumulate(ch, acc);
              }
            });

        for (int ch = 0; ch < num_chunks; ++ch) {
          const auto& sb = sparse_chunks[ch];
          for (int i = 0; i < N * 6; ++i) g_cam[i] += sb.g_cam[i];
          for (int i = 0; i < N * 48; ++i) sparse_diag.ptr[i] += sb.diag.ptr[i];
          for (int idx = 0; idx < sb.num_off; ++idx) {
            const uint64_t key = sb.off_keys[idx];
            const int ca = static_cast<int>(key >> 32);
            const int cb = static_cast<int>(key & 0xffffffffu);
            const SchurScalar* p =
                sb.off_pool.ptr + static_cast<size_t>(idx) * 48;
            Eigen::Matrix<SchurScalar, 6, 6, Eigen::RowMajor> blk;
            for (int r = 0; r < 6; ++r) {
              for (int c = 0; c < 6; ++c) blk(r, c) = p[8 * r + c];
            }
            bsc.AddBlock(ca, cb, blk);
          }
        }
      } else {
        ParallelFor(
            num_chunks, num_chunks, 1,
            [&](const int ch_begin, const int ch_end, const int) {
              for (int ch = ch_begin; ch < ch_end; ++ch) {
                DiagOnlyAccessor<SchurScalar> acc{diag_chunks[ch]};
                accumulate(ch, acc);
              }
            });

        for (int ch = 0; ch < num_chunks; ++ch) {
          const auto& db = diag_chunks[ch];
          for (int i = 0; i < N * 6; ++i) g_cam[i] += db.g_cam[i];
          for (int i = 0; i < N * 48; ++i) {
            sparse_diag.ptr[i] += db.bcc_diag.ptr[i];
            pcg_s_diag.ptr[i] += db.s_diag.ptr[i];
          }
        }
      }
    }

    // ------------------------------------------------------------------
    // 5. Camera LM diagonal damping (and fixed DOF identity rows)
    // ------------------------------------------------------------------
    for (int i = 0; i < N; ++i) {
      SchurScalar* Sii = get_diag_block(i);
      for (int d = 0; d < 6; ++d) {
        const bool dof_fixed = (d < 3 && fix_pos) || (d >= 3 && fix_ori);
        if (dof_fixed) {
          for (int c = 0; c < 6; ++c) {
            Sii[8 * d + c] = SchurScalar(0);
            Sii[8 * c + d] = SchurScalar(0);
          }
          Sii[8 * d + d] = SchurScalar(1);
          g_cam[6 * i + d] = 0.0;
          cam_diag[6 * i + d] = 0.0;
        } else {
          const double diag =
              std::max(static_cast<double>(Sii[8 * d + d]), 1e-6);
          cam_diag[6 * i + d] = diag;
          Sii[8 * d + d] += static_cast<SchurScalar>(lambda * diag + 1e-9);
        }
      }
      if (solver_mode == FastLinearSolverMode::kBlockSparse) {
        Eigen::Matrix<SchurScalar, 6, 6, Eigen::RowMajor> blk;
        for (int r = 0; r < 6; ++r) {
          for (int c = 0; c < 6; ++c) blk(r, c) = Sii[8 * r + c];
        }
        bsc.AddDiagonalBlock(i, blk);
      } else if (solver_mode == FastLinearSolverMode::kIterativePcg) {
        SchurScalar* Mii = pcg_s_diag.ptr + static_cast<size_t>(i) * 48;
        for (int e = 0; e < 48; ++e) Mii[e] += Sii[e];
      }
    }

    // ------------------------------------------------------------------
    // 6. Linear Solve (Skyline, BlockSparse-AMD, or Matrix-Free Schur PCG)
    // ------------------------------------------------------------------
    bool spd = true;
    if (N > 0) {
      if (solver_mode == FastLinearSolverMode::kSkyline) {
        spd = FactorizeSkyline(S);
        if (spd) {
          SolveSkyline(S, g_cam.data(), dx_cam.data());
        }
      } else if (solver_mode == FastLinearSolverMode::kBlockSparse) {
        spd = bsc.Factorize(num_threads);
        if (spd) {
          bsc.Solve(g_cam.data(), dx_cam.data());
        }
      } else {
        double g_n2 = 0.0;
        for (int i = 0; i < 6 * N; ++i) g_n2 += g_cam[i] * g_cam[i];
        const double g_norm = std::sqrt(g_n2);
        // Adaptive Eisenstat-Walker forcing sequence (bounded in [1e-3, 1e-1])
        double eta = 1e-1;
        if (prev_g_norm > 0.0 && g_norm > 0.0) {
          eta = std::clamp(0.5 * std::sqrt(g_norm / prev_g_norm), 1e-3, 1e-1);
        }
        prev_g_norm = g_norm;
        const bool use_ic0 =
            (opts.preconditioner_type == theia::opt::CLUSTER_JACOBI);
        spd = SolveIterativeSchurPcg(P, N, T, num_threads, fix_pos, fix_ori,
                                     sparse_diag, pcg_s_diag, pcg_rel_off,
                                     Hpp_inv_all, obs_j, g_cam, 100, eta,
                                     use_ic0, dx_cam);
      }
    }
    if (!spd) {
      lambda = std::min(1e10, lambda * nu);
      nu *= 2.0;
      continue;
    }

    // ------------------------------------------------------------------
    // 7. Back-substitution + trial state + predicted quadratic reduction
    // ------------------------------------------------------------------
    double pred_red_cam = 0.0;
    for (int i = 0; i < P.num_cams; ++i) {
      trial_cams[i] = P.cams[i];
      if (i < N) {
        const double* dx = dx_cam.data() + 6 * i;
        for (int d = 0; d < 6; ++d) {
          pred_red_cam +=
              0.5 * dx[d] * (lambda * cam_diag[6 * i + d] * dx[d] + g_cam[6 * i + d]);
        }
        if (!fix_pos) {
          trial_cams[i].c[0] += dx[0];
          trial_cams[i].c[1] += dx[1];
          trial_cams[i].c[2] += dx[2];
        }
        if (!fix_ori) {
          LeftExpMulRot(dx + 3, P.cams[i].R, trial_cams[i].R);
        }
      }
    }

    const int bsub_chunks = static_cast<int>(P.residual_bounds.size()) - 1;
    std::vector<double> pred_pt_chunks(bsub_chunks, 0.0);
    if (T > 0) {
      ParallelFor(
          num_threads, bsub_chunks, 1,
          [&](const int first_chunk, const int end_chunk, const int) {
            for (int chunk = first_chunk; chunk < end_chunk; ++chunk) {
            const int begin = P.residual_bounds[chunk];
            const int end = P.residual_bounds[chunk + 1];
            double local_pred = 0.0;
            // Per observation products of the block of tracks up to
            // block_end, for the AVX2 path.
            std::vector<double> block_u;
            int block_o0 = 0, block_end = begin;
            for (int t = begin; t < end; ++t) {
#ifdef THEIA_SIMD_MATH
              if (batch != nullptr && t == block_end) {
                block_end = NextBlockEnd(P.track_obs_off, t, end);
                block_o0 = P.track_obs_off[t];
                const int n = P.track_obs_off[block_end] - block_o0;
                block_u.resize(4 * static_cast<size_t>(n + 3));
                BackSubstituteObs_Avx2(P, *batch, N, dx_cam, obs_j, block_o0, n,
                                       block_u.data());
              }
#endif
              const double* Hinv = Hpp_inv_all.data() + 6 * t;
              double rhs[3] = {gp_all[3 * t + 0], gp_all[3 * t + 1],
                               gp_all[3 * t + 2]};
              const int oa = P.track_obs_off[t];
              const int ob = P.track_obs_off[t + 1];
              if (batch != nullptr) {
                for (int o = oa; o < ob; ++o) {
                  const double* u = block_u.data() + 4 * (o - block_o0);
                  rhs[0] -= u[0];
                  rhs[1] -= u[1];
                  rhs[2] -= u[2];
                }
              }
              for (int o = batch != nullptr ? ob : oa; o < ob; ++o) {
                const int cid = P.obs_cam[o];
                if (cid >= N) continue;
                const double* R = P.cams[cid].R;
                const double* dxc = dx_cam.data() + 6 * cid;
                const CachedObsJ& J = obs_j[o];
                const double dqx =
                    -(R[0] * dxc[0] + R[1] * dxc[1] + R[2] * dxc[2]) +
                    (dxc[4] * J.qz - dxc[5] * J.qy);
                const double dqy =
                    -(R[3] * dxc[0] + R[4] * dxc[1] + R[5] * dxc[2]) +
                    (dxc[5] * J.qx - dxc[3] * J.qz);
                const double dqz =
                    -(R[6] * dxc[0] + R[7] * dxc[1] + R[8] * dxc[2]) +
                    (dxc[3] * J.qy - dxc[4] * J.qx);
                const double dr0 = J.j00 * dqx + J.j01 * dqy + J.j02 * dqz;
                const double dr1 = J.j10 * dqx + J.j11 * dqy + J.j12 * dqz;
                const double v0 = J.j00 * dr0 + J.j10 * dr1;
                const double v1 = J.j01 * dr0 + J.j11 * dr1;
                const double v2 = J.j02 * dr0 + J.j12 * dr1;
                rhs[0] -= R[0] * v0 + R[3] * v1 + R[6] * v2;
                rhs[1] -= R[1] * v0 + R[4] * v1 + R[7] * v2;
                rhs[2] -= R[2] * v0 + R[5] * v1 + R[8] * v2;
                if (J.depth_w != 0.0f) {
                  const double drd = static_cast<double>(J.depth_w) * dqz;
                  const double vd = static_cast<double>(J.depth_w) * drd;
                  rhs[0] -= R[6] * vd;
                  rhs[1] -= R[7] * vd;
                  rhs[2] -= R[8] * vd;
                }
              }
              const double dx0 =
                  Hinv[0] * rhs[0] + Hinv[1] * rhs[1] + Hinv[2] * rhs[2];
              const double dx1 =
                  Hinv[1] * rhs[0] + Hinv[3] * rhs[1] + Hinv[4] * rhs[2];
              const double dx2 =
                  Hinv[2] * rhs[0] + Hinv[4] * rhs[1] + Hinv[5] * rhs[2];
              local_pred +=
                  0.5 * (dx0 * (lambda * pt_diag[3 * t + 0] * dx0 +
                                gp_all[3 * t + 0]) +
                         dx1 * (lambda * pt_diag[3 * t + 1] * dx1 +
                                gp_all[3 * t + 1]) +
                         dx2 * (lambda * pt_diag[3 * t + 2] * dx2 +
                                gp_all[3 * t + 2]));
              trial_px[t] = P.pt_x[t] + dx0;
              trial_py[t] = P.pt_y[t] + dx1;
              trial_pz[t] = P.pt_z[t] + dx2;
            }
            pred_pt_chunks[chunk] = local_pred;
            }
          });
    }
    double pred_red_pt = 0.0;
    for (double v : pred_pt_chunks) pred_red_pt += v;

    // ------------------------------------------------------------------
    // 8. Trial cost evaluation & Nielsen LM trust-region update
    // ------------------------------------------------------------------
    int trial_invalid = 0;
    const double trial_cost =
        EvaluateCost(P, opts, trial_cams, trial_px, trial_py, trial_pz, batch,
                     num_threads, &trial_invalid);
    const double pred_red = std::max(pred_red_cam + pred_red_pt, 1e-12);
    const double rho = (cur_cost - trial_cost) / pred_red;

    // No step may add unprojectable observations, or the cost would fall by
    // moving points out of view.
    if (trial_invalid <= cur_invalid && std::isfinite(trial_cost) &&
        trial_cost < cur_cost) {
      const double rel_dec = (cur_cost - trial_cost) / std::max(cur_cost, 1e-12);
      P.cams.swap(trial_cams);
      P.pt_x.swap(trial_px);
      P.pt_y.swap(trial_py);
      P.pt_z.swap(trial_pz);
      cur_cost = trial_cost;
      cur_invalid = trial_invalid;
      const double tmp = 2.0 * rho - 1.0;
      lambda =
          std::max(1e-9, lambda * std::max(1.0 / 3.0, 1.0 - tmp * tmp * tmp));
      nu = 2.0;
      if (rel_dec < opts.function_tolerance) {
        break;
      }
    } else {
      if (RejectedLmStepHasConverged(cur_cost, trial_cost, pred_red,
                                     opts.function_tolerance)) {
        break;
      }
      lambda = std::min(1e10, lambda * nu);
      nu *= 2.0;
    }
  }

  summary->final_cost = cur_cost;
  summary->setup_time_in_seconds = setup_time_s;
  summary->solve_time_in_seconds = solve_timer.ElapsedTimeInSeconds();
  summary->success = std::isfinite(cur_cost);

  const char* mode_name =
      (solver_mode == FastLinearSolverMode::kSkyline)
          ? "Skyline"
          : (solver_mode == FastLinearSolverMode::kBlockSparse
                 ? "BlockSparse-AMD"
                 : "SchurJacobi-PCG");
  LOG_IF(INFO, opts.verbose)
      << "FastBundleAdjuster (" << mode_name << ", "
      << (std::is_same_v<SchurScalar, float> ? "fp32-mixed" : "fp64")
      << (use_kernels ? kKernelName : ", scalar") << ", " << num_threads
      << " thr): cams=" << N << " tracks=" << T << " obs=" << P.num_obs
      << " setup=" << setup_time_s << "s solve=" << summary->solve_time_in_seconds
      << "s cost=" << summary->initial_cost << " -> " << summary->final_cost;
}

}  // namespace

bool TryFastBundleAdjust(
    const BundleAdjustmentOptions& options,
    const std::unordered_set<ViewId>& var_view_ids,
    const std::unordered_set<ViewId>& const_view_ids,
    const std::unordered_set<TrackId>& var_track_ids,
    const std::unordered_set<TrackId>& const_track_ids,
    const std::vector<RelativePoseConstraint>& relative_pose_constraints,
    Reconstruction* reconstruction,
    BundleAdjustmentSummary* summary) {
  CHECK_NOTNULL(reconstruction);
  CHECK_NOTNULL(summary);

  // Fast-path eligibility checks.
  if (options.use_inverse_depth_parametrization ||
      options.orthographic_camera) {
    return false;
  }
  if (options.intrinsics_to_optimize != OptimizeIntrinsicsType::NONE) {
    return TryFastBundleAdjustVarIntrinsics(
        options, var_view_ids, const_view_ids, var_track_ids, const_track_ids,
        relative_pose_constraints, reconstruction, summary);
  }

  Timer setup_timer;

  // Collect free views (sorted ascending by ViewId to preserve temporal order).
  std::vector<ViewId> free_vids;
  free_vids.reserve(var_view_ids.size());
  for (const ViewId vid : var_view_ids) {
    if (const_view_ids.count(vid) != 0) continue;
    const View* v = reconstruction->View(vid);
    if (v == nullptr || !v->IsEstimated()) continue;
    if (v->Camera().GetCameraIntrinsicsModelType() ==
        CameraIntrinsicsModelType::ORTHOGRAPHIC) {
      return false;
    }
    free_vids.push_back(vid);
  }
  std::sort(free_vids.begin(), free_vids.end());
  const int num_free = static_cast<int>(free_vids.size());

  // Collect fixed views that participate (explicit const_view_ids or observing
  // optimized tracks).
  std::unordered_map<ViewId, int> vid_to_idx;
  vid_to_idx.reserve(free_vids.size() + const_view_ids.size() + 16);
  for (int i = 0; i < num_free; ++i) {
    vid_to_idx[free_vids[i]] = i;
  }

  std::vector<ViewId> all_vids = free_vids;
  std::vector<const View*> all_view_ptrs;
  all_view_ptrs.reserve(free_vids.size() + const_view_ids.size() + 16);
  for (const ViewId vid : free_vids) {
    all_view_ptrs.push_back(reconstruction->View(vid));
  }
  auto ensure_fixed_view = [&](const ViewId vid) -> int {
    auto it = vid_to_idx.find(vid);
    if (it != vid_to_idx.end()) return it->second;
    const View* v = reconstruction->View(vid);
    if (v == nullptr || !v->IsEstimated()) return -1;
    if (v->Camera().GetCameraIntrinsicsModelType() ==
        CameraIntrinsicsModelType::ORTHOGRAPHIC) {
      return -2;
    }
    const int idx = static_cast<int>(all_vids.size());
    vid_to_idx[vid] = idx;
    all_vids.push_back(vid);
    all_view_ptrs.push_back(v);
    return idx;
  };

  for (const ViewId vid : const_view_ids) {
    if (ensure_fixed_view(vid) == -2) return false;
  }

  // Gather variable tracks and raw observations.
  struct RawObs {
    int cam_idx;
    int track_idx;
    double u, v;
    double si00, si01, si10, si11;
    double depth_prior;
    double depth_sqrt_info;
  };

  std::vector<TrackId> active_var_tids;
  active_var_tids.reserve(var_track_ids.size());
  std::vector<Eigen::Vector3d> raw_pts;
  raw_pts.reserve(var_track_ids.size());
  std::vector<RawObs> raw_obs;

  bool all_identity_cov = true;
  bool has_any_depth_prior = false;
  bool has_any_point_prior = false;

  std::vector<FastProblem::ConstObs> const_obs;

  // The lookups of tracks, views and features only read the reconstruction, so
  // they run in parallel. Each chunk fills its own buffer; the buffers are
  // concatenated in order, so the problem does not depend on the thread count.
  const int gather_threads = std::max(1, options.num_threads);
  struct GatheredObs {
    ViewId view_id;
    const Feature* feature;
  };
  struct TrackChunk {
    std::vector<TrackId> track_ids;
    std::vector<Eigen::Vector3d> points;
    std::vector<int> num_obs;
    std::vector<GatheredObs> obs;
    bool unsupported = false;
  };
  const std::vector<TrackId> candidates(var_track_ids.begin(),
                                        var_track_ids.end());
  const int num_candidates = static_cast<int>(candidates.size());
  std::vector<TrackChunk> chunks(
      std::max(1, NumParallelChunks(gather_threads, num_candidates, 1024)));
  ParallelFor(
      gather_threads, num_candidates, 1024,
      [&](const int begin, const int end, const int chunk) {
        TrackChunk& out = chunks[chunk];
        out.track_ids.reserve(end - begin);
        out.points.reserve(end - begin);
        out.num_obs.reserve(end - begin);
        out.obs.reserve(static_cast<size_t>(end - begin) * 8);
        for (int i = begin; i < end; ++i) {
          const TrackId tid = candidates[i];
          if (const_track_ids.count(tid) != 0) continue;
          const Track* tr = reconstruction->Track(tid);
          if (tr == nullptr || !tr->IsEstimated()) continue;
          const Eigen::Vector4d& hpt = tr->Point();
          if (!hpt.allFinite() || std::abs(hpt[3]) < 1e-12) {
            // Point at/near infinity: let Ceres SphereManifold<4> handle it.
            out.unsupported = true;
            return;
          }
          int num_obs = 0;
          for (const ViewId vid : tr->ViewIds()) {
            const View* v = reconstruction->View(vid);
            if (v == nullptr || !v->IsEstimated()) continue;
            const Feature* feat = v->GetFeature(tid);
            // A view without the feature still has to be checked for the
            // camera model below.
            out.obs.push_back({vid, feat});
            ++num_obs;
          }
          out.track_ids.push_back(tid);
          out.points.push_back(hpt.head<3>() / hpt[3]);
          out.num_obs.push_back(num_obs);
        }
      });

  // Camera indices in the order of the first observation. Most observations hit
  // the small cache.
  constexpr int kCacheSize = 256;
  ViewId cached_view[kCacheSize];
  int cached_index[kCacheSize];
  std::fill(cached_view, cached_view + kCacheSize, kInvalidViewId);
  auto camera_index = [&](const ViewId vid) {
    const int slot = static_cast<int>(vid % kCacheSize);
    if (cached_view[slot] != vid) {
      cached_index[slot] = ensure_fixed_view(vid);
      cached_view[slot] = vid;
    }
    return cached_index[slot];
  };

  size_t num_gathered = 0;
  for (const TrackChunk& chunk : chunks) {
    if (chunk.unsupported) return false;
    num_gathered += chunk.obs.size();
  }
  raw_obs.reserve(num_gathered);
  for (const TrackChunk& chunk : chunks) {
    size_t next = 0;
    for (size_t i = 0; i < chunk.track_ids.size(); ++i) {
      const int t_idx = static_cast<int>(active_var_tids.size());
      const size_t obs_start = raw_obs.size();
      for (int k = 0; k < chunk.num_obs[i]; ++k, ++next) {
        const int c_idx = camera_index(chunk.obs[next].view_id);
        if (c_idx == -2) return false;
        const Feature* feat = chunk.obs[next].feature;
        if (c_idx < 0 || feat == nullptr) continue;
        double si00 = 1.0, si01 = 0.0, si10 = 0.0, si11 = 1.0;
        if (!IsIdentityCov2x2(feat->covariance_)) {
          const Eigen::Matrix2d si = feat->SqrtInformation();
          si00 = si(0, 0); si01 = si(0, 1); si10 = si(1, 0); si11 = si(1, 1);
          all_identity_cov = false;
        }
        double dp = 0.0;
        double dsi = 0.0;
        if (options.use_depth_priors && feat->depth_prior() != 0.0 &&
            feat->depth_prior_variance() > 0.0) {
          dp = feat->depth_prior();
          dsi = 1.0 / std::sqrt(feat->depth_prior_variance());
          has_any_depth_prior = true;
        }
        raw_obs.push_back({c_idx, t_idx, feat->point_.x(), feat->point_.y(),
                           si00, si01, si10, si11, dp, dsi});
      }
      if (raw_obs.size() == obs_start) continue;
      const TrackId tid = chunk.track_ids[i];
      active_var_tids.push_back(tid);
      raw_pts.push_back(chunk.points[i]);
      if (options.use_point_priors &&
          reconstruction->Track(tid)->HasPositionPrior()) {
        if (options.use_homogeneous_point_parametrization) {
          has_any_point_prior = true;
        } else {
          LOG_FIRST_N(WARNING, 1)
              << "Point priors (use_point_priors) require "
                 "use_homogeneous_point_parametrization and are ignored.";
        }
      }
    }
  }

  // Gather observations of constant tracks observed by free views.
  for (const TrackId tid : const_track_ids) {
    const Track* tr = reconstruction->Track(tid);
    if (tr == nullptr || !tr->IsEstimated()) continue;
    const Eigen::Vector4d& hpt = tr->Point();
    if (!hpt.allFinite()) continue;
    const bool at_infinity = std::abs(hpt[3]) < 1e-12;
    const Eigen::Vector3d pt3 = hpt.head<3>() / hpt[3];
    for (const ViewId vid : tr->ViewIds()) {
      auto it = vid_to_idx.find(vid);
      if (it == vid_to_idx.end() || it->second >= num_free) continue;
      // As for variable tracks at infinity, which fall back.
      if (at_infinity) return false;
      const Feature* feat = reconstruction->View(vid)->GetFeature(tid);
      if (feat == nullptr) continue;
      const Eigen::Matrix2d si = feat->SqrtInformation();
      double dp = 0.0, dsi = 0.0;
      if (options.use_depth_priors && feat->depth_prior() != 0.0 &&
          feat->depth_prior_variance() > 0.0) {
        dp = feat->depth_prior();
        dsi = 1.0 / std::sqrt(feat->depth_prior_variance());
      }
      const_obs.push_back({it->second, pt3[0], pt3[1], pt3[2], feat->point_.x(),
                           feat->point_.y(), si(0, 0), si(0, 1), si(1, 0),
                           si(1, 1), dp, dsi});
    }
  }

  // Also include observations of estimated tracks not in var_track_ids or
  // const_track_ids that are observed by free views (BundleAdjuster::AddView
  // adds those tracks as constant!). Skip when all tracks are already covered.
  if (var_track_ids.size() + const_track_ids.size() <
      static_cast<size_t>(reconstruction->NumTracks())) {
    std::vector<std::vector<FastProblem::ConstObs>> view_obs(num_free);
    std::vector<uint8_t> view_sees_infinity(num_free, 0);
    ParallelFor(
        gather_threads, num_free, 1,
        [&](const int begin, const int end, const int) {
          for (int i = begin; i < end; ++i) {
            const View* v = all_view_ptrs[i];
            for (const auto& track_and_feature : v->Features()) {
              const TrackId tid = track_and_feature.first;
              const Track* tr = reconstruction->Track(tid);
              if (tr == nullptr || !tr->IsEstimated()) continue;
              if (var_track_ids.count(tid) != 0 ||
                  const_track_ids.count(tid) != 0) {
                continue;
              }
              const Eigen::Vector4d& hpt = tr->Point();
              if (!hpt.allFinite()) continue;
              if (std::abs(hpt[3]) < 1e-12) {
                view_sees_infinity[i] = 1;
                continue;
              }
              const Eigen::Vector3d pt3 = hpt.head<3>() / hpt[3];
              const Feature* feat = &track_and_feature.second;
              double si00 = 1.0, si01 = 0.0, si10 = 0.0, si11 = 1.0;
              if (!IsIdentityCov2x2(feat->covariance_)) {
                const Eigen::Matrix2d si = feat->SqrtInformation();
                si00 = si(0, 0); si01 = si(0, 1); si10 = si(1, 0); si11 = si(1, 1);
              }
              double dp = 0.0, dsi = 0.0;
              if (options.use_depth_priors && feat->depth_prior() != 0.0 &&
                  feat->depth_prior_variance() > 0.0) {
                dp = feat->depth_prior();
                dsi = 1.0 / std::sqrt(feat->depth_prior_variance());
              }
              view_obs[i].push_back({i, pt3[0], pt3[1], pt3[2],
                                     feat->point_.x(), feat->point_.y(), si00,
                                     si01, si10, si11, dp, dsi});
            }
          }
        });
    for (const uint8_t sees_infinity : view_sees_infinity) {
      if (sees_infinity) return false;
    }
    for (const auto& obs : view_obs) {
      const_obs.insert(const_obs.end(), obs.begin(), obs.end());
    }
  }

  // Collect relative pose edges on active views.
  std::vector<RelPoseEdge> rel_edges;
  rel_edges.reserve(relative_pose_constraints.size());
  for (const auto& rc : relative_pose_constraints) {
    auto iti = vid_to_idx.find(rc.view_id_i);
    auto itj = vid_to_idx.find(rc.view_id_j);
    if (iti == vid_to_idx.end() || itj == vid_to_idx.end()) continue;
    const Camera& cam_i = reconstruction->View(rc.view_id_i)->Camera();
    const Camera& cam_j = reconstruction->View(rc.view_id_j)->Camera();
    const Eigen::Matrix3d Ri = cam_i.GetOrientationAsRotationMatrix();
    const Eigen::Matrix3d Rj = cam_j.GetOrientationAsRotationMatrix();
    const Sophus::SE3d gi(Sophus::SO3d(Ri), -(Ri * cam_i.GetPosition()));
    const Sophus::SE3d gj(Sophus::SO3d(Rj), -(Rj * cam_j.GetPosition()));
    Eigen::Matrix<double, 6, 6> si = Eigen::Matrix<double, 6, 6>::Zero();
    si.diagonal().head<3>().setConstant(rc.translation_sqrt_weight);
    si.diagonal().tail<3>().setConstant(rc.rotation_sqrt_weight);
    rel_edges.push_back({iti->second, itj->second, gj * gi.inverse(), si,
                         rc.scale_invariant_translation,
                         rc.rotation_sqrt_weight,
                         rc.translation_direction_sqrt_weight,
                         rc.translation_magnitude_sqrt_weight});
  }

  // ------------------------------------------------------------------
  // Analyze skyline bandwidth on free cameras (and apply RCM if wide).
  // ------------------------------------------------------------------
  const int num_tracks = static_cast<int>(active_var_tids.size());
  std::vector<int> perm(num_free);
  for (int i = 0; i < num_free; ++i) perm[i] = i;

  auto compute_skyline = [&](const std::vector<int>& old_to_new,
                             std::vector<int>* col_top_out,
                             int* max_span_out) -> double {
    col_top_out->resize(num_free);
    for (int j = 0; j < num_free; ++j) (*col_top_out)[j] = j;
    int max_span = 0;
    // Per track min/max free camera
    std::vector<int> t_min(num_tracks, num_free);
    for (const auto& o : raw_obs) {
      if (o.cam_idx < num_free) {
        const int nc = old_to_new[o.cam_idx];
        if (nc < t_min[o.track_idx]) t_min[o.track_idx] = nc;
      }
    }
    for (const auto& o : raw_obs) {
      if (o.cam_idx < num_free) {
        const int nc = old_to_new[o.cam_idx];
        const int mn = t_min[o.track_idx];
        if (mn < (*col_top_out)[nc]) (*col_top_out)[nc] = mn;
        if (nc - mn > max_span) max_span = nc - mn;
      }
    }
    for (const auto& e : rel_edges) {
      if (e.cam_i < num_free && e.cam_j < num_free) {
        const int a = old_to_new[e.cam_i];
        const int b = old_to_new[e.cam_j];
        const int lo = std::min(a, b);
        const int hi = std::max(a, b);
        if (lo < (*col_top_out)[hi]) (*col_top_out)[hi] = lo;
        if (hi - lo > max_span) max_span = hi - lo;
      }
    }
    long long total_blocks = 0;
    for (int j = 0; j < num_free; ++j) {
      total_blocks += (j - (*col_top_out)[j] + 1);
    }
    *max_span_out = max_span;
    return num_free > 0 ? static_cast<double>(total_blocks) / num_free : 0.0;
  };

  std::vector<int> col_top;
  int max_span = 0;
  double avg_height = compute_skyline(perm, &col_top, &max_span);

  // If natural ViewId ordering is wider than threshold and N > 128, try RCM
  // ONLY for moderately sized graphs (skip O(deg^2) adjacency build on giant
  // dense photo-tourism hubs where Matrix-Free Schur-Jacobi PCG dominates!).
  const bool explicit_iterative =
      (options.linear_solver_type == theia::opt::ITERATIVE_SCHUR);
  const bool skip_rcm_huge =
      explicit_iterative ||
      (num_free > 1000 &&
       avg_height > static_cast<double>(options.fast_ba_max_avg_bandwidth));

  if (!skip_rcm_huge && num_free > 128 &&
      avg_height > static_cast<double>(options.fast_ba_max_avg_bandwidth)) {
    // Build free-camera adjacency graph
    std::vector<std::vector<int>> t_cams(num_tracks);
    for (const auto& o : raw_obs) {
      if (o.cam_idx < num_free) t_cams[o.track_idx].push_back(o.cam_idx);
    }
    std::vector<std::vector<int>> adj(num_free);
    for (int t = 0; t < num_tracks; ++t) {
      const auto& vc = t_cams[t];
      for (size_t a = 0; a < vc.size(); ++a) {
        for (size_t b = a + 1; b < vc.size(); ++b) {
          adj[vc[a]].push_back(vc[b]);
          adj[vc[b]].push_back(vc[a]);
        }
      }
    }
    for (const auto& e : rel_edges) {
      if (e.cam_i < num_free && e.cam_j < num_free) {
        adj[e.cam_i].push_back(e.cam_j);
        adj[e.cam_j].push_back(e.cam_i);
      }
    }
    for (int i = 0; i < num_free; ++i) {
      std::sort(adj[i].begin(), adj[i].end());
      adj[i].erase(std::unique(adj[i].begin(), adj[i].end()), adj[i].end());
    }
    const std::vector<int> rcm_new_to_old = ComputeRcmOrder(num_free, adj);
    std::vector<int> rcm_old_to_new(num_free);
    for (int new_i = 0; new_i < num_free; ++new_i) {
      rcm_old_to_new[rcm_new_to_old[new_i]] = new_i;
    }
    std::vector<int> rcm_col_top;
    int rcm_max_span = 0;
    const double rcm_avg =
        compute_skyline(rcm_old_to_new, &rcm_col_top, &rcm_max_span);
    if (rcm_avg < avg_height) {
      perm = std::move(rcm_old_to_new);
      col_top = std::move(rcm_col_top);
      max_span = rcm_max_span;
      avg_height = rcm_avg;
    }
  }

  // Automatic 3-tier linear solver selection based on problem shape:
  //   1. kSkyline: narrow-band trails / small graphs (N <= 128 or avg_h <= max_bw)
  //   2. kBlockSparse: medium unordered / loop-closure graphs (N <= 1000)
  //   3. kIterativePcg: explicit ITERATIVE_SCHUR or large dense/multi-loop graphs
  FastLinearSolverMode solver_mode = FastLinearSolverMode::kSkyline;
  if (explicit_iterative) {
    solver_mode = FastLinearSolverMode::kIterativePcg;
  } else if (num_free > 128 &&
             avg_height >
                 static_cast<double>(options.fast_ba_max_avg_bandwidth)) {
    solver_mode = (num_free > 1000) ? FastLinearSolverMode::kIterativePcg
                                    : FastLinearSolverMode::kBlockSparse;
  }

  // Build final FastProblem with permuted free camera indices [0, num_free).
  FastProblem P;
  P.num_cams = static_cast<int>(all_vids.size());
  P.num_free_cams = num_free;
  P.num_var_tracks = num_tracks;
  P.num_const_tracks = static_cast<int>(const_obs.size());
  P.num_obs = static_cast<int>(raw_obs.size());
  P.all_identity_cov = all_identity_cov;
  P.has_any_depth_prior = has_any_depth_prior;
  P.has_any_point_prior = has_any_point_prior;

  // Remap camera indices: old_idx -> new_idx
  auto map_cam = [&](const int old_idx) -> int {
    return (old_idx < num_free) ? perm[old_idx] : old_idx;
  };

  P.cams.resize(P.num_cams);
  bool all_div = (P.num_cams > 0);
  const double* first_K = nullptr;
  for (int old_i = 0; old_i < P.num_cams; ++old_i) {
    const int ni = map_cam(old_i);
    const ViewId vid = all_vids[old_i];
    const View* v = reconstruction->View(vid);
    const Camera& cam = v->Camera();
    CamData& cd = P.cams[ni];
    cd.view_id = vid;
    const Eigen::Vector3d pos = cam.GetPosition();
    cd.c[0] = pos[0];
    cd.c[1] = pos[1];
    cd.c[2] = pos[2];
    const Eigen::Matrix3d Rm = cam.GetOrientationAsRotationMatrix();
    cd.R[0] = Rm(0, 0); cd.R[1] = Rm(0, 1); cd.R[2] = Rm(0, 2);
    cd.R[3] = Rm(1, 0); cd.R[4] = Rm(1, 1); cd.R[5] = Rm(1, 2);
    cd.R[6] = Rm(2, 0); cd.R[7] = Rm(2, 1); cd.R[8] = Rm(2, 2);
    cd.fixed = (ni >= num_free);
    cd.model_type = cam.GetCameraIntrinsicsModelType();
    cd.intrinsics = cam.intrinsics();

    if (cd.model_type != CameraIntrinsicsModelType::DIVISION_UNDISTORTION) {
      all_div = false;
    } else {
      if (first_K == nullptr) {
        first_K = cd.intrinsics;
      } else if (first_K != cd.intrinsics) {
        for (int k = 0; k < 5; ++k) {
          if (std::abs(first_K[k] - cd.intrinsics[k]) > 1e-15) all_div = false;
        }
      }
    }

    if (v->HasGravityPrior()) {
      cd.has_grav = true;
      Eigen::Vector3d gp = v->GetGravityPrior();
      if (options.gravity_prior_error_type ==
              GravityPriorErrorType::DIRECTION_CROSS &&
          gp.norm() > 1e-12) {
        gp.normalize();
      }
      cd.g_prior[0] = gp[0];
      cd.g_prior[1] = gp[1];
      cd.g_prior[2] = gp[2];
      const Eigen::Matrix3d gsi = v->GetGravityPriorSqrtInformation();
      std::memcpy(cd.g_si, gsi.data(), sizeof(double) * 9);
    }
    if (v->HasPositionPrior()) {
      cd.has_pos_prior = true;
      const Eigen::Vector3d pp = v->GetPositionPrior();
      cd.pos_prior[0] = pp[0];
      cd.pos_prior[1] = pp[1];
      cd.pos_prior[2] = pp[2];
      const Eigen::Matrix3d psi = v->GetPositionPriorSqrtInformation();
      std::memcpy(cd.pos_si, psi.data(), sizeof(double) * 9);
    }
    if (v->HasOrientationPrior()) {
      cd.has_ori_prior = true;
      cd.R_prior = Sophus::SO3d::exp(v->GetOrientationPrior()).matrix();
      const Eigen::Matrix3d osi = v->GetOrientationPriorSqrtInformation();
      std::memcpy(cd.ori_si, osi.data(), sizeof(double) * 9);
    }
  }
  P.all_division_shared = all_div && (first_K != nullptr);
  if (P.all_division_shared) {
    std::memcpy(P.shared_K, first_K, sizeof(double) * 5);
  }

  // Remap relative pose edges & constant track observations.
  for (auto& e : rel_edges) {
    e.cam_i = map_cam(e.cam_i);
    e.cam_j = map_cam(e.cam_j);
  }
  P.rel_edges = std::move(rel_edges);
  for (auto& co : const_obs) {
    co.cam_idx = map_cam(co.cam_idx);
  }
  P.const_obs = std::move(const_obs);

  // Bucket-sort variable tracks by minimum free camera index in O(T + N_obs)!
  std::vector<int32_t> counts(num_tracks, 0);
  std::vector<int32_t> min_cam(num_tracks, num_free);
  for (auto& o : raw_obs) {
    o.cam_idx = map_cam(o.cam_idx);
    counts[o.track_idx]++;
    if (o.cam_idx < num_free && o.cam_idx < min_cam[o.track_idx]) {
      min_cam[o.track_idx] = o.cam_idx;
    }
  }

  std::vector<int32_t> cam_bucket(num_free + 2, 0);
  for (int t = 0; t < num_tracks; ++t) cam_bucket[min_cam[t] + 1]++;
  for (int c = 1; c <= num_free + 1; ++c) cam_bucket[c] += cam_bucket[c - 1];

  std::vector<int32_t> new_track_of(num_tracks);
  std::vector<int32_t> old_track_of(num_tracks);
  for (int t = 0; t < num_tracks; ++t) {
    const int nt = cam_bucket[min_cam[t]]++;
    new_track_of[t] = nt;
    old_track_of[nt] = t;
  }

  P.var_track_ids.resize(num_tracks);
  P.pt_x.resize(num_tracks);
  P.pt_y.resize(num_tracks);
  P.pt_z.resize(num_tracks);
  if (has_any_point_prior) {
    P.pt_has_prior.assign(num_tracks, 0);
    P.pt_prior_xyz.resize(static_cast<size_t>(num_tracks) * 3, 0.0);
    P.pt_prior_si.resize(static_cast<size_t>(num_tracks) * 9, 0.0);
  }
  P.track_obs_off.resize(num_tracks + 1);

  int off = 0;
  for (int nt = 0; nt < num_tracks; ++nt) {
    const int ot = old_track_of[nt];
    P.var_track_ids[nt] = active_var_tids[ot];
    P.pt_x[nt] = raw_pts[ot][0];
    P.pt_y[nt] = raw_pts[ot][1];
    P.pt_z[nt] = raw_pts[ot][2];
    if (has_any_point_prior) {
      const Track* tr = reconstruction->Track(active_var_tids[ot]);
      if (tr->HasPositionPrior()) {
        P.pt_has_prior[nt] = 1;
        const Eigen::Vector3d pr = tr->PositionPrior();
        P.pt_prior_xyz[3 * nt + 0] = pr[0];
        P.pt_prior_xyz[3 * nt + 1] = pr[1];
        P.pt_prior_xyz[3 * nt + 2] = pr[2];
        const Eigen::Matrix3d psi = tr->PositionPriorSqrtInformation();
        std::memcpy(P.pt_prior_si.data() + 9 * nt, psi.data(),
                    sizeof(double) * 9);
      }
    }
    P.track_obs_off[nt] = off;
    off += counts[ot];
  }
  P.track_obs_off[num_tracks] = off;

  std::vector<int32_t> cursor(P.track_obs_off.begin(),
                              P.track_obs_off.begin() + num_tracks);
  P.obs_cam.resize(P.num_obs);
  P.obs_u.resize(P.num_obs);
  P.obs_v.resize(P.num_obs);
  if (!all_identity_cov) P.obs_si.resize(static_cast<size_t>(P.num_obs) * 4);
  if (has_any_depth_prior) {
    P.obs_depth.resize(P.num_obs);
    P.obs_depth_sqrt_info.resize(P.num_obs);
  }

  for (const auto& o : raw_obs) {
    const int nt = new_track_of[o.track_idx];
    const int dst = cursor[nt]++;
    P.obs_cam[dst] = o.cam_idx;
    P.obs_u[dst] = o.u;
    P.obs_v[dst] = o.v;
    if (!all_identity_cov) {
      P.obs_si[4 * dst + 0] = o.si00;
      P.obs_si[4 * dst + 1] = o.si01;
      P.obs_si[4 * dst + 2] = o.si10;
      P.obs_si[4 * dst + 3] = o.si11;
    }
    if (has_any_depth_prior) {
      P.obs_depth[dst] = o.depth_prior;
      P.obs_depth_sqrt_info[dst] = o.depth_sqrt_info;
    }
  }

  // Sort observations within each track by ascending cam_idx so Schur outer
  // products always index upper-triangular blocks (ca <= cb) directly.
  if (num_tracks > 0) {
    ParallelFor(
        std::max(1, options.num_threads), num_tracks, 512,
        [&](const int begin, const int end, const int) {
          for (int nt = begin; nt < end; ++nt) {
            const int a = P.track_obs_off[nt];
            const int b = P.track_obs_off[nt + 1];
            for (int i = a + 1; i < b; ++i) {
              const int32_t kc = P.obs_cam[i];
              const double ku = P.obs_u[i], kv = P.obs_v[i];
              double ksi[4] = {0, 0, 0, 0};
              if (!all_identity_cov) {
                std::memcpy(ksi, P.obs_si.data() + 4 * i, sizeof(double) * 4);
              }
              double kdp = 0.0, kdsi = 0.0;
              if (has_any_depth_prior) {
                kdp = P.obs_depth[i];
                kdsi = P.obs_depth_sqrt_info[i];
              }
              int j = i - 1;
              while (j >= a && P.obs_cam[j] > kc) {
                P.obs_cam[j + 1] = P.obs_cam[j];
                P.obs_u[j + 1] = P.obs_u[j];
                P.obs_v[j + 1] = P.obs_v[j];
                if (!all_identity_cov) {
                  std::memcpy(P.obs_si.data() + 4 * (j + 1),
                              P.obs_si.data() + 4 * j, sizeof(double) * 4);
                }
                if (has_any_depth_prior) {
                  P.obs_depth[j + 1] = P.obs_depth[j];
                  P.obs_depth_sqrt_info[j + 1] = P.obs_depth_sqrt_info[j];
                }
                --j;
              }
              P.obs_cam[j + 1] = kc;
              P.obs_u[j + 1] = ku;
              P.obs_v[j + 1] = kv;
              if (!all_identity_cov) {
                std::memcpy(P.obs_si.data() + 4 * (j + 1), ksi,
                            sizeof(double) * 4);
              }
              if (has_any_depth_prior) {
                P.obs_depth[j + 1] = kdp;
                P.obs_depth_sqrt_info[j + 1] = kdsi;
              }
            }
          }
        });
  }

  // Build undirected free-camera co-visibility edge list ONLY when using
  // Block-Sparse AMD Cholesky (kIterativePcg is completely matrix-free!).
  std::vector<std::pair<int, int>> sparse_edges;
  if (solver_mode == FastLinearSolverMode::kBlockSparse) {
    for (int nt = 0; nt < num_tracks; ++nt) {
      const int a = P.track_obs_off[nt];
      const int b = P.track_obs_off[nt + 1];
      for (int i = a; i < b && P.obs_cam[i] < num_free; ++i) {
        const int ci = P.obs_cam[i];
        for (int j = i + 1; j < b && P.obs_cam[j] < num_free; ++j) {
          sparse_edges.emplace_back(ci, P.obs_cam[j]);
        }
      }
    }
    for (const auto& e : P.rel_edges) {
      if (e.cam_i < num_free && e.cam_j < num_free && e.cam_i != e.cam_j) {
        sparse_edges.emplace_back(std::min(e.cam_i, e.cam_j),
                                  std::max(e.cam_i, e.cam_j));
      }
    }
    std::sort(sparse_edges.begin(), sparse_edges.end());
    sparse_edges.erase(std::unique(sparse_edges.begin(), sparse_edges.end()),
                       sparse_edges.end());
  }

  const double setup_time_s = setup_timer.ElapsedTimeInSeconds();

  if (options.use_mixed_precision_solves) {
    RunLevenbergMarquardt<float>(P, options, col_top, max_span,
                                 solver_mode, sparse_edges, setup_time_s,
                                 summary);
  } else {
    RunLevenbergMarquardt<double>(P, options, col_top, max_span,
                                  solver_mode, sparse_edges, setup_time_s,
                                  summary);
  }

  // Write optimized poses and 3D points back into the reconstruction.
  for (int i = 0; i < num_free; ++i) {
    const CamData& cd = P.cams[i];
    Camera* cam = reconstruction->MutableView(cd.view_id)->MutableCamera();
    if (!options.constant_camera_position) {
      cam->SetPosition(Eigen::Vector3d(cd.c[0], cd.c[1], cd.c[2]));
    }
    if (!options.constant_camera_orientation) {
      double aa[3];
      RotRowMajorToAngleAxis(cd.R, aa);
      cam->SetOrientationFromAngleAxis(Eigen::Vector3d(aa[0], aa[1], aa[2]));
    }
  }
  for (int t = 0; t < num_tracks; ++t) {
    Track* tr = reconstruction->MutableTrack(P.var_track_ids[t]);
    *tr->MutablePoint() = Eigen::Vector4d(P.pt_x[t], P.pt_y[t], P.pt_z[t], 1.0);
  }

  return true;
}

}  // namespace theia
