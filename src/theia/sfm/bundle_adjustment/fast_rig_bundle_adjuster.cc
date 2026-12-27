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

#include "theia/sfm/bundle_adjustment/fast_rig_bundle_adjuster.h"
#include "theia/sfm/bundle_adjustment/fast_lm_termination.h"

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Sophus/sophus/so3.hpp>
#include <glog/logging.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "theia/opt/block_sparse_cholesky.h"
#include "theia/sfm/bundle_adjustment/analytic_reprojection_error.h"
#include "theia/sfm/bundle_adjustment/camera_projection_avx2.h"
#include "theia/sfm/bundle_adjustment/reprojection_batch_avx2.h"
#include "theia/sfm/camera/camera.h"
#include "theia/sfm/camera/camera_intrinsics_model_type.h"
#include "theia/sfm/feature.h"
#include "theia/sfm/init_free/parallel_for.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/rig/camera_rig.h"
#include "theia/sfm/rig/rig_capture.h"
#include "theia/sfm/rig/rig_utils.h"
#include "theia/sfm/track.h"
#include "theia/sfm/view.h"
#include "theia/util/timer.h"

#if (defined(__x86_64__) || defined(_M_X64)) && \
    (defined(__GNUC__) || defined(__clang__))
#define THEIA_FAST_RIG_BA_X86_AVX2_DISPATCH 1
#include <immintrin.h>
#else
#define THEIA_FAST_RIG_BA_X86_AVX2_DISPATCH 0
#endif

#if defined(__aarch64__) || defined(_M_ARM64)
#define THEIA_FAST_RIG_BA_ARM64_NEON 1
#include <arm_neon.h>
#else
#define THEIA_FAST_RIG_BA_ARM64_NEON 0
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

// False if THEIA_DISABLE_AVX2_BA=1.
inline bool UseAvx2() {
#if THEIA_FAST_RIG_BA_X86_AVX2_DISPATCH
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
    return Eigen::Matrix3d::Identity() - 0.5 * W +
           (1.0 / 12.0 + th2 / 720.0) * (W * W);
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
      return {a * std::atan(s / a), 1.0 / std::sqrt(1.0 + s * s * inv_a2)};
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
inline bool ProjectGenericCamera(const CameraIntrinsicsModelType model_type,
                                 const double* K,
                                 const double qx,
                                 const double qy,
                                 const double qz,
                                 double* px,
                                 double* py,
                                 double Jq_out[6]) {
  // Same degenerate-point guard as RigReprojectionError / AnalyticRigReprojectionError.
  if (qx * qx + qy * qy + qz * qz < 1e-8) {
    return false;
  }
  const bool is_ray_model =
      (model_type == CameraIntrinsicsModelType::FISHEYE ||
       model_type == CameraIntrinsicsModelType::DOUBLE_SPHERE ||
       model_type == CameraIntrinsicsModelType::EXTENDED_UNIFIED);
  if (!is_ray_model && std::abs(qz) < 1e-12) {
    return false;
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
    case CameraIntrinsicsModelType::PINHOLE:
      dispatch(PinholeCameraModel{});
      break;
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
    case CameraIntrinsicsModelType::DIVISION_UNDISTORTION:
      dispatch(DivisionUndistortionCameraModel{});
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
  if (!ok || !std::isfinite(pix[0]) || !std::isfinite(pix[1])) {
    return false;
  }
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
// Unified Rig + Non-Rig Problem Representation.
// ============================================================================
struct SensorCam {
  double R_rc[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};  // row-major R_rig_to_cam
  double o_s[3] = {0, 0, 0};                    // sensor center in rig frame
  CameraIntrinsicsModelType model_type = CameraIntrinsicsModelType::PINHOLE;
  const double* intrinsics = nullptr;
};

struct PosePrior {
  double R_rc[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};  // row-major R_rig_to_cam
  double o_s[3] = {0, 0, 0};                    // sensor center in rig frame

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

struct PoseData {
  bool is_capture = false;
  bool has_residual = false;
  CaptureId capture_id = kInvalidCaptureId;
  ViewId view_id = kInvalidViewId;
  double timestamp = 0.0;
  double c[3] = {0, 0, 0};                      // c_rig (or c_view)
  double R[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};    // row-major R_wr (or R_wc)
  std::vector<PosePrior> priors;
};

struct FastRigProblem {
  int num_poses = 0;  // all poses [0, num_poses) are free in BundleAdjustRigReconstruction
  int num_var_tracks = 0;
  int num_obs = 0;

  bool all_identity_cov = true;
  bool has_any_depth_prior = false;
  bool has_any_point_prior = false;

  std::vector<PoseData> poses;
  std::vector<SensorCam> sensor_cams;

  // Variable tracks (bucket-sorted by minimum pose index)
  std::vector<TrackId> var_track_ids;
  std::vector<double> pt_x, pt_y, pt_z;
  std::vector<uint8_t> pt_has_prior;
  std::vector<double> pt_prior_xyz;   // 3 * num_var_tracks
  std::vector<double> pt_prior_si;    // 9 * num_var_tracks (col-major)
  std::vector<int32_t> track_obs_off;  // size num_var_tracks + 1

  // Observations sorted by ascending obs_pose within each track
  std::vector<int32_t> obs_pose;
  std::vector<int32_t> obs_scam;
  std::vector<double> obs_u, obs_v;
  std::vector<double> obs_si;          // 4 * num_obs if !all_identity_cov
  std::vector<double> obs_depth;       // num_obs if has_any_depth_prior
  std::vector<double> obs_depth_sqrt_info;
};

// ============================================================================
// Block-6x6 Skyline matrix stored with 6x8 padded rows (48 scalars / block).
// Upper triangular U such that S = U^T U.
// ============================================================================
template <typename Scalar>
struct BlockSkylinePadded {
  int N = 0;
  std::vector<int> col_top;
  std::vector<int> col_off;
  int num_blocks = 0;
  AlignedBuffer<Scalar> data;

  void InitStructure(const int num_free_poses,
                     const std::vector<int>& top_per_col) {
    N = num_free_poses;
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
// Runtime-dispatched AVX2+FMA microkernels.
// ============================================================================
#if THEIA_FAST_RIG_BA_X86_AVX2_DISPATCH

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

#endif  // THEIA_FAST_RIG_BA_X86_AVX2_DISPATCH

#if THEIA_FAST_RIG_BA_ARM64_NEON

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
  const float64x2_t v00 = vld1q_f64(jc0 + 0), v01 = vld1q_f64(jc0 + 2),
                    v02 = vld1q_f64(jc0 + 4);
  const float64x2_t v10 = vld1q_f64(jc1 + 0), v11 = vld1q_f64(jc1 + 2),
                    v12 = vld1q_f64(jc1 + 4);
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

#endif  // THEIA_FAST_RIG_BA_ARM64_NEON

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
#if THEIA_FAST_RIG_BA_X86_AVX2_DISPATCH
  if (UseAvx2()) {
    if constexpr (std::is_same_v<Scalar, float>) {
      return FactorizeSkylineFp32_Avx2(S);
    } else {
      return FactorizeSkylineFp64_Avx2(S);
    }
  }
#elif THEIA_FAST_RIG_BA_ARM64_NEON
  return FactorizeSkylineNeon(S);
#endif
  return FactorizeSkylineScalar(S);
}

// y -= U^T x and y -= U x for one 6x8 block of the factor, in double.
#if THEIA_FAST_RIG_BA_ARM64_NEON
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
// Reverse Cuthill-McKee (RCM) ordering on pose co-visibility graph.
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
    const int best = bfs_farthest(bfs_farthest(start_cand));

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

// Helper: R_wc = R_rc * R_wr (both row-major 3x3).
inline void MulRotRowMajor(const double A[9], const double B[9], double C[9]) {
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      C[3 * r + c] = A[3 * r + 0] * B[0 + c] + A[3 * r + 1] * B[3 + c] +
                     A[3 * r + 2] * B[6 + c];
    }
  }
}

// ============================================================================
// Per-observation cached effective Jacobian in p_rig space:
//   m_ij = (J_q_w * R_rc)_ij   (2x3)
//   px, py, pz = p_rig = R_wr * (X - c_rig)
//   md = d_w * (R_rc row 2)    (1x3, zero when no depth prior)
// ============================================================================
struct CachedRigObsJ {
  float m00, m01, m02;
  float m10, m11, m12;
  float px, py, pz;
  float md0, md1, md2;
};

// 0.5 * rho of the point prior of track t at (X, Y, Z), 0 without one.
inline double PointPriorCost(const FastRigProblem& P,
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
inline bool FinishPointBlock(const FastRigProblem& P,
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

// The cameras and poses as the AVX2 loops use them; a null pointer selects the
// scalar loops.
struct BatchCameras;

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
// Tracks are short, so the observations are batched across tracks: a block of
// consecutive tracks is projected first and then accumulated track by track.
// Only the projection is instantiated per camera model. The scalar loops above
// and below remain the reference.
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

// R row major, then the center: the rig pose (R_wr, c).
struct alignas(32) HotPose {
  double pose[12];
};

// What the loops need of a SensorCam.
struct alignas(64) HotSensor {
  double pose[12];  // R_rc row major, then o_s
  const double* intrinsics;
  double tan_half_omega;  // FOV only
  CameraIntrinsicsModelType model_type;
};

// Observations [0, n) of a block. X, Y and Z hold the point of each observation
// and are padded to a multiple of four.
struct ObsBlock {
  const HotPose* poses;
  const HotSensor* sensors;
  const int32_t* obs_pose;
  const int32_t* obs_scam;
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
  double qz[4];         // depth in the camera frame
  double jq[6][4];
  double p[3][4];  // point in the rig frame
  double Rwr[9][4];
  double Rrc[9][4];
  int valid;  // lane bits
};

// The fields of four doubles above, and those set without Jacobians.
constexpr int kGroupFields = 30;
constexpr int kResidualFields = 3;
static_assert(offsetof(ProjectionGroup, valid) ==
                  kGroupFields * 4 * sizeof(double),
              "layout");

// Projects a block into (n + 3) / 4 groups. Without Jacobians only the
// residual, qz and valid are set. With an index, the results of observation
// index[i] go to its own lane and the lane bits are only added.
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
    const HotSensor* sensor[4];
    const double* rig_pose[4];
    const double* sensor_pose[4];
    for (int l = 0; l < 4; ++l) {
      sensor[l] = block.sensors + block.obs_scam[obs[l]];
      sensor_pose[l] = sensor[l]->pose;
      rig_pose[l] = block.poses[block.obs_pose[obs[l]]].pose;
    }
    if (block.shared_intrinsics == nullptr) {
      const double* intrinsics[4];
      alignas(32) double tan_half_omega[4];
      for (int l = 0; l < 4; ++l) {
        intrinsics[l] = sensor[l]->intrinsics;
        tan_half_omega[l] = sensor[l]->tan_half_omega;
      }
      avx2::LoadIntrinsics(intrinsics, &K, tan_half_omega);
    }
    avx2::Poses4 rig, cam;
    avx2::LoadPoses(rig_pose, &rig);
    avx2::LoadPoses(sensor_pose, &cam);
    // p = R_wr (X - c), q = R_rc (p - o_s).
    __m256d p[3], q[3];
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
    avx2::WorldToCamera(rig, X, Y, Z, p);
    avx2::WorldToCamera(cam, p[0], p[1], p[2], q);
    const int valid = avx2::ProjectAvx2<
        kOutput,
        avx2::ProjectionGuard::kFastRigBundleAdjuster>(
        K, q[0], q[1], q[2], &proj);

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
    _mm256_store_pd(out->qz, q[2]);
    if constexpr (kJacobian) {
      for (int i = 0; i < 6; ++i) {
        _mm256_store_pd(out->jq[i], proj.jq[i / 3][i % 3]);
      }
      for (int i = 0; i < 3; ++i) _mm256_store_pd(out->p[i], p[i]);
      for (int i = 0; i < 9; ++i) {
        _mm256_store_pd(out->Rwr[i], rig.R[i]);
        _mm256_store_pd(out->Rrc[i], cam.R[i]);
      }
    }
    if constexpr (kIndexed) {
      const double* src = reinterpret_cast<const double*>(&scattered);
      for (int l = 0; l < lanes; ++l) {
        ProjectionGroup& group = groups[obs[l] / 4];
        double* dst = reinterpret_cast<double*>(&group) + obs[l] % 4;
        for (int f = 0; f < (kJacobian ? kGroupFields : kResidualFields); ++f) {
          dst[4 * f] = src[4 * f + l];
        }
        group.valid |= ((valid >> l) & 1) << (obs[l] % 4);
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

// For problems with several camera models. Models alternate between the sensors
// of a rig, so the observations of a block are collected per model.
template <bool kJacobian>
void ProjectMixedGroups(const ObsBlock& block, ProjectionGroup* groups) {
  // Only a single long track exceeds kBlockObs observations.
  for (int base = 0; base < block.n; base += kBlockObs) {
    const int count = std::min(kBlockObs, block.n - base);
    // Lanes without an observation or a kernel stay zero and invalid.
    std::memset(groups + base / 4, 0,
                sizeof(ProjectionGroup) * ((count + 3) / 4));
    CameraIntrinsicsModelType models[kBlockObs];
    for (int k = 0; k < count; ++k) {
      models[k] = block.sensors[block.obs_scam[base + k]].model_type;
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

struct BatchCameras {
  std::vector<HotSensor> sensors;
  std::vector<HotPose> poses;
  ProjectGroupsFn jacobians = &ProjectMixedGroups<true>;
  ProjectGroupsFn residuals = &ProjectMixedGroups<false>;
  const double* shared_intrinsics = nullptr;

  // Takes over the sensors and selects the projection. Extrinsics and
  // intrinsics are constant in this solver.
  void Init(const std::vector<SensorCam>& sensor_cams) {
    sensors.resize(sensor_cams.size());
    for (size_t i = 0; i < sensor_cams.size(); ++i) {
      const SensorCam& sc = sensor_cams[i];
      HotSensor& hot = sensors[i];
      std::copy(sc.R_rc, sc.R_rc + 9, hot.pose);
      std::copy(sc.o_s, sc.o_s + 3, hot.pose + 9);
      hot.intrinsics = sc.intrinsics;
      hot.tan_half_omega =
          sc.model_type == CameraIntrinsicsModelType::FOV
              ? std::tan(sc.intrinsics[analytic::FovPolicy::kExtra] / 2.0)
              : 0.0;
      hot.model_type = sc.model_type;
    }

    if (sensor_cams.empty()) return;
    const SensorCam& first = sensor_cams.front();
    for (const SensorCam& sc : sensor_cams) {
      if (sc.model_type != first.model_type) return;
    }
    avx2::DispatchCameraModel(first.model_type, [&](auto tag) {
      using Model = typename decltype(tag)::type;
      jacobians = &ProjectGroups<Model, true, false>;
      residuals = &ProjectGroups<Model, false, false>;
      for (const SensorCam& sc : sensor_cams) {
        if (!std::equal(first.intrinsics,
                        first.intrinsics + Model::kIntrinsicsSize,
                        sc.intrinsics)) {
          return;
        }
      }
      shared_intrinsics = first.intrinsics;
    });
  }

  // Takes over the rig poses; to be called whenever they change.
  void Update(const std::vector<PoseData>& problem_poses) {
    poses.resize(problem_poses.size());
    for (size_t i = 0; i < problem_poses.size(); ++i) {
      std::copy(problem_poses[i].R, problem_poses[i].R + 9, poses[i].pose);
      std::copy(problem_poses[i].c, problem_poses[i].c + 3, poses[i].pose + 9);
    }
  }
};

// Point coordinates of the observations of a block, one entry per observation.
struct PointBuffer {
  AlignedBuffer<double> X, Y, Z;
  size_t capacity = 0;

  void Fill(const FastRigProblem& P,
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

  ObsBlock Block(const FastRigProblem& P,
                 const BatchCameras& batch,
                 const int t0,
                 const int t1) const {
    const int o0 = P.track_obs_off[t0];
    return {batch.poses.data(),
            batch.sensors.data(),
            P.obs_pose.data() + o0,
            P.obs_scam.data() + o0,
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
THEIA_AVX2_INLINE void LoadObsSqrtInformation(const FastRigProblem& P,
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

// Cost of the reprojection, depth and point prior residuals of the tracks
// [tb, te). Adds the number of rejected observations to *invalid.
THEIA_AVX2 __attribute__((flatten)) double CostChunk_Avx2(
    const FastRigProblem& P,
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
              P.obs_depth_sqrt_info[o] * (group.qz[l] - P.obs_depth[o]);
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
// and E^T of the observation, as in the scalar loop.
template <typename SchurScalar>
inline void AddDepthPrior(const FastRigProblem& P,
                          const int o,
                          const double* Rwr,
                          const double* Rrc,
                          const double p[3],
                          const double qz,
                          const LossFunctionType loss_type,
                          const double depth_loss_w,
                          const bool fix_pos,
                          const bool fix_ori,
                          double Hpp[6],
                          double gp[3],
                          SchurScalar* Bcc,  // nullptr for a fixed pose
                          double* gc,
                          SchurScalar* Et,
                          CachedRigObsJ* cached) {
  const double rd = P.obs_depth_sqrt_info[o] * (qz - P.obs_depth[o]);
  const double lw =
      EvaluateLoss(loss_type, depth_loss_w, rd * rd).sqrt_weight;
  const double d_w = P.obs_depth_sqrt_info[o] * lw;
  const double rd_w = rd * lw;
  const double md0 = d_w * Rrc[6];
  const double md1 = d_w * Rrc[7];
  const double md2 = d_w * Rrc[8];
  cached->md0 = static_cast<float>(md0);
  cached->md1 = static_cast<float>(md1);
  cached->md2 = static_cast<float>(md2);
  const double jdp[3] = {md0 * Rwr[0] + md1 * Rwr[3] + md2 * Rwr[6],
                         md0 * Rwr[1] + md1 * Rwr[4] + md2 * Rwr[7],
                         md0 * Rwr[2] + md1 * Rwr[5] + md2 * Rwr[8]};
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
    jdc[3] = -md1 * p[2] + md2 * p[1];
    jdc[4] = md0 * p[2] - md2 * p[0];
    jdc[5] = -md0 * p[1] + md1 * p[0];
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

// W = E H^-1 of one pose of a track, and g_c -= E H^-1 g_p.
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
    const FastRigProblem& P,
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
    std::vector<CachedRigObsJ>& obs_j) {
  acc.Reset();

  PointBuffer points;
  std::vector<ProjectionGroup> groups;
  // Per observation of a block: Jp and residual, jc0[8] and jc1[8], E^T, and
  // per pose of a track W.
  size_t capacity = 0;
  AlignedBuffer<PointRows> rows;
  AlignedBuffer<SchurScalar> Jc_buf;
  AlignedBuffer<SchurScalar> Et_buf;
  AlignedBuffer<SchurScalar> W_buf;
  std::vector<int> poses_t;  // free poses of a track
  std::vector<int> obs_t;    // and the first observation of each in the block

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
      poses_t.reserve(capacity);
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
      __m256d jq[2][3], p[3], Rwr[9], Rrc[9];
      for (int i = 0; i < 6; ++i) {
        jq[i / 3][i % 3] = _mm256_load_pd(group.jq[i]);
      }
      for (int i = 0; i < 3; ++i) p[i] = _mm256_load_pd(group.p[i]);
      for (int i = 0; i < 9; ++i) {
        Rwr[i] = _mm256_load_pd(group.Rwr[i]);
        Rrc[i] = _mm256_load_pd(group.Rrc[i]);
      }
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

      // M = J_q R_rc, the Jacobian by the point in the rig frame.
      __m256d m[2][3], jp[2][3], jc[2][6], e[3][6];
      avx2::PointJacobian(jq, Rrc, m);
      avx2::PointJacobian(m, Rwr, jp);
      avx2::PoseJacobian(m, jp, p, jc);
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

      // Cache M and p for the back-substitution; zero for invalid ones.
      const __m256d valid = avx2::LaneMask(group.valid);
      __m128 a = MaskedToFloat(valid, m[0][0]);
      __m128 b = MaskedToFloat(valid, m[0][1]);
      __m128 c = MaskedToFloat(valid, m[0][2]);
      __m128 d = MaskedToFloat(valid, m[1][0]);
      __m128 f = MaskedToFloat(valid, m[1][1]);
      __m128 g = MaskedToFloat(valid, m[1][2]);
      __m128 h = MaskedToFloat(valid, p[0]);
      __m128 i = MaskedToFloat(valid, p[1]);
      __m128 j = MaskedToFloat(valid, p[2]), z0 = _mm_setzero_ps();
      __m128 z1 = _mm_setzero_ps(), z2 = _mm_setzero_ps();
      _MM_TRANSPOSE4_PS(a, b, c, d);
      _MM_TRANSPOSE4_PS(f, g, h, i);
      _MM_TRANSPOSE4_PS(j, z0, z1, z2);
      const __m128 head[4] = {a, b, c, d}, mid[4] = {f, g, h, i};
      const __m128 tail[4] = {j, z0, z1, z2};
      static_assert(sizeof(CachedRigObsJ) == 12 * sizeof(float), "layout");
      for (int l = 0; l < std::min(4, n - k); ++l) {
        float* dst = &obs_j[o0 + k + l].m00;
        _mm_storeu_ps(dst, head[l]);
        _mm_storeu_ps(dst + 4, mid[l]);
        _mm_storeu_ps(dst + 8, tail[l]);  // pz, md = 0
      }
    }

    // Schur elimination, track by track.
    for (int t = t0; t < t1; ++t) {
      poses_t.clear();
      obs_t.clear();
      int prev_pose = -1;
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
        const int pid = P.obs_pose[o];
        SchurScalar* Bcc = nullptr;
        double* gc = nullptr;
        SchurScalar* Et = Et_buf.ptr + 24 * k;
        if (pid < N) {
          const SchurScalar* jc0 = Jc_buf.ptr + 16 * k;
          const SchurScalar* jc1 = jc0 + 8;
          Bcc = acc.GetBccDiag(pid);
          AddOuter2x6_Block(Bcc, jc0, jc1);
          gc = acc.GetG(pid);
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
        }
        if (P.has_any_depth_prior && P.obs_depth[o] != 0.0) {
          const double p[3] = {group.p[0][lane], group.p[1][lane],
                               group.p[2][lane]};
          AddDepthPrior(P, o, batch.poses[pid].pose,
                        batch.sensors[P.obs_scam[o]].pose, p, group.qz[lane],
                        loss_type, depth_loss_w, fix_pos, fix_ori, depth_Hpp,
                        depth_gp, Bcc, gc, Et, &obs_j[o]);
        }
        if (pid >= N) continue;
        // Several sensors of one capture add up to one E^T.
        if (pid == prev_pose) {
          SchurScalar* sum = Et_buf.ptr + 24 * obs_t.back();
          for (int i = 0; i < 24; i += 4) {
            avx2::StoreRow4<SchurScalar>(
                sum + i,
                avx2::LoadRow4<SchurScalar>(sum + i) +
                    avx2::LoadRow4<SchurScalar>(Et + i));
          }
        } else {
          prev_pose = pid;
          poses_t.push_back(pid);
          obs_t.push_back(k);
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

      const int nf = static_cast<int>(poses_t.size());
      for (int a = 0; a < nf; ++a) {
        ComputeW_Avx2(Et_buf.ptr + 24 * obs_t[a], Hinv, gp,
                      W_buf.ptr + 24 * a, acc.GetG(poses_t[a]));
      }
      // Column by column: S is stored by column, so the blocks of one column
      // lie close together. The poses are distinct and ascending.
      for (int b = 0; b < nf; ++b) {
        const auto column = acc.GetColumn(poses_t[b]);
        const auto Etb = LoadEt_Block(Et_buf.ptr + 24 * obs_t[b]);
        for (int a = Accessor::kDiagOnly ? b : 0; a <= b; ++a) {
          SubMat6x3_Block(column.Block(poses_t[a]), W_buf.ptr + 24 * a, Etb);
        }
      }
    }
  }
}

// Per observation part of the back-substitution for observations
// [o0, o0 + n): out receives R_wr^T (M^T M + md md^T) dp, four doubles per
// observation, and needs room for n rounded up to a multiple of four.
THEIA_AVX2 __attribute__((flatten)) void BackSubstituteObs_Avx2(
    const FastRigProblem& P,
    const BatchCameras& batch,
    const int N,
    const std::vector<double>& dx_cam,
    const std::vector<CachedRigObsJ>& obs_j,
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
      const int pid = P.obs_pose[o];
      pose[l] = batch.poses[pid].pose;
      dx[l] = pid < N ? dx_cam.data() + 6 * pid : kZero;
      J[l] = &obs_j[o].m00;
    }
    __m256d R[9], d0[4], d2[4];
    avx2::LoadTransposed<9>(pose, R);
    avx2::Transpose4(_mm256_loadu_pd(dx[0]), _mm256_loadu_pd(dx[1]),
                     _mm256_loadu_pd(dx[2]), _mm256_loadu_pd(dx[3]), d0);
    avx2::Transpose4(_mm256_loadu_pd(dx[0] + 2), _mm256_loadu_pd(dx[1] + 2),
                     _mm256_loadu_pd(dx[2] + 2), _mm256_loadu_pd(dx[3] + 2),
                     d2);
    // The cached floats: m00 m01 m02 m10 | m11 m12 px py | pz md0 md1 md2.
    __m128 a[4], b[4], c[4];
    for (int l = 0; l < 4; ++l) {
      a[l] = _mm_loadu_ps(J[l]);
      b[l] = _mm_loadu_ps(J[l] + 4);
      c[l] = _mm_loadu_ps(J[l] + 8);
    }
    _MM_TRANSPOSE4_PS(a[0], a[1], a[2], a[3]);
    _MM_TRANSPOSE4_PS(b[0], b[1], b[2], b[3]);
    _MM_TRANSPOSE4_PS(c[0], c[1], c[2], c[3]);
    const __m256d m00 = _mm256_cvtps_pd(a[0]), m01 = _mm256_cvtps_pd(a[1]);
    const __m256d m02 = _mm256_cvtps_pd(a[2]), m10 = _mm256_cvtps_pd(a[3]);
    const __m256d m11 = _mm256_cvtps_pd(b[0]), m12 = _mm256_cvtps_pd(b[1]);
    const __m256d px = _mm256_cvtps_pd(b[2]), py = _mm256_cvtps_pd(b[3]);
    const __m256d pz = _mm256_cvtps_pd(c[0]), md0 = _mm256_cvtps_pd(c[1]);
    const __m256d md1 = _mm256_cvtps_pd(c[2]), md2 = _mm256_cvtps_pd(c[3]);

    // dp = -R_wr dc + dtheta x p
    __m256d t[3];
    for (int r = 0; r < 3; ++r) {
      t[r] = _mm256_fmadd_pd(
          R[3 * r + 2], d0[2],
          _mm256_fmadd_pd(R[3 * r + 1], d0[1],
                          _mm256_mul_pd(R[3 * r], d0[0])));
    }
    const __m256d dtx = d0[3], dty = d2[2], dtz = d2[3];
    const __m256d dpx = _mm256_fmsub_pd(dty, pz, dtz * py) - t[0];
    const __m256d dpy = _mm256_fmsub_pd(dtz, px, dtx * pz) - t[1];
    const __m256d dpz = _mm256_fmsub_pd(dtx, py, dty * px) - t[2];
    const __m256d dr0 = _mm256_fmadd_pd(
        m02, dpz, _mm256_fmadd_pd(m01, dpy, m00 * dpx));
    const __m256d dr1 = _mm256_fmadd_pd(
        m12, dpz, _mm256_fmadd_pd(m11, dpy, m10 * dpx));
    const __m256d drd = _mm256_fmadd_pd(
        md2, dpz, _mm256_fmadd_pd(md1, dpy, md0 * dpx));
    const __m256d v0 =
        _mm256_fmadd_pd(md0, drd, _mm256_fmadd_pd(m00, dr0, m10 * dr1));
    const __m256d v1 =
        _mm256_fmadd_pd(md1, drd, _mm256_fmadd_pd(m01, dr0, m11 * dr1));
    const __m256d v2 =
        _mm256_fmadd_pd(md2, drd, _mm256_fmadd_pd(m02, dr0, m12 * dr1));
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
// Cost evaluation (exact theia::opt cost = 0.5 * sum rho(||r||^2)).
// ============================================================================
double EvaluateCost(const FastRigProblem& P,
                    const BundleAdjustmentOptions& opts,
                    const std::vector<PoseData>& poses,
                    const std::vector<double>& px,
                    const std::vector<double>& py,
                    const std::vector<double>& pz,
                    BatchCameras* batch,  // nullptr: scalar loops
                    const int num_threads,
                    int* invalid_obs_count = nullptr) {
  const LossFunctionType loss_type = opts.loss_function_type;
  const double loss_w = opts.robust_loss_width;
  const double depth_loss_w = opts.robust_loss_width_depth_prior;
  const double pt_loss_w = opts.robust_loss_width_point_prior;

  const int num_chunks = NumParallelChunks(num_threads, P.num_var_tracks, 512);
  std::vector<double> chunk_costs(std::max(1, num_chunks), 0.0);
  std::vector<int> chunk_invalid(std::max(1, num_chunks), 0);

#ifdef THEIA_SIMD_MATH
  if (batch != nullptr) batch->Update(poses);
#endif

  if (P.num_var_tracks > 0) {
    ParallelFor(
        num_threads, P.num_var_tracks, 512,
        [&](const int begin, const int end, const int chunk) {
#ifdef THEIA_SIMD_MATH
          if (batch != nullptr) {
            chunk_costs[chunk] = CostChunk_Avx2(
                P, *batch, loss_type, loss_w, depth_loss_w, pt_loss_w, px, py,
                pz, begin, end, &chunk_invalid[chunk]);
            return;
          }
#endif
          double local_cost = 0.0;
          int local_invalid = 0;
          const bool id_cov = P.all_identity_cov;
          const bool use_depth = P.has_any_depth_prior;

          for (int t = begin; t < end; ++t) {
            const double X = px[t], Y = py[t], Z = pz[t];
            const int oa = P.track_obs_off[t];
            const int ob = P.track_obs_off[t + 1];
            for (int o = oa; o < ob; ++o) {
              const PoseData& pose = poses[P.obs_pose[o]];
              const SensorCam& sc = P.sensor_cams[P.obs_scam[o]];
              const double dx = X - pose.c[0];
              const double dy = Y - pose.c[1];
              const double dz = Z - pose.c[2];
              const double* Rwr = pose.R;
              const double prx = Rwr[0] * dx + Rwr[1] * dy + Rwr[2] * dz;
              const double pry = Rwr[3] * dx + Rwr[4] * dy + Rwr[5] * dz;
              const double prz = Rwr[6] * dx + Rwr[7] * dy + Rwr[8] * dz;

              const double rx = prx - sc.o_s[0];
              const double ry = pry - sc.o_s[1];
              const double rz = prz - sc.o_s[2];
              const double* Rrc = sc.R_rc;
              const double qx = Rrc[0] * rx + Rrc[1] * ry + Rrc[2] * rz;
              const double qy = Rrc[3] * rx + Rrc[4] * ry + Rrc[5] * rz;
              const double qz = Rrc[6] * rx + Rrc[7] * ry + Rrc[8] * rz;

              double u_pred = 0.0, v_pred = 0.0;
              if (!ProjectGenericCamera(sc.model_type, sc.intrinsics, qx, qy,
                                        qz, &u_pred, &v_pred, nullptr)) {
                local_invalid++;
                continue;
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
        });
  }

  double total_cost = 0.0;
  int total_invalid = 0;
  for (double c : chunk_costs) total_cost += c;
  for (int inv : chunk_invalid) total_invalid += inv;
  if (invalid_obs_count != nullptr) {
    *invalid_obs_count = total_invalid;
  }

  // Unary priors on poses (supporting both rig member views and non-rig views).
  const Eigen::Vector3d g_w = opts.gravity_world_direction;
  const Eigen::Vector3d g_w_unit =
      (g_w.norm() > 1e-12) ? g_w.normalized() : Eigen::Vector3d(0, 0, -1);

  for (int i = 0; i < P.num_poses; ++i) {
    const PoseData& pose = poses[i];
    for (const PosePrior& pr : pose.priors) {
      double R_wc[9];
      MulRotRowMajor(pr.R_rc, pose.R, R_wc);

      if (opts.use_gravity_priors && pr.has_grav) {
        if (opts.gravity_prior_error_type ==
            GravityPriorErrorType::DIRECTION_CROSS) {
          const double gx = R_wc[0] * g_w_unit[0] + R_wc[1] * g_w_unit[1] +
                            R_wc[2] * g_w_unit[2];
          const double gy = R_wc[3] * g_w_unit[0] + R_wc[4] * g_w_unit[1] +
                            R_wc[5] * g_w_unit[2];
          const double gz = R_wc[6] * g_w_unit[0] + R_wc[7] * g_w_unit[1] +
                            R_wc[8] * g_w_unit[2];
          const double* gp = pr.g_prior;
          const double c0 = gp[1] * gz - gp[2] * gy;
          const double c1 = gp[2] * gx - gp[0] * gz;
          const double c2 = gp[0] * gy - gp[1] * gx;
          const double* si = pr.g_si;
          const double r0 = si[0] * c0 + si[3] * c1 + si[6] * c2;
          const double r1 = si[1] * c0 + si[4] * c1 + si[7] * c2;
          const double r2 = si[2] * c0 + si[5] * c1 + si[8] * c2;
          total_cost += 0.5 * (r0 * r0 + r1 * r1 + r2 * r2);
        } else {
          const double gx =
              R_wc[0] * g_w[0] + R_wc[1] * g_w[1] + R_wc[2] * g_w[2] -
              pr.g_prior[0];
          const double gy =
              R_wc[3] * g_w[0] + R_wc[4] * g_w[1] + R_wc[5] * g_w[2] -
              pr.g_prior[1];
          const double gz =
              R_wc[6] * g_w[0] + R_wc[7] * g_w[1] + R_wc[8] * g_w[2] -
              pr.g_prior[2];
          const double* si = pr.g_si;
          const double r0 = si[0] * gx + si[3] * gy + si[6] * gz;
          const double r1 = si[1] * gx + si[4] * gy + si[7] * gz;
          const double r2 = si[2] * gx + si[5] * gy + si[8] * gz;
          total_cost += 0.5 * (r0 * r0 + r1 * r1 + r2 * r2);
        }
      }

      if (opts.use_position_priors && pr.has_pos_prior) {
        // c_cam = c_rig + R_wr^T * o_s
        const double* Rwr = pose.R;
        const double cx_cam = pose.c[0] + Rwr[0] * pr.o_s[0] +
                              Rwr[3] * pr.o_s[1] + Rwr[6] * pr.o_s[2];
        const double cy_cam = pose.c[1] + Rwr[1] * pr.o_s[0] +
                              Rwr[4] * pr.o_s[1] + Rwr[7] * pr.o_s[2];
        const double cz_cam = pose.c[2] + Rwr[2] * pr.o_s[0] +
                              Rwr[5] * pr.o_s[1] + Rwr[8] * pr.o_s[2];
        const double d0 = pr.pos_prior[0] - cx_cam;
        const double d1 = pr.pos_prior[1] - cy_cam;
        const double d2 = pr.pos_prior[2] - cz_cam;
        const double* si = pr.pos_si;
        const double r0 = si[0] * d0 + si[3] * d1 + si[6] * d2;
        const double r1 = si[1] * d0 + si[4] * d1 + si[7] * d2;
        const double r2 = si[2] * d0 + si[5] * d1 + si[8] * d2;
        total_cost += 0.5 * (r0 * r0 + r1 * r1 + r2 * r2);
      }

      if (opts.use_orientation_priors && pr.has_ori_prior) {
        Eigen::Matrix3d Rm;
        Rm << R_wc[0], R_wc[1], R_wc[2], R_wc[3], R_wc[4], R_wc[5], R_wc[6],
            R_wc[7], R_wc[8];
        const Sophus::SO3d err(Rm * pr.R_prior.transpose());
        const Eigen::Vector3d log_err = err.log();
        const Eigen::Map<const Eigen::Matrix3d> si(pr.ori_si);
        const Eigen::Vector3d r = si * log_err;
        total_cost += 0.5 * r.squaredNorm();
      }
    }
  }

  return total_cost;
}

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

template <typename Scalar>
struct SparseChunkAccum {
  AlignedBuffer<Scalar> diag;
  std::vector<double> g_cam;
  AlignedBuffer<Scalar> off_pool;
  std::vector<uint64_t> off_keys;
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
  AlignedBuffer<Scalar> bcc_diag;
  AlignedBuffer<Scalar> s_diag;
  std::vector<double> g_cam;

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
    const FastRigProblem& P,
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
    std::vector<CachedRigObsJ>& obs_j) {
  acc.Reset();
  auto get_g = [&](const int c) -> double* { return acc.GetG(c); };

  std::vector<int> poses_t;
  AlignedBuffer<SchurScalar> Et_buf;
  AlignedBuffer<SchurScalar> W_buf;
  size_t cap_m = 32;
  poses_t.reserve(cap_m);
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
      poses_t.reserve(cap_m);
      Et_buf.Resize(cap_m * 24);
      W_buf.Resize(cap_m * 24);
    }
    const double X = P.pt_x[t], Y = P.pt_y[t], Z = P.pt_z[t];

    double Hpp[6] = {0, 0, 0, 0, 0, 0};
    double gp[3] = {0, 0, 0};
    poses_t.clear();
    int nf = 0;
    int prev_pose = -1;

    for (int o = oa; o < ob; ++o) {
      const int pid = P.obs_pose[o];
      const PoseData& pose = P.poses[pid];
      const SensorCam& sc = P.sensor_cams[P.obs_scam[o]];
      const double* Rwr = pose.R;
      const double* Rrc = sc.R_rc;

      const double dx = X - pose.c[0];
      const double dy = Y - pose.c[1];
      const double dz = Z - pose.c[2];
      const double prx = Rwr[0] * dx + Rwr[1] * dy + Rwr[2] * dz;
      const double pry = Rwr[3] * dx + Rwr[4] * dy + Rwr[5] * dz;
      const double prz = Rwr[6] * dx + Rwr[7] * dy + Rwr[8] * dz;

      const double rx = prx - sc.o_s[0];
      const double ry = pry - sc.o_s[1];
      const double rz = prz - sc.o_s[2];
      const double qx = Rrc[0] * rx + Rrc[1] * ry + Rrc[2] * rz;
      const double qy = Rrc[3] * rx + Rrc[4] * ry + Rrc[5] * rz;
      const double qz = Rrc[6] * rx + Rrc[7] * ry + Rrc[8] * rz;

      double u_pred = 0.0, v_pred = 0.0;
      double Jq[6];
      if (!ProjectGenericCamera(sc.model_type, sc.intrinsics, qx, qy, qz,
                                &u_pred, &v_pred, Jq)) {
        obs_j[o] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
        continue;
      }

      const double ex = u_pred - P.obs_u[o];
      const double ey = v_pred - P.obs_v[o];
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
      r0 *= w_sqrt;
      r1 *= w_sqrt;
      j00 *= w_sqrt; j01 *= w_sqrt; j02 *= w_sqrt;
      j10 *= w_sqrt; j11 *= w_sqrt; j12 *= w_sqrt;

      // Effective Jacobian w.r.t. p_rig = R_wr * (X - c_rig):
      // M_rot = J_q_w * R_rc  (2x3)
      const double m00 = j00 * Rrc[0] + j01 * Rrc[3] + j02 * Rrc[6];
      const double m01 = j00 * Rrc[1] + j01 * Rrc[4] + j02 * Rrc[7];
      const double m02 = j00 * Rrc[2] + j01 * Rrc[5] + j02 * Rrc[8];
      const double m10 = j10 * Rrc[0] + j11 * Rrc[3] + j12 * Rrc[6];
      const double m11 = j10 * Rrc[1] + j11 * Rrc[4] + j12 * Rrc[7];
      const double m12 = j10 * Rrc[2] + j11 * Rrc[5] + j12 * Rrc[8];

      // d r / d X = M_rot * R_wr
      const double jp00 = m00 * Rwr[0] + m01 * Rwr[3] + m02 * Rwr[6];
      const double jp01 = m00 * Rwr[1] + m01 * Rwr[4] + m02 * Rwr[7];
      const double jp02 = m00 * Rwr[2] + m01 * Rwr[5] + m02 * Rwr[8];
      const double jp10 = m10 * Rwr[0] + m11 * Rwr[3] + m12 * Rwr[6];
      const double jp11 = m10 * Rwr[1] + m11 * Rwr[4] + m12 * Rwr[7];
      const double jp12 = m10 * Rwr[2] + m11 * Rwr[5] + m12 * Rwr[8];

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
      double md0 = 0.0, md1 = 0.0, md2 = 0.0;
      if (use_depth && P.obs_depth[o] != 0.0) {
        const double rd = P.obs_depth_sqrt_info[o] * (qz - P.obs_depth[o]);
        const double lw =
            EvaluateLoss(loss_type, depth_loss_w, rd * rd).sqrt_weight;
        d_w = P.obs_depth_sqrt_info[o] * lw;
        rd_w = rd * lw;
        // d(rd_w)/d(p_rig) = d_w * (R_rc row 2)
        md0 = d_w * Rrc[6];
        md1 = d_w * Rrc[7];
        md2 = d_w * Rrc[8];
        const double jdp0 = md0 * Rwr[0] + md1 * Rwr[3] + md2 * Rwr[6];
        const double jdp1 = md0 * Rwr[1] + md1 * Rwr[4] + md2 * Rwr[7];
        const double jdp2 = md0 * Rwr[2] + md1 * Rwr[5] + md2 * Rwr[8];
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

      obs_j[o] = {static_cast<float>(m00), static_cast<float>(m01),
                  static_cast<float>(m02), static_cast<float>(m10),
                  static_cast<float>(m11), static_cast<float>(m12),
                  static_cast<float>(prx), static_cast<float>(pry),
                  static_cast<float>(prz), static_cast<float>(md0),
                  static_cast<float>(md1), static_cast<float>(md2)};

      if (pid < N) {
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
          // M_rot * (-[p_rig]_x)
          jc0[3] = static_cast<SchurScalar>(-m01 * prz + m02 * pry);
          jc0[4] = static_cast<SchurScalar>(m00 * prz - m02 * prx);
          jc0[5] = static_cast<SchurScalar>(-m00 * pry + m01 * prx);
          jc1[3] = static_cast<SchurScalar>(-m11 * prz + m12 * pry);
          jc1[4] = static_cast<SchurScalar>(m10 * prz - m12 * prx);
          jc1[5] = static_cast<SchurScalar>(-m10 * pry + m11 * prx);
        } else {
          jc0[3] = jc0[4] = jc0[5] = SchurScalar(0);
          jc1[3] = jc1[4] = jc1[5] = SchurScalar(0);
        }
        jc0[6] = jc0[7] = SchurScalar(0);
        jc1[6] = jc1[7] = SchurScalar(0);

        SchurScalar* Bcc = acc.GetBccDiag(pid);
#if THEIA_FAST_RIG_BA_ARM64_NEON
        if constexpr (std::is_same_v<SchurScalar, float>) {
          AddOuter2x6_Fp32_Neon(Bcc, jc0, jc1);
        } else {
          AddOuter2x6_Fp64_Neon(Bcc, jc0, jc1);
        }
#else
        AddOuter2x6_Scalar(Bcc, jc0, jc1);
#endif
        double* gc = get_g(pid);
        for (int a = 0; a < 6; ++a) {
          gc[a] -= static_cast<double>(jc0[a]) * r0 +
                   static_cast<double>(jc1[a]) * r1;
        }

        // Accumulate into unique per-(track, pose) Et block so multi-sensor
        // observations of the same track from the same RigCapture sum cleanly
        // into one E_{t, pose} without duplicate pose entries!
        SchurScalar* Et = nullptr;
        if (pid == prev_pose) {
          Et = Et_buf.ptr + 24 * (nf - 1);
        } else {
          prev_pose = pid;
          Et = Et_buf.ptr + 24 * nf;
          std::memset(Et, 0, sizeof(SchurScalar) * 24);
          poses_t.push_back(pid);
          nf++;
        }
        for (int a = 0; a < 6; ++a) {
          Et[0 + a] += static_cast<SchurScalar>(
              jp00 * static_cast<double>(jc0[a]) +
              jp10 * static_cast<double>(jc1[a]));
          Et[8 + a] += static_cast<SchurScalar>(
              jp01 * static_cast<double>(jc0[a]) +
              jp11 * static_cast<double>(jc1[a]));
          Et[16 + a] += static_cast<SchurScalar>(
              jp02 * static_cast<double>(jc0[a]) +
              jp12 * static_cast<double>(jc1[a]));
        }

        if (d_w != 0.0) {
          const double jdp[3] = {
              md0 * Rwr[0] + md1 * Rwr[3] + md2 * Rwr[6],
              md0 * Rwr[1] + md1 * Rwr[4] + md2 * Rwr[7],
              md0 * Rwr[2] + md1 * Rwr[5] + md2 * Rwr[8]};
          double jdc[6] = {0, 0, 0, 0, 0, 0};
          if (!fix_pos) {
            jdc[0] = -jdp[0];
            jdc[1] = -jdp[1];
            jdc[2] = -jdp[2];
          }
          if (!fix_ori) {
            jdc[3] = -md1 * prz + md2 * pry;
            jdc[4] = md0 * prz - md2 * prx;
            jdc[5] = -md0 * pry + md1 * prx;
          }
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
      }
    }

    double Hinv[6];
    if (!FinishPointBlock(P, t, loss_type, pt_loss_w, lambda, Hpp, gp,
                          Hpp_inv_all, gp_all, pt_diag, Hinv)) {
      continue;
    }

    for (int a = 0; a < nf; ++a) {
      const SchurScalar* Eta = Et_buf.ptr + 24 * a;
      SchurScalar* Wa = W_buf.ptr + 24 * a;
      double* gc = get_g(poses_t[a]);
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
      const auto column = acc.GetColumn(poses_t[b]);
      const SchurScalar* Etb = Et_buf.ptr + 24 * b;
      for (int a = Accessor::kDiagOnly ? b : 0; a <= b; ++a) {
        SchurScalar* Sab = column.Block(poses_t[a]);
        const SchurScalar* Wa = W_buf.ptr + 24 * a;
#if THEIA_FAST_RIG_BA_ARM64_NEON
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

// Matrix-free parallel Block-6x6 Schur-Jacobi PCG solver.
template <typename SchurScalar>
bool SolveIterativeSchurPcg(
    const FastRigProblem& P,
    const int N,
    const int T,
    const int num_threads,
    const bool fix_pos,
    const bool fix_ori,
    const AlignedBuffer<SchurScalar>& bcc_diag,
    const AlignedBuffer<SchurScalar>& s_diag,
    const std::vector<double>& Hpp_inv_all,
    const std::vector<CachedRigObsJ>& obs_j,
    const std::vector<double>& rhs,
    const int max_cg_iters,
    const double eta,
    std::vector<double>& x) {
  if (N == 0) return true;
  const int dim = 6 * N;
  std::fill(x.begin(), x.end(), 0.0);

  std::vector<Eigen::Matrix<double, 6, 6>> M_inv(N);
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

  auto apply_precond = [&](const std::vector<double>& r,
                           std::vector<double>& z) {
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
                const int pid = P.obs_pose[o];
                if (pid >= N) continue;
                const double* Rwr = P.poses[pid].R;
                const double* vc = v.data() + 6 * pid;
                const CachedRigObsJ& J = obs_j[o];
                const double dpx =
                    (fix_pos ? 0.0
                             : -(Rwr[0] * vc[0] + Rwr[1] * vc[1] +
                                 Rwr[2] * vc[2])) +
                    (fix_ori ? 0.0 : (vc[4] * J.pz - vc[5] * J.py));
                const double dpy =
                    (fix_pos ? 0.0
                             : -(Rwr[3] * vc[0] + Rwr[4] * vc[1] +
                                 Rwr[5] * vc[2])) +
                    (fix_ori ? 0.0 : (vc[5] * J.px - vc[3] * J.pz));
                const double dpz =
                    (fix_pos ? 0.0
                             : -(Rwr[6] * vc[0] + Rwr[7] * vc[1] +
                                 Rwr[8] * vc[2])) +
                    (fix_ori ? 0.0 : (vc[3] * J.py - vc[4] * J.px));
                const double dr0 = J.m00 * dpx + J.m01 * dpy + J.m02 * dpz;
                const double dr1 = J.m10 * dpx + J.m11 * dpy + J.m12 * dpz;
                double v0 = J.m00 * dr0 + J.m10 * dr1;
                double v1 = J.m01 * dr0 + J.m11 * dr1;
                double v2 = J.m02 * dr0 + J.m12 * dr1;
                const double drd =
                    J.md0 * dpx + J.md1 * dpy + J.md2 * dpz;
                v0 += J.md0 * drd;
                v1 += J.md1 * drd;
                v2 += J.md2 * drd;
                u0 += Rwr[0] * v0 + Rwr[3] * v1 + Rwr[6] * v2;
                u1 += Rwr[1] * v0 + Rwr[4] * v1 + Rwr[7] * v2;
                u2 += Rwr[2] * v0 + Rwr[5] * v1 + Rwr[8] * v2;
              }
              const double w0 = Hinv[0] * u0 + Hinv[1] * u1 + Hinv[2] * u2;
              const double w1 = Hinv[1] * u0 + Hinv[3] * u1 + Hinv[4] * u2;
              const double w2 = Hinv[2] * u0 + Hinv[4] * u1 + Hinv[5] * u2;
              for (int o = oa; o < ob; ++o) {
                const int pid = P.obs_pose[o];
                if (pid >= N) continue;
                const double* Rwr = P.poses[pid].R;
                const CachedRigObsJ& J = obs_j[o];
                const double dpw_x = Rwr[0] * w0 + Rwr[1] * w1 + Rwr[2] * w2;
                const double dpw_y = Rwr[3] * w0 + Rwr[4] * w1 + Rwr[5] * w2;
                const double dpw_z = Rwr[6] * w0 + Rwr[7] * w1 + Rwr[8] * w2;
                const double dr0 =
                    J.m00 * dpw_x + J.m01 * dpw_y + J.m02 * dpw_z;
                const double dr1 =
                    J.m10 * dpw_x + J.m11 * dpw_y + J.m12 * dpw_z;
                double q0 = J.m00 * dr0 + J.m10 * dr1;
                double q1 = J.m01 * dr0 + J.m11 * dr1;
                double q2 = J.m02 * dr0 + J.m12 * dr1;
                const double drd =
                    J.md0 * dpw_x + J.md1 * dpw_y + J.md2 * dpw_z;
                q0 += J.md0 * drd;
                q1 += J.md1 * drd;
                q2 += J.md2 * drd;
                double* yc = ly.data() + 6 * pid;
                if (!fix_pos) {
                  yc[0] += -(Rwr[0] * q0 + Rwr[3] * q1 + Rwr[6] * q2);
                  yc[1] += -(Rwr[1] * q0 + Rwr[4] * q1 + Rwr[7] * q2);
                  yc[2] += -(Rwr[2] * q0 + Rwr[5] * q1 + Rwr[8] * q2);
                }
                if (!fix_ori) {
                  yc[3] += -q1 * J.pz + q2 * J.py;
                  yc[4] += q0 * J.pz - q2 * J.px;
                  yc[5] += -q0 * J.py + q1 * J.px;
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
    FastRigProblem& P,
    const BundleAdjustmentOptions& opts,
    const std::vector<int>& col_top,
    FastLinearSolverMode solver_mode,
    const std::vector<std::pair<int, int>>& sparse_edges,
    const double setup_time_s,
    BundleAdjustmentSummary* summary) {
  Timer solve_timer;
  const int N = P.num_poses;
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
  std::vector<CachedRigObsJ> obs_j(P.num_obs);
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

  if (solver_mode == FastLinearSolverMode::kSkyline) {
    for (int ch = 0; ch <= num_chunks; ++ch) {
      c_beg[ch] = static_cast<int>(static_cast<long long>(N) * ch / num_chunks);
    }
    for (int ch = 0; ch < num_chunks; ++ch) {
      const int target_c = c_beg[ch];
      int lo = 0, hi = T;
      while (lo < hi) {
        const int mid = (lo + hi) >> 1;
        const int oa = P.track_obs_off[mid];
        const int mc = (oa < P.track_obs_off[mid + 1]) ? P.obs_pose[oa] : N;
        if (mc < target_c) {
          lo = mid + 1;
        } else {
          hi = mid;
        }
      }
      t_beg[ch] = lo;
    }
    t_beg[num_chunks] = T;

    halos.resize(num_chunks);
    for (int ch = 0; ch < num_chunks; ++ch) {
      const int cs = c_beg[ch + 1];
      int max_c = cs - 1;
      for (int t = t_beg[ch]; t < t_beg[ch + 1]; ++t) {
        for (int o = P.track_obs_off[t]; o < P.track_obs_off[t + 1]; ++o) {
          const int c = P.obs_pose[o];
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
    for (int ch = 0; ch <= num_chunks; ++ch) {
      t_beg[ch] = static_cast<int>(static_cast<long long>(T) * ch / num_chunks);
    }
    sparse_chunks.resize(num_chunks);
    for (int ch = 0; ch < num_chunks; ++ch) {
      sparse_chunks[ch].Init(N);
    }
  } else {
    for (int ch = 0; ch <= num_chunks; ++ch) {
      t_beg[ch] = static_cast<int>(static_cast<long long>(T) * ch / num_chunks);
    }
    diag_chunks.resize(num_chunks);
    for (int ch = 0; ch < num_chunks; ++ch) {
      diag_chunks[ch].Init(N);
    }
  }

  auto get_diag_block = [&](int i) -> SchurScalar* {
    return (solver_mode == FastLinearSolverMode::kSkyline)
               ? S.Block(i, i)
               : (sparse_diag.ptr + static_cast<size_t>(i) * 48);
  };

  std::vector<PoseData> trial_poses(N);
  std::vector<double> trial_px(T), trial_py(T), trial_pz(T);

  BatchCameras* batch = nullptr;  // nullptr: scalar loops
#ifdef THEIA_SIMD_MATH
  BatchCameras batch_cameras;
  if (use_kernels) {
    batch_cameras.Init(P.sensor_cams);
    batch = &batch_cameras;
  }
#endif

  int cur_invalid = 0;
  double cur_cost = EvaluateCost(P, opts, P.poses, P.pt_x, P.pt_y, P.pt_z,
                                 batch, num_threads, &cur_invalid);
  summary->initial_cost = cur_cost;

  double lambda = 1e-4;
  double nu = 2.0;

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
    }
    std::fill(g_cam.begin(), g_cam.end(), 0.0);

    // ------------------------------------------------------------------
    // 1. Unary priors on poses (rig member views & non-rig views)
    // ------------------------------------------------------------------
    for (int i = 0; i < N; ++i) {
      const PoseData& pose = P.poses[i];
      if (pose.priors.empty()) continue;
      SchurScalar* Sii = get_diag_block(i);
      double* gi = g_cam.data() + 6 * i;

      for (const PosePrior& pr : pose.priors) {
        double R_wc[9];
        MulRotRowMajor(pr.R_rc, pose.R, R_wc);

        if (opts.use_gravity_priors && pr.has_grav && !fix_ori) {
          const double* si = pr.g_si;
          double r[3];
          double Jg_cam[9];
          if (opts.gravity_prior_error_type ==
              GravityPriorErrorType::DIRECTION_CROSS) {
            const double gx = R_wc[0] * g_w_unit[0] + R_wc[1] * g_w_unit[1] +
                              R_wc[2] * g_w_unit[2];
            const double gy = R_wc[3] * g_w_unit[0] + R_wc[4] * g_w_unit[1] +
                              R_wc[5] * g_w_unit[2];
            const double gz = R_wc[6] * g_w_unit[0] + R_wc[7] * g_w_unit[1] +
                              R_wc[8] * g_w_unit[2];
            const double* gp = pr.g_prior;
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
                Jg_cam[3 * row + col] = si[row + 0] * M[0 + col] +
                                        si[row + 3] * M[3 + col] +
                                        si[row + 6] * M[6 + col];
              }
            }
          } else {
            const double gx =
                R_wc[0] * g_w[0] + R_wc[1] * g_w[1] + R_wc[2] * g_w[2];
            const double gy =
                R_wc[3] * g_w[0] + R_wc[4] * g_w[1] + R_wc[5] * g_w[2];
            const double gz =
                R_wc[6] * g_w[0] + R_wc[7] * g_w[1] + R_wc[8] * g_w[2];
            const double e0 = gx - pr.g_prior[0];
            const double e1 = gy - pr.g_prior[1];
            const double e2 = gz - pr.g_prior[2];
            r[0] = si[0] * e0 + si[3] * e1 + si[6] * e2;
            r[1] = si[1] * e0 + si[4] * e1 + si[7] * e2;
            r[2] = si[2] * e0 + si[5] * e1 + si[8] * e2;
            const double M[9] = {0.0, gz, -gy, -gz, 0.0, gx, gy, -gx, 0.0};
            for (int row = 0; row < 3; ++row) {
              for (int col = 0; col < 3; ++col) {
                Jg_cam[3 * row + col] = si[row + 0] * M[0 + col] +
                                        si[row + 3] * M[3 + col] +
                                        si[row + 6] * M[6 + col];
              }
            }
          }
          // Chain through dth_cam = R_rc * dth_rig: Jg_rig = Jg_cam * R_rc
          double Jg_rig[9];
          MulRotRowMajor(Jg_cam, pr.R_rc, Jg_rig);
          for (int a = 0; a < 3; ++a) {
            gi[3 + a] -= Jg_rig[0 + a] * r[0] + Jg_rig[3 + a] * r[1] +
                         Jg_rig[6 + a] * r[2];
            for (int b = 0; b < 3; ++b) {
              const double v = Jg_rig[0 + a] * Jg_rig[0 + b] +
                               Jg_rig[3 + a] * Jg_rig[3 + b] +
                               Jg_rig[6 + a] * Jg_rig[6 + b];
              Sii[8 * (3 + a) + (3 + b)] += static_cast<SchurScalar>(v);
            }
          }
        }

        if (opts.use_position_priors && pr.has_pos_prior &&
            (!fix_pos || !fix_ori)) {
          // c_cam = c_rig + R_wr^T * o_s
          // dc_cam = dc_rig + R_wr^T * [o_s]_x * dth_rig
          const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>
              Rwr(pose.R);
          const Eigen::Vector3d o_s(pr.o_s[0], pr.o_s[1], pr.o_s[2]);
          const Eigen::Vector3d c_rig(pose.c[0], pose.c[1], pose.c[2]);
          const Eigen::Vector3d c_cam = c_rig + Rwr.transpose() * o_s;
          const Eigen::Vector3d d(pr.pos_prior[0] - c_cam[0],
                                  pr.pos_prior[1] - c_cam[1],
                                  pr.pos_prior[2] - c_cam[2]);
          const Eigen::Map<const Eigen::Matrix3d> si(pr.pos_si);
          const Eigen::Vector3d r = si * d;

          Eigen::Matrix<double, 3, 6> Jp = Eigen::Matrix<double, 3, 6>::Zero();
          if (!fix_pos) {
            Jp.block<3, 3>(0, 0) = -si;
          }
          if (!fix_ori && o_s.squaredNorm() > 0.0) {
            Jp.block<3, 3>(0, 3) =
                -(si * Rwr.transpose() * analytic::Skew(o_s));
          }
          const Eigen::Matrix<double, 6, 1> g_p = -(Jp.transpose() * r);
          const Eigen::Matrix<double, 6, 6> H_p = Jp.transpose() * Jp;
          for (int a = 0; a < 6; ++a) {
            gi[a] += g_p[a];
            for (int b = 0; b < 6; ++b) {
              Sii[8 * a + b] += static_cast<SchurScalar>(H_p(a, b));
            }
          }
        }

        if (opts.use_orientation_priors && pr.has_ori_prior && !fix_ori) {
          Eigen::Matrix3d Rm;
          Rm << R_wc[0], R_wc[1], R_wc[2], R_wc[3], R_wc[4], R_wc[5], R_wc[6],
              R_wc[7], R_wc[8];
          const Eigen::Vector3d phi =
              Sophus::SO3d(Rm * pr.R_prior.transpose()).log();
          const Eigen::Map<const Eigen::Matrix3d> si(pr.ori_si);
          const Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>
              Rrc(pr.R_rc);
          const Eigen::Vector3d r = si * phi;
          // dth_cam = R_rc * dth_rig
          const Eigen::Matrix3d J = si * InvLeftJacobianSO3(phi) * Rrc;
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
    }

    // ------------------------------------------------------------------
    // 2. Parallel Fused Projection + Analytic Jacobian + Schur Elimination
    // ------------------------------------------------------------------
#ifdef THEIA_SIMD_MATH
    // A rejected step leaves the trial poses behind.
    if (batch != nullptr) batch->Update(P.poses);
#endif
    if (T > 0) {
      if (solver_mode == FastLinearSolverMode::kSkyline) {
        ParallelFor(
            num_chunks, num_chunks, 1,
            [&](const int ch_begin, const int ch_end, const int) {
              for (int ch = ch_begin; ch < ch_end; ++ch) {
                SkylineAccessor<SchurScalar> acc{S, halos[ch], g_cam,
                                                 c_beg[ch + 1]};
#ifdef THEIA_SIMD_MATH
                if (batch != nullptr) {
                  AccumulateSchurChunk_Avx2<SchurScalar>(
                      P, *batch, N, t_beg[ch], t_beg[ch + 1], loss_type, loss_w,
                      depth_loss_w, pt_loss_w, fix_pos, fix_ori, lambda, acc,
                      Hpp_inv_all, gp_all, pt_diag, obs_j);
                  continue;
                }
#endif
                AccumulateSchurChunkImpl<SchurScalar>(
                    P, N, t_beg[ch], t_beg[ch + 1], loss_type, loss_w,
                    depth_loss_w, pt_loss_w, fix_pos, fix_ori, lambda, acc,
                    Hpp_inv_all, gp_all, pt_diag, obs_j);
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
#ifdef THEIA_SIMD_MATH
                if (batch != nullptr) {
                  AccumulateSchurChunk_Avx2<SchurScalar>(
                      P, *batch, N, t_beg[ch], t_beg[ch + 1], loss_type, loss_w,
                      depth_loss_w, pt_loss_w, fix_pos, fix_ori, lambda, acc,
                      Hpp_inv_all, gp_all, pt_diag, obs_j);
                  continue;
                }
#endif
                AccumulateSchurChunkImpl<SchurScalar>(
                    P, N, t_beg[ch], t_beg[ch + 1], loss_type, loss_w,
                    depth_loss_w, pt_loss_w, fix_pos, fix_ori, lambda, acc,
                    Hpp_inv_all, gp_all, pt_diag, obs_j);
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
#ifdef THEIA_SIMD_MATH
                if (batch != nullptr) {
                  AccumulateSchurChunk_Avx2<SchurScalar>(
                      P, *batch, N, t_beg[ch], t_beg[ch + 1], loss_type, loss_w,
                      depth_loss_w, pt_loss_w, fix_pos, fix_ori, lambda, acc,
                      Hpp_inv_all, gp_all, pt_diag, obs_j);
                  continue;
                }
#endif
                AccumulateSchurChunkImpl<SchurScalar>(
                    P, N, t_beg[ch], t_beg[ch + 1], loss_type, loss_w,
                    depth_loss_w, pt_loss_w, fix_pos, fix_ori, lambda, acc,
                    Hpp_inv_all, gp_all, pt_diag, obs_j);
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
    // 3. LM diagonal damping & fixed DOF identity rows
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
    // 4. Linear Solve (Skyline, BlockSparse-AMD, or Matrix-Free Schur PCG)
    // ------------------------------------------------------------------
    bool spd = true;
    if (N > 0) {
      if (solver_mode == FastLinearSolverMode::kSkyline) {
        spd = FactorizeSkyline(S);
        if (spd) {
          SolveSkyline(S, g_cam.data(), dx_cam.data());
        }
      } else if (solver_mode == FastLinearSolverMode::kBlockSparse) {
        spd = bsc.Factorize();
        if (spd) {
          bsc.Solve(g_cam.data(), dx_cam.data());
        }
      } else {
        spd = SolveIterativeSchurPcg(P, N, T, num_threads, fix_pos, fix_ori,
                                     sparse_diag, pcg_s_diag, Hpp_inv_all,
                                     obs_j, g_cam, 100, 1e-1, dx_cam);
      }
    }
    if (!spd) {
      lambda = std::min(1e10, lambda * nu);
      nu *= 2.0;
      if (lambda >= 1e10 && nu > 1e4) break;
      continue;
    }

    // ------------------------------------------------------------------
    // 5. Back-substitution + trial state + predicted reduction
    // ------------------------------------------------------------------
    double pred_red_cam = 0.0;
    for (int i = 0; i < N; ++i) {
      trial_poses[i] = P.poses[i];
      const double* dx = dx_cam.data() + 6 * i;
      for (int d = 0; d < 6; ++d) {
        pred_red_cam +=
            0.5 * dx[d] *
            (lambda * cam_diag[6 * i + d] * dx[d] + g_cam[6 * i + d]);
      }
      if (!fix_pos) {
        trial_poses[i].c[0] += dx[0];
        trial_poses[i].c[1] += dx[1];
        trial_poses[i].c[2] += dx[2];
      }
      if (!fix_ori) {
        LeftExpMulRot(dx + 3, P.poses[i].R, trial_poses[i].R);
      }
    }

    const int bsub_chunks = NumParallelChunks(num_threads, T, 512);
    std::vector<double> pred_pt_chunks(std::max(1, bsub_chunks), 0.0);
    if (T > 0) {
      ParallelFor(
          num_threads, T, 512,
          [&](const int begin, const int end, const int chunk) {
            double local_pred = 0.0;
            // Per observation products of the block of tracks up to
            // block_end, for the AVX2 path.
            std::vector<double> block_u;
            int block_o0 = 0;
            [[maybe_unused]] int block_end = begin;  // AVX2 only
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
              } else {
                for (int o = oa; o < ob; ++o) {
                  const int pid = P.obs_pose[o];
                  if (pid >= N) continue;
                  const double* Rwr = P.poses[pid].R;
                  const double* dxc = dx_cam.data() + 6 * pid;
                  const CachedRigObsJ& J = obs_j[o];
                  const double dpx =
                      -(Rwr[0] * dxc[0] + Rwr[1] * dxc[1] + Rwr[2] * dxc[2]) +
                      (dxc[4] * J.pz - dxc[5] * J.py);
                  const double dpy =
                      -(Rwr[3] * dxc[0] + Rwr[4] * dxc[1] + Rwr[5] * dxc[2]) +
                      (dxc[5] * J.px - dxc[3] * J.pz);
                  const double dpz =
                      -(Rwr[6] * dxc[0] + Rwr[7] * dxc[1] + Rwr[8] * dxc[2]) +
                      (dxc[3] * J.py - dxc[4] * J.px);
                  const double dr0 = J.m00 * dpx + J.m01 * dpy + J.m02 * dpz;
                  const double dr1 = J.m10 * dpx + J.m11 * dpy + J.m12 * dpz;
                  double v0 = J.m00 * dr0 + J.m10 * dr1;
                  double v1 = J.m01 * dr0 + J.m11 * dr1;
                  double v2 = J.m02 * dr0 + J.m12 * dr1;
                  const double drd = J.md0 * dpx + J.md1 * dpy + J.md2 * dpz;
                  v0 += J.md0 * drd;
                  v1 += J.md1 * drd;
                  v2 += J.md2 * drd;
                  rhs[0] -= Rwr[0] * v0 + Rwr[3] * v1 + Rwr[6] * v2;
                  rhs[1] -= Rwr[1] * v0 + Rwr[4] * v1 + Rwr[7] * v2;
                  rhs[2] -= Rwr[2] * v0 + Rwr[5] * v1 + Rwr[8] * v2;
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
          });
    }
    double pred_red_pt = 0.0;
    for (double v : pred_pt_chunks) pred_red_pt += v;

    // ------------------------------------------------------------------
    // 6. Trial cost evaluation & Nielsen LM trust-region update
    // ------------------------------------------------------------------
    int trial_invalid = 0;
    const double trial_cost = EvaluateCost(
        P, opts, trial_poses, trial_px, trial_py, trial_pz, batch, num_threads,
        &trial_invalid);
    const double pred_red = std::max(pred_red_cam + pred_red_pt, 1e-12);
    const double rho = (cur_cost - trial_cost) / pred_red;

    if (trial_invalid <= cur_invalid && std::isfinite(trial_cost) &&
        trial_cost < cur_cost) {
      const double rel_dec = (cur_cost - trial_cost) / std::max(cur_cost, 1e-12);
      P.poses.swap(trial_poses);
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
      if (lambda >= 1e10 && nu > 1e4) break;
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
      << "FastRigBundleAdjuster (" << mode_name << ", "
      << (std::is_same_v<SchurScalar, float> ? "fp32-mixed" : "fp64")
      << (use_kernels ? kKernelName : ", scalar") << ", " << num_threads
      << " thr): poses=" << N << " tracks=" << T << " obs=" << P.num_obs
      << " setup=" << setup_time_s << "s solve=" << summary->solve_time_in_seconds
      << "s cost=" << summary->initial_cost << " -> " << summary->final_cost;
}

}  // namespace

bool TryFastRigBundleAdjust(const BundleAdjustmentOptions& options,
                            Reconstruction* reconstruction,
                            BundleAdjustmentSummary* summary) {
  CHECK_NOTNULL(reconstruction);
  CHECK_NOTNULL(summary);

  // Fast-path eligibility checks.
  if (options.intrinsics_to_optimize != OptimizeIntrinsicsType::NONE ||
      options.use_inverse_depth_parametrization ||
      options.orthographic_camera) {
    return false;
  }

  Timer setup_timer;

  struct ViewMapping {
    int pose_idx = -1;
    int scam_idx = -1;
  };
  std::unordered_map<ViewId, ViewMapping> view_map;
  std::vector<PoseData> raw_poses;
  std::vector<SensorCam> sensor_cams;

  auto fill_view_prior = [&](const View* v,
                             const Eigen::Matrix3d& R_rc_mat,
                             const Eigen::Vector3d& o_s_vec,
                             PoseData* pd) {
    const bool need_grav = options.use_gravity_priors && v->HasGravityPrior();
    const bool need_pos = options.use_position_priors && v->HasPositionPrior();
    const bool need_ori =
        options.use_orientation_priors && v->HasOrientationPrior();
    if (!need_grav && !need_pos && !need_ori) return;

    PosePrior pr;
    pr.R_rc[0] = R_rc_mat(0, 0); pr.R_rc[1] = R_rc_mat(0, 1);
    pr.R_rc[2] = R_rc_mat(0, 2);
    pr.R_rc[3] = R_rc_mat(1, 0); pr.R_rc[4] = R_rc_mat(1, 1);
    pr.R_rc[5] = R_rc_mat(1, 2);
    pr.R_rc[6] = R_rc_mat(2, 0); pr.R_rc[7] = R_rc_mat(2, 1);
    pr.R_rc[8] = R_rc_mat(2, 2);
    pr.o_s[0] = o_s_vec[0];
    pr.o_s[1] = o_s_vec[1];
    pr.o_s[2] = o_s_vec[2];

    if (need_grav) {
      pr.has_grav = true;
      Eigen::Vector3d gp = v->GetGravityPrior();
      if (options.gravity_prior_error_type ==
              GravityPriorErrorType::DIRECTION_CROSS &&
          gp.norm() > 1e-12) {
        gp.normalize();
      }
      pr.g_prior[0] = gp[0];
      pr.g_prior[1] = gp[1];
      pr.g_prior[2] = gp[2];
      const Eigen::Matrix3d gsi = v->GetGravityPriorSqrtInformation();
      std::memcpy(pr.g_si, gsi.data(), sizeof(double) * 9);
    }
    if (need_pos) {
      pr.has_pos_prior = true;
      const Eigen::Vector3d pp = v->GetPositionPrior();
      pr.pos_prior[0] = pp[0];
      pr.pos_prior[1] = pp[1];
      pr.pos_prior[2] = pp[2];
      const Eigen::Matrix3d psi = v->GetPositionPriorSqrtInformation();
      std::memcpy(pr.pos_si, psi.data(), sizeof(double) * 9);
    }
    if (need_ori) {
      pr.has_ori_prior = true;
      pr.R_prior = Sophus::SO3d::exp(v->GetOrientationPrior()).matrix();
      const Eigen::Matrix3d osi = v->GetOrientationPriorSqrtInformation();
      std::memcpy(pr.ori_si, osi.data(), sizeof(double) * 9);
    }
    pd->priors.push_back(pr);
    pd->has_residual = true;
  };

  // 1. Register estimated RigCaptures (matching BundleAdjuster::AddRigCapture).
  std::unordered_set<CaptureId> seen_captures;
  for (const CaptureId capture_id : reconstruction->CaptureIds()) {
    const RigCapture* capture = reconstruction->GetRigCapture(capture_id);
    if (capture == nullptr || !capture->IsEstimated() ||
        seen_captures.count(capture_id) != 0) {
      continue;
    }
    const CameraRig* rig = reconstruction->GetCameraRig(capture->GetRigId());
    if (rig == nullptr) continue;

    struct RigMember {
      ViewId view_id;
      const View* view;
      const RigSensor* sensor;
    };
    std::vector<RigMember> members;
    for (const auto& sensor_and_view : capture->ViewIds()) {
      const RigSensor* sensor = rig->GetSensor(sensor_and_view.first);
      const ViewId vid = sensor_and_view.second;
      const View* v = reconstruction->View(vid);
      if (sensor == nullptr || v == nullptr || !v->IsEstimated() ||
          view_map.count(vid) != 0) {
        continue;
      }
      if (v->Camera().GetCameraIntrinsicsModelType() ==
          CameraIntrinsicsModelType::ORTHOGRAPHIC) {
        return false;
      }
      members.push_back({vid, v, sensor});
    }
    if (members.empty()) continue;

    seen_captures.insert(capture_id);
    const int p_idx = static_cast<int>(raw_poses.size());
    PoseData pd;
    pd.is_capture = true;
    pd.capture_id = capture_id;
    pd.timestamp = capture->GetTimestamp();
    const Eigen::Vector3d pos = capture->GetPosition();
    pd.c[0] = pos[0];
    pd.c[1] = pos[1];
    pd.c[2] = pos[2];
    const Eigen::Matrix3d Rwr = capture->GetOrientationAsRotationMatrix();
    pd.R[0] = Rwr(0, 0); pd.R[1] = Rwr(0, 1); pd.R[2] = Rwr(0, 2);
    pd.R[3] = Rwr(1, 0); pd.R[4] = Rwr(1, 1); pd.R[5] = Rwr(1, 2);
    pd.R[6] = Rwr(2, 0); pd.R[7] = Rwr(2, 1); pd.R[8] = Rwr(2, 2);

    for (const RigMember& m : members) {
      const int sc_idx = static_cast<int>(sensor_cams.size());
      SensorCam sc;
      const Eigen::Matrix3d Rrc = m.sensor->GetOrientationAsRotationMatrix();
      sc.R_rc[0] = Rrc(0, 0); sc.R_rc[1] = Rrc(0, 1); sc.R_rc[2] = Rrc(0, 2);
      sc.R_rc[3] = Rrc(1, 0); sc.R_rc[4] = Rrc(1, 1); sc.R_rc[5] = Rrc(1, 2);
      sc.R_rc[6] = Rrc(2, 0); sc.R_rc[7] = Rrc(2, 1); sc.R_rc[8] = Rrc(2, 2);
      sc.o_s[0] = m.sensor->position[0];
      sc.o_s[1] = m.sensor->position[1];
      sc.o_s[2] = m.sensor->position[2];
      sc.model_type = m.view->Camera().GetCameraIntrinsicsModelType();
      sc.intrinsics = m.view->Camera().intrinsics();
      sensor_cams.push_back(sc);

      view_map[m.view_id] = {p_idx, sc_idx};
      fill_view_prior(m.view, Rrc, m.sensor->position, &pd);
    }
    raw_poses.push_back(std::move(pd));
  }

  // 2. Register remaining estimated non-rig Views.
  for (const ViewId vid : reconstruction->ViewIds()) {
    if (view_map.count(vid) != 0) continue;
    const View* v = reconstruction->View(vid);
    if (v == nullptr || !v->IsEstimated()) continue;
    if (v->Camera().GetCameraIntrinsicsModelType() ==
        CameraIntrinsicsModelType::ORTHOGRAPHIC) {
      return false;
    }

    const int p_idx = static_cast<int>(raw_poses.size());
    const int sc_idx = static_cast<int>(sensor_cams.size());

    const Camera& cam = v->Camera();
    SensorCam sc;
    sc.model_type = cam.GetCameraIntrinsicsModelType();
    sc.intrinsics = cam.intrinsics();
    sensor_cams.push_back(sc);

    PoseData pd;
    pd.is_capture = false;
    pd.view_id = vid;
    pd.timestamp = v->GetTimestamp();
    const Eigen::Vector3d pos = cam.GetPosition();
    pd.c[0] = pos[0];
    pd.c[1] = pos[1];
    pd.c[2] = pos[2];
    const Eigen::Matrix3d Rwc = cam.GetOrientationAsRotationMatrix();
    pd.R[0] = Rwc(0, 0); pd.R[1] = Rwc(0, 1); pd.R[2] = Rwc(0, 2);
    pd.R[3] = Rwc(1, 0); pd.R[4] = Rwc(1, 1); pd.R[5] = Rwc(1, 2);
    pd.R[6] = Rwc(2, 0); pd.R[7] = Rwc(2, 1); pd.R[8] = Rwc(2, 2);

    fill_view_prior(v, Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero(),
                    &pd);
    view_map[vid] = {p_idx, sc_idx};
    raw_poses.push_back(std::move(pd));
  }

  const int num_poses = static_cast<int>(raw_poses.size());

  // Sort poses chronologically (tie-breaking by is_capture and id) to preserve
  // sequential trajectory locality for narrow skyline bandwidth.
  std::vector<int> sort_new_to_old(num_poses);
  for (int i = 0; i < num_poses; ++i) sort_new_to_old[i] = i;
  std::sort(sort_new_to_old.begin(), sort_new_to_old.end(),
            [&](int a, int b) {
              const PoseData& pa = raw_poses[a];
              const PoseData& pb = raw_poses[b];
              if (pa.timestamp != pb.timestamp) {
                return pa.timestamp < pb.timestamp;
              }
              if (pa.is_capture != pb.is_capture) {
                return pa.is_capture && !pb.is_capture;
              }
              if (pa.is_capture) return pa.capture_id < pb.capture_id;
              return pa.view_id < pb.view_id;
            });
  std::vector<int> sort_old_to_new(num_poses);
  for (int ni = 0; ni < num_poses; ++ni) {
    sort_old_to_new[sort_new_to_old[ni]] = ni;
  }
  for (auto& kv : view_map) {
    kv.second.pose_idx = sort_old_to_new[kv.second.pose_idx];
  }
  std::vector<PoseData> ordered_poses(num_poses);
  for (int ni = 0; ni < num_poses; ++ni) {
    ordered_poses[ni] = std::move(raw_poses[sort_new_to_old[ni]]);
  }
  raw_poses = std::move(ordered_poses);

  // 3. Gather estimated tracks and raw observations.
  struct RawObs {
    int pose_idx;
    int scam_idx;
    int track_idx;
    double u, v;
    double si00, si01, si10, si11;
    double depth_prior;
    double depth_sqrt_info;
  };

  const auto& track_ids = reconstruction->TrackIds();
  std::vector<TrackId> active_var_tids;
  active_var_tids.reserve(track_ids.size());
  std::vector<Eigen::Vector3d> raw_pts;
  raw_pts.reserve(track_ids.size());
  std::vector<RawObs> raw_obs;
  raw_obs.reserve(track_ids.size() * 8);

  bool all_identity_cov = true;
  bool has_any_depth_prior = false;
  bool has_any_point_prior = false;
  const bool use_point_priors =
      options.use_point_priors && options.use_homogeneous_point_parametrization;

  for (const TrackId tid : track_ids) {
    const Track* tr = reconstruction->Track(tid);
    if (tr == nullptr || !tr->IsEstimated()) continue;
    const Eigen::Vector4d& hpt = tr->Point();
    if (!hpt.allFinite() || std::abs(hpt[3]) < 1e-12) {
      // Point at/near infinity: fall back to BundleAdjuster SphereManifold<4>.
      return false;
    }
    const Eigen::Vector3d pt3 = hpt.head<3>() / hpt[3];

    const int t_idx = static_cast<int>(active_var_tids.size());
    const size_t obs_start = raw_obs.size();
    for (const ViewId vid : tr->ViewIds()) {
      auto it = view_map.find(vid);
      if (it == view_map.end()) continue;
      const Feature* feat = reconstruction->View(vid)->GetFeature(tid);
      if (feat == nullptr) continue;
      double si00 = 1.0, si01 = 0.0, si10 = 0.0, si11 = 1.0;
      if (!IsIdentityCov2x2(feat->covariance_)) {
        const Eigen::Matrix2d si = feat->SqrtInformation();
        si00 = si(0, 0);
        si01 = si(0, 1);
        si10 = si(1, 0);
        si11 = si(1, 1);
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
      raw_poses[it->second.pose_idx].has_residual = true;
      raw_obs.push_back({it->second.pose_idx, it->second.scam_idx, t_idx,
                         feat->point_.x(), feat->point_.y(), si00, si01, si10,
                         si11, dp, dsi});
    }
    if (raw_obs.size() == obs_start) continue;
    active_var_tids.push_back(tid);
    raw_pts.push_back(pt3);
    if (use_point_priors && tr->HasPositionPrior()) {
      has_any_point_prior = true;
    } else if (options.use_point_priors && tr->HasPositionPrior()) {
      LOG_FIRST_N(WARNING, 1)
          << "Point priors (use_point_priors) require "
             "use_homogeneous_point_parametrization and are ignored.";
    }
  }

  // 4. Analyze skyline bandwidth on poses (and apply RCM if wide).
  const int num_tracks = static_cast<int>(active_var_tids.size());
  std::vector<int> perm(num_poses);
  for (int i = 0; i < num_poses; ++i) perm[i] = i;

  auto compute_skyline = [&](const std::vector<int>& old_to_new,
                             std::vector<int>* col_top_out) -> double {
    col_top_out->resize(num_poses);
    for (int j = 0; j < num_poses; ++j) (*col_top_out)[j] = j;
    std::vector<int> t_min(num_tracks, num_poses);
    for (const auto& o : raw_obs) {
      const int nc = old_to_new[o.pose_idx];
      if (nc < t_min[o.track_idx]) t_min[o.track_idx] = nc;
    }
    for (const auto& o : raw_obs) {
      const int nc = old_to_new[o.pose_idx];
      const int mn = t_min[o.track_idx];
      if (mn < (*col_top_out)[nc]) (*col_top_out)[nc] = mn;
    }
    long long total_blocks = 0;
    for (int j = 0; j < num_poses; ++j) {
      total_blocks += (j - (*col_top_out)[j] + 1);
    }
    return num_poses > 0 ? static_cast<double>(total_blocks) / num_poses : 0.0;
  };

  std::vector<int> col_top;
  double avg_height = compute_skyline(perm, &col_top);

  const bool explicit_iterative =
      (options.linear_solver_type == theia::opt::ITERATIVE_SCHUR);
  const bool skip_rcm_huge =
      explicit_iterative ||
      (num_poses > 1000 &&
       avg_height > static_cast<double>(options.fast_ba_max_avg_bandwidth));

  if (!skip_rcm_huge && num_poses > 128 &&
      avg_height > static_cast<double>(options.fast_ba_max_avg_bandwidth)) {
    std::vector<std::vector<int>> t_poses(num_tracks);
    for (const auto& o : raw_obs) {
      t_poses[o.track_idx].push_back(o.pose_idx);
    }
    std::vector<std::vector<int>> adj(num_poses);
    for (int t = 0; t < num_tracks; ++t) {
      auto& vp = t_poses[t];
      std::sort(vp.begin(), vp.end());
      vp.erase(std::unique(vp.begin(), vp.end()), vp.end());
      for (size_t a = 0; a < vp.size(); ++a) {
        for (size_t b = a + 1; b < vp.size(); ++b) {
          adj[vp[a]].push_back(vp[b]);
          adj[vp[b]].push_back(vp[a]);
        }
      }
    }
    for (int i = 0; i < num_poses; ++i) {
      std::sort(adj[i].begin(), adj[i].end());
      adj[i].erase(std::unique(adj[i].begin(), adj[i].end()), adj[i].end());
    }
    const std::vector<int> rcm_new_to_old = ComputeRcmOrder(num_poses, adj);
    std::vector<int> rcm_old_to_new(num_poses);
    for (int new_i = 0; new_i < num_poses; ++new_i) {
      rcm_old_to_new[rcm_new_to_old[new_i]] = new_i;
    }
    std::vector<int> rcm_col_top;
    const double rcm_avg = compute_skyline(rcm_old_to_new, &rcm_col_top);
    if (rcm_avg < avg_height) {
      perm = std::move(rcm_old_to_new);
      col_top = std::move(rcm_col_top);
      avg_height = rcm_avg;
    }
  }

  // 3-tier linear solver selection:
  //   1. kSkyline: N <= 128 or narrow band (avg_height <= max_avg_bandwidth)
  //   2. kBlockSparse: medium graphs (N <= 1000)
  //   3. kIterativePcg: N > 1000 or explicit ITERATIVE_SCHUR
  FastLinearSolverMode solver_mode = FastLinearSolverMode::kSkyline;
  if (explicit_iterative) {
    solver_mode = FastLinearSolverMode::kIterativePcg;
  } else if (num_poses > 128 &&
             avg_height >
                 static_cast<double>(options.fast_ba_max_avg_bandwidth)) {
    solver_mode = (num_poses > 1000) ? FastLinearSolverMode::kIterativePcg
                                     : FastLinearSolverMode::kBlockSparse;
  }

  // 5. Build FastRigProblem with permuted pose indices.
  FastRigProblem P;
  P.num_poses = num_poses;
  P.num_var_tracks = num_tracks;
  P.num_obs = static_cast<int>(raw_obs.size());
  P.all_identity_cov = all_identity_cov;
  P.has_any_depth_prior = has_any_depth_prior;
  P.has_any_point_prior = has_any_point_prior;
  P.sensor_cams = std::move(sensor_cams);

  P.poses.resize(num_poses);
  for (int old_i = 0; old_i < num_poses; ++old_i) {
    P.poses[perm[old_i]] = std::move(raw_poses[old_i]);
  }

  // Bucket-sort variable tracks by minimum pose index in O(T + N_obs).
  std::vector<int32_t> counts(num_tracks, 0);
  std::vector<int32_t> min_pose(num_tracks, num_poses);
  for (auto& o : raw_obs) {
    o.pose_idx = perm[o.pose_idx];
    counts[o.track_idx]++;
    if (o.pose_idx < min_pose[o.track_idx]) {
      min_pose[o.track_idx] = o.pose_idx;
    }
  }

  std::vector<int32_t> pose_bucket(num_poses + 2, 0);
  for (int t = 0; t < num_tracks; ++t) pose_bucket[min_pose[t] + 1]++;
  for (int c = 1; c <= num_poses + 1; ++c) {
    pose_bucket[c] += pose_bucket[c - 1];
  }

  std::vector<int32_t> new_track_of(num_tracks);
  std::vector<int32_t> old_track_of(num_tracks);
  for (int t = 0; t < num_tracks; ++t) {
    const int nt = pose_bucket[min_pose[t]]++;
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
  P.obs_pose.resize(P.num_obs);
  P.obs_scam.resize(P.num_obs);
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
    P.obs_pose[dst] = o.pose_idx;
    P.obs_scam[dst] = o.scam_idx;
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

  // Sort observations within each track by ascending pose_idx (so multi-sensor
  // observations from the same RigCapture are contiguous and Schur outer
  // products always index upper-triangular blocks).
  if (num_tracks > 0) {
    ParallelFor(
        std::max(1, options.num_threads), num_tracks, 512,
        [&](const int begin, const int end, const int) {
          for (int nt = begin; nt < end; ++nt) {
            const int a = P.track_obs_off[nt];
            const int b = P.track_obs_off[nt + 1];
            for (int i = a + 1; i < b; ++i) {
              const int32_t kp = P.obs_pose[i];
              const int32_t ks = P.obs_scam[i];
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
              while (j >= a && P.obs_pose[j] > kp) {
                P.obs_pose[j + 1] = P.obs_pose[j];
                P.obs_scam[j + 1] = P.obs_scam[j];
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
              P.obs_pose[j + 1] = kp;
              P.obs_scam[j + 1] = ks;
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

  std::vector<std::pair<int, int>> sparse_edges;
  if (solver_mode == FastLinearSolverMode::kBlockSparse) {
    for (int nt = 0; nt < num_tracks; ++nt) {
      const int a = P.track_obs_off[nt];
      const int b = P.track_obs_off[nt + 1];
      for (int i = a; i < b; ++i) {
        const int ci = P.obs_pose[i];
        for (int j = i + 1; j < b; ++j) {
          if (ci < P.obs_pose[j]) {
            sparse_edges.emplace_back(ci, P.obs_pose[j]);
          }
        }
      }
    }
    std::sort(sparse_edges.begin(), sparse_edges.end());
    sparse_edges.erase(std::unique(sparse_edges.begin(), sparse_edges.end()),
                       sparse_edges.end());
  }

  const double setup_time_s = setup_timer.ElapsedTimeInSeconds();

  if (options.use_mixed_precision_solves) {
    RunLevenbergMarquardt<float>(
        P, options, col_top, solver_mode, sparse_edges, setup_time_s, summary);
  } else {
    RunLevenbergMarquardt<double>(
        P, options, col_top, solver_mode, sparse_edges, setup_time_s, summary);
  }

  // 6. Write back capture poses (+ propagate to member views), non-rig views,
  //    and 3D points.
  for (int i = 0; i < num_poses; ++i) {
    const PoseData& pd = P.poses[i];
    if (!pd.has_residual) continue;
    if (pd.is_capture) {
      RigCapture* cap = reconstruction->MutableRigCapture(pd.capture_id);
      if (cap == nullptr) continue;
      if (!options.constant_camera_position) {
        cap->SetPosition(Eigen::Vector3d(pd.c[0], pd.c[1], pd.c[2]));
      }
      if (!options.constant_camera_orientation) {
        double aa[3];
        RotRowMajorToAngleAxis(pd.R, aa);
        cap->SetOrientationFromAngleAxis(
            Eigen::Vector3d(aa[0], aa[1], aa[2]));
      }
      PropagateCameraPosesForCapture(
          pd.capture_id, reconstruction, /*update_view_estimated=*/false);
    } else {
      Camera* cam = reconstruction->MutableView(pd.view_id)->MutableCamera();
      if (!options.constant_camera_position) {
        cam->SetPosition(Eigen::Vector3d(pd.c[0], pd.c[1], pd.c[2]));
      }
      if (!options.constant_camera_orientation) {
        double aa[3];
        RotRowMajorToAngleAxis(pd.R, aa);
        cam->SetOrientationFromAngleAxis(
            Eigen::Vector3d(aa[0], aa[1], aa[2]));
      }
    }
  }
  for (int t = 0; t < num_tracks; ++t) {
    Track* tr = reconstruction->MutableTrack(P.var_track_ids[t]);
    *tr->MutablePoint() =
        Eigen::Vector4d(P.pt_x[t], P.pt_y[t], P.pt_z[t], 1.0);
  }

  return true;
}

}  // namespace theia
