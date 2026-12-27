// Copyright (C) 2026, Steffen Urban
// All rights reserved.
//
// BSD-style license (see LICENSE).

#include "theia/sfm/bundle_adjustment/fast_bal_solver.h"
#include "theia/sfm/bundle_adjustment/fast_bal_solver_kernels.h"
#include "theia/sfm/bundle_adjustment/fast_lm_termination.h"

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <glog/logging.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "theia/math/rotation_utils.h"
#include "theia/sfm/init_free/parallel_for.h"
#include "theia/util/timer.h"

namespace theia {
namespace {

using bal_internal::BALCam;
using bal_internal::BALProblem;
using bal_internal::CachedBALObsJ;
using bal_internal::EvaluateLoss;
using bal_internal::InvSym3x3;
using bal_internal::LocalObsJ;

// Above this number of observations the Jacobians are recomputed in every PCG
// iteration. THEIA_BAL_MAX_CACHED_OBS overrides it (for tests).
constexpr int kMaxCachedObs = 8000000;
constexpr int kDenseMaxCams = 160;

// ============================================================================
// Fast 8 MB chunked buffered ASCII parser for BAL .txt files.
// ============================================================================
class FastBALAsciiReader {
 public:
  static constexpr size_t kBufCap = 8 * 1024 * 1024;

  explicit FastBALAsciiReader(FILE* fp)
      : fp_(fp), buf_(kBufCap + 1, '\0'), cur_(buf_.data()), end_(buf_.data()) {}

  bool NextInt(int* out) {
    if (!PrepareToken()) return false;
    char* endptr = nullptr;
    const long val = std::strtol(cur_, &endptr, 10);
    if (endptr == cur_ || (*endptr != '\0' && !IsSpace(*endptr))) {
      return false;
    }
    if (val < std::numeric_limits<int>::min() ||
        val > std::numeric_limits<int>::max()) {
      return false;
    }
    *out = static_cast<int>(val);
    cur_ = endptr;
    return true;
  }

  bool NextDouble(double* out) {
    if (!PrepareToken()) return false;
    char* endptr = nullptr;
    const double val = std::strtod(cur_, &endptr);
    if (endptr == cur_ || (*endptr != '\0' && !IsSpace(*endptr))) {
      return false;
    }
    *out = val;
    cur_ = endptr;
    return true;
  }

 private:
  static inline bool IsSpace(const char c) {
    return c == ' ' || c == '\n' || c == '\r' || c == '\t' || c == '\v' ||
           c == '\f';
  }

  void Refill() {
    const size_t rem = static_cast<size_t>(end_ - cur_);
    if (rem > 0 && cur_ > buf_.data()) {
      std::memmove(buf_.data(), cur_, rem);
    }
    cur_ = buf_.data();
    end_ = buf_.data() + rem;
    if (!eof_) {
      const size_t space = kBufCap - rem;
      if (space > 0) {
        const size_t n = std::fread(end_, 1, space, fp_);
        end_ += n;
        if (n < space) {
          eof_ = true;
        }
      }
    }
    *end_ = '\0';
  }

  bool PrepareToken() {
    while (true) {
      while (cur_ < end_ && IsSpace(*cur_)) {
        ++cur_;
      }
      if (cur_ < end_) {
        break;
      }
      if (eof_) {
        return false;
      }
      Refill();
      if (cur_ == end_ && eof_) {
        return false;
      }
    }
    if (!eof_) {
      const char* p = cur_;
      while (p < end_ && !IsSpace(*p)) {
        ++p;
      }
      if (p == end_) {
        Refill();
      }
    }
    return cur_ < end_;
  }

  FILE* fp_;
  std::vector<char> buf_;
  char* cur_;
  char* end_;
  bool eof_ = false;
};

// ============================================================================
// SO(3) and small linear algebra helpers.
// ============================================================================
inline void AngleAxisToRotRowMajor(const double aa[3], double R[9]) {
  const double th2 = aa[0] * aa[0] + aa[1] * aa[1] + aa[2] * aa[2];
  if (th2 < 1e-16) {
    R[0] = 1.0; R[1] = -aa[2]; R[2] = aa[1];
    R[3] = aa[2]; R[4] = 1.0; R[5] = -aa[0];
    R[6] = -aa[1]; R[7] = aa[0]; R[8] = 1.0;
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

// ============================================================================
// Exact Theia PINHOLE + S-rotated BAL projection and analytic Jacobians.
// ============================================================================
template <int D>
inline bool EvalBALObs(const BALCam& cam,
                       const double X,
                       const double Y,
                       const double Z,
                       const double obs_u,
                       const double obs_v,
                       const LossFunctionType loss_type,
                       const double loss_w,
                       double* qx_out,
                       double* qy_out,
                       double* qz_out,
                       double* r0_out,
                       double* r1_out,
                       double Jq_w[6],
                       double JK_w[6]) {
  const double dx = X - cam.c[0];
  const double dy = Y - cam.c[1];
  const double dz = Z - cam.c[2];
  const double qx = cam.R[0] * dx + cam.R[1] * dy + cam.R[2] * dz;
  const double qy = cam.R[3] * dx + cam.R[4] * dy + cam.R[5] * dz;
  const double qz = cam.R[6] * dx + cam.R[7] * dy + cam.R[8] * dz;
  if (std::abs(qz) < 1e-12) return false;

  const double inv_z = 1.0 / qz;
  const double nx = qx * inv_z;
  const double ny = qy * inv_z;
  const double r2 = nx * nx + ny * ny;
  const double r4 = r2 * r2;
  const double dd = 1.0 + r2 * (cam.k1 + cam.k2 * r2);
  const double dx_dist = nx * dd;
  const double dy_dist = ny * dd;
  const double u_pred = cam.f * dx_dist;
  const double v_pred = cam.f * dy_dist;
  if (!std::isfinite(u_pred) || !std::isfinite(v_pred)) return false;

  const double ex = u_pred - obs_u;
  const double ey = v_pred - obs_v;
  const double w =
      EvaluateLoss(loss_type, loss_w, ex * ex + ey * ey).sqrt_weight;

  const double dr = cam.k1 + 2.0 * cam.k2 * r2;
  const double din00 = dd + 2.0 * nx * nx * dr;
  const double din01 = 2.0 * nx * ny * dr;
  const double din11 = dd + 2.0 * ny * ny * dr;
  const double fwz = cam.f * inv_z * w;

  Jq_w[0] = fwz * din00;
  Jq_w[1] = fwz * din01;
  Jq_w[2] = -(Jq_w[0] * nx + Jq_w[1] * ny);
  Jq_w[3] = fwz * din01;
  Jq_w[4] = fwz * din11;
  Jq_w[5] = -(Jq_w[3] * nx + Jq_w[4] * ny);

  if constexpr (D == 9) {
    const double fw = cam.f * w;
    JK_w[0] = w * dx_dist;
    JK_w[1] = fw * nx * r2;
    JK_w[2] = fw * nx * r4;
    JK_w[3] = w * dy_dist;
    JK_w[4] = fw * ny * r2;
    JK_w[5] = fw * ny * r4;
  }

  *qx_out = qx;
  *qy_out = qy;
  *qz_out = qz;
  if (r0_out) *r0_out = w * ex;
  if (r1_out) *r1_out = w * ey;
  return true;
}

int MaxTrackLength(const BALProblem& P) {
  int max_length = 0;
  for (int t = 0; t < P.num_pts; ++t) {
    max_length =
        std::max(max_length, P.track_obs_off[t + 1] - P.track_obs_off[t]);
  }
  return max_length;
}

double EvaluateBALCost(const BALProblem& P,
                       const BundleAdjustmentOptions& opts,
                       const std::vector<BALCam>& cams,
                       const std::vector<double>& px,
                       const std::vector<double>& py,
                       const std::vector<double>& pz,
                       const int num_threads) {
  const int T = P.num_pts;
  if (T <= 0) return 0.0;
  const LossFunctionType loss_type = opts.loss_function_type;
  const double loss_w = opts.robust_loss_width;
  const int n_chunks = NumParallelChunks(num_threads, T, 512);
  std::vector<double> chunk_cost(n_chunks, 0.0);
#ifdef THEIA_SIMD_MATH_X86_AVX2
  const bool use_avx2 = avx2::CpuSupportsAvx2Fma();
  const int max_track_length = use_avx2 ? MaxTrackLength(P) : 0;
#endif

  ParallelFor(
      num_threads, T, 512,
      [&](const int begin, const int end, const int chunk) {
#ifdef THEIA_SIMD_MATH_X86_AVX2
        if (use_avx2) {
          bal_internal::BlockScratch scratch;
          scratch.Resize(max_track_length);
          chunk_cost[chunk] = bal_internal::CostRange(
              P, {loss_type, loss_w}, cams.data(), px.data(), py.data(),
              pz.data(), begin, end, &scratch);
          return;
        }
#endif
        double local = 0.0;
        for (int t = begin; t < end; ++t) {
          const double X = px[t], Y = py[t], Z = pz[t];
          const int oa = P.track_obs_off[t];
          const int ob = P.track_obs_off[t + 1];
          for (int o = oa; o < ob; ++o) {
            const BALCam& cam = cams[P.obs_cam[o]];
            const double dx = X - cam.c[0];
            const double dy = Y - cam.c[1];
            const double dz = Z - cam.c[2];
            const double qx = cam.R[0] * dx + cam.R[1] * dy + cam.R[2] * dz;
            const double qy = cam.R[3] * dx + cam.R[4] * dy + cam.R[5] * dz;
            const double qz = cam.R[6] * dx + cam.R[7] * dy + cam.R[8] * dz;
            if (std::abs(qz) < 1e-12) {
              chunk_cost[chunk] = std::numeric_limits<double>::infinity();
              return;
            }
            const double inv_z = 1.0 / qz;
            const double nx = qx * inv_z;
            const double ny = qy * inv_z;
            const double r2 = nx * nx + ny * ny;
            const double dd = 1.0 + r2 * (cam.k1 + cam.k2 * r2);
            const double u_pred = cam.f * nx * dd;
            const double v_pred = cam.f * ny * dd;
            if (!std::isfinite(u_pred) || !std::isfinite(v_pred)) {
              chunk_cost[chunk] = std::numeric_limits<double>::infinity();
              return;
            }
            const double ex = u_pred - P.obs_u[o];
            const double ey = v_pred - P.obs_v[o];
            local += 0.5 * EvaluateLoss(loss_type, loss_w, ex * ex + ey * ey).rho;
          }
        }
        chunk_cost[chunk] = local;
      });

  double total = 0.0;
  for (double c : chunk_cost) {
    if (!std::isfinite(c)) return std::numeric_limits<double>::infinity();
    total += c;
  }
  return total;
}

bool LoadBALFileFlat(const std::string& bal_file, BALProblem* P) {
  FILE* fp = std::fopen(bal_file.c_str(), "rb");
  if (fp == nullptr) {
    LOG(ERROR) << "Could not open BAL file: " << bal_file;
    return false;
  }

  FastBALAsciiReader reader(fp);

  int num_cameras = 0;
  int num_points = 0;
  int num_observations = 0;
  if (!reader.NextInt(&num_cameras) || !reader.NextInt(&num_points) ||
      !reader.NextInt(&num_observations) || num_cameras < 0 ||
      num_points < 0 || num_observations < 0) {
    LOG(ERROR) << "Invalid BAL header in: " << bal_file;
    std::fclose(fp);
    return false;
  }

  P->num_cams = num_cameras;
  P->num_pts = num_points;

  // Pass 1 into temporary flat raw arrays (freed immediately after CSR scatter).
  std::vector<int32_t> raw_cam(num_observations);
  std::vector<int32_t> raw_pt(num_observations);
  std::vector<double> raw_u(num_observations);
  std::vector<double> raw_v(num_observations);
  for (int i = 0; i < num_observations; ++i) {
    int cam_idx = -1, pt_idx = -1;
    double x = 0.0, y = 0.0;
    if (!reader.NextInt(&cam_idx) || !reader.NextInt(&pt_idx) ||
        !reader.NextDouble(&x) || !reader.NextDouble(&y)) {
      LOG(ERROR) << "Failed to parse observation " << i << " in " << bal_file;
      std::fclose(fp);
      return false;
    }
    if (cam_idx < 0 || cam_idx >= num_cameras || pt_idx < 0 ||
        pt_idx >= num_points) {
      LOG(ERROR) << "Observation " << i << " refers to camera " << cam_idx
                 << " and point " << pt_idx << ", which are not in "
                 << bal_file;
      std::fclose(fp);
      return false;
    }
    raw_cam[i] = cam_idx;
    raw_pt[i] = pt_idx;
    raw_u[i] = x;
    raw_v[i] = -y;  // Match ReadBALFile 180-deg X-rotation: obs = (x, -y).
  }

  // Read cameras (rx, ry, rz, tx, ty, tz, f, k1, k2).
  P->cams.resize(num_cameras);
  const Eigen::DiagonalMatrix<double, 3> flip_x180(1.0, -1.0, -1.0);
  for (int i = 0; i < num_cameras; ++i) {
    double p[9];
    for (int k = 0; k < 9; ++k) {
      if (!reader.NextDouble(&p[k])) {
        LOG(ERROR) << "Failed to parse camera " << i << " in " << bal_file;
        std::fclose(fp);
        return false;
      }
    }
    Eigen::Matrix3d R_bal;
    theia::AngleAxisToRotationMatrix(
        p, theia::ColumnMajorAdapter3x3(R_bal.data()));
    const Eigen::Vector3d t_bal(p[3], p[4], p[5]);
    const Eigen::Vector3d C = -(R_bal.transpose() * t_bal);
    const Eigen::Matrix3d R_theia = flip_x180 * R_bal;

    BALCam& cam = P->cams[i];
    cam.c[0] = C[0];
    cam.c[1] = C[1];
    cam.c[2] = C[2];
    for (int r = 0; r < 3; ++r) {
      for (int col = 0; col < 3; ++col) {
        cam.R[3 * r + col] = R_theia(r, col);
      }
    }
    cam.f = p[6];
    cam.k1 = p[7];
    cam.k2 = p[8];
    cam.f_lb = (cam.f >= 1.0) ? 1.0 : -std::numeric_limits<double>::infinity();
  }

  // Read 3D points (X, Y, Z).
  P->pt_x.resize(num_points);
  P->pt_y.resize(num_points);
  P->pt_z.resize(num_points);
  for (int i = 0; i < num_points; ++i) {
    if (!reader.NextDouble(&P->pt_x[i]) || !reader.NextDouble(&P->pt_y[i]) ||
        !reader.NextDouble(&P->pt_z[i])) {
      LOG(ERROR) << "Failed to parse point " << i << " in " << bal_file;
      std::fclose(fp);
      return false;
    }
  }
  std::fclose(fp);

  // Bucket-sort observations into CSR by track (zero hash maps).
  P->track_obs_off.assign(static_cast<size_t>(num_points) + 1, 0);
  for (int i = 0; i < num_observations; ++i) {
    ++P->track_obs_off[static_cast<size_t>(raw_pt[i]) + 1];
  }
  for (int t = 0; t < num_points; ++t) {
    P->track_obs_off[t + 1] += P->track_obs_off[t];
  }
  const int32_t valid_obs = P->track_obs_off[num_points];

  std::vector<int32_t> write_pos(P->track_obs_off.begin(),
                                 P->track_obs_off.begin() + num_points);
  P->obs_cam.resize(valid_obs);
  P->obs_u.resize(valid_obs);
  P->obs_v.resize(valid_obs);

  for (int i = 0; i < num_observations; ++i) {
    const int32_t pos = write_pos[raw_pt[i]]++;
    P->obs_cam[pos] = raw_cam[i];
    P->obs_u[pos] = raw_u[i];
    P->obs_v[pos] = raw_v[i];
  }

  // Free raw temporary arrays immediately to minimize peak RAM.
  std::vector<int32_t>().swap(raw_cam);
  std::vector<int32_t>().swap(raw_pt);
  std::vector<double>().swap(raw_u);
  std::vector<double>().swap(raw_v);
  std::vector<int32_t>().swap(write_pos);

  // In-place deduplication of duplicate (cam_idx, track_idx) observations.
  int32_t dst = 0;
  int32_t prev_start = 0;
  for (int t = 0; t < num_points; ++t) {
    const int32_t start = prev_start;
    const int32_t end = P->track_obs_off[t + 1];
    prev_start = end;
    P->track_obs_off[t] = dst;
    for (int32_t o = start; o < end; ++o) {
      const int32_t cid = P->obs_cam[o];
      bool dup = false;
      for (int32_t prev = P->track_obs_off[t]; prev < dst; ++prev) {
        if (P->obs_cam[prev] == cid) {
          dup = true;
          break;
        }
      }
      if (!dup) {
        P->obs_cam[dst] = cid;
        P->obs_u[dst] = P->obs_u[o];
        P->obs_v[dst] = P->obs_v[o];
        ++dst;
      }
    }
  }
  P->track_obs_off[num_points] = dst;
  P->num_obs = dst;
  return true;
}

// ============================================================================
// Templated 6-DOF / 9-DOF Schur LM Solver (Dense LLT for small N, Matrix-Free
// Parallel Block-(DxD) Schur-Jacobi PCG for large BAL graphs).
// ============================================================================
template <int D, typename SchurScalar>
void RunBALSchurLM(BALProblem& P,
                   const BundleAdjustmentOptions& opts,
                   const double setup_time_s,
                   BundleAdjustmentSummary* summary) {
  Timer solve_timer;
  const int N = P.num_cams;
  const int T = P.num_pts;
  const int P_dim = D * N;
  const int num_threads = std::max(1, opts.num_threads);
  const bool fix_pos = opts.constant_camera_position;
  const bool fix_ori = opts.constant_camera_orientation;
  const LossFunctionType loss_type = opts.loss_function_type;
  const double loss_w = opts.robust_loss_width;

  const bool use_pcg =
      (opts.linear_solver_type == theia::opt::ITERATIVE_SCHUR) ||
      (N > kDenseMaxCams);
  const char* max_cached_env = std::getenv("THEIA_BAL_MAX_CACHED_OBS");
  const int max_cached_obs =
      max_cached_env ? std::atoi(max_cached_env) : kMaxCachedObs;
  const bool cache_obs_j = use_pcg && (P.num_obs <= max_cached_obs);
  int num_pcg_iterations = 0;
  double pcg_time_s = 0.0;

  double cur_cost =
      EvaluateBALCost(P, opts, P.cams, P.pt_x, P.pt_y, P.pt_z, num_threads);
  summary->initial_cost = cur_cost;
  if (!std::isfinite(cur_cost)) {
    summary->final_cost = cur_cost;
    summary->setup_time_in_seconds = setup_time_s;
    summary->solve_time_in_seconds = solve_timer.ElapsedTimeInSeconds();
    summary->success = false;
    return;
  }

  if (N == 0 || T == 0 || P.num_obs == 0) {
    summary->final_cost = cur_cost;
    summary->setup_time_in_seconds = setup_time_s;
    summary->solve_time_in_seconds = solve_timer.ElapsedTimeInSeconds();
    summary->success = true;
    return;
  }

  const int n_chunks = NumParallelChunks(num_threads, T, 512);
  std::vector<int> t_beg(n_chunks + 1, 0);
  for (int ch = 0; ch <= n_chunks; ++ch) {
    t_beg[ch] = static_cast<int>(static_cast<int64_t>(T) * ch / n_chunks);
  }

  struct DenseChunk {
    std::vector<double> g;
    std::vector<SchurScalar> S;
  };
  struct DiagChunk {
    std::vector<double> g;
    std::vector<SchurScalar> bcc_diag;
    std::vector<SchurScalar> s_diag;
  };

  std::vector<DenseChunk> dense_chunks;
  std::vector<DiagChunk> diag_chunks;
  Eigen::Matrix<SchurScalar, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>
      S_dense;
  const size_t diag_total = static_cast<size_t>(N) * D * D;
  std::vector<SchurScalar> global_bcc_diag;
  std::vector<SchurScalar> global_s_diag;
  std::vector<CachedBALObsJ<D>> obs_j;
  std::vector<std::vector<double>> pcg_ty;

  if (!use_pcg) {
    dense_chunks.resize(n_chunks);
    for (int ch = 0; ch < n_chunks; ++ch) {
      dense_chunks[ch].g.assign(P_dim, 0.0);
      dense_chunks[ch].S.assign(static_cast<size_t>(P_dim) * P_dim,
                                SchurScalar(0));
    }
    S_dense.resize(P_dim, P_dim);
  } else {
    diag_chunks.resize(n_chunks);
    for (int ch = 0; ch < n_chunks; ++ch) {
      diag_chunks[ch].g.assign(P_dim, 0.0);
      diag_chunks[ch].bcc_diag.assign(diag_total, SchurScalar(0));
      diag_chunks[ch].s_diag.assign(diag_total, SchurScalar(0));
    }
    global_bcc_diag.assign(diag_total, SchurScalar(0));
    global_s_diag.assign(diag_total, SchurScalar(0));
    pcg_ty.assign(n_chunks, std::vector<double>(P_dim, 0.0));
    if (cache_obs_j) {
      obs_j.resize(P.num_obs);
    }
  }

  std::vector<double> Hpp_inv_all(static_cast<size_t>(T) * 6, 0.0);
  std::vector<double> gp_all(static_cast<size_t>(T) * 3, 0.0);
  std::vector<double> pt_diag(static_cast<size_t>(T) * 3, 0.0);
  std::vector<double> g_vec(P_dim, 0.0);
  std::vector<double> dx_vec(P_dim, 0.0);
  std::vector<double> cam_diag(P_dim, 0.0);
  std::vector<double> raw_b_diag(P_dim, 0.0);
  std::vector<std::vector<double>> chunk_b_diag(
      n_chunks, std::vector<double>(P_dim, 0.0));

  std::vector<BALCam> trial_cams(N);
  std::vector<double> trial_px(T), trial_py(T), trial_pz(T);

#ifdef THEIA_SIMD_MATH_X86_AVX2
  // Buffers of the AVX2 kernels.
  const bool use_avx2 = avx2::CpuSupportsAvx2Fma();
  std::vector<bal_internal::BlockScratch> scratch(use_avx2 ? n_chunks : 0);
  std::vector<std::vector<double>> Et_bufs(scratch.size());
  std::vector<std::vector<double>> W_bufs(scratch.size());
  std::vector<std::vector<int32_t>> cam_bufs(scratch.size());
  std::vector<std::vector<bal_internal::CamSums>> cam_sums(scratch.size());
  std::vector<bal_internal::CamOperand> cam_operands;
  if (use_avx2) {
    const int max_track_length = MaxTrackLength(P);
    for (int ch = 0; ch < n_chunks; ++ch) {
      scratch[ch].Resize(max_track_length);
      Et_bufs[ch].resize(static_cast<size_t>(max_track_length) * 3 * D);
      W_bufs[ch].resize(static_cast<size_t>(max_track_length) * 3 * D);
      cam_bufs[ch].resize(max_track_length);
      if (use_pcg) cam_sums[ch].resize(N);
    }
    cam_operands.resize(N);
  }
#endif

  double lambda = 1e-4;
  double nu = 2.0;

  for (int iter = 0; iter < opts.max_num_iterations; ++iter) {
    if (solve_timer.ElapsedTimeInSeconds() > opts.max_solver_time_in_seconds) {
      break;
    }
    summary->num_iterations = iter + 1;

    std::fill(g_vec.begin(), g_vec.end(), 0.0);
    std::fill(raw_b_diag.begin(), raw_b_diag.end(), 0.0);
    if (!use_pcg) {
      S_dense.setZero();
    } else {
      std::fill(global_bcc_diag.begin(), global_bcc_diag.end(), SchurScalar(0));
      std::fill(global_s_diag.begin(), global_s_diag.end(), SchurScalar(0));
    }

    // 1. Parallel Fused Projection + Analytic Jacobians + Point Schur
    ParallelFor(
        n_chunks, n_chunks, 1,
        [&](const int ch_begin, const int ch_end, const int) {
          std::vector<int> cams_t;
          std::vector<double> Et_buf;
          std::vector<double> W_buf;
          cams_t.reserve(64);
          Et_buf.reserve(64 * 3 * D);
          W_buf.reserve(64 * 3 * D);

          for (int ch = ch_begin; ch < ch_end; ++ch) {
            std::fill(chunk_b_diag[ch].begin(), chunk_b_diag[ch].end(), 0.0);
            if (!use_pcg) {
              std::fill(dense_chunks[ch].g.begin(), dense_chunks[ch].g.end(),
                        0.0);
              std::fill(dense_chunks[ch].S.begin(), dense_chunks[ch].S.end(),
                        SchurScalar(0));
            } else {
              std::fill(diag_chunks[ch].g.begin(), diag_chunks[ch].g.end(),
                        0.0);
              std::fill(diag_chunks[ch].bcc_diag.begin(),
                        diag_chunks[ch].bcc_diag.end(), SchurScalar(0));
              std::fill(diag_chunks[ch].s_diag.begin(),
                        diag_chunks[ch].s_diag.end(), SchurScalar(0));
            }
            double* chunk_g = !use_pcg ? dense_chunks[ch].g.data()
                                       : diag_chunks[ch].g.data();

#ifdef THEIA_SIMD_MATH_X86_AVX2
            if (use_avx2) {
              bal_internal::AccumulateArgs<D, SchurScalar> args{
                  &P,
                  {loss_type, loss_w},
                  fix_pos,
                  fix_ori,
                  lambda,
                  cache_obs_j ? obs_j.data() : nullptr,
                  Hpp_inv_all.data(),
                  gp_all.data(),
                  pt_diag.data(),
                  chunk_g,
                  chunk_b_diag[ch].data(),
                  use_pcg ? diag_chunks[ch].bcc_diag.data() : nullptr,
                  use_pcg ? diag_chunks[ch].s_diag.data() : nullptr,
                  use_pcg ? nullptr : dense_chunks[ch].S.data(),
                  Et_bufs[ch].data(),
                  W_bufs[ch].data(),
                  cam_bufs[ch].data()};
              bal_internal::AccumulateRange<D, SchurScalar>(
                  args, t_beg[ch], t_beg[ch + 1], &scratch[ch]);
              continue;
            }
#endif

            for (int t = t_beg[ch]; t < t_beg[ch + 1]; ++t) {
              const double X = P.pt_x[t], Y = P.pt_y[t], Z = P.pt_z[t];
              const int32_t oa = P.track_obs_off[t];
              const int32_t ob = P.track_obs_off[t + 1];
              double Hpp[6] = {0, 0, 0, 0, 0, 0};
              double gp[3] = {0, 0, 0};

              cams_t.clear();
              Et_buf.clear();

              for (int32_t o = oa; o < ob; ++o) {
                const int32_t cid = P.obs_cam[o];
                const BALCam& cam = P.cams[cid];
                double qx = 0.0, qy = 0.0, qz = 0.0, r0 = 0.0, r1 = 0.0;
                double Jq_w[6];
                double JK_w[6] = {0};
                if (!EvalBALObs<D>(cam, X, Y, Z, P.obs_u[o], P.obs_v[o],
                                   loss_type, loss_w, &qx, &qy, &qz, &r0, &r1,
                                   Jq_w, JK_w)) {
                  if (cache_obs_j) {
                    obs_j[o] = {};
                  }
                  continue;
                }

                const double j00 = Jq_w[0], j01 = Jq_w[1], j02 = Jq_w[2];
                const double j10 = Jq_w[3], j11 = Jq_w[4], j12 = Jq_w[5];
                if (cache_obs_j) {
                  if constexpr (D == 6) {
                    obs_j[o] = {static_cast<float>(j00), static_cast<float>(j01),
                                static_cast<float>(j02), static_cast<float>(j10),
                                static_cast<float>(j11), static_cast<float>(j12),
                                static_cast<float>(qx),  static_cast<float>(qy),
                                static_cast<float>(qz)};
                  } else {
                    obs_j[o] = {
                        static_cast<float>(j00), static_cast<float>(j01),
                        static_cast<float>(j02), static_cast<float>(j10),
                        static_cast<float>(j11), static_cast<float>(j12),
                        static_cast<float>(qx),  static_cast<float>(qy),
                        static_cast<float>(qz),
                        {static_cast<float>(JK_w[0]), static_cast<float>(JK_w[1]),
                         static_cast<float>(JK_w[2]), static_cast<float>(JK_w[3]),
                         static_cast<float>(JK_w[4]), static_cast<float>(JK_w[5])}};
                  }
                }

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

                double jc0[D] = {0};
                double jc1[D] = {0};
                if (!fix_pos) {
                  jc0[0] = -jp00; jc0[1] = -jp01; jc0[2] = -jp02;
                  jc1[0] = -jp10; jc1[1] = -jp11; jc1[2] = -jp12;
                }
                if (!fix_ori) {
                  jc0[3] = -j01 * qz + j02 * qy;
                  jc0[4] =  j00 * qz - j02 * qx;
                  jc0[5] = -j00 * qy + j01 * qx;
                  jc1[3] = -j11 * qz + j12 * qy;
                  jc1[4] =  j10 * qz - j12 * qx;
                  jc1[5] = -j10 * qy + j11 * qx;
                }
                if constexpr (D == 9) {
                  jc0[6] = JK_w[0]; jc0[7] = JK_w[1]; jc0[8] = JK_w[2];
                  jc1[6] = JK_w[3]; jc1[7] = JK_w[4]; jc1[8] = JK_w[5];
                }

                const int off = cid * D;
                double* gc = chunk_g + off;
                double* bd = chunk_b_diag[ch].data() + off;
                for (int a = 0; a < D; ++a) {
                  gc[a] -= jc0[a] * r0 + jc1[a] * r1;
                  bd[a] += jc0[a] * jc0[a] + jc1[a] * jc1[a];
                }

                if (!use_pcg) {
                  SchurScalar* S_mat = dense_chunks[ch].S.data();
                  for (int a = 0; a < D; ++a) {
                    SchurScalar* row =
                        S_mat + static_cast<size_t>(off + a) * P_dim + off;
                    for (int b = a; b < D; ++b) {
                      row[b] += static_cast<SchurScalar>(jc0[a] * jc0[b] +
                                                         jc1[a] * jc1[b]);
                    }
                  }
                } else {
                  SchurScalar* Bii = diag_chunks[ch].bcc_diag.data() +
                                     static_cast<size_t>(cid) * D * D;
                  for (int a = 0; a < D; ++a) {
                    SchurScalar* row = Bii + a * D;
                    for (int b = 0; b < D; ++b) {
                      row[b] += static_cast<SchurScalar>(jc0[a] * jc0[b] +
                                                         jc1[a] * jc1[b]);
                    }
                  }
                }

                cams_t.push_back(cid);
                const size_t et_base = Et_buf.size();
                Et_buf.resize(et_base + 3 * D);
                double* Et = Et_buf.data() + et_base;
                for (int a = 0; a < D; ++a) {
                  Et[0 * D + a] = jp00 * jc0[a] + jp10 * jc1[a];
                  Et[1 * D + a] = jp01 * jc0[a] + jp11 * jc1[a];
                  Et[2 * D + a] = jp02 * jc0[a] + jp12 * jc1[a];
                }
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

              double Hinv[6];
              if (!InvSym3x3(Hpp, Hinv)) {
                std::memset(Hpp_inv_all.data() + 6 * t, 0, sizeof(double) * 6);
                gp_all[3 * t + 0] = gp_all[3 * t + 1] = gp_all[3 * t + 2] = 0.0;
                continue;
              }
              std::memcpy(Hpp_inv_all.data() + 6 * t, Hinv, sizeof(double) * 6);
              gp_all[3 * t + 0] = gp[0];
              gp_all[3 * t + 1] = gp[1];
              gp_all[3 * t + 2] = gp[2];

              const int nf = static_cast<int>(cams_t.size());
              W_buf.resize(Et_buf.size());
              for (int a = 0; a < nf; ++a) {
                const int off_a = cams_t[a] * D;
                const double* Eta = Et_buf.data() + static_cast<size_t>(a) * 3 * D;
                double* Wa = W_buf.data() + static_cast<size_t>(a) * 3 * D;
                double* gc = chunk_g + off_a;
                for (int r = 0; r < D; ++r) {
                  const double e0 = Eta[0 * D + r];
                  const double e1 = Eta[1 * D + r];
                  const double e2 = Eta[2 * D + r];
                  const double w0 = e0 * Hinv[0] + e1 * Hinv[1] + e2 * Hinv[2];
                  const double w1 = e0 * Hinv[1] + e1 * Hinv[3] + e2 * Hinv[4];
                  const double w2 = e0 * Hinv[2] + e1 * Hinv[4] + e2 * Hinv[5];
                  Wa[3 * r + 0] = w0;
                  Wa[3 * r + 1] = w1;
                  Wa[3 * r + 2] = w2;
                  gc[r] -= w0 * gp[0] + w1 * gp[1] + w2 * gp[2];
                }
              }

              for (int a = 0; a < nf; ++a) {
                const int ca = cams_t[a];
                const double* Wa = W_buf.data() + static_cast<size_t>(a) * 3 * D;
                if (use_pcg) {
                  const double* Eta =
                      Et_buf.data() + static_cast<size_t>(a) * 3 * D;
                  SchurScalar* Sii = diag_chunks[ch].s_diag.data() +
                                     static_cast<size_t>(ca) * D * D;
                  for (int r = 0; r < D; ++r) {
                    const double w0 = Wa[3 * r];
                    const double w1 = Wa[3 * r + 1];
                    const double w2 = Wa[3 * r + 2];
                    SchurScalar* row = Sii + r * D;
                    for (int c = 0; c < D; ++c) {
                      row[c] -= static_cast<SchurScalar>(
                          w0 * Eta[c] + w1 * Eta[D + c] + w2 * Eta[2 * D + c]);
                    }
                  }
                  continue;
                }
                for (int b = a; b < nf; ++b) {
                  const int cb = cams_t[b];
                  const double* Etb =
                      Et_buf.data() + static_cast<size_t>(b) * 3 * D;
                  const int oa_g = ca * D;
                  const int ob_g = cb * D;
                  SchurScalar* S_mat = dense_chunks[ch].S.data();
                  if (ca == cb) {
                    for (int r = 0; r < D; ++r) {
                      const double w0 = Wa[3 * r];
                      const double w1 = Wa[3 * r + 1];
                      const double w2 = Wa[3 * r + 2];
                      SchurScalar* row =
                          S_mat + static_cast<size_t>(oa_g + r) * P_dim + ob_g;
                      for (int c = r; c < D; ++c) {
                        row[c] -= static_cast<SchurScalar>(
                            w0 * Etb[c] + w1 * Etb[D + c] + w2 * Etb[2 * D + c]);
                      }
                    }
                  } else if (ca < cb) {
                    for (int r = 0; r < D; ++r) {
                      const double w0 = Wa[3 * r];
                      const double w1 = Wa[3 * r + 1];
                      const double w2 = Wa[3 * r + 2];
                      SchurScalar* row =
                          S_mat + static_cast<size_t>(oa_g + r) * P_dim + ob_g;
                      for (int c = 0; c < D; ++c) {
                        row[c] -= static_cast<SchurScalar>(
                            w0 * Etb[c] + w1 * Etb[D + c] + w2 * Etb[2 * D + c]);
                      }
                    }
                  } else {
                    // ca > cb: store transpose directly in upper block (cb, ca).
                    for (int r = 0; r < D; ++r) {
                      const double w0 = Wa[3 * r];
                      const double w1 = Wa[3 * r + 1];
                      const double w2 = Wa[3 * r + 2];
                      for (int c = 0; c < D; ++c) {
                        S_mat[static_cast<size_t>(ob_g + c) * P_dim +
                              (oa_g + r)] -=
                            static_cast<SchurScalar>(w0 * Etb[c] +
                                                     w1 * Etb[D + c] +
                                                     w2 * Etb[2 * D + c]);
                      }
                    }
                  }
                }
              }
            }
          }
        });

    // Reduce chunk accumulators
    for (int ch = 0; ch < n_chunks; ++ch) {
      for (int i = 0; i < P_dim; ++i) raw_b_diag[i] += chunk_b_diag[ch][i];
    }
    if (!use_pcg) {
      for (int ch = 0; ch < n_chunks; ++ch) {
        for (int i = 0; i < P_dim; ++i) g_vec[i] += dense_chunks[ch].g[i];
        const SchurScalar* src = dense_chunks[ch].S.data();
        SchurScalar* dst = S_dense.data();
        const size_t total = static_cast<size_t>(P_dim) * P_dim;
        for (size_t e = 0; e < total; ++e) dst[e] += src[e];
      }
    } else {
      for (int ch = 0; ch < n_chunks; ++ch) {
        const auto& dc = diag_chunks[ch];
        for (int i = 0; i < P_dim; ++i) g_vec[i] += dc.g[i];
        for (size_t i = 0; i < diag_total; ++i) {
          global_bcc_diag[i] += dc.bcc_diag[i];
          global_s_diag[i] += dc.s_diag[i];
        }
      }
    }

    // Check gradient tolerance convergence
    double max_g = 0.0;
    for (int i = 0; i < P_dim; ++i) {
      max_g = std::max(max_g, std::abs(g_vec[i]));
    }
    for (int t = 0; t < 3 * T; ++t) {
      max_g = std::max(max_g, std::abs(gp_all[t]));
    }
    if (max_g <= opts.gradient_tolerance) {
      break;
    }

    // 2. LM diagonal damping + fixed DOF handling
    for (int i = 0; i < N; ++i) {
      const int off = i * D;
      for (int d = 0; d < D; ++d) {
        const bool dof_fixed =
            (d < 3 && fix_pos) || (d >= 3 && d < 6 && fix_ori);
        if (dof_fixed) {
          if (!use_pcg) {
            for (int c = 0; c < P_dim; ++c) {
              S_dense(off + d, c) = SchurScalar(0);
              S_dense(c, off + d) = SchurScalar(0);
            }
            S_dense(off + d, off + d) = SchurScalar(1);
          } else {
            SchurScalar* Bii =
                global_bcc_diag.data() + static_cast<size_t>(i) * D * D;
            for (int c = 0; c < D; ++c) {
              Bii[d * D + c] = SchurScalar(0);
              Bii[c * D + d] = SchurScalar(0);
            }
            Bii[d * D + d] = SchurScalar(1);
          }
          g_vec[off + d] = 0.0;
          cam_diag[off + d] = 0.0;
        } else {
          const double diag_val = std::max(raw_b_diag[off + d], 1e-6);
          if (!use_pcg) {
            S_dense(off + d, off + d) +=
                static_cast<SchurScalar>(lambda * diag_val + 1e-9);
          } else {
            SchurScalar* Bii =
                global_bcc_diag.data() + static_cast<size_t>(i) * D * D;
            Bii[d * D + d] +=
                static_cast<SchurScalar>(lambda * diag_val + 1e-9);
          }
          cam_diag[off + d] = diag_val;
        }
      }
      if (use_pcg) {
        SchurScalar* Mii =
            global_s_diag.data() + static_cast<size_t>(i) * D * D;
        const SchurScalar* Bii =
            global_bcc_diag.data() + static_cast<size_t>(i) * D * D;
        for (int e = 0; e < D * D; ++e) Mii[e] += Bii[e];
      }
    }

    // 3. Linear Solve
    bool spd = true;
    if (!use_pcg) {
      for (int r = 0; r < P_dim; ++r) {
        for (int c = r + 1; c < P_dim; ++c) {
          S_dense(c, r) = S_dense(r, c);
        }
      }
      Eigen::LLT<Eigen::Matrix<SchurScalar, Eigen::Dynamic, Eigen::Dynamic>> llt(
          S_dense);
      if (llt.info() != Eigen::Success) {
        spd = false;
      } else {
        Eigen::Matrix<SchurScalar, Eigen::Dynamic, 1> rhs_s(P_dim);
        for (int i = 0; i < P_dim; ++i) {
          rhs_s[i] = static_cast<SchurScalar>(g_vec[i]);
        }
        Eigen::Matrix<SchurScalar, Eigen::Dynamic, 1> sol_s = llt.solve(rhs_s);
        for (int i = 0; i < P_dim; ++i) {
          dx_vec[i] = static_cast<double>(sol_s[i]);
          if (!std::isfinite(dx_vec[i])) spd = false;
        }
      }
    } else {
      // Matrix-Free Parallel Block-(DxD) Schur-Jacobi PCG
      std::fill(dx_vec.begin(), dx_vec.end(), 0.0);
      using MatD = Eigen::Matrix<double, D, D>;
      using VecD = Eigen::Matrix<double, D, 1>;
      std::vector<MatD> M_inv(N);
      for (int i = 0; i < N; ++i) {
        MatD M;
        const SchurScalar* p =
            global_s_diag.data() + static_cast<size_t>(i) * D * D;
        for (int r = 0; r < D; ++r) {
          for (int c = 0; c < D; ++c) {
            M(r, c) = static_cast<double>(p[r * D + c]);
          }
        }
        M = 0.5 * (M + M.transpose());
        Eigen::LDLT<MatD> ldlt(M);
        if (ldlt.info() == Eigen::Success && ldlt.isPositive()) {
          M_inv[i] = ldlt.solve(MatD::Identity());
        } else {
          M_inv[i].setZero();
          for (int d = 0; d < D; ++d) {
            M_inv[i](d, d) = (M(d, d) > 1e-12) ? (1.0 / M(d, d)) : 1.0;
          }
        }
      }

      auto apply_precond = [&](const std::vector<double>& r,
                               std::vector<double>& z) {
        for (int i = 0; i < N; ++i) {
          const int off = i * D;
          Eigen::Map<const VecD> ri(r.data() + off);
          Eigen::Map<VecD> zi(z.data() + off);
          zi.noalias() = M_inv[i] * ri;
          if (fix_pos) zi[0] = zi[1] = zi[2] = 0.0;
          if (fix_ori) zi[3] = zi[4] = zi[5] = 0.0;
        }
      };

      auto apply_S = [&](const std::vector<double>& v,
                         std::vector<double>& y) {
        for (int i = 0; i < N; ++i) {
          const int off = i * D;
          const SchurScalar* B =
              global_bcc_diag.data() + static_cast<size_t>(i) * D * D;
          const double* vi = v.data() + off;
          double* yi = y.data() + off;
          for (int r = 0; r < D; ++r) {
            double s = 0.0;
            const SchurScalar* row = B + r * D;
            for (int c = 0; c < D; ++c) {
              s += static_cast<double>(row[c]) * vi[c];
            }
            yi[r] = s;
          }
        }

#ifdef THEIA_SIMD_MATH_X86_AVX2
        if (use_avx2) {
          bal_internal::BuildCamOperands(P.cams.data(), v.data(), N, D,
                                         fix_pos, fix_ori,
                                         cam_operands.data());
        }
#endif

        ParallelFor(
            num_threads, T, 512,
            [&](const int begin, const int end, const int chunk) {
              auto& ly = pcg_ty[chunk];
#ifdef THEIA_SIMD_MATH_X86_AVX2
              if (use_avx2) {
                const bal_internal::OperatorArgs args{
                    &P,      cam_operands.data(), Hpp_inv_all.data(),
                    {loss_type, loss_w},          fix_pos,
                    fix_ori};
                bal_internal::OperatorRange<D>(
                    args, begin, end, cache_obs_j ? obs_j.data() : nullptr,
                    &scratch[chunk], cam_sums[chunk].data(), ly.data());
                return;
              }
#endif
              std::fill(ly.begin(), ly.end(), 0.0);
              std::vector<LocalObsJ<D>> local_obs;
              if (!cache_obs_j) local_obs.reserve(64);

              for (int t = begin; t < end; ++t) {
                const double* Hinv = Hpp_inv_all.data() + 6 * t;
                const int32_t oa = P.track_obs_off[t];
                const int32_t ob = P.track_obs_off[t + 1];
                double u0 = 0.0, u1 = 0.0, u2 = 0.0;

                if (cache_obs_j) {
                  for (int32_t o = oa; o < ob; ++o) {
                    const int32_t cid = P.obs_cam[o];
                    const double* R = P.cams[cid].R;
                    const double* vc = v.data() + cid * D;
                    const CachedBALObsJ<D>& J = obs_j[o];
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
                    double dr0 = J.j00 * dqx + J.j01 * dqy + J.j02 * dqz;
                    double dr1 = J.j10 * dqx + J.j11 * dqy + J.j12 * dqz;
                    if constexpr (D == 9) {
                      dr0 += static_cast<double>(J.jk[0]) * vc[6] +
                             static_cast<double>(J.jk[1]) * vc[7] +
                             static_cast<double>(J.jk[2]) * vc[8];
                      dr1 += static_cast<double>(J.jk[3]) * vc[6] +
                             static_cast<double>(J.jk[4]) * vc[7] +
                             static_cast<double>(J.jk[5]) * vc[8];
                    }
                    const double v0 = J.j00 * dr0 + J.j10 * dr1;
                    const double v1 = J.j01 * dr0 + J.j11 * dr1;
                    const double v2 = J.j02 * dr0 + J.j12 * dr1;
                    u0 += R[0] * v0 + R[3] * v1 + R[6] * v2;
                    u1 += R[1] * v0 + R[4] * v1 + R[7] * v2;
                    u2 += R[2] * v0 + R[5] * v1 + R[8] * v2;
                  }
                  const double w0 =
                      Hinv[0] * u0 + Hinv[1] * u1 + Hinv[2] * u2;
                  const double w1 =
                      Hinv[1] * u0 + Hinv[3] * u1 + Hinv[4] * u2;
                  const double w2 =
                      Hinv[2] * u0 + Hinv[4] * u1 + Hinv[5] * u2;
                  for (int32_t o = oa; o < ob; ++o) {
                    const int32_t cid = P.obs_cam[o];
                    const double* R = P.cams[cid].R;
                    const CachedBALObsJ<D>& J = obs_j[o];
                    const double dqw_x = R[0] * w0 + R[1] * w1 + R[2] * w2;
                    const double dqw_y = R[3] * w0 + R[4] * w1 + R[5] * w2;
                    const double dqw_z = R[6] * w0 + R[7] * w1 + R[8] * w2;
                    const double dr0 =
                        J.j00 * dqw_x + J.j01 * dqw_y + J.j02 * dqw_z;
                    const double dr1 =
                        J.j10 * dqw_x + J.j11 * dqw_y + J.j12 * dqw_z;
                    const double q0 = J.j00 * dr0 + J.j10 * dr1;
                    const double q1 = J.j01 * dr0 + J.j11 * dr1;
                    const double q2 = J.j02 * dr0 + J.j12 * dr1;
                    double* yc = ly.data() + cid * D;
                    if (!fix_pos) {
                      yc[0] += -(R[0] * q0 + R[3] * q1 + R[6] * q2);
                      yc[1] += -(R[1] * q0 + R[4] * q1 + R[7] * q2);
                      yc[2] += -(R[2] * q0 + R[5] * q1 + R[8] * q2);
                    }
                    if (!fix_ori) {
                      yc[3] += -q1 * J.qz + q2 * J.qy;
                      yc[4] +=  q0 * J.qz - q2 * J.qx;
                      yc[5] += -q0 * J.qy + q1 * J.qx;
                    }
                    if constexpr (D == 9) {
                      yc[6] += static_cast<double>(J.jk[0]) * dr0 +
                               static_cast<double>(J.jk[3]) * dr1;
                      yc[7] += static_cast<double>(J.jk[1]) * dr0 +
                               static_cast<double>(J.jk[4]) * dr1;
                      yc[8] += static_cast<double>(J.jk[2]) * dr0 +
                               static_cast<double>(J.jk[5]) * dr1;
                    }
                  }
                } else {
                  // Zero-cache on-the-fly Jacobian computation (once per track).
                  local_obs.clear();
                  const double X = P.pt_x[t], Y = P.pt_y[t], Z = P.pt_z[t];
                  for (int32_t o = oa; o < ob; ++o) {
                    const int32_t cid = P.obs_cam[o];
                    const BALCam& cam = P.cams[cid];
                    double qx = 0.0, qy = 0.0, qz = 0.0;
                    double Jq_w[6];
                    double JK_w[6] = {0};
                    if (!EvalBALObs<D>(cam, X, Y, Z, P.obs_u[o], P.obs_v[o],
                                       loss_type, loss_w, &qx, &qy, &qz,
                                       nullptr, nullptr, Jq_w, JK_w)) {
                      continue;
                    }
                    LocalObsJ<D> lo;
                    lo.cid = cid;
                    lo.j00 = Jq_w[0]; lo.j01 = Jq_w[1]; lo.j02 = Jq_w[2];
                    lo.j10 = Jq_w[3]; lo.j11 = Jq_w[4]; lo.j12 = Jq_w[5];
                    lo.qx = qx; lo.qy = qy; lo.qz = qz;
                    if constexpr (D == 9) {
                      for (int k = 0; k < 6; ++k) lo.jk[k] = JK_w[k];
                    }
                    local_obs.push_back(lo);

                    const double* R = cam.R;
                    const double* vc = v.data() + cid * D;
                    const double dqx =
                        (fix_pos ? 0.0
                                 : -(R[0] * vc[0] + R[1] * vc[1] + R[2] * vc[2])) +
                        (fix_ori ? 0.0 : (vc[4] * qz - vc[5] * qy));
                    const double dqy =
                        (fix_pos ? 0.0
                                 : -(R[3] * vc[0] + R[4] * vc[1] + R[5] * vc[2])) +
                        (fix_ori ? 0.0 : (vc[5] * qx - vc[3] * qz));
                    const double dqz =
                        (fix_pos ? 0.0
                                 : -(R[6] * vc[0] + R[7] * vc[1] + R[8] * vc[2])) +
                        (fix_ori ? 0.0 : (vc[3] * qy - vc[4] * qx));
                    double dr0 = lo.j00 * dqx + lo.j01 * dqy + lo.j02 * dqz;
                    double dr1 = lo.j10 * dqx + lo.j11 * dqy + lo.j12 * dqz;
                    if constexpr (D == 9) {
                      dr0 += lo.jk[0] * vc[6] + lo.jk[1] * vc[7] +
                             lo.jk[2] * vc[8];
                      dr1 += lo.jk[3] * vc[6] + lo.jk[4] * vc[7] +
                             lo.jk[5] * vc[8];
                    }
                    const double v0 = lo.j00 * dr0 + lo.j10 * dr1;
                    const double v1 = lo.j01 * dr0 + lo.j11 * dr1;
                    const double v2 = lo.j02 * dr0 + lo.j12 * dr1;
                    u0 += R[0] * v0 + R[3] * v1 + R[6] * v2;
                    u1 += R[1] * v0 + R[4] * v1 + R[7] * v2;
                    u2 += R[2] * v0 + R[5] * v1 + R[8] * v2;
                  }
                  const double w0 =
                      Hinv[0] * u0 + Hinv[1] * u1 + Hinv[2] * u2;
                  const double w1 =
                      Hinv[1] * u0 + Hinv[3] * u1 + Hinv[4] * u2;
                  const double w2 =
                      Hinv[2] * u0 + Hinv[4] * u1 + Hinv[5] * u2;
                  for (const LocalObsJ<D>& lo : local_obs) {
                    const double* R = P.cams[lo.cid].R;
                    const double dqw_x = R[0] * w0 + R[1] * w1 + R[2] * w2;
                    const double dqw_y = R[3] * w0 + R[4] * w1 + R[5] * w2;
                    const double dqw_z = R[6] * w0 + R[7] * w1 + R[8] * w2;
                    const double dr0 =
                        lo.j00 * dqw_x + lo.j01 * dqw_y + lo.j02 * dqw_z;
                    const double dr1 =
                        lo.j10 * dqw_x + lo.j11 * dqw_y + lo.j12 * dqw_z;
                    const double q0 = lo.j00 * dr0 + lo.j10 * dr1;
                    const double q1 = lo.j01 * dr0 + lo.j11 * dr1;
                    const double q2 = lo.j02 * dr0 + lo.j12 * dr1;
                    double* yc = ly.data() + lo.cid * D;
                    if (!fix_pos) {
                      yc[0] += -(R[0] * q0 + R[3] * q1 + R[6] * q2);
                      yc[1] += -(R[1] * q0 + R[4] * q1 + R[7] * q2);
                      yc[2] += -(R[2] * q0 + R[5] * q1 + R[8] * q2);
                    }
                    if (!fix_ori) {
                      yc[3] += -q1 * lo.qz + q2 * lo.qy;
                      yc[4] +=  q0 * lo.qz - q2 * lo.qx;
                      yc[5] += -q0 * lo.qy + q1 * lo.qx;
                    }
                    if constexpr (D == 9) {
                      yc[6] += lo.jk[0] * dr0 + lo.jk[3] * dr1;
                      yc[7] += lo.jk[1] * dr0 + lo.jk[4] * dr1;
                      yc[8] += lo.jk[2] * dr0 + lo.jk[5] * dr1;
                    }
                  }
                }
              }
            });

        for (int ch = 0; ch < n_chunks; ++ch) {
          const auto& ly = pcg_ty[ch];
          for (int i = 0; i < P_dim; ++i) y[i] -= ly[i];
        }
        if (fix_pos || fix_ori) {
          for (int i = 0; i < N; ++i) {
            const int off = i * D;
            if (fix_pos) {
              y[off + 0] = v[off + 0];
              y[off + 1] = v[off + 1];
              y[off + 2] = v[off + 2];
            }
            if (fix_ori) {
              y[off + 3] = v[off + 3];
              y[off + 4] = v[off + 4];
              y[off + 5] = v[off + 5];
            }
          }
        }
      };

      std::vector<double> r = g_vec;
      std::vector<double> z(P_dim, 0.0);
      std::vector<double> p(P_dim, 0.0);
      std::vector<double> Ap(P_dim, 0.0);
      double rhs_n2 = 0.0;
      for (int i = 0; i < P_dim; ++i) rhs_n2 += r[i] * r[i];
      const double rhs_norm = std::sqrt(rhs_n2);
      if (rhs_norm > 0.0) {
        const double stop_norm = std::max(1e-12, 1e-1 * rhs_norm);
        apply_precond(r, z);
        p = z;
        double rz = 0.0;
        for (int i = 0; i < P_dim; ++i) rz += r[i] * z[i];
        if (!(rz > 0.0) || !std::isfinite(rz)) {
          spd = false;
        } else {
          const int max_cg = 150;
          Timer pcg_timer;
          for (int cg = 0; cg < max_cg; ++cg) {
            apply_S(p, Ap);
            ++num_pcg_iterations;
            double pAp = 0.0;
            for (int i = 0; i < P_dim; ++i) pAp += p[i] * Ap[i];
            if (!(pAp > 0.0) || !std::isfinite(pAp)) break;
            const double alpha = rz / pAp;
            double r_n2 = 0.0;
            for (int i = 0; i < P_dim; ++i) {
              dx_vec[i] += alpha * p[i];
              r[i] -= alpha * Ap[i];
              r_n2 += r[i] * r[i];
            }
            if (std::sqrt(r_n2) <= stop_norm) break;
            apply_precond(r, z);
            double rz_new = 0.0;
            for (int i = 0; i < P_dim; ++i) rz_new += r[i] * z[i];
            if (!(rz_new > 0.0) || !std::isfinite(rz_new)) break;
            const double beta = rz_new / rz;
            for (int i = 0; i < P_dim; ++i) p[i] = z[i] + beta * p[i];
            rz = rz_new;
          }
          pcg_time_s += pcg_timer.ElapsedTimeInSeconds();
        }
        for (int i = 0; i < P_dim; ++i) {
          if (!std::isfinite(dx_vec[i])) spd = false;
        }
      }
    }

    if (!spd) {
      lambda = std::min(1e10, lambda * nu);
      nu *= 2.0;
      continue;
    }

    // 4. Trial cameras + predicted reduction + point back-substitution
    double pred_red_cam = 0.0;
    for (int i = 0; i < N; ++i) {
      trial_cams[i] = P.cams[i];
      const int off = i * D;
      const double* dx = dx_vec.data() + off;
      for (int d = 0; d < D; ++d) {
        pred_red_cam +=
            0.5 * dx[d] * (lambda * cam_diag[off + d] * dx[d] + g_vec[off + d]);
      }
      if (!fix_pos) {
        trial_cams[i].c[0] += dx[0];
        trial_cams[i].c[1] += dx[1];
        trial_cams[i].c[2] += dx[2];
      }
      if (!fix_ori) {
        LeftExpMulRot(dx + 3, P.cams[i].R, trial_cams[i].R);
      }
      if constexpr (D == 9) {
        trial_cams[i].f = std::max(P.cams[i].f_lb, P.cams[i].f + dx[6]);
        trial_cams[i].k1 += dx[7];
        trial_cams[i].k2 += dx[8];
      }
    }

    std::vector<double> pred_pt_chunks(n_chunks, 0.0);
#ifdef THEIA_SIMD_MATH_X86_AVX2
    if (use_avx2) {
      bal_internal::BuildCamOperands(P.cams.data(), dx_vec.data(), N, D,
                                     fix_pos, fix_ori, cam_operands.data());
    }
#endif
    ParallelFor(
        num_threads, T, 512,
        [&](const int begin, const int end, const int chunk) {
#ifdef THEIA_SIMD_MATH_X86_AVX2
          if (use_avx2) {
            const bal_internal::BackSubstitutionArgs args{
                {&P, cam_operands.data(), Hpp_inv_all.data(),
                 {loss_type, loss_w}, fix_pos, fix_ori},
                gp_all.data(),
                pt_diag.data(),
                lambda,
                trial_px.data(),
                trial_py.data(),
                trial_pz.data()};
            pred_pt_chunks[chunk] = bal_internal::BackSubstituteRange<D>(
                args, begin, end, cache_obs_j ? obs_j.data() : nullptr,
                &scratch[chunk]);
            return;
          }
#endif
          double local_pred = 0.0;
          for (int t = begin; t < end; ++t) {
            const double* Hinv = Hpp_inv_all.data() + 6 * t;
            double rhs[3] = {gp_all[3 * t], gp_all[3 * t + 1],
                             gp_all[3 * t + 2]};
            const int32_t oa = P.track_obs_off[t];
            const int32_t ob = P.track_obs_off[t + 1];
            const double X = P.pt_x[t], Y = P.pt_y[t], Z = P.pt_z[t];

            for (int32_t o = oa; o < ob; ++o) {
              const int32_t cid = P.obs_cam[o];
              const double* R = P.cams[cid].R;
              const double* dxc = dx_vec.data() + cid * D;

              double j00, j01, j02, j10, j11, j12, qx, qy, qz;
              double jk[6] = {0};
              if (cache_obs_j) {
                const CachedBALObsJ<D>& J = obs_j[o];
                j00 = J.j00; j01 = J.j01; j02 = J.j02;
                j10 = J.j10; j11 = J.j11; j12 = J.j12;
                qx = J.qx; qy = J.qy; qz = J.qz;
                if constexpr (D == 9) {
                  for (int k = 0; k < 6; ++k) jk[k] = J.jk[k];
                }
              } else {
                double Jq_w[6];
                if (!EvalBALObs<D>(P.cams[cid], X, Y, Z, P.obs_u[o], P.obs_v[o],
                                   loss_type, loss_w, &qx, &qy, &qz, nullptr,
                                   nullptr, Jq_w, jk)) {
                  continue;
                }
                j00 = Jq_w[0]; j01 = Jq_w[1]; j02 = Jq_w[2];
                j10 = Jq_w[3]; j11 = Jq_w[4]; j12 = Jq_w[5];
              }

              const double dqx =
                  (fix_pos ? 0.0
                           : -(R[0] * dxc[0] + R[1] * dxc[1] + R[2] * dxc[2])) +
                  (fix_ori ? 0.0 : (dxc[4] * qz - dxc[5] * qy));
              const double dqy =
                  (fix_pos ? 0.0
                           : -(R[3] * dxc[0] + R[4] * dxc[1] + R[5] * dxc[2])) +
                  (fix_ori ? 0.0 : (dxc[5] * qx - dxc[3] * qz));
              const double dqz =
                  (fix_pos ? 0.0
                           : -(R[6] * dxc[0] + R[7] * dxc[1] + R[8] * dxc[2])) +
                  (fix_ori ? 0.0 : (dxc[3] * qy - dxc[4] * qx));
              double dr0 = j00 * dqx + j01 * dqy + j02 * dqz;
              double dr1 = j10 * dqx + j11 * dqy + j12 * dqz;
              if constexpr (D == 9) {
                dr0 += jk[0] * dxc[6] + jk[1] * dxc[7] + jk[2] * dxc[8];
                dr1 += jk[3] * dxc[6] + jk[4] * dxc[7] + jk[5] * dxc[8];
              }
              const double v0 = j00 * dr0 + j10 * dr1;
              const double v1 = j01 * dr0 + j11 * dr1;
              const double v2 = j02 * dr0 + j12 * dr1;
              rhs[0] -= R[0] * v0 + R[3] * v1 + R[6] * v2;
              rhs[1] -= R[1] * v0 + R[4] * v1 + R[7] * v2;
              rhs[2] -= R[2] * v0 + R[5] * v1 + R[8] * v2;
            }

            const double dx0 =
                Hinv[0] * rhs[0] + Hinv[1] * rhs[1] + Hinv[2] * rhs[2];
            const double dx1 =
                Hinv[1] * rhs[0] + Hinv[3] * rhs[1] + Hinv[4] * rhs[2];
            const double dx2 =
                Hinv[2] * rhs[0] + Hinv[4] * rhs[1] + Hinv[5] * rhs[2];
            local_pred += 0.5 *
                          (dx0 * (lambda * pt_diag[3 * t + 0] * dx0 +
                                  gp_all[3 * t + 0]) +
                           dx1 * (lambda * pt_diag[3 * t + 1] * dx1 +
                                  gp_all[3 * t + 1]) +
                           dx2 * (lambda * pt_diag[3 * t + 2] * dx2 +
                                  gp_all[3 * t + 2]));
            trial_px[t] = X + dx0;
            trial_py[t] = Y + dx1;
            trial_pz[t] = Z + dx2;
          }
          pred_pt_chunks[chunk] = local_pred;
        });

    double pred_red_pt = 0.0;
    for (double v : pred_pt_chunks) pred_red_pt += v;

    const double trial_cost = EvaluateBALCost(P, opts, trial_cams, trial_px,
                                              trial_py, trial_pz, num_threads);
    const double pred_red = std::max(pred_red_cam + pred_red_pt, 1e-12);
    const double rho = (cur_cost - trial_cost) / pred_red;

    if (std::isfinite(trial_cost) && trial_cost < cur_cost) {
      const double rel_dec =
          (cur_cost - trial_cost) / std::max(cur_cost, 1e-12);
      P.cams.swap(trial_cams);
      P.pt_x.swap(trial_px);
      P.pt_y.swap(trial_py);
      P.pt_z.swap(trial_pz);
      cur_cost = trial_cost;
      const double tmp = 2.0 * rho - 1.0;
      lambda = std::max(
          1e-9, lambda * std::max(1.0 / 3.0, 1.0 - tmp * tmp * tmp));
      nu = 2.0;
      if (rel_dec < opts.function_tolerance) break;
    } else {
      if (RejectedLmStepHasConverged(cur_cost, trial_cost, pred_red,
                                     opts.function_tolerance)) {
        break;
      }
      if (lambda >= 1e10 && nu > 1e6) break;
      lambda = std::min(1e10, lambda * nu);
      nu *= 2.0;
    }
  }

  summary->final_cost = cur_cost;
  summary->setup_time_in_seconds = setup_time_s;
  summary->solve_time_in_seconds = solve_timer.ElapsedTimeInSeconds();
  summary->success = std::isfinite(cur_cost);

  LOG_IF(INFO, opts.verbose)
      << "FastBALSolver (" << D << "-DOF, "
      << (use_pcg ? (cache_obs_j ? "PCG-cached" : "PCG-zero-cache") : "DenseLLT")
      << ", " << (std::is_same_v<SchurScalar, float> ? "fp32-mixed" : "fp64")
      << ", " << num_threads << " thr): cams=" << N << " pts=" << T
      << " obs=" << P.num_obs << " setup=" << setup_time_s
      << "s solve=" << summary->solve_time_in_seconds
      << "s cost=" << summary->initial_cost << " -> " << summary->final_cost
      << " pcg_iters=" << num_pcg_iterations << " pcg_s=" << pcg_time_s;
}

}  // namespace

bool BundleAdjustBALFile(const std::string& bal_file,
                         const BundleAdjustmentOptions& options,
                         BundleAdjustmentSummary* summary) {
  CHECK_NOTNULL(summary);
  *summary = BundleAdjustmentSummary();

  Timer setup_timer;
  BALProblem problem;
  if (!LoadBALFileFlat(bal_file, &problem)) {
    summary->success = false;
    summary->setup_time_in_seconds = setup_timer.ElapsedTimeInSeconds();
    return false;
  }
  const double setup_time_s = setup_timer.ElapsedTimeInSeconds();

  const bool opt_intrinsics =
      (options.intrinsics_to_optimize != OptimizeIntrinsicsType::NONE);
  if (opt_intrinsics) {
    if (options.use_mixed_precision_solves) {
      RunBALSchurLM<9, float>(problem, options, setup_time_s, summary);
    } else {
      RunBALSchurLM<9, double>(problem, options, setup_time_s, summary);
    }
  } else {
    if (options.use_mixed_precision_solves) {
      RunBALSchurLM<6, float>(problem, options, setup_time_s, summary);
    } else {
      RunBALSchurLM<6, double>(problem, options, setup_time_s, summary);
    }
  }

  return summary->success;
}

}  // namespace theia
