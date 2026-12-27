// The kernels of camera_projection_avx2.h against the projection functions of
// the fast bundle adjusters: agreement and time per observation, for all camera
// models. See README.md.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <random>
#include <string>
#include <vector>

#include "projection_common.h"
#include "theia/sfm/bundle_adjustment/camera_projection_avx2.h"

namespace ba_kernels {
namespace {

using theia::CameraIntrinsicsModelType;
using theia::avx2::ProjectionGuard;
using theia::avx2::ProjectionOutput;

constexpr int kNumCameras = 64;
constexpr int kNumObs = 4096;

// A plausible, moderately distorted camera of the model.
void RandomCamera(const CameraIntrinsicsModelType type, std::mt19937_64& rng,
                  double* K) {
  const auto U = [&rng](const double a, const double b) {
    return std::uniform_real_distribution<double>(a, b)(rng);
  };
  std::fill(K, K + kStride, 0.0);
  int i = 0;
  const auto coefficients = [&](const std::vector<double>& magnitudes) {
    for (const double m : magnitudes) K[i++] = U(-m, m);
  };
  K[i++] = U(800, 1500);
  K[i++] = U(0.98, 1.02);
  if (type == CameraIntrinsicsModelType::PINHOLE ||
      type == CameraIntrinsicsModelType::PINHOLE_RADIAL_TANGENTIAL ||
      type == CameraIntrinsicsModelType::FISHEYE ||
      type == CameraIntrinsicsModelType::DOUBLE_SPHERE ||
      type == CameraIntrinsicsModelType::EXTENDED_UNIFIED) {
    K[i++] = U(-0.5, 0.5);
  }
  K[i++] = U(900, 1000);
  K[i++] = U(500, 600);
  switch (type) {
    case CameraIntrinsicsModelType::PINHOLE:
    case CameraIntrinsicsModelType::RADIAL_FISHEYE:
      coefficients({0.1, 0.02});
      break;
    case CameraIntrinsicsModelType::PINHOLE_RADIAL_TANGENTIAL:
      coefficients({0.1, 0.02, 0.005, 0.002, 0.002});
      break;
    case CameraIntrinsicsModelType::FOV:
      K[i++] = U(0.5, 1.0);
      break;
    case CameraIntrinsicsModelType::DIVISION_UNDISTORTION:
      K[i++] = U(-2e-7, -5e-8);
      break;
    case CameraIntrinsicsModelType::DOUBLE_SPHERE:
      K[i++] = U(-0.2, 0.2);
      K[i++] = U(0.4, 0.7);
      break;
    case CameraIntrinsicsModelType::EXTENDED_UNIFIED:
      K[i++] = U(0.4, 0.7);
      K[i++] = U(0.8, 1.2);
      break;
    case CameraIntrinsicsModelType::FULL_OPENCV:
      coefficients({0.1, 0.02, 0.002, 0.002, 0.005, 0.02, 0.005, 0.002});
      break;
    case CameraIntrinsicsModelType::FISHEYE:
      coefficients({0.05, 0.01, 0.002, 5e-4});
      break;
    case CameraIntrinsicsModelType::THIN_PRISM_FISHEYE:
      coefficients({0.05, 0.01, 0.002, 0.002, 0.002, 5e-4, 0.002, 0.002});
      break;
    case CameraIntrinsicsModelType::RAD_TAN_THIN_PRISM_FISHEYE:
      coefficients({0.05, 0.01, 0.002, 5e-4, 1e-4, 5e-5, 0.002, 0.002, 0.002,
                    5e-4, 0.002, 5e-4});
      break;
    default:
      break;
  }
}

ProjectionData MakeData(const CameraIntrinsicsModelType type) {
  std::mt19937_64 rng(31 + static_cast<int>(type));
  const auto U = [&rng](const double a, const double b) {
    return std::uniform_real_distribution<double>(a, b)(rng);
  };
  ProjectionData d;
  d.K.resize(kStride * kNumCameras);
  for (int c = 0; c < kNumCameras; ++c) {
    RandomCamera(type, rng, &d.K[kStride * c]);
    if (type == CameraIntrinsicsModelType::FOV) {
      d.tan_half_omega.push_back(std::tan(d.K[kStride * c + 4] / 2.0));
    }
  }
  for (int o = 0; o < kNumObs; ++o) {
    const double z = U(2.0, 20.0);
    d.q.push_back(z * U(-0.6, 0.6));
    d.q.push_back(z * U(-0.4, 0.4));
    d.q.push_back(z);
    d.cam.push_back(static_cast<int>(rng() % kNumCameras));
  }
  return d;
}

// Where the intrinsics of the lanes come from: one camera per lane, all lanes
// the camera of the first observation, or one per lane with tan(omega / 2) of
// FOV cached per camera.
enum class Source { kPerLane, kShared, kCachedTan };

// Gathers four observations and projects them.
template <class Model, ProjectionOutput kOutput, ProjectionGuard kGuard,
          Source kSource>
THEIA_AVX2 __attribute__((noinline)) void KernelLoop(const ProjectionData& d) {
  theia::avx2::IntrinsicsAvx2<Model> intrinsics;
  theia::avx2::ProjectionAvx2<Model::kIntrinsicsSize> out;
  if constexpr (kSource == Source::kShared) {
    theia::avx2::BroadcastIntrinsics(&d.K[0], &intrinsics);
  }
  const int n = d.num_obs();
  for (int o = 0; o + 4 <= n; o += 4) {
    if constexpr (kSource != Source::kShared) {
      const double* K[4];
      for (int l = 0; l < 4; ++l) K[l] = &d.K[kStride * d.cam[o + l]];
      if constexpr (kSource == Source::kCachedTan) {
        double t[4];
        for (int l = 0; l < 4; ++l) t[l] = d.tan_half_omega[d.cam[o + l]];
        theia::avx2::LoadIntrinsics(K, &intrinsics, t);
      } else {
        theia::avx2::LoadIntrinsics(K, &intrinsics);
      }
    }
    const double* q = &d.q[3 * o];
    const __m256d qx = _mm256_set_pd(q[9], q[6], q[3], q[0]);
    const __m256d qy = _mm256_set_pd(q[10], q[7], q[4], q[1]);
    const __m256d qz = _mm256_set_pd(q[11], q[8], q[5], q[2]);
    theia::avx2::ProjectAvx2<kOutput, kGuard>(intrinsics, qx, qy, qz, &out);
    EscapeMemory(&out);
  }
}

// ----------------------------------------------------------------------------
// Agreement with the production functions.
// ----------------------------------------------------------------------------
struct Agreement {
  double worst = 0.0;
  int mismatches = 0;
};

double GroupError(const double* a, const double* b, const int n) {
  double scale = 0.0, diff = 0.0;
  for (int i = 0; i < n; ++i) {
    scale = std::max(scale, std::abs(a[i]));
    diff = std::max(diff, std::abs(a[i] - b[i]));
  }
  return diff == 0.0 ? 0.0 : diff / scale;
}

template <class Model, ProjectionOutput kOutput, ProjectionGuard kGuard>
THEIA_AVX2 void Agree(const ProjectionData& d, Agreement* a) {
  constexpr int N = Model::kIntrinsicsSize;
  constexpr bool kJk = kOutput == ProjectionOutput::kPixelJqJk;
  const CameraIntrinsicsModelType type = Model().Type();
  theia::avx2::IntrinsicsAvx2<Model> intrinsics;
  theia::avx2::ProjectionAvx2<N> out;
  for (int o = 0; o + 4 <= d.num_obs(); o += 4) {
    const double* K[4];
    for (int l = 0; l < 4; ++l) K[l] = &d.K[kStride * d.cam[o + l]];
    theia::avx2::LoadIntrinsics(K, &intrinsics);
    const double* q = &d.q[3 * o];
    const int valid = theia::avx2::ProjectAvx2<kOutput, kGuard>(
        intrinsics, _mm256_set_pd(q[9], q[6], q[3], q[0]),
        _mm256_set_pd(q[10], q[7], q[4], q[1]),
        _mm256_set_pd(q[11], q[8], q[5], q[2]), &out);
    alignas(32) double px[4], py[4], jq[6][4], jk[2][N][4];
    _mm256_store_pd(px, out.px);
    _mm256_store_pd(py, out.py);
    for (int i = 0; i < 6; ++i) _mm256_store_pd(jq[i], out.jq[i / 3][i % 3]);
    if constexpr (kJk) {
      for (int i = 0; i < 2; ++i) {
        for (int j = 0; j < N; ++j) _mm256_store_pd(jk[i][j], out.jk[i][j]);
      }
    }
    for (int l = 0; l < 4; ++l) {
      ScalarResult r;
      if constexpr (kGuard == ProjectionGuard::kFastBundleAdjuster) {
        CallFast(type, K[l], q + 3 * l, true, &r);
      } else if constexpr (kGuard == ProjectionGuard::kFastRigBundleAdjuster) {
        CallRig(type, K[l], q + 3 * l, true, &r);
      } else {
        CallIntrinsics(type, K[l], q + 3 * l, true, true, &r);
      }
      if (r.valid != (((valid >> l) & 1) != 0)) {
        ++a->mismatches;
        continue;
      }
      // Unguarded zero depth gives non finite values in both.
      if (!r.valid || !std::isfinite(r.pix[0] + r.pix[1])) continue;
      const double pix[2] = {px[l], py[l]};
      a->worst = std::max(a->worst, GroupError(r.pix, pix, 2));
      double kq[6];
      for (int i = 0; i < 6; ++i) kq[i] = jq[i][l];
      a->worst = std::max(a->worst, GroupError(r.jq, kq, 6));
      if constexpr (kJk) {
        double s[2 * N], k[2 * N];
        for (int j = 0; j < N; ++j) {
          s[j] = r.jk[j];
          s[N + j] = r.jk[kStride + j];
          k[j] = jk[0][j][l];
          k[N + j] = jk[1][j][l];
        }
        a->worst = std::max(a->worst, GroupError(s, k, 2 * N));
      }
    }
  }
}

// The benchmark points plus points around the guards. None is within 1e-4 of
// the optical axis, where FISHEYE depends on the version of the scalar code.
ProjectionData CheckData(ProjectionData d) {
  const double special[][3] = {
      {0.3, 0.2, -2.0},   {3.0, -2.0, 0.1},  {0.3, 0.2, 0.0},
      {0.3, 0.2, 1e-13},  {1e-3, 1e-3, 2.0}, {5e-5, 0.0, 5e-5},
      {0.0, 1e-13, 1e-13}, {50.0, 40.0, 1.0}};
  for (const auto& p : special) {
    for (int k = 0; k < 3; ++k) d.q.push_back(p[k]);
    d.cam.push_back(static_cast<int>(d.cam.size()) % kNumCameras);
  }
  return d;
}

template <class Model>
bool CheckModel(const char* name, const ProjectionData& data) {
  const ProjectionData d = CheckData(data);
  Agreement fast, rig, intrinsics;
  Agree<Model, ProjectionOutput::kPixelJq,
        ProjectionGuard::kFastBundleAdjuster>(d, &fast);
  Agree<Model, ProjectionOutput::kPixelJq,
        ProjectionGuard::kFastRigBundleAdjuster>(d, &rig);
  Agree<Model, ProjectionOutput::kPixelJqJk,
        ProjectionGuard::kFastIntrinsicsBundleAdjuster>(d, &intrinsics);
  bool ok = true;
  for (const Agreement* a : {&fast, &rig, &intrinsics}) {
    ok = ok && a->mismatches == 0 && a->worst <= 1e-12;
  }
  std::printf(
      "%-28s fast %.1e/%d  rig %.1e/%d  intrinsics %.1e/%d  %s\n", name,
      fast.worst, fast.mismatches, rig.worst, rig.mismatches, intrinsics.worst,
      intrinsics.mismatches, ok ? "PASS" : "FAIL");
  return ok;
}

// ----------------------------------------------------------------------------
// Timing. All variants are sampled round robin and the minimum is kept.
// ----------------------------------------------------------------------------
struct Row {
  std::string model;
  // scalar, kernel, kernel with shared intrinsics; residual, Jq, Jq+JK.
  std::function<void()> pass[3][3];
  double ns[3][3];
};

template <class Model, Source kPerLane = Source::kPerLane>
void AddRow(const char* name, const ProjectionData& d, ScalarResult* ring,
            std::vector<Row>* rows) {
  constexpr auto kPixel = ProjectionOutput::kPixel;
  constexpr auto kJq = ProjectionOutput::kPixelJq;
  constexpr auto kJk = ProjectionOutput::kPixelJqJk;
  constexpr auto kFast = ProjectionGuard::kFastBundleAdjuster;
  constexpr auto kIntr = ProjectionGuard::kFastIntrinsicsBundleAdjuster;
  const CameraIntrinsicsModelType type = Model().Type();
  Row r;
  r.model = name;
  r.pass[0][0] = [&d, ring, type] { LoopFast(type, d, false, ring); };
  r.pass[0][1] = [&d, ring, type] { LoopFast(type, d, true, ring); };
  r.pass[0][2] = [&d, ring, type] { LoopIntrinsics(type, d, ring); };
  constexpr auto kOne = Source::kShared;
  r.pass[1][0] = [&d] { KernelLoop<Model, kPixel, kFast, kPerLane>(d); };
  r.pass[1][1] = [&d] { KernelLoop<Model, kJq, kFast, kPerLane>(d); };
  r.pass[1][2] = [&d] { KernelLoop<Model, kJk, kIntr, kPerLane>(d); };
  r.pass[2][0] = [&d] { KernelLoop<Model, kPixel, kFast, kOne>(d); };
  r.pass[2][1] = [&d] { KernelLoop<Model, kJq, kFast, kOne>(d); };
  r.pass[2][2] = [&d] { KernelLoop<Model, kJk, kIntr, kOne>(d); };
  for (auto& variant : r.ns) {
    for (double& ns : variant) ns = 1e300;
  }
  rows->push_back(r);
}

void Time(std::vector<Row>& rows, const int rounds) {
  for (int round = 0; round < rounds; ++round) {
    for (Row& r : rows) {
      for (int v = 0; v < 3; ++v) {
        for (int w = 0; w < 3; ++w) {
          r.pass[v][w]();  // warm up
          const auto t0 = std::chrono::steady_clock::now();
          r.pass[v][w]();
          r.pass[v][w]();
          const auto t1 = std::chrono::steady_clock::now();
          r.ns[v][w] = std::min(
              r.ns[v][w],
              std::chrono::duration<double, std::nano>(t1 - t0).count() /
                  (2 * kNumObs));
        }
      }
    }
  }
  std::printf("\nns per observation, speedup over the production function\n");
  std::printf("%-28s %-26s %-26s %-26s %s\n", "", "residual", "residual+Jq",
              "residual+Jq+JK", "shared K, ns");
  std::printf("%-28s %-26s %-26s %-26s %s\n", "model",
              "scalar  kernel    x", "scalar  kernel    x",
              "scalar  kernel    x", "res    Jq  Jq+JK");
  for (const Row& r : rows) {
    std::printf("%-28s", r.model.c_str());
    for (int w = 0; w < 3; ++w) {
      std::printf(" %6.2f %7.2f %5.2f     ", r.ns[0][w], r.ns[1][w],
                  r.ns[0][w] / r.ns[1][w]);
    }
    std::printf("%5.2f %5.2f %6.2f\n", r.ns[2][0], r.ns[2][1], r.ns[2][2]);
  }
}

}  // namespace
}  // namespace ba_kernels

// Usage: camera_projection_bench [rounds] (default 200). Exit code 1 if a
// kernel disagrees with a production function.
int main(int argc, char** argv) {
  using namespace ba_kernels;
  if (!theia::avx2::CpuSupportsAvx2Fma()) {
    std::printf("This benchmark needs AVX2 and FMA.\n");
    return 1;
  }
  const int rounds = argc > 1 ? std::atoi(argv[1]) : 200;

  std::vector<ProjectionData> data;
  data.reserve(16);
  static ScalarResult ring[kRing];
  std::vector<Row> rows;
  bool ok = true;
  std::printf("== Kernels against the solver functions ==\n");
  std::printf("worst relative error / lanes with a different validity\n");
#define BA_MODEL(NAME, MODEL)                                        \
  data.push_back(MakeData(CameraIntrinsicsModelType::NAME));         \
  ok &= CheckModel<theia::MODEL>(#NAME, data.back());                \
  AddRow<theia::MODEL>(#NAME, data.back(), ring, &rows);
  THEIA_AVX2_CAMERA_MODEL_LIST(BA_MODEL)
#undef BA_MODEL
  data.push_back(MakeData(CameraIntrinsicsModelType::FOV));
  AddRow<theia::FOVCameraModel, Source::kCachedTan>("FOV, cached tan",
                                                    data.back(), ring, &rows);
  if (!ok) return 1;
  Time(rows, rounds);
  return 0;
}
