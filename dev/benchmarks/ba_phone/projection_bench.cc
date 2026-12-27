// Micro benchmark of the SIMD projection kernels against the scalar code:
// world to camera, projection, residual and the Jacobian by the point, per
// observation, for observations of many cameras in random order.
//   projection_bench [rounds]
// The header works on x86-64 (AVX2) and aarch64 (NEON).
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>

#include <Eigen/Geometry>

#include "theia/sfm/bundle_adjustment/analytic_reprojection_error.h"
#include "theia/sfm/bundle_adjustment/camera_projection_avx2.h"
#include "theia/sfm/bundle_adjustment/reprojection_batch_avx2.h"

#ifdef THEIA_SIMD_MATH

namespace theia {
namespace {

struct Cam {
  double pose[12];  // R row major, then c
  double K[16];
};
struct Data {
  std::vector<Cam> cams;
  std::vector<int> cam;
  std::vector<double> X, Y, Z, u, v;
};
// ex, ey, Jq[6], Jp[6]
struct alignas(32) Out {
  double v[14][4];
};

double U(std::mt19937_64& rng, const double lo, const double hi) {
  return std::uniform_real_distribution<double>(lo, hi)(rng);
}

template <class Model>
Data Make(const int num_cams, const int num_obs) {
  std::mt19937_64 rng(7);
  Data d;
  d.cams.resize(num_cams);
  for (Cam& c : d.cams) {
    const Eigen::Vector3d w(U(rng, -.1, .1), U(rng, -.1, .1), U(rng, -.1, .1));
    const Eigen::Matrix<double, 3, 3, Eigen::RowMajor> R =
        Eigen::AngleAxisd(w.norm(), w.normalized()).toRotationMatrix();
    std::copy(R.data(), R.data() + 9, c.pose);
    for (int i = 9; i < 12; ++i) c.pose[i] = U(rng, -1, 1);
    for (double& k : c.K) k = U(rng, -1e-3, 1e-3);
    c.K[0] = U(rng, 800, 1600);
    c.K[1] = U(rng, .95, 1.05);
    c.K[Model::kIntrinsicsSize > 8 ? 3 : 2] = U(rng, 600, 680);
    c.K[Model::kIntrinsicsSize > 8 ? 4 : 3] = U(rng, 440, 520);
  }
  for (int o = 0; o < num_obs; ++o) {
    d.cam.push_back(rng() % num_cams);
    d.X.push_back(U(rng, -2, 2));
    d.Y.push_back(U(rng, -2, 2));
    d.Z.push_back(U(rng, 4, 10));
    d.u.push_back(U(rng, 100, 1200));
    d.v.push_back(U(rng, 100, 900));
  }
  return d;
}

template <class Model, bool kJacobian>
__attribute__((noinline)) void RunScalar(const Data& d, const int n, Out* out) {
  for (int o = 0; o < n; ++o) {
    const Cam& c = d.cams[d.cam[o]];
    const double* R = c.pose;
    const double dx = d.X[o] - R[9], dy = d.Y[o] - R[10], dz = d.Z[o] - R[11];
    double q[3];
    for (int i = 0; i < 3; ++i) {
      q[i] = R[3 * i] * dx + R[3 * i + 1] * dy + R[3 * i + 2] * dz;
    }
    double pix[2] = {0, 0};
    // Jq and JK go together, as in ProjectGenericCamera of the bundle adjuster.
    // (For PINHOLE the solvers have their own, cheaper, scalar function.)
    analytic::Mat23 J;
    analytic::Mat2N<Model::kIntrinsicsSize> JK;
    analytic::AnalyticModel<Model>::Project(c.K,
                                            q,
                                            pix,
                                            kJacobian ? &J : nullptr,
                                            kJacobian ? &JK : nullptr);
    Out& result = out[o / 4];
    const int l = o % 4;
    result.v[0][l] = pix[0] - d.u[o];
    result.v[1][l] = pix[1] - d.v[o];
    if (kJacobian) {
      const double jq[6] = {
          J(0, 0), J(0, 1), J(0, 2), J(1, 0), J(1, 1), J(1, 2)};
      for (int r = 0; r < 2; ++r) {
        for (int k = 0; k < 3; ++k) {
          result.v[2 + 3 * r + k][l] = jq[3 * r + k];
          result.v[8 + 3 * r + k][l] = jq[3 * r] * R[k] +
                                       jq[3 * r + 1] * R[3 + k] +
                                       jq[3 * r + 2] * R[6 + k];
        }
      }
    }
  }
}

template <class Model, bool kJacobian>
THEIA_AVX2 __attribute__((noinline, flatten)) void RunKernel(const Data& d,
                                                             const int n,
                                                             Out* out) {
  avx2::IntrinsicsAvx2<Model> K;
  avx2::ProjectionAvx2<Model::kIntrinsicsSize> proj;
  for (int o = 0; o + 3 < n; o += 4) {
    const double* pose[4];
    const double* intrinsics[4];
    for (int l = 0; l < 4; ++l) {
      pose[l] = d.cams[d.cam[o + l]].pose;
      intrinsics[l] = d.cams[d.cam[o + l]].K;
    }
    avx2::LoadIntrinsics(intrinsics, &K);
    avx2::Poses4 poses;
    avx2::LoadPoses(pose, &poses);
    __m256d q[3];
    avx2::WorldToCamera(poses,
                        _mm256_loadu_pd(&d.X[o]),
                        _mm256_loadu_pd(&d.Y[o]),
                        _mm256_loadu_pd(&d.Z[o]),
                        q);
    avx2::ProjectAvx2<kJacobian ? avx2::ProjectionOutput::kPixelJq
                                : avx2::ProjectionOutput::kPixel>(
        K, q[0], q[1], q[2], &proj);
    Out& result = out[o / 4];
    _mm256_store_pd(result.v[0], proj.px - _mm256_loadu_pd(&d.u[o]));
    _mm256_store_pd(result.v[1], proj.py - _mm256_loadu_pd(&d.v[o]));
    if constexpr (kJacobian) {
      __m256d jp[2][3];
      avx2::PointJacobian(proj.jq, poses.R, jp);
      for (int r = 0; r < 2; ++r) {
        for (int k = 0; k < 3; ++k) {
          _mm256_store_pd(result.v[2 + 3 * r + k], proj.jq[r][k]);
          _mm256_store_pd(result.v[8 + 3 * r + k], jp[r][k]);
        }
      }
    }
  }
}

double Time(void (*fn)(const Data&, int, Out*),
            const Data& d,
            Out* out,
            const int reps) {
  const int n = d.cam.size();
  const auto t0 = std::chrono::steady_clock::now();
  for (int r = 0; r < reps; ++r) {
    fn(d, n, out);
    asm volatile("" : : "g"(out) : "memory");
  }
  return std::chrono::duration<double, std::nano>(
             std::chrono::steady_clock::now() - t0)
             .count() /
         (static_cast<double>(reps) * n);
}

template <class Model>
void Bench(const char* name, const int rounds) {
  for (const bool large : {false, true}) {
    const int num_obs = large ? 200000 : 256;
    const Data d = Make<Model>(large ? 248 : 16, num_obs);
    std::vector<Out> a(num_obs / 4), b(num_obs / 4);
    double worst = 0.0;
    RunScalar<Model, true>(d, num_obs, a.data());
    RunKernel<Model, true>(d, num_obs, b.data());
    const int groups[4] = {0, 2, 8, 14};
    for (int o = 0; o < num_obs; ++o) {
      for (int g = 0; g < 3; ++g) {
        double scale = 0, diff = 0;
        for (int k = groups[g]; k < groups[g + 1]; ++k) {
          scale = std::max(scale, std::abs(a[o / 4].v[k][o % 4]));
          diff = std::max(
              diff, std::abs(a[o / 4].v[k][o % 4] - b[o / 4].v[k][o % 4]));
        }
        worst = std::max(worst, diff / std::max(scale, 1e-300));
      }
    }
    void (*fn[4])(const Data&, int, Out*) = {RunScalar<Model, false>,
                                             RunKernel<Model, false>,
                                             RunScalar<Model, true>,
                                             RunKernel<Model, true>};
    std::vector<double> t[4];
    for (int r = 0; r < rounds; ++r) {
      for (int i = 0; i < 4; ++i) {
        t[i].push_back(Time(fn[i], d, a.data(), large ? 1 : 400));
      }
    }
    double m[4];
    for (int i = 0; i < 4; ++i) {
      std::sort(t[i].begin(), t[i].end());
      m[i] = t[i][t[i].size() / 2];
    }
    std::printf(
        "PROJ model=%s set=%s residual_ns scalar=%.2f kernel=%.2f x%.2f | "
        "jacobian_ns scalar=%.2f kernel=%.2f x%.2f | max_rel_diff=%.2g\n",
        name,
        large ? "large" : "cached",
        m[0],
        m[1],
        m[0] / m[1],
        m[2],
        m[3],
        m[2] / m[3],
        worst);
  }
}

}  // namespace
}  // namespace theia

int main(int argc, char** argv) {
  using namespace theia;
  const int rounds = argc > 1 ? std::atoi(argv[1]) : 51;
  Bench<PinholeCameraModel>("PINHOLE", rounds);
  Bench<FisheyeCameraModel>("FISHEYE", rounds);
  Bench<FullOpenCVCameraModel>("FULL_OPENCV", rounds);
  return 0;
}

#else
int main() { return 0; }
#endif
