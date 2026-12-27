// Copyright (C) 2026 TheiaSfM Contributors.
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

// The solvers with the SIMD kernels against the same solvers with the scalar
// loops, on the same scene, for every camera model of the native bundle
// adjusters.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <random>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "gtest/gtest.h"

#include "theia/opt/block_sparse_cholesky.h"
#include "theia/sfm/bundle_adjustment/bundle_adjustment.h"
#include "theia/sfm/bundle_adjustment/fast_bal_solver.h"
#include "theia/sfm/bundle_adjustment/simd_math_avx2.h"
#include "theia/sfm/camera/camera.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/rig/camera_rig.h"

#ifdef THEIA_SIMD_MATH

namespace theia {
namespace {

using Model = CameraIntrinsicsModelType;

const std::vector<Model> kModels = {Model::PINHOLE,
                                    Model::PINHOLE_RADIAL_TANGENTIAL,
                                    Model::FISHEYE,
                                    Model::FOV,
                                    Model::DIVISION_UNDISTORTION,
                                    Model::DOUBLE_SPHERE,
                                    Model::EXTENDED_UNIFIED,
                                    Model::FULL_OPENCV,
                                    Model::RADIAL_FISHEYE,
                                    Model::THIN_PRISM_FISHEYE,
                                    Model::RAD_TAN_THIN_PRISM_FISHEYE};

class Random {
 public:
  double U(const double lo, const double hi) {
    return lo + (hi - lo) * (static_cast<double>(rng_() >> 11) * 0x1.0p-53);
  }
  Eigen::Vector3d U3(const double s) {
    const double a = U(-s, s), b = U(-s, s), c = U(-s, s);
    return Eigen::Vector3d(a, b, c);
  }
  uint64_t Index(const int n) { return rng_() % n; }

 private:
  std::mt19937_64 rng_{1234};
};

void SetupCamera(const Model model, Camera* camera) {
  camera->SetCameraIntrinsicsModelType(model);
  camera->SetImageSize(1920, 1440);
  camera->SetFocalLength(800);
  camera->SetPrincipalPoint(960, 720);
  double* k = camera->mutable_intrinsics();
  const bool skew = model == Model::PINHOLE ||
                    model == Model::PINHOLE_RADIAL_TANGENTIAL ||
                    model == Model::FISHEYE || model == Model::DOUBLE_SPHERE ||
                    model == Model::EXTENDED_UNIFIED;
  double* extra = k + (skew ? 5 : 4);
  const int num_extra =
      camera->CameraIntrinsics()->NumParameters() - (skew ? 5 : 4);
  switch (model) {
    case Model::FOV:
      extra[0] = 0.5;
      break;
    case Model::DIVISION_UNDISTORTION:
      extra[0] = -5e-8;
      break;
    case Model::DOUBLE_SPHERE:
      extra[0] = -0.1;
      extra[1] = 0.55;
      break;
    case Model::EXTENDED_UNIFIED:
      extra[0] = 0.55;
      extra[1] = 1.1;
      break;
    default: {
      const double values[4] = {0.01, -0.002, 0.0005, -0.0002};
      for (int i = 0; i < num_extra; ++i) extra[i] = values[i % 4];
    }
  }
}

// Observes the point in the given views with noise and some outliers, then
// perturbs it.
void AddPoint(const Eigen::Vector3d& X,
              const std::vector<ViewId>& views,
              const bool covariance,
              Random* random,
              Reconstruction* reconstruction) {
  const TrackId t = reconstruction->AddTrack();
  reconstruction->MutableTrack(t)->SetPoint(X.homogeneous());
  for (const ViewId v : views) {
    Eigen::Vector2d pixel;
    if (reconstruction->View(v)->Camera().ProjectPoint(X.homogeneous(),
                                                       &pixel) <= 0) {
      continue;
    }
    const double noise = random->Index(20) == 0 ? 8.0 : 0.7;
    pixel[0] += random->U(-noise, noise);
    pixel[1] += random->U(-noise, noise);
    Feature feature(pixel);
    if (covariance) {
      feature.covariance_ << random->U(0.5, 2.0), 0.1, 0.1, random->U(0.5, 2.0);
    }
    reconstruction->AddObservation(v, t, feature);
  }
  const Eigen::Vector3d noisy = X + random->U3(0.05);
  reconstruction->MutableTrack(t)->SetPoint(noisy.homogeneous());
  reconstruction->MutableTrack(t)->SetEstimated(true);
}

// Cameras along x, each track seen by six neighbours.
void MakeScene(const std::vector<Model>& models,
               const bool shared_intrinsics,
               const bool covariance,
               Reconstruction* reconstruction) {
  Random random;
  const int kCameras = 24, kPoints = 700, kTrackLength = 6;
  std::vector<ViewId> views;
  for (int i = 0; i < kCameras; ++i) {
    const std::string name = std::to_string(i);
    const ViewId v = shared_intrinsics
                         ? reconstruction->AddView(name, 0, i)
                         : reconstruction->AddView(name, i, i);
    Camera* camera = reconstruction->MutableView(v)->MutableCamera();
    SetupCamera(models[shared_intrinsics ? 0 : i % models.size()], camera);
    const double a = random.U(-0.2, 0.2), b = random.U(-0.2, 0.2);
    camera->SetPosition(Eigen::Vector3d(0.2 * i, a, b));
    camera->SetOrientationFromAngleAxis(random.U3(0.05));
    reconstruction->MutableView(v)->SetEstimated(true);
    views.push_back(v);
  }
  for (int p = 0; p < kPoints; ++p) {
    const int start =
        static_cast<int>(random.Index(kCameras - kTrackLength + 1));
    const std::vector<ViewId> observers(views.begin() + start,
                                        views.begin() + start + kTrackLength);
    const double x = 0.2 * (start + 0.5 * kTrackLength) + random.U(-1, 1);
    const double y = random.U(-2, 2), z = random.U(4, 10);
    AddPoint(Eigen::Vector3d(x, y, z), observers, covariance, &random,
             reconstruction);
  }
  for (int i = 2; i < kCameras; ++i) {
    Camera* camera = reconstruction->MutableView(views[i])->MutableCamera();
    camera->SetPosition(camera->GetPosition() + random.U3(0.02));
    camera->SetOrientationFromAngleAxis(
        camera->GetOrientationAsAngleAxis() + random.U3(0.004));
  }
}

// A rig of four sensors moving along x.
void MakeRigScene(const Model model, Reconstruction* reconstruction) {
  Random random;
  const int kCaptures = 12, kPoints = 500, kSensors = 4, kLength = 3;
  CameraRig rig("rig");
  for (int s = 0; s < kSensors; ++s) {
    rig.AddSensor("s" + std::to_string(s),
                  Eigen::Vector3d(0.15 * (s % 2), 0.15 * (s / 2), 0.0),
                  random.U3(0.05));
  }
  const RigId rig_id = reconstruction->AddCameraRig(rig);
  std::vector<std::vector<ViewId>> views(kCaptures);
  std::vector<CaptureId> ids;
  std::vector<Eigen::Vector3d> positions, rotations;
  const auto set_capture = [&](const int i,
                               const Eigen::Vector3d& c,
                               const Eigen::Vector3d& w) {
    RigCapture* capture = reconstruction->MutableRigCapture(ids[i]);
    capture->SetPosition(c);
    capture->SetOrientationFromAngleAxis(w);
    capture->SetEstimated(true);
    const Eigen::Matrix3d R =
        Eigen::AngleAxisd(w.norm(), w.normalized()).toRotationMatrix();
    for (int s = 0; s < kSensors; ++s) {
      const RigSensor* sensor =
          reconstruction->GetCameraRig(rig_id)->GetSensor(s);
      Camera* camera =
          reconstruction->MutableView(views[i][s])->MutableCamera();
      camera->SetPosition(c + R.transpose() * sensor->position);
      camera->SetOrientationFromRotationMatrix(
          sensor->GetOrientationAsRotationMatrix() * R);
    }
  };
  for (int i = 0; i < kCaptures; ++i) {
    std::map<RigCameraId, std::string> names;
    for (int s = 0; s < kSensors; ++s) {
      names[s] = std::to_string(i) + "_" + std::to_string(s);
    }
    ids.push_back(reconstruction->AddRigCapture(rig_id, i, names));
    for (int s = 0; s < kSensors; ++s) {
      const ViewId v =
          reconstruction->GetRigCapture(ids[i])->ViewIdForCamera(s);
      views[i].push_back(v);
      SetupCamera(model, reconstruction->MutableView(v)->MutableCamera());
      reconstruction->MutableView(v)->SetEstimated(true);
    }
    const double a = random.U(-0.2, 0.2), b = random.U(-0.2, 0.2);
    positions.emplace_back(0.2 * i, a, b);
    rotations.push_back(random.U3(0.05));
    set_capture(i, positions[i], rotations[i]);
  }
  for (int p = 0; p < kPoints; ++p) {
    const int start = static_cast<int>(random.Index(kCaptures - kLength + 1));
    std::vector<ViewId> observers;
    for (int k = 0; k < kLength; ++k) {
      const int s = static_cast<int>(random.Index(kSensors));
      observers.push_back(views[start + k][s]);
      observers.push_back(views[start + k][(s + 1) % kSensors]);
    }
    const double x = 0.2 * (start + 0.5 * kLength) + random.U(-1, 1);
    const double y = random.U(-2, 2), z = random.U(4, 10);
    AddPoint(Eigen::Vector3d(x, y, z), observers, false, &random,
             reconstruction);
  }
  for (int i = 2; i < kCaptures; ++i) {
    set_capture(i,
                positions[i] + random.U3(0.02),
                rotations[i] + random.U3(0.004));
  }
}

struct Result {
  BundleAdjustmentSummary summary;
  std::vector<double> parameters;  // cameras and points
};

void Collect(const Reconstruction& reconstruction, Result* result) {
  std::vector<ViewId> views = reconstruction.ViewIds();
  std::sort(views.begin(), views.end());
  for (const ViewId v : views) {
    const Camera& camera = reconstruction.View(v)->Camera();
    for (int i = 0; i < 3; ++i) {
      result->parameters.push_back(camera.GetPosition()[i]);
      result->parameters.push_back(camera.GetOrientationAsAngleAxis()[i]);
    }
    const int n = camera.CameraIntrinsics()->NumParameters();
    for (int i = 0; i < n; ++i) {
      result->parameters.push_back(camera.intrinsics()[i]);
    }
  }
  std::vector<TrackId> tracks = reconstruction.TrackIds();
  std::sort(tracks.begin(), tracks.end());
  for (const TrackId t : tracks) {
    const Eigen::Vector3d X =
        reconstruction.Track(t)->Point().hnormalized();
    for (int i = 0; i < 3; ++i) result->parameters.push_back(X[i]);
  }
}

BundleAdjustmentOptions Options() {
  BundleAdjustmentOptions options;
  options.num_threads = 2;
  options.max_num_iterations = 6;
  options.function_tolerance = 0.0;
  options.gradient_tolerance = 0.0;
  options.parameter_tolerance = 0.0;
  options.use_inner_iterations = false;
  return options;
}

void ExpectEqual(const Result& kernel,
                 const Result& scalar,
                 const std::string& name) {
  EXPECT_TRUE(kernel.summary.success) << name;
  EXPECT_TRUE(scalar.summary.success) << name;
  EXPECT_LT(scalar.summary.final_cost, 0.5 * scalar.summary.initial_cost)
      << name;
  EXPECT_NEAR(kernel.summary.initial_cost,
              scalar.summary.initial_cost,
              1e-10 * scalar.summary.initial_cost)
      << name;
  EXPECT_NEAR(kernel.summary.final_cost,
              scalar.summary.final_cost,
              1e-7 * scalar.summary.final_cost)
      << name;
  ASSERT_EQ(kernel.parameters.size(), scalar.parameters.size()) << name;
  double worst = 0.0;
  for (size_t i = 0; i < scalar.parameters.size(); ++i) {
    worst = std::max(
        worst,
        std::abs(kernel.parameters[i] - scalar.parameters[i]) /
            std::max(1.0, std::abs(scalar.parameters[i])));
  }
  EXPECT_LT(worst, 1e-5) << name;
  std::printf("    %-40s cost %.10g / %.10g, parameters %.1e\n",
              name.c_str(),
              kernel.summary.final_cost,
              scalar.summary.final_cost,
              worst);
}

void CompareScene(const std::vector<Model>& models,
                  const bool shared_intrinsics,
                  const bool covariance,
                  const BundleAdjustmentOptions& options,
                  const std::string& name) {
  Result results[2];
  for (const bool kernels : {false, true}) {
    avx2::SetKernelsEnabledForTesting(kernels);
    Reconstruction reconstruction;
    MakeScene(models, shared_intrinsics, covariance, &reconstruction);
    results[kernels].summary =
        BundleAdjustReconstruction(options, &reconstruction);
    Collect(reconstruction, &results[kernels]);
  }
  avx2::SetKernelsEnabledForTesting(true);
  ExpectEqual(results[1], results[0], name);
}

std::string Name(const Model model) {
  return "model " + std::to_string(static_cast<int>(model));
}

TEST(SimdKernelsSolver, FixedIntrinsics) {
  for (const Model model : kModels) {
    CompareScene({model}, false, false, Options(), Name(model));
  }
}

TEST(SimdKernelsSolver, PerCameraIntrinsics) {
  BundleAdjustmentOptions options = Options();
  options.intrinsics_to_optimize =
      OptimizeIntrinsicsType::FOCAL_LENGTH_RADIAL_DISTORTION;
  for (const Model model : kModels) {
    CompareScene({model}, false, false, options, Name(model));
  }
}

TEST(SimdKernelsSolver, SharedIntrinsics) {
  BundleAdjustmentOptions options = Options();
  options.intrinsics_to_optimize =
      OptimizeIntrinsicsType::FOCAL_LENGTH_RADIAL_DISTORTION;
  for (const Model model : kModels) {
    CompareScene({model}, true, false, options, Name(model));
  }
}

TEST(SimdKernelsSolver, Rig) {
  for (const Model model : kModels) {
    Result results[2];
    for (const bool kernels : {false, true}) {
      avx2::SetKernelsEnabledForTesting(kernels);
      Reconstruction reconstruction;
      MakeRigScene(model, &reconstruction);
      results[kernels].summary =
          BundleAdjustRigReconstruction(Options(), &reconstruction);
      Collect(reconstruction, &results[kernels]);
    }
    avx2::SetKernelsEnabledForTesting(true);
    ExpectEqual(results[1], results[0], Name(model));
  }
}

TEST(SimdKernelsSolver, MixedModelsAndCovariances) {
  const std::vector<Model> mixed = {
      Model::PINHOLE, Model::FISHEYE, Model::FULL_OPENCV};
  CompareScene(mixed, false, false, Options(), "mixed");
  CompareScene(mixed, false, true, Options(), "mixed, covariances");
  CompareScene({Model::PINHOLE}, false, true, Options(), "covariances");
  BundleAdjustmentOptions options = Options();
  options.intrinsics_to_optimize =
      OptimizeIntrinsicsType::FOCAL_LENGTH_RADIAL_DISTORTION;
  CompareScene(mixed, false, true, options, "mixed, intrinsics, covariances");
}

TEST(SimdKernelsSolver, Losses) {
  for (const LossFunctionType loss : {LossFunctionType::TRIVIAL,
                                      LossFunctionType::HUBER,
                                      LossFunctionType::SOFTLONE,
                                      LossFunctionType::CAUCHY,
                                      LossFunctionType::ARCTAN,
                                      LossFunctionType::TUKEY,
                                      LossFunctionType::TRUNCATED}) {
    BundleAdjustmentOptions options = Options();
    options.loss_function_type = loss;
    options.robust_loss_width = 20.0;
    const std::string name = "loss " + std::to_string(static_cast<int>(loss));
    CompareScene({Model::PINHOLE}, false, false, options, name);
    options.intrinsics_to_optimize =
        OptimizeIntrinsicsType::FOCAL_LENGTH_RADIAL_DISTORTION;
    CompareScene({Model::PINHOLE}, false, false, options, name + " intrinsics");
  }
}

// The solver of BAL files: a camera with f, k1, k2 per view.
TEST(SimdKernelsSolver, Bal) {
  Random random;
  const int kCameras = 20, kPoints = 600, kLength = 5;
  struct BalCamera {
    Eigen::Vector3d w, t;
  };
  std::vector<BalCamera> cameras(kCameras);
  for (BalCamera& camera : cameras) {
    camera.w = random.U3(0.05);
    const Eigen::Matrix3d R =
        Eigen::AngleAxisd(camera.w.norm(), camera.w.normalized())
            .toRotationMatrix();
    camera.t = -R * random.U3(1.5);
  }
  std::vector<Eigen::Vector3d> points(kPoints);
  std::string observations;
  char line[200];
  for (int p = 0; p < kPoints; ++p) {
    const double a = random.U(-2, 2), b = random.U(-2, 2);
    points[p] = Eigen::Vector3d(a, b, random.U(-10, -6));
    for (int k = 0; k < kLength; ++k) {
      const int i = (p + 3 * k) % kCameras;
      const Eigen::Vector3d& w = cameras[i].w;
      const Eigen::Vector3d P =
          Eigen::AngleAxisd(w.norm(), w.normalized()) * points[p] +
          cameras[i].t;
      const double x = -P[0] / P[2], y = -P[1] / P[2];
      const double r2 = x * x + y * y;
      const double d = 800.0 * (1.0 - 0.02 * r2 + 0.004 * r2 * r2);
      const double u = d * x + random.U(-0.7, 0.7);
      const double v = d * y + random.U(-0.7, 0.7);
      std::snprintf(line, sizeof(line), "%d %d %.10f %.10f\n", i, p, u, v);
      observations += line;
    }
  }
  const std::string path = "simd_kernels_bal.txt";  // in the working directory
  FILE* file = std::fopen(path.c_str(), "w");
  ASSERT_NE(file, nullptr) << path;
  std::fprintf(
      file, "%d %d %d\n", kCameras, kPoints, kPoints * kLength);
  std::fputs(observations.c_str(), file);
  for (const BalCamera& camera : cameras) {
    for (int k = 0; k < 3; ++k) {
      std::fprintf(file, "%.17g\n", camera.w[k] + random.U(-0.004, 0.004));
    }
    for (int k = 0; k < 3; ++k) {
      std::fprintf(file, "%.17g\n", camera.t[k] + random.U(-0.02, 0.02));
    }
    std::fprintf(file, "800\n-0.02\n0.004\n");
  }
  for (const Eigen::Vector3d& X : points) {
    for (int k = 0; k < 3; ++k) {
      std::fprintf(file, "%.17g\n", X[k] + random.U(-0.05, 0.05));
    }
  }
  std::fclose(file);

  for (const auto intrinsics :
       {OptimizeIntrinsicsType::NONE,
        OptimizeIntrinsicsType::FOCAL_LENGTH_RADIAL_DISTORTION}) {
    BundleAdjustmentOptions options = Options();
    options.intrinsics_to_optimize = intrinsics;
    Result results[2];
    for (const bool kernels : {false, true}) {
      avx2::SetKernelsEnabledForTesting(kernels);
      EXPECT_TRUE(
          BundleAdjustBALFile(path, options, &results[kernels].summary));
    }
    avx2::SetKernelsEnabledForTesting(true);
    ExpectEqual(results[1], results[0], "bal");
  }
  std::remove(path.c_str());
}

}  // namespace
}  // namespace theia

#endif  // THEIA_SIMD_MATH

namespace theia {
namespace {

// The threaded factorization of a dense and of a banded matrix against a dense
// LLT. On ARM64 the factor does not depend on the number of threads.
TEST(BlockSparseCholesky, ThreadedFactorize) {
  constexpr int kBlocks = 64;
  for (const int band : {kBlocks, 5}) {
    std::mt19937 rng(band);
    std::uniform_real_distribution<double> uniform(-1.0, 1.0);
    std::vector<std::pair<int, int>> edges;
    for (int i = 0; i < kBlocks; ++i) {
      for (int j = i + 1; j < std::min(kBlocks, i + band); ++j) {
        edges.emplace_back(i, j);
      }
    }
    opt::BlockSparseCholesky<double, 6> bsc;
    bsc.AnalyzePattern(kBlocks, edges);
    Eigen::MatrixXd A = Eigen::MatrixXd::Zero(6 * kBlocks, 6 * kBlocks);
    Eigen::VectorXd b(6 * kBlocks);
    for (int i = 0; i < b.size(); ++i) b[i] = uniform(rng);
    std::vector<opt::BlockSparseCholesky<double, 6>::BlockMat> blocks;
    for (const auto& e : edges) {
      opt::BlockSparseCholesky<double, 6>::BlockMat blk;
      for (int k = 0; k < 36; ++k) blk.data()[k] = uniform(rng);
      blocks.push_back(blk);
      A.block<6, 6>(6 * e.first, 6 * e.second) = blk;
      A.block<6, 6>(6 * e.second, 6 * e.first) = blk.transpose();
    }
    A.diagonal().array() += 6.0 * kBlocks;
    const Eigen::VectorXd expected = A.llt().solve(b);

    Eigen::VectorXd previous;
    for (const int num_threads : {1, 2, 6}) {
      bsc.ZeroValues();
      for (size_t e = 0; e < edges.size(); ++e) {
        bsc.AddBlock(edges[e].first, edges[e].second, blocks[e]);
      }
      for (int i = 0; i < kBlocks; ++i) {
        bsc.AddDiagonalBlock(i, A.block<6, 6>(6 * i, 6 * i));
      }
      ASSERT_TRUE(bsc.Factorize(num_threads));
      Eigen::VectorXd x(b.size());
      bsc.Solve(b.data(), x.data());
      EXPECT_LT((x - expected).norm(), 1e-12 * expected.norm())
          << "band " << band << ", threads " << num_threads;
#if defined(__aarch64__)
      if (num_threads == 6) {
        EXPECT_TRUE((x.array() == previous.array()).all()) << "band " << band;
      }
#endif
      previous = x;
    }
  }
}

}  // namespace
}  // namespace theia
