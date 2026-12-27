// End-to-end bundle adjustment benchmark on synthetic scenes (fixed seed).
// Usage: ba_phone_bench <scene> <threads> [dir for the BAL file] [--verbose]
// scene: bal, rig or <std|intr|shared|unordered>_<camera model>.
// THEIA_DISABLE_NEON_BA=1 (ARM) or THEIA_DISABLE_AVX2_BA=1 (x86) turns the
// SIMD kernels off.
#include <sched.h>
#include <sys/resource.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <random>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <glog/logging.h>

#include "theia/sfm/bundle_adjustment/bundle_adjustment.h"
#include "theia/sfm/bundle_adjustment/fast_bal_solver.h"
#include "theia/sfm/camera/camera.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/rig/camera_rig.h"

using namespace theia;

namespace {

std::mt19937_64 rng(1234);
double U(const double lo, const double hi) {
  return lo + (hi - lo) * (static_cast<double>(rng() >> 11) * 0x1.0p-53);
}
Eigen::Vector3d U3(const double s) {
  const double a = U(-s, s), b = U(-s, s), c = U(-s, s);
  return Eigen::Vector3d(a, b, c);
}

// All camera models of the native bundle adjusters.
const std::pair<const char*, CameraIntrinsicsModelType> kModels[] = {
    {"pinhole", CameraIntrinsicsModelType::PINHOLE},
    {"radtan", CameraIntrinsicsModelType::PINHOLE_RADIAL_TANGENTIAL},
    {"fisheye", CameraIntrinsicsModelType::FISHEYE},
    {"fov", CameraIntrinsicsModelType::FOV},
    {"division", CameraIntrinsicsModelType::DIVISION_UNDISTORTION},
    {"doublesphere", CameraIntrinsicsModelType::DOUBLE_SPHERE},
    {"extunified", CameraIntrinsicsModelType::EXTENDED_UNIFIED},
    {"fullopencv", CameraIntrinsicsModelType::FULL_OPENCV},
    {"radialfisheye", CameraIntrinsicsModelType::RADIAL_FISHEYE},
    {"thinprism", CameraIntrinsicsModelType::THIN_PRISM_FISHEYE},
    {"radtanthinprism",
     CameraIntrinsicsModelType::RAD_TAN_THIN_PRISM_FISHEYE},
};

void SetupCamera(const CameraIntrinsicsModelType model, Camera* cam) {
  using M = CameraIntrinsicsModelType;
  cam->SetCameraIntrinsicsModelType(model);
  cam->SetImageSize(1920, 1440);
  cam->SetFocalLength(800);
  cam->SetPrincipalPoint(960, 720);
  double* k = cam->mutable_intrinsics();
  const bool skew = model == M::PINHOLE ||
                    model == M::PINHOLE_RADIAL_TANGENTIAL ||
                    model == M::FISHEYE || model == M::DOUBLE_SPHERE ||
                    model == M::EXTENDED_UNIFIED;
  const int first = skew ? 5 : 4;
  double* extra = k + first;
  switch (model) {
    case M::FOV:
      extra[0] = 0.5;
      break;
    case M::DIVISION_UNDISTORTION:
      extra[0] = -5e-8;
      break;
    case M::DOUBLE_SPHERE:
      extra[0] = -0.1;
      extra[1] = 0.55;
      break;
    case M::EXTENDED_UNIFIED:
      extra[0] = 0.55;
      extra[1] = 1.1;
      break;
    default: {
      const double values[4] = {0.01, -0.002, 0.0005, -0.0002};
      const int n = cam->CameraIntrinsics()->NumParameters() - first;
      for (int i = 0; i < n; ++i) extra[i] = values[i % 4];
    }
  }
}

struct SceneSpec {
  CameraIntrinsicsModelType model;
  int cams;
  int points;
  int track_len;
  bool sequential;
  bool shared_intrinsics;
};

// Observes the point in the given views with pixel noise, then perturbs it.
void AddPoint(const Eigen::Vector3d& X, const std::vector<ViewId>& views,
              Reconstruction* r) {
  const TrackId t = r->AddTrack();
  r->MutableTrack(t)->SetPoint(X.homogeneous());
  for (const ViewId v : views) {
    Eigen::Vector2d px;
    if (r->View(v)->Camera().ProjectPoint(X.homogeneous(), &px) <= 0) continue;
    px[0] += U(-0.7, 0.7);
    px[1] += U(-0.7, 0.7);
    r->AddObservation(v, t, Feature(px));
  }
  const Eigen::Vector3d noisy = X + U3(0.05);
  r->MutableTrack(t)->SetPoint(noisy.homogeneous());
  r->MutableTrack(t)->SetEstimated(true);
}

void MakeScene(const SceneSpec& s, Reconstruction* r) {
  std::vector<ViewId> views;
  for (int i = 0; i < s.cams; ++i) {
    const std::string name = std::to_string(i);
    const ViewId v = s.shared_intrinsics ? r->AddView(name, 0, i)
                                         : r->AddView(name, i, i);
    Camera* cam = r->MutableView(v)->MutableCamera();
    SetupCamera(s.model, cam);
    const double a = U(-2, 2), b = U(-2, 2), c = U(-1, 1);
    cam->SetPosition(s.sequential
                         ? Eigen::Vector3d(0.2 * i, a * 0.1, c * 0.2)
                         : Eigen::Vector3d(a, b, c));
    cam->SetOrientationFromAngleAxis(U3(0.05));
    r->MutableView(v)->SetEstimated(true);
    views.push_back(v);
  }
  for (int p = 0; p < s.points; ++p) {
    std::vector<ViewId> obs;
    double x0 = 0, depth_lo = 6;
    if (s.sequential) {
      const int start = static_cast<int>(rng() % (s.cams - s.track_len + 1));
      for (int k = 0; k < s.track_len; ++k) obs.push_back(views[start + k]);
      x0 = 0.2 * (start + 0.5 * s.track_len);
      depth_lo = 4;
    } else {
      while (static_cast<int>(obs.size()) < s.track_len) {
        const ViewId v = views[rng() % s.cams];
        bool dup = false;
        for (const ViewId o : obs) dup |= (o == v);
        if (!dup) obs.push_back(v);
      }
    }
    const double w = s.sequential ? 1 : 2;
    const double x = x0 + U(-w, w), y = U(-2, 2), z = U(depth_lo, 10);
    AddPoint(Eigen::Vector3d(x, y, z), obs, r);
  }
  // Perturb the poses; the first two stay as generated.
  for (int i = 2; i < s.cams; ++i) {
    Camera* cam = r->MutableView(views[i])->MutableCamera();
    cam->SetPosition(cam->GetPosition() + U3(0.02));
    cam->SetOrientationFromAngleAxis(cam->GetOrientationAsAngleAxis() +
                                     U3(0.004));
  }
}

// Rig of four sensors moving along x, all looking roughly along +z.
void MakeRigScene(const int captures, const int points, Reconstruction* r) {
  const int kSensors = 4;
  CameraRig rig("rig");
  for (int s = 0; s < kSensors; ++s) {
    rig.AddSensor("s" + std::to_string(s),
                  Eigen::Vector3d(0.15 * (s % 2), 0.15 * (s / 2), 0.0),
                  U3(0.05));
  }
  const RigId rig_id = r->AddCameraRig(rig);
  std::vector<std::vector<ViewId>> views(captures);
  std::vector<CaptureId> ids;
  std::vector<Eigen::Vector3d> pos, aa;
  auto set_capture = [&](const int i, const Eigen::Vector3d& c,
                         const Eigen::Vector3d& w) {
    RigCapture* cap = r->MutableRigCapture(ids[i]);
    cap->SetPosition(c);
    cap->SetOrientationFromAngleAxis(w);
    cap->SetEstimated(true);
    const Eigen::Matrix3d Rwb =
        Eigen::AngleAxisd(w.norm(), w.normalized()).toRotationMatrix();
    for (int s = 0; s < kSensors; ++s) {
      const RigSensor* sensor = r->GetCameraRig(rig_id)->GetSensor(s);
      Camera* cam = r->MutableView(views[i][s])->MutableCamera();
      cam->SetPosition(c + Rwb.transpose() * sensor->position);
      cam->SetOrientationFromRotationMatrix(
          sensor->GetOrientationAsRotationMatrix() * Rwb);
    }
  };
  for (int i = 0; i < captures; ++i) {
    std::map<RigCameraId, std::string> names;
    for (int s = 0; s < kSensors; ++s) {
      names[s] = std::to_string(i) + "_" + std::to_string(s);
    }
    ids.push_back(r->AddRigCapture(rig_id, i, names));
    for (int s = 0; s < kSensors; ++s) {
      const ViewId v = r->GetRigCapture(ids[i])->ViewIdForCamera(s);
      views[i].push_back(v);
      SetupCamera(CameraIntrinsicsModelType::PINHOLE,
                  r->MutableView(v)->MutableCamera());
      r->MutableView(v)->SetEstimated(true);
    }
    const double a = U(-0.2, 0.2), b = U(-0.2, 0.2);
    pos.emplace_back(0.2 * i, a, b);
    aa.push_back(U3(0.05));
    set_capture(i, pos[i], aa[i]);
  }
  const int len = 3;  // captures per track, each seen by two sensors
  for (int p = 0; p < points; ++p) {
    const int start = static_cast<int>(rng() % (captures - len + 1));
    std::vector<ViewId> obs;
    for (int k = 0; k < len; ++k) {
      const int s0 = static_cast<int>(rng() % kSensors);
      obs.push_back(views[start + k][s0]);
      obs.push_back(views[start + k][(s0 + 1) % kSensors]);
    }
    const double x = 0.2 * (start + 0.5 * len) + U(-1, 1), y = U(-2, 2),
                 z = U(4, 10);
    AddPoint(Eigen::Vector3d(x, y, z), obs, r);
  }
  for (int i = 2; i < captures; ++i) {
    set_capture(i, pos[i] + U3(0.02), aa[i] + U3(0.004));
  }
}

// BAL text file, Bundler convention: p = -P / P.z with P = R X + t.
void WriteBal(const std::string& path, const int cams, const int points,
              const int len) {
  struct C {
    double w[3], t[3], f, k1, k2;
  };
  std::vector<C> c(cams);
  std::vector<Eigen::Matrix3d> R(cams);
  for (int i = 0; i < cams; ++i) {
    const Eigen::Vector3d w = U3(0.05);
    R[i] = Eigen::AngleAxisd(w.norm(), w.normalized()).toRotationMatrix();
    const double a = U(-2, 2), b = U(-2, 2), z = U(-1, 1);
    const Eigen::Vector3d t = -R[i] * Eigen::Vector3d(a, b, z);
    for (int k = 0; k < 3; ++k) {
      c[i].w[k] = w[k];
      c[i].t[k] = t[k];
    }
    c[i].f = 800;
    c[i].k1 = -0.02;
    c[i].k2 = 0.004;
  }
  std::vector<Eigen::Vector3d> X(points);
  std::string obs;
  char line[200];
  for (int p = 0; p < points; ++p) {
    const double a = U(-2, 2), b = U(-2, 2), z = U(-10, -6);
    X[p] = Eigen::Vector3d(a, b, z);
    std::vector<int> used;
    while (static_cast<int>(used.size()) < len) {
      const int i = static_cast<int>(rng() % cams);
      bool dup = false;
      for (const int o : used) dup |= (o == i);
      if (dup) continue;
      used.push_back(i);
      const Eigen::Vector3d P =
          R[i] * X[p] + Eigen::Vector3d(c[i].t[0], c[i].t[1], c[i].t[2]);
      const double x = -P[0] / P[2], y = -P[1] / P[2];
      const double r2 = x * x + y * y;
      const double d = c[i].f * (1 + c[i].k1 * r2 + c[i].k2 * r2 * r2);
      const double u = d * x + U(-0.7, 0.7);
      const double v = d * y + U(-0.7, 0.7);
      std::snprintf(line, sizeof(line), "%d %d %.10f %.10f\n", i, p, u, v);
      obs += line;
    }
  }
  FILE* f = std::fopen(path.c_str(), "w");
  CHECK(f != nullptr) << path;
  std::fprintf(f, "%d %d %d\n", cams, points, points * len);
  std::fputs(obs.c_str(), f);
  for (int i = 0; i < cams; ++i) {
    for (int k = 0; k < 3; ++k) {
      std::fprintf(f, "%.17g\n", c[i].w[k] + U(-0.004, 0.004));
    }
    for (int k = 0; k < 3; ++k) {
      std::fprintf(f, "%.17g\n", c[i].t[k] + U(-0.02, 0.02));
    }
    std::fprintf(f, "%.17g\n%.17g\n%.17g\n", c[i].f, c[i].k1, c[i].k2);
  }
  for (int p = 0; p < points; ++p) {
    for (int k = 0; k < 3; ++k) {
      std::fprintf(f, "%.17g\n", X[p][k] + U(-0.05, 0.05));
    }
  }
  std::fclose(f);
}

// FNV-1a over the bits of all cameras and points, to compare two runs exactly.
uint64_t Hash(const Reconstruction& r) {
  uint64_t h = 14695981039346656037ull;
  const auto add = [&h](const double x) {
    uint64_t bits;
    std::memcpy(&bits, &x, 8);
    h = (h ^ bits) * 1099511628211ull;
  };
  std::vector<ViewId> views = r.ViewIds();
  std::sort(views.begin(), views.end());
  for (const ViewId v : views) {
    const Camera& cam = r.View(v)->Camera();
    for (int i = 0; i < 3; ++i) add(cam.GetPosition()[i]);
    for (int i = 0; i < 3; ++i) add(cam.GetOrientationAsAngleAxis()[i]);
    const int n = cam.CameraIntrinsics()->NumParameters();
    for (int i = 0; i < n; ++i) add(cam.intrinsics()[i]);
  }
  std::vector<TrackId> tracks = r.TrackIds();
  std::sort(tracks.begin(), tracks.end());
  for (const TrackId t : tracks) {
    for (int i = 0; i < 4; ++i) add(r.Track(t)->Point()[i]);
  }
  return h;
}

double Now() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

}  // namespace

int main(int argc, char** argv) {
  google::InitGoogleLogging(argv[0]);
  if (argc < 3) {
    std::fprintf(stderr, "usage: %s <scene> <threads> [dir] [--verbose]\n",
                 argv[0]);
    return 2;
  }
  const std::string scene = argv[1];
  const int threads = std::atoi(argv[2]);
  const std::string dir = argc > 3 ? argv[3] : ".";
  const bool verbose = argc > 4 && std::string(argv[4]) == "--verbose";

  BundleAdjustmentOptions o;
  o.num_threads = threads;
  o.verbose = verbose;
  o.max_num_iterations = 10;
  o.function_tolerance = 0.0;
  o.gradient_tolerance = 0.0;
  o.parameter_tolerance = 0.0;
  o.use_inner_iterations = false;
  const auto kIntr = OptimizeIntrinsicsType::FOCAL_LENGTH_RADIAL_DISTORTION;

  Reconstruction r;
  BundleAdjustmentSummary sum;
  double t0 = 0, t1 = 0;
  if (scene == "bal") {
    const std::string path = dir + "/bal_scene.txt";
    WriteBal(path, 200, 30000, 6);
    o.intrinsics_to_optimize = kIntr;
    t0 = Now();
    CHECK(BundleAdjustBALFile(path, o, &sum));
    t1 = Now();
    std::remove(path.c_str());
  } else if (scene == "rig") {
    MakeRigScene(120, 16000, &r);
    t0 = Now();
    sum = BundleAdjustRigReconstruction(o, &r);
    t1 = Now();
  } else {
    SceneSpec s;
    // <kind>_<model>: std (fixed intrinsics, sequential), intr (intrinsics
    // per camera, unordered), shared (one set, unordered), unordered.
    const size_t split = scene.find('_');
    const std::string kind = scene.substr(0, split);
    const std::string name =
        split == std::string::npos ? "" : scene.substr(split + 1);
    bool found = false;
    for (const auto& m : kModels) {
      if (name != m.first) continue;
      found = true;
      s = {m.second, 300, 20000, 6, false, false};
    }
    if (found && kind == "std") {
      s.points = 30000;
      s.sequential = true;
    } else if (found && kind == "intr") {
      o.intrinsics_to_optimize = kIntr;
    } else if (found && kind == "shared") {
      s.cams = 150;
      s.shared_intrinsics = true;
      o.intrinsics_to_optimize = kIntr;
    } else if (!found || kind != "unordered") {
      std::fprintf(stderr, "unknown scene %s\n", scene.c_str());
      return 2;
    }
    MakeScene(s, &r);
    t0 = Now();
    sum = BundleAdjustReconstruction(o, &r);
    t1 = Now();
  }

  cpu_set_t set;
  sched_getaffinity(0, sizeof(set), &set);
  unsigned mask = 0;
  for (int i = 0; i < 16; ++i) mask |= CPU_ISSET(i, &set) ? 1u << i : 0u;
  rusage ru;
  getrusage(RUSAGE_SELF, &ru);
  std::printf(
      "RESULT scene=%s threads=%d mask=%x cpu=%d wall=%.6f setup=%.6f "
      "solve=%.6f iters=%d success=%d initial=%.17g final=%.17g rss_mb=%ld hash=%016llx\n",
      scene.c_str(), threads, mask, sched_getcpu(), t1 - t0,
      sum.setup_time_in_seconds, sum.solve_time_in_seconds, sum.num_iterations,
      sum.success ? 1 : 0, sum.initial_cost, sum.final_cost,
      ru.ru_maxrss / 1024,
      static_cast<unsigned long long>(Hash(r)));
  return 0;
}
