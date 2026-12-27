// Replays an SfM pipeline for a video sequence (matching each view with its
// four successors, two view geometry, track building, global estimation,
// outlier removal, final bundle adjustment) from the observations of a saved
// reconstruction, and prints the time of every stage.
//   sfm_replay convert <reconstruction file> <input.bin>
//   sfm_replay run <input.bin> <threads> [data size factor] [outlier ratio]
// "convert" keeps only observations, intrinsics, priors (and the saved poses
// for the pair baselines and the evaluation), so the peak memory of "run" does
// not contain the saved reconstruction. All views share the intrinsics of the
// first one. REPLAY_LEAN=1 frees buffers early. Keep the data out of git.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>
#include <glog/logging.h>
#ifdef __ANDROID__
#include <malloc.h>
#endif

#include "theia/io/reconstruction_reader.h"
#include "theia/matching/feature_correspondence.h"
#include "theia/sfm/bundle_adjustment/bundle_adjustment.h"
#include "theia/sfm/camera/camera.h"
#include "theia/sfm/camera_intrinsics_prior.h"
#include "theia/sfm/compute_mean_reprojection_error.h"
#include "theia/sfm/estimate_track.h"
#include "theia/sfm/estimate_twoview_info.h"
#include "theia/sfm/global_reconstruction_estimator.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/reconstruction_estimator_options.h"
#include "theia/sfm/set_outlier_tracks_to_unestimated.h"
#include "theia/sfm/track_builder.h"
#include "theia/sfm/transformation/align_point_clouds.h"
#include "theia/sfm/transformation/transform_reconstruction.h"
#include "theia/sfm/twoview_info.h"
#include "theia/sfm/view_graph/view_graph.h"

using namespace theia;

namespace {

struct Obs {
  uint32_t track;
  double x, y;
};

struct ViewIn {
  std::string name;
  double timestamp = 0;
  double C[3] = {0, 0, 0};  // saved camera centre
  double aa[3] = {0, 0, 0};
  int has_gravity = 0;
  double gravity[3] = {0, 0, 0};
  int has_position = 0;
  double position[3] = {0, 0, 0};
  std::vector<Obs> obs;  // sorted by track
};

struct Input {
  int model = 0;
  int width = 0, height = 0;
  std::vector<double> intrinsics;
  std::vector<ViewIn> views;
};

template <typename T>
void Put(std::ofstream& f, const T& v) {
  f.write(reinterpret_cast<const char*>(&v), sizeof(T));
}
template <typename T>
void Get(std::ifstream& f, T* v) {
  f.read(reinterpret_cast<char*>(v), sizeof(T));
}

int Convert(const char* in, const char* out) {
  Reconstruction rec;
  CHECK(ReadReconstruction(in, &rec)) << in;
  std::vector<ViewId> ids = rec.ViewIds();  // returned by value
  std::sort(ids.begin(), ids.end(), [&](ViewId a, ViewId b) {
    return rec.View(a)->GetTimestamp() < rec.View(b)->GetTimestamp();
  });
  std::ofstream f(out, std::ios::binary);
  CHECK(f.good()) << out;
  const Camera& cam0 = rec.View(ids[0])->Camera();
  Put(f, static_cast<int>(cam0.GetCameraIntrinsicsModelType()));
  Put(f, cam0.ImageWidth());
  Put(f, cam0.ImageHeight());
  const int np = cam0.CameraIntrinsics()->NumParameters();
  Put(f, np);
  for (int i = 0; i < np; ++i) Put(f, cam0.intrinsics()[i]);
  Put(f, static_cast<int>(ids.size()));
  size_t num_obs = 0;
  int grav = 0, pos = 0;
  for (const ViewId v : ids) {
    const View& view = *rec.View(v);
    const int len = view.Name().size();
    Put(f, len);
    f.write(view.Name().data(), len);
    Put(f, view.GetTimestamp());
    const Eigen::Vector3d C = view.Camera().GetPosition();
    const Eigen::Vector3d aa = view.Camera().GetOrientationAsAngleAxis();
    for (int i = 0; i < 3; ++i) Put(f, C[i]);
    for (int i = 0; i < 3; ++i) Put(f, aa[i]);
    Put(f, static_cast<int>(view.HasGravityPrior()));
    Eigen::Vector3d g = Eigen::Vector3d::Zero();
    if (view.HasGravityPrior()) g = view.GetGravityPrior(), ++grav;
    for (int i = 0; i < 3; ++i) Put(f, g[i]);
    Put(f, static_cast<int>(view.HasPositionPrior()));
    Eigen::Vector3d p = Eigen::Vector3d::Zero();
    if (view.HasPositionPrior()) p = view.GetPositionPrior(), ++pos;
    for (int i = 0; i < 3; ++i) Put(f, p[i]);
    std::vector<TrackId> tracks = view.TrackIds();
    std::sort(tracks.begin(), tracks.end());
    Put(f, static_cast<int>(tracks.size()));
    for (const TrackId t : tracks) {
      const Feature* feat = view.GetFeature(t);
      Put(f, static_cast<uint32_t>(t));
      Put(f, feat->point_.x());
      Put(f, feat->point_.y());
    }
    num_obs += tracks.size();
  }
  std::vector<double> sq;
  double offdiag = 0;
  for (const ViewId v : ids) {
    if (!rec.View(v)->HasGravityPrior()) continue;
    Eigen::Matrix3d S = rec.View(v)->GetGravityPriorSqrtInformation();
    sq.push_back(S(0, 0));
    S.diagonal().setZero();
    offdiag = std::max(offdiag, S.cwiseAbs().maxCoeff());
  }
  std::sort(sq.begin(), sq.end());
  if (!sq.empty()) {
    std::printf("GRAVITY sqrt_info min=%.5f median=%.5f max=%.5f offdiag=%g\n",
                sq.front(), sq[sq.size() / 2], sq.back(), offdiag);
  }
  std::printf(
      "CONVERT views=%zu tracks=%d obs=%zu gravity_priors=%d position_priors=%d "
      "model=%d size=%dx%d focal=%.3f saved_reproj=%.4f\n",
      ids.size(), rec.NumTracks(), num_obs, grav, pos,
      static_cast<int>(cam0.GetCameraIntrinsicsModelType()), cam0.ImageWidth(),
      cam0.ImageHeight(), cam0.FocalLength(),
      ComputeMeanReprojectionError(rec));
  return 0;
}

void Load(const char* path, Input* in) {
  std::ifstream f(path, std::ios::binary);
  CHECK(f.good()) << path;
  Get(f, &in->model);
  Get(f, &in->width);
  Get(f, &in->height);
  int np = 0, nv = 0;
  Get(f, &np);
  in->intrinsics.resize(np);
  for (double& d : in->intrinsics) Get(f, &d);
  Get(f, &nv);
  in->views.resize(nv);
  for (ViewIn& v : in->views) {
    int len = 0, n = 0;
    Get(f, &len);
    v.name.resize(len);
    f.read(&v.name[0], len);
    Get(f, &v.timestamp);
    for (double& d : v.C) Get(f, &d);
    for (double& d : v.aa) Get(f, &d);
    Get(f, &v.has_gravity);
    for (double& d : v.gravity) Get(f, &d);
    Get(f, &v.has_position);
    for (double& d : v.position) Get(f, &d);
    Get(f, &n);
    v.obs.resize(n);
    for (Obs& o : v.obs) {
      Get(f, &o.track);
      Get(f, &o.x);
      Get(f, &o.y);
    }
  }
  CHECK(f.good());
}

// Changes the amount of data. factor < 1 drops whole tracks at random; factor
// > 1 copies a random share of the tracks with 0.5 px jitter (SYNTHETIC extra
// matches, standing in for the tracks the saved file no longer holds).
void ScaleTracks(const double factor, Input* in) {
  if (factor == 1.0) return;
  auto uniform = [](const uint32_t track) {  // fixed per track
    uint64_t z = track + 0x9e3779b97f4a7c15ull;
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
    return ((z ^ (z >> 31)) >> 11) * 0x1.0p-53;
  };
  std::mt19937 rng(5);
  std::normal_distribution<double> jitter(0.0, 0.5);
  for (ViewIn& v : in->views) {
    std::vector<Obs> out;
    out.reserve(v.obs.size() * std::max(1.0, factor) + 16);
    for (const Obs& o : v.obs) {
      if (factor > 1 || uniform(o.track) < factor) out.push_back(o);
    }
    if (factor > 1) {
      for (const Obs& o : v.obs) {
        if (uniform(o.track) < factor - 1) {
          const double dx = jitter(rng), dy = jitter(rng);
          out.push_back({o.track + (1u << 24), o.x + dx, o.y + dy});
        }
      }
    }
    v.obs.swap(out);  // still sorted by track
  }
}

// Returns freed heap pages to the system (bionic); no-op elsewhere.
void Purge(const bool lean) {
#ifdef __ANDROID__
  if (lean) mallopt(M_PURGE, 0);
#endif
  (void)lean;
}

double Now() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

long StatusKb(const char* key) {
  std::ifstream f("/proc/self/status");
  std::string line;
  while (std::getline(f, line)) {
    if (line.rfind(key, 0) == 0) {
      return std::atol(line.c_str() + std::strlen(key) + 1);
    }
  }
  return 0;
}

double stage_start = 0;
void Stage(const char* name) {
  const double t = Now();
  std::printf("STAGE %s %.3f hwm_mb=%ld rss_mb=%ld\n", name, t - stage_start,
              StatusKb("VmHWM") / 1024, StatusKb("VmRSS") / 1024);
  std::fflush(stdout);
  stage_start = Now();
}

struct Pair {
  int i, j;
  std::vector<FeatureCorrespondence> corrs;
  TwoViewInfo info;
  std::vector<int> inliers;
  bool ok = false;
};

int Run(const char* path, const int threads, const double factor,
        const double outliers) {
  // REPLAY_LEAN=1: exact allocation of the match vectors, free them while the
  // graph is built, and purge the allocator after the big stages.
  const bool lean = std::getenv("REPLAY_LEAN") != nullptr;
  Input in;
  Load(path, &in);
  ScaleTracks(factor, &in);
  size_t num_obs = 0;
  for (const ViewIn& v : in.views) num_obs += v.obs.size();
  std::printf("INFO factor=%g outliers=%g lean=%d observations=%zu\n", factor,
              outliers, lean ? 1 : 0, num_obs);
  Purge(lean);
  const int nv = in.views.size();
  stage_start = Now();
  const double total_start = stage_start;

  const Eigen::Vector3d grav_dir_w(0, 0, 1);
  const double grav_w = 1.0 / std::sin(20.0 * M_PI / 180.0);

  Reconstruction recon;
  std::vector<ViewId> vids(nv);
  CameraIntrinsicsPrior prior;
  for (int i = 0; i < nv; ++i) {
    const ViewIn& v = in.views[i];
    vids[i] = recon.AddView(v.name, 0, v.timestamp);
    CHECK_NE(vids[i], kInvalidViewId);
    View* view = recon.MutableView(vids[i]);
    Camera* cam = view->MutableCamera();
    cam->SetCameraIntrinsicsModelType(
        static_cast<CameraIntrinsicsModelType>(in.model));
    cam->SetImageSize(in.width, in.height);
    std::copy(in.intrinsics.begin(), in.intrinsics.end(),
              cam->mutable_intrinsics());
    if (i == 0) prior = cam->CameraIntrinsicsPriorFromIntrinsics();
    view->SetCameraIntrinsicsPrior(prior);
    if (v.has_position) {
      view->SetPositionPrior(Eigen::Vector3d(v.position),
                             Eigen::Matrix3d::Identity());
    }
    if (v.has_gravity) {
      view->SetGravityPrior(Eigen::Vector3d(v.gravity),
                            grav_w * Eigen::Matrix3d::Identity());
    }
  }
  const double focal = recon.View(vids[0])->Camera().FocalLength();
  Stage("add_views");

  std::vector<Pair> pairs;
  pairs.reserve(4 * nv);
  for (int i = 0; i < nv; ++i) {
    for (int j = i + 1; j <= std::min(i + 4, nv - 1); ++j) {
      Pair p;
      p.i = i;
      p.j = j;
      const std::vector<Obs>& a = in.views[i].obs;
      const std::vector<Obs>& b = in.views[j].obs;
      if (lean) {
        size_t n = 0;
        for (size_t k = 0, l = 0; k < a.size() && l < b.size();) {
          if (a[k].track < b[l].track) {
            ++k;
          } else if (a[k].track > b[l].track) {
            ++l;
          } else {
            ++n;
            ++k;
            ++l;
          }
        }
        p.corrs.reserve(n + static_cast<size_t>(std::llround(outliers * n)));
      }
      for (size_t k = 0, l = 0; k < a.size() && l < b.size();) {
        if (a[k].track < b[l].track) {
          ++k;
        } else if (a[k].track > b[l].track) {
          ++l;
        } else {
          p.corrs.emplace_back(Feature(a[k].x, a[k].y), Feature(b[l].x, b[l].y));
          ++k;
          ++l;
        }
      }
      // Random correspondences, which RANSAC has to reject.
      std::mt19937 rng(1000003u * i + j);
      std::uniform_real_distribution<double> ux(0, in.width),
          uy(0, in.height);
      const size_t extra = std::llround(outliers * p.corrs.size());
      for (size_t k = 0; k < extra; ++k) {
        const double x1 = ux(rng), y1 = uy(rng), x2 = ux(rng), y2 = uy(rng);
        p.corrs.emplace_back(Feature(x1, y1), Feature(x2, y2));
      }
      if (p.corrs.size() >= 8) pairs.push_back(std::move(p));
    }
  }
  size_t num_corrs = 0;
  for (const Pair& p : pairs) num_corrs += p.corrs.size();
  std::printf("INFO candidate_pairs=%zu correspondences=%zu\n", pairs.size(),
              num_corrs);
  Stage("rebuild_matches");

  EstimateTwoViewInfoOptions tv;
  tv.max_sampson_error_pixels = 2.0;
  tv.max_ransac_iterations = 200;
  tv.min_ransac_iterations = 5;
  tv.ransac_type = RansacType::RANSAC;
  tv.expected_ransac_confidence = 0.95;
  tv.use_lo = true;
  tv.use_mle = true;
  tv.lo_start_iterations = 10;
  tv.use_sturm_5pt = true;
  tv.use_monodepth = false;
  {
    std::atomic<size_t> next{0};
    auto work = [&]() {
      for (size_t k = next++; k < pairs.size(); k = next++) {
        Pair& p = pairs[k];
        p.ok = EstimateTwoViewInfo(tv, prior, prior, p.corrs, &p.info,
                                   &p.inliers) &&
               !p.inliers.empty();
      }
    };
    std::vector<std::thread> workers;
    for (int t = 0; t < threads; ++t) workers.emplace_back(work);
    for (auto& w : workers) w.join();
  }
  Stage("two_view");
  Purge(lean);

  auto view_graph = std::make_unique<ViewGraph>();
  auto track_builder = std::make_unique<TrackBuilder>(3, 10);
  // The file holds only the surviving tracks. Where no pair across a frame
  // boundary keeps 30 inliers (the estimator's minimum), the view graph would
  // split, while production had more features there. The pairs across such a
  // boundary get their relative pose from the saved reconstruction instead.
  std::vector<int> cross(nv - 1, 0);
  for (const Pair& p : pairs) {
    if (!p.ok) continue;
    for (int k = p.i; k < p.j; ++k) {
      cross[k] = std::max<int>(cross[k], p.inliers.size());
    }
  }
  std::vector<std::pair<int, int>> bridged;
  for (int i = 0; i < nv; ++i) {
    for (int j = i + 1; j <= std::min(i + 4, nv - 1); ++j) {
      for (int k = i; k < j; ++k) {
        if (cross[k] < 30) {
          bridged.emplace_back(i, j);
          break;
        }
      }
    }
  }
  auto saved_rotation = [&](const int i) {
    Camera c;
    c.SetOrientationFromAngleAxis(Eigen::Vector3d(in.views[i].aa));
    return Eigen::Matrix3d(c.GetOrientationAsRotationMatrix());
  };
  size_t edges = 0, inlier_feats = 0;
  for (const auto& b : bridged) {
    const Eigen::Matrix3d R1 = saved_rotation(b.first);
    const Eigen::AngleAxisd rel(saved_rotation(b.second) * R1.transpose());
    const Eigen::Vector3d d = Eigen::Vector3d(in.views[b.second].C) -
                              Eigen::Vector3d(in.views[b.first].C);
    TwoViewInfo info;
    info.rotation_2 = rel.angle() * rel.axis();
    info.position_2 = (R1 * d).normalized();
    info.num_verified_matches = 30;
    info.num_homography_inliers = 0;
    info.focal_length_1 = focal;
    info.focal_length_2 = focal;
    info.scale_estimate = d.norm();
    view_graph->AddEdge(vids[b.first], vids[b.second], info);
    ++edges;
  }
  std::printf("INFO bridged_edges=%zu\n", bridged.size());
  for (Pair& p : pairs) {
    if (!p.ok) continue;
    const bool is_bridged =
        std::find(bridged.begin(), bridged.end(),
                  std::make_pair(p.i, p.j)) != bridged.end();
    TwoViewInfo info;
    info.rotation_2 = p.info.rotation_2;
    info.position_2 = p.info.position_2;
    info.num_verified_matches = p.inliers.size();
    info.num_homography_inliers = 0;
    info.focal_length_1 = focal;
    info.focal_length_2 = focal;
    info.scale_estimate = (Eigen::Vector3d(in.views[p.j].C) -
                           Eigen::Vector3d(in.views[p.i].C))
                              .norm();
    if (!is_bridged) view_graph->AddEdge(vids[p.i], vids[p.j], info);
    for (const int k : p.inliers) {
      track_builder->AddFeatureCorrespondence(vids[p.i], p.corrs[k].feature1,
                                              vids[p.j], p.corrs[k].feature2);
    }
    edges += !is_bridged;
    inlier_feats += p.inliers.size();
    if (lean) {
      std::vector<FeatureCorrespondence>().swap(p.corrs);
      std::vector<int>().swap(p.inliers);
    }
  }
  std::printf("INFO edges=%zu inlier_features=%zu inliers_per_pair=%.1f\n",
              edges, inlier_feats, inlier_feats / std::max<double>(edges, 1));
  pairs = std::vector<Pair>();
  Stage("graph_build");
  Purge(lean);

  track_builder->BuildTracks(&recon);
  track_builder.reset();
  std::printf("INFO built_tracks=%d\n", recon.NumTracks());
  Stage("build_tracks");
  Purge(lean);

  ReconstructionEstimatorOptions o;
  o.num_threads = threads;
  o.rotation_filtering_max_difference_degrees = 15.0;
  o.bundle_adjustment_robust_loss_width = 0.004 * in.width;
  o.bundle_adjustment_loss_function_type = static_cast<LossFunctionType>(1);
  o.bundle_adjust_tracks = false;
  o.subsample_tracks_for_bundle_adjustment = false;
  o.filter_relative_translations_with_1dsfm = true;
  o.refine_camera_positions_and_points_after_position_estimation = true;
  o.intrinsics_to_optimize = OptimizeIntrinsicsType::NONE;
  o.min_triangulation_angle_degrees = 1.0;
  o.partial_bundle_adjustment_num_views = 10;
  o.num_retriangulation_iterations = 0;
  o.triangulation_method = static_cast<TriangulationMethodType>(0);
  o.track_parametrization_type = TrackParametrizationType::XYZW_MANIFOLD;
  o.track_selection_image_grid_cell_size_pixels = in.width / 30;
  o.bundle_adjustment_backend = BundleAdjustmentBackend::AUTO;
  o.use_mixed_precision_solves = true;
  o.max_num_iterations = 30;
  o.use_inner_iterations = false;
  o.optimize_for_forward_facing_trajectory = true;
  o.linear_solver_type = theia::opt::SPARSE_SCHUR;
  o.preconditioner_type = theia::opt::CLUSTER_TRIDIAGONAL;
  o.visibility_clustering_type = theia::opt::CANONICAL_VIEWS;
  o.global_position_estimator_type =
      GlobalPositionEstimatorType::LEAST_UNSQUARED_DEVIATION;
  o.global_rotation_estimator_type = GlobalRotationEstimatorType::HYBRID;
  o.least_unsquared_deviation_position_estimator_options.use_scale_estimates =
      true;
  o.least_unsquared_deviation_position_estimator_options
      .min_valid_scale_estimate = 0.0;
  ReconstructionEstimatorSummary rs;
  {
    GlobalReconstructionEstimator estimator(o);
    rs = estimator.Estimate(view_graph.get(), &recon);
  }
  std::printf(
      "INFO estimate success=%d pose_s=%.3f ba_s=%.3f triangulation_s=%.3f "
      "total_s=%.3f\n",
      rs.success ? 1 : 0, rs.pose_estimation_time, rs.bundle_adjustment_time,
      rs.triangulation_time, rs.total_time);
  view_graph.reset();
  Stage("global_estimate");
  Purge(lean);
  CHECK(rs.success);

  // align_recon_to_gravity
  {
    std::vector<double> rv[3];
    for (const ViewId id : vids) {
      const View& view = *recon.View(id);
      if (!view.HasGravityPrior()) continue;
      const Eigen::Vector3d g =
          (view.Camera().GetOrientationAsRotationMatrix().transpose() *
           view.GetGravityPrior().normalized())
              .normalized();
      const Eigen::AngleAxisd a(
          Eigen::Quaterniond::FromTwoVectors(g, grav_dir_w));
      for (int k = 0; k < 3; ++k) rv[k].push_back(a.angle() * a.axis()[k]);
    }
    if (!rv[0].empty()) {
      Eigen::Vector3d m;
      for (int k = 0; k < 3; ++k) {
        std::sort(rv[k].begin(), rv[k].end());
        const size_t n = rv[k].size();
        m[k] = 0.5 * (rv[k][(n - 1) / 2] + rv[k][n / 2]);
      }
      const Eigen::Matrix3d R =
          m.norm() > 0
              ? Eigen::AngleAxisd(m.norm(), m.normalized()).toRotationMatrix()
              : Eigen::Matrix3d::Identity();
      TransformReconstruction(R, Eigen::Vector3d::Zero(), 1.0, &recon);
    }
  }
  Stage("gravity_align");

  std::printf("INFO reproj_before_cleaning=%.4f\n",
              ComputeMeanReprojectionError(recon));
  const auto all_tracks = recon.TrackIds();
  SetOutlierTracksToUnestimated(
      std::unordered_set<TrackId>(all_tracks.begin(), all_tracks.end()), 5.0,
      0.35, &recon);
  Stage("outlier_removal");

  BundleAdjustmentOptions ba;
  ba.num_threads = threads;
  ba.robust_loss_width = 1.345;
  ba.loss_function_type = LossFunctionType::HUBER;
  ba.backend = BundleAdjustmentBackend::AUTO;
  ba.use_mixed_precision_solves = true;
  ba.linear_solver_type = theia::opt::SPARSE_SCHUR;
  ba.preconditioner_type = theia::opt::CLUSTER_TRIDIAGONAL;
  ba.visibility_clustering_type = theia::opt::CANONICAL_VIEWS;
  ba.use_gravity_priors = true;
  ba.gravity_prior_error_type = GravityPriorErrorType::DIRECTION_CROSS;
  ba.gravity_world_direction = grav_dir_w;
  ba.use_depth_priors = true;
  ba.use_position_priors = false;
  ba.use_homogeneous_point_parametrization = true;
  ba.max_num_iterations = 15;
  ba.use_inner_iterations = false;
  ba.optimize_for_forward_facing_trajectory = true;
  ba.intrinsics_to_optimize = OptimizeIntrinsicsType::NONE;
  std::vector<ViewId> est;
  for (const ViewId id : vids) {
    if (recon.View(id)->IsEstimated()) est.push_back(id);
  }
  std::sort(est.begin(), est.end());
  CHECK_GE(est.size(), 2);
  const std::vector<ViewId> const_views{est[0], est[1]};
  const std::vector<ViewId> var_views(est.begin() + 2, est.end());
  const BundleAdjustmentSummary s =
      BundleAdjustPartialViewsConstant(ba, var_views, const_views, &recon);
  std::printf(
      "INFO final_ba success=%d iters=%d initial=%.6g final=%.8g setup_s=%.3f "
      "solve_s=%.3f\n",
      s.success ? 1 : 0, s.num_iterations, s.initial_cost, s.final_cost,
      s.setup_time_in_seconds, s.solve_time_in_seconds);
  Stage("final_ba");
  std::printf("TOTAL %.3f\n", Now() - total_start);

  int est_tracks = 0;
  for (const TrackId t : recon.TrackIds()) {
    est_tracks += recon.Track(t)->IsEstimated();
  }
  std::vector<Eigen::Vector3d> mine, saved;
  std::vector<Eigen::Matrix3d> R_mine, R_saved;
  double path_length = 0;
  for (int i = 0; i < nv; ++i) {
    if (i) {
      path_length += (Eigen::Vector3d(in.views[i].C) -
                      Eigen::Vector3d(in.views[i - 1].C))
                         .norm();
    }
    const View& view = *recon.View(vids[i]);
    if (!view.IsEstimated()) continue;
    mine.push_back(view.Camera().GetPosition());
    saved.emplace_back(in.views[i].C);
    R_mine.push_back(view.Camera().GetOrientationAsRotationMatrix());
    Camera c;
    c.SetOrientationFromAngleAxis(Eigen::Vector3d(in.views[i].aa));
    R_saved.push_back(c.GetOrientationAsRotationMatrix());
  }
  Eigen::Matrix3d R;
  Eigen::Vector3d t;
  double scale = 1;
  AlignPointCloudsUmeyama(mine, saved, &R, &t, &scale);
  std::vector<double> err, rot;
  double sum = 0;
  for (size_t i = 0; i < mine.size(); ++i) {
    err.push_back((scale * R * mine[i] + t - saved[i]).norm());
    sum += err.back() * err.back();
    rot.push_back(Eigen::AngleAxisd(R_mine[i] * R.transpose() *
                                    R_saved[i].transpose())
                      .angle() *
                  180.0 / M_PI);
  }
  std::sort(err.begin(), err.end());
  std::sort(rot.begin(), rot.end());
  std::printf(
      "EVAL views=%zu/%d tracks=%d reproj=%.4f pos_median=%.4f pos_p95=%.4f "
      "pos_max=%.4f pos_rmse=%.4f path_length=%.2f sim_scale=%.5f "
      "rot_median_deg=%.4f rot_max_deg=%.4f peak_rss_mb=%ld threads=%d\n",
      mine.size(), nv, est_tracks, ComputeMeanReprojectionError(recon),
      err[err.size() / 2], err[err.size() * 95 / 100], err.back(),
      std::sqrt(sum / err.size()), path_length, scale, rot[rot.size() / 2],
      rot.back(), StatusKb("VmHWM") / 1024, threads);
  // Is the difference local noise or slow drift? Relative rotation between
  // neighbouring views, and a separate alignment on each side of the first gap.
  std::vector<double> step;
  for (size_t i = 1; i < mine.size(); ++i) {
    step.push_back(
        Eigen::AngleAxisd((R_mine[i] * R_mine[i - 1].transpose()) *
                          (R_saved[i] * R_saved[i - 1].transpose()).transpose())
            .angle() *
        180.0 / M_PI);
  }
  std::sort(step.begin(), step.end());
  // Rotations aligned on their own (positions of a long path constrain the
  // similarity's rotation poorly), per block of 500 views, and how well each
  // reconstruction agrees with the gravity measurements.
  auto rotation_errors = [&](const size_t begin, const size_t end) {
    Eigen::Matrix3d M = Eigen::Matrix3d::Zero();
    for (size_t i = begin; i < end; ++i) {
      M += R_saved[i].transpose() * R_mine[i];
    }
    const Eigen::JacobiSVD<Eigen::Matrix3d> svd(
        M, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Matrix3d Q = svd.matrixU() * svd.matrixV().transpose();
    std::vector<double> e;
    for (size_t i = begin; i < end; ++i) {
      e.push_back(Eigen::AngleAxisd(R_mine[i] * Q.transpose() *
                                    R_saved[i].transpose())
                      .angle() *
                  180.0 / M_PI);
    }
    std::sort(e.begin(), e.end());
    return e[e.size() / 2];
  };
  std::printf("EVAL3 rot_only_aligned_median_deg=%.4f blocks500=",
              rotation_errors(0, mine.size()));
  for (size_t b = 0; b + 250 < mine.size(); b += 500) {
    std::printf("%.2f,", rotation_errors(b, std::min(mine.size(), b + 500)));
  }
  std::vector<double> g_mine, g_saved;
  for (int i = 0, k = 0; i < nv; ++i) {
    if (!recon.View(vids[i])->IsEstimated()) continue;
    if (in.views[i].has_gravity) {
      const Eigen::Vector3d g =
          Eigen::Vector3d(in.views[i].gravity).normalized();
      auto angle = [&](const Eigen::Matrix3d& Rcw) {
        return std::acos(std::min(1.0, std::max(-1.0, g.dot(Rcw * grav_dir_w)))) *
               180.0 / M_PI;
      };
      g_mine.push_back(angle(R_mine[k]));
      g_saved.push_back(angle(R_saved[k]));
    }
    ++k;
  }
  std::sort(g_mine.begin(), g_mine.end());
  std::sort(g_saved.begin(), g_saved.end());
  if (!g_mine.empty()) {
    std::printf(" gravity_median_deg mine=%.3f saved=%.3f",
                g_mine[g_mine.size() / 2], g_saved[g_saved.size() / 2]);
  }
  std::printf("\n");
  std::printf("EVAL2 step_rot_median_deg=%.4f step_rot_p95_deg=%.4f\n",
              step[step.size() / 2], step[step.size() * 95 / 100]);
  if (!bridged.empty() && mine.size() == static_cast<size_t>(nv)) {
    const int cut = bridged.front().first + 2;
    for (const auto& range : {std::make_pair(0, cut), std::make_pair(cut, nv)}) {
      const std::vector<Eigen::Vector3d> a(mine.begin() + range.first,
                                           mine.begin() + range.second);
      const std::vector<Eigen::Vector3d> b(saved.begin() + range.first,
                                           saved.begin() + range.second);
      Eigen::Matrix3d Rs;
      Eigen::Vector3d ts;
      double ss = 1;
      AlignPointCloudsUmeyama(a, b, &Rs, &ts, &ss);
      std::vector<double> e;
      for (size_t i = 0; i < a.size(); ++i) {
        e.push_back((ss * Rs * a[i] + ts - b[i]).norm());
      }
      std::sort(e.begin(), e.end());
      std::printf("EVAL2 part=%d-%d pos_median=%.4f pos_p95=%.4f scale=%.5f\n",
                  range.first, range.second, e[e.size() / 2],
                  e[e.size() * 95 / 100], ss);
    }
  }
  if (const char* dump = std::getenv("DUMP")) {
    std::ofstream d(dump);
    d.precision(12);
    for (int i = 0; i < nv; ++i) {
      const View& view = *recon.View(vids[i]);
      const Eigen::Vector3d C = view.Camera().GetPosition();
      const Eigen::Vector3d aa = view.Camera().GetOrientationAsAngleAxis();
      d << i << ' ' << view.IsEstimated() << ' ' << aa.transpose() << ' '
        << C.transpose() << ' ' << Eigen::Vector3d(in.views[i].aa).transpose()
        << ' ' << Eigen::Vector3d(in.views[i].C).transpose() << '\n';
    }
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  google::InitGoogleLogging(argv[0]);
  if (argc == 4 && std::string(argv[1]) == "convert") {
    return Convert(argv[2], argv[3]);
  }
  if (argc >= 4 && std::string(argv[1]) == "run") {
    return Run(argv[2], std::atoi(argv[3]), argc > 4 ? std::atof(argv[4]) : 1.0,
               argc > 5 ? std::atof(argv[5]) : 0.0);
  }
  std::fprintf(stderr, "usage: %s convert|run ...\n", argv[0]);
  return 2;
}
