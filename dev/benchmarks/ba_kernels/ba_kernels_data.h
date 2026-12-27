// Synthetic data: cameras around a cloud of points.
#ifndef DEV_BENCHMARKS_BA_KERNELS_BA_KERNELS_DATA_H_
#define DEV_BENCHMARKS_BA_KERNELS_BA_KERNELS_DATA_H_

#include <cmath>
#include <random>

#include "ba_kernels_simd.h"

namespace ba_kernels {

inline double Uniform(std::mt19937_64& rng, const double lo, const double hi) {
  return std::uniform_real_distribution<double>(lo, hi)(rng);
}

inline void RandomUnit(std::mt19937_64& rng, double v[3]) {
  double n2;
  do {
    for (int i = 0; i < 3; ++i) v[i] = Uniform(rng, -1, 1);
    n2 = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
  } while (n2 > 1.0 || n2 < 1e-2);
  for (int i = 0; i < 3; ++i) v[i] /= std::sqrt(n2);
}

inline void RandomRotation(std::mt19937_64& rng, double R[9]) {
  double aa[3];
  RandomUnit(rng, aa);
  const double th = Uniform(rng, 0, M_PI);
  for (int i = 0; i < 3; ++i) aa[i] *= th;
  theia::AngleAxisToRotRowMajor(aa, R);
}

struct SceneOptions {
  double max_uv = 0.7;  // |x/z|, |y/z| of the observed points
  double max_k1 = 0.1, max_k2 = 0.02;
  bool negative_depth = false;
  bool special_angles = false;  // camera rotations 0, tiny, near pi
};

// Cameras share one of a few base poses (with a small perturbation). Each point
// is generated in the frame of a base pose and observed only by cameras of that
// pose, so that the requested depth and field of view hold for all observations.
inline void MakeScene(const uint64_t seed, const int num_cams,
                      const int num_points, const int num_obs,
                      const SceneOptions& opt, Scene* s) {
  std::mt19937_64 rng(seed);
  const int num_poses = 8;
  const double angles[] = {0.0,  1e-12,       1e-9, 1e-7, 1e-4,
                           M_PI, M_PI - 1e-7, 3.0};
  std::vector<double> pose_R(9 * num_poses), pose_c(3 * num_poses);
  for (int p = 0; p < num_poses; ++p) {
    if (opt.special_angles) {
      double aa[3];
      RandomUnit(rng, aa);
      for (int i = 0; i < 3; ++i) aa[i] *= angles[p];
      theia::AngleAxisToRotRowMajor(aa, &pose_R[9 * p]);
    } else {
      RandomRotation(rng, &pose_R[9 * p]);
    }
    for (int i = 0; i < 3; ++i) pose_c[3 * p + i] = Uniform(rng, -5, 5);
  }
  s->cams.assign(num_cams, CamData());
  s->K.resize(7 * num_cams);
  for (int i = 0; i < num_cams; ++i) {
    CamData& cam = s->cams[i];
    const int p = i % num_poses;
    double d[3];
    for (int a = 0; a < 3; ++a) {
      // Keep the special rotations exact.
      d[a] = opt.special_angles ? 0.0 : Uniform(rng, -0.02, 0.02);
      cam.c[a] = pose_c[3 * p + a] + Uniform(rng, -0.02, 0.02);
    }
    theia::LeftExpMulRot(d, &pose_R[9 * p], cam.R);
    double* K = &s->K[7 * i];
    K[0] = Uniform(rng, 800, 1600);
    K[1] = Uniform(rng, 0.95, 1.05);
    K[2] = Uniform(rng, -1, 1);
    K[3] = Uniform(rng, 600, 680);
    K[4] = Uniform(rng, 440, 520);
    K[5] = Uniform(rng, -opt.max_k1, opt.max_k1);
    K[6] = Uniform(rng, -opt.max_k2, opt.max_k2);
    cam.intrinsics = K;
  }
  std::vector<int> pose_of_point(num_points);
  s->pt_x.resize(num_points);
  s->pt_y.resize(num_points);
  s->pt_z.resize(num_points);
  for (int t = 0; t < num_points; ++t) {
    const int p = static_cast<int>(rng() % num_poses);
    pose_of_point[t] = p;
    double z = Uniform(rng, 2, 10);
    if (opt.negative_depth) z = -z;
    const double q[3] = {Uniform(rng, -opt.max_uv, opt.max_uv) * z,
                         Uniform(rng, -opt.max_uv, opt.max_uv) * z, z};
    const double* R = &pose_R[9 * p];
    double X[3];
    for (int a = 0; a < 3; ++a) {
      X[a] = R[a] * q[0] + R[3 + a] * q[1] + R[6 + a] * q[2] + pose_c[3 * p + a];
    }
    s->pt_x[t] = X[0];
    s->pt_y[t] = X[1];
    s->pt_z[t] = X[2];
  }
  // Observations are sorted by point, the camera of each one is random.
  s->obs_cam.resize(num_obs);
  s->obs_pt.resize(num_obs);
  s->obs_u.resize(num_obs);
  s->obs_v.resize(num_obs);
  const int per_pose = num_cams / num_poses;
  for (int o = 0; o < num_obs; ++o) {
    const int t = static_cast<int>(static_cast<int64_t>(o) * num_points /
                                   num_obs);
    const int cid = static_cast<int>(rng() % per_pose) * num_poses +
                    pose_of_point[t];
    s->obs_cam[o] = cid;
    s->obs_pt[o] = t;
    s->obs_u[o] = s->obs_v[o] = 0.0;
    Res3 r = {0.0, 0.0};
    CostObs(*s, o, &r);
    s->obs_u[o] = r.ex + Uniform(rng, -2, 2);
    s->obs_v[o] = r.ey + Uniform(rng, -2, 2);
  }
}

// Scalar reference construction of the lanes of observations o .. o+3.
inline void FillLanes(const Scene& s, const int o, Lanes* l) {
  for (int i = 0; i < 4; ++i) {
    const CamData& cam = s.cams[s.obs_cam[o + i]];
    const int t = s.obs_pt[o + i];
    for (int k = 0; k < 9; ++k) l->R[k][i] = cam.R[k];
    for (int k = 0; k < 3; ++k) l->c[k][i] = cam.c[k];
    l->X[0][i] = s.pt_x[t];
    l->X[1][i] = s.pt_y[t];
    l->X[2][i] = s.pt_z[t];
    const double* K = cam.intrinsics;
    l->f[i] = K[0];
    l->fy[i] = K[0] * K[1];
    l->skew[i] = K[2];
    l->cx[i] = K[3];
    l->cy[i] = K[4];
    l->k1[i] = K[5];
    l->k2[i] = K[6];
    l->u[i] = s.obs_u[o + i];
    l->v[i] = s.obs_v[o + i];
  }
}

}  // namespace ba_kernels

#endif  // DEV_BENCHMARKS_BA_KERNELS_BA_KERNELS_DATA_H_
