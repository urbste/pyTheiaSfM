// Data shared by camera_projection_bench.cc and the translation units which
// wrap the camera projection functions of the three fast bundle adjusters.
#ifndef DEV_BENCHMARKS_BA_KERNELS_PROJECTION_COMMON_H_
#define DEV_BENCHMARKS_BA_KERNELS_PROJECTION_COMMON_H_

#include <vector>

#include "theia/sfm/camera/camera_intrinsics_model_type.h"

namespace ba_kernels {

inline void EscapeMemory(const void* p) {
  asm volatile("" : : "g"(p) : "memory");
}

constexpr int kStride = 16;  // intrinsics per camera
constexpr int kRing = 64;

struct ProjectionData {
  std::vector<double> K;  // kStride per camera
  std::vector<double> q;  // 3 per observation, camera frame
  std::vector<int> cam;   // per observation
  std::vector<double> tan_half_omega;  // per camera, FOV only
  int num_obs() const { return static_cast<int>(cam.size()); }
};

struct ScalarResult {
  bool valid;
  double pix[2];
  double jq[6];
  double jk[2 * kStride];  // row 1 starts at kStride
};

// One point through the production function of a solver. jq and jk as wanted.
void CallFast(theia::CameraIntrinsicsModelType type, const double* K,
              const double* q, bool want_jq, ScalarResult* r);
void CallRig(theia::CameraIntrinsicsModelType type, const double* K,
             const double* q, bool want_jq, ScalarResult* r);
void CallIntrinsics(theia::CameraIntrinsicsModelType type, const double* K,
                    const double* q, bool want_jq, bool want_jk,
                    ScalarResult* r);

// All observations, as the loop of a solver would call the function: the model
// is a run time value and the outputs go to a small ring buffer.
void LoopFast(theia::CameraIntrinsicsModelType type, const ProjectionData& d,
              bool want_jq, ScalarResult* ring);
void LoopIntrinsics(theia::CameraIntrinsicsModelType type,
                    const ProjectionData& d, ScalarResult* ring);

}  // namespace ba_kernels

#endif  // DEV_BENCHMARKS_BA_KERNELS_PROJECTION_COMMON_H_
