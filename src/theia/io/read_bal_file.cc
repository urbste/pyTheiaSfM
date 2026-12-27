// Copyright (C) 2026, Steffen Urban
// All rights reserved.
//
// BSD-style license (see LICENSE).

#include "theia/io/read_bal_file.h"

#include <Eigen/Core>
#include <glog/logging.h>

#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "theia/math/rotation_utils.h"
#include "theia/sfm/camera/camera.h"
#include "theia/sfm/camera/camera_intrinsics_model_type.h"
#include "theia/sfm/camera/pinhole_camera_model.h"
#include "theia/sfm/feature.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/track.h"
#include "theia/sfm/view.h"

namespace theia {
namespace {

class FastAsciiReader {
 public:
  static constexpr size_t kBufCap = 8 * 1024 * 1024;

  explicit FastAsciiReader(FILE* fp)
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

}  // namespace

bool ReadBALFile(const std::string& bal_file, Reconstruction* reconstruction) {
  CHECK_NOTNULL(reconstruction);

  FILE* fp = std::fopen(bal_file.c_str(), "rb");
  if (fp == nullptr) {
    LOG(ERROR) << "Could not open BAL file: " << bal_file;
    return false;
  }

  FastAsciiReader reader(fp);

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

  struct RawObs {
    int cam_idx;
    int pt_idx;
    double x;
    double y;
  };
  std::vector<RawObs> obs(num_observations);
  for (int i = 0; i < num_observations; ++i) {
    if (!reader.NextInt(&obs[i].cam_idx) || !reader.NextInt(&obs[i].pt_idx) ||
        !reader.NextDouble(&obs[i].x) || !reader.NextDouble(&obs[i].y)) {
      LOG(ERROR) << "Failed to parse observation " << i << " in " << bal_file;
      std::fclose(fp);
      return false;
    }
    if (obs[i].cam_idx < 0 || obs[i].cam_idx >= num_cameras ||
        obs[i].pt_idx < 0 || obs[i].pt_idx >= num_points) {
      LOG(ERROR) << "Observation " << i << " refers to camera "
                 << obs[i].cam_idx << " and point " << obs[i].pt_idx
                 << ", which are not in " << bal_file;
      std::fclose(fp);
      return false;
    }
  }

  // Read cameras (9 parameters each: rx, ry, rz, tx, ty, tz, f, k1, k2).
  std::vector<ViewId> view_ids(num_cameras, kInvalidViewId);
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

    const ViewId vid = reconstruction->AddView(
        "bal_cam_" + std::to_string(i), static_cast<CameraIntrinsicsGroupId>(i),
        static_cast<double>(i));
    view_ids[i] = vid;
    View* view = reconstruction->MutableView(vid);
    view->SetEstimated(true);

    Camera* cam = view->MutableCamera();
    cam->SetCameraIntrinsicsModelType(CameraIntrinsicsModelType::PINHOLE);
    cam->SetPrincipalPoint(0.0, 0.0);
    auto* pinhole = dynamic_cast<PinholeCameraModel*>(
        cam->MutableCameraIntrinsics().get());
    if (pinhole != nullptr) {
      // Set focal length directly in parameter buffer so real-world BAL files
      // with noisy/negative initial focal estimates (e.g. venice-1778) load
      // identically to Ceres BAL without tripping SetFocalLength's CHECK_GT.
      pinhole->mutable_parameters()[PinholeCameraModel::FOCAL_LENGTH] = p[6];
      pinhole->SetAspectRatio(1.0);
      pinhole->SetSkew(0.0);
      pinhole->SetRadialDistortion(p[7], p[8]);
    } else if (p[6] > 0.0) {
      cam->SetFocalLength(p[6]);
    }

    Eigen::Matrix3d R_bal;
    theia::AngleAxisToRotationMatrix(p, theia::ColumnMajorAdapter3x3(R_bal.data()));
    const Eigen::Vector3d t_bal(p[3], p[4], p[5]);
    const Eigen::Vector3d C = -(R_bal.transpose() * t_bal);
    const Eigen::Matrix3d R_theia = flip_x180 * R_bal;

    cam->SetPosition(C);
    cam->SetOrientationFromRotationMatrix(R_theia);
  }

  // Read 3D points (3 values each: X, Y, Z).
  std::vector<TrackId> track_ids(num_points, kInvalidTrackId);
  for (int i = 0; i < num_points; ++i) {
    double xyz[3];
    if (!reader.NextDouble(&xyz[0]) || !reader.NextDouble(&xyz[1]) ||
        !reader.NextDouble(&xyz[2])) {
      LOG(ERROR) << "Failed to parse point " << i << " in " << bal_file;
      std::fclose(fp);
      return false;
    }
    const TrackId tid = reconstruction->AddTrack();
    track_ids[i] = tid;
    Track* track = reconstruction->MutableTrack(tid);
    track->SetEstimated(true);
    Eigen::Vector4d pt(xyz[0], xyz[1], xyz[2], 1.0);
    *track->MutablePoint() = pt.normalized();
  }

  std::fclose(fp);

  // Add observations (negating y to match the 180-degree X-rotation).
  for (const auto& o : obs) {
    // Skip duplicate (view, track) observations if any exist in a BAL file.
    const ViewId vid = view_ids[o.cam_idx];
    const TrackId tid = track_ids[o.pt_idx];
    if (reconstruction->View(vid)->GetFeature(tid) != nullptr) {
      continue;
    }
    reconstruction->AddObservation(vid, tid, Feature(o.x, -o.y));
  }

  return true;
}

}  // namespace theia
