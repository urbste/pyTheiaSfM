// Copyright (C) 2017 The Regents of the University of California (Regents).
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
//
// Please contact the author of this library if you have any questions.
// Author: Chris Sweeney (cmsweeney@cs.ucsb.edu)

#include "theia/sfm/set_outlier_tracks_to_unestimated.h"

#include <Eigen/Core>
#include <cmath>
#include <glog/logging.h>
#include <unordered_set>
#include <vector>

#include "theia/math/util.h"
#include "theia/sfm/camera/camera.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/track.h"
#include "theia/sfm/types.h"
#include "theia/sfm/view.h"
#include "theia/sfm/init_free/parallel_for.h"

namespace theia {
namespace {

bool HasSufficientTriangulationAngle(const Eigen::Vector3d* ray_directions,
                                     const int num_rays,
                                     const double cos_of_min_angle) {
  for (int i = 0; i < num_rays; ++i) {
    for (int j = i + 1; j < num_rays; ++j) {
      if (ray_directions[i].dot(ray_directions[j]) < cos_of_min_angle) {
        return true;
      }
    }
  }
  return false;
}

// What to do with a track.
enum class TrackCheck : unsigned char { KEEP, BAD_REPROJECTION, BAD_ANGLE };

// Only reads the reconstruction, so that tracks can be checked in parallel.
TrackCheck CheckTrack(const TrackId track_id,
                      const Track& track,
                      const Reconstruction& reconstruction,
                      const double max_sq_reprojection_error,
                      const double cos_of_min_angle) {
  constexpr int kStackRayCapacity = 32;
  Eigen::Vector3d stack_rays[kStackRayCapacity];
  std::vector<Eigen::Vector3d> overflow_rays;

  const Eigen::Vector4d& point = track.Point();
  const Eigen::Vector3d point3d = point.hnormalized();

  int num_projections = 0;
  double sum_sq_reprojection_error = 0.0;
  bool use_overflow = false;

  for (const ViewId view_id : track.ViewIds()) {
    const View* view = CHECK_NOTNULL(reconstruction.View(view_id));
    if (!view->IsEstimated()) {
      continue;
    }

    const Camera& camera = view->Camera();
    const Feature* feature = view->GetFeature(track_id);
    // Reproject the observations.
    Eigen::Vector2d projection;
    const double depth = camera.ProjectPoint(point, &projection);
    // Remove the track if the reprojection is behind the camera.
    if (depth < 0) {
      return TrackCheck::BAD_REPROJECTION;
    }
    sum_sq_reprojection_error += (projection - feature->point_).squaredNorm();

    const Eigen::Vector3d ray_direction =
        (point3d - camera.GetPosition()).normalized();
    if (!use_overflow) {
      if (num_projections < kStackRayCapacity) {
        stack_rays[num_projections] = ray_direction;
      } else {
        overflow_rays.assign(stack_rays, stack_rays + kStackRayCapacity);
        overflow_rays.push_back(ray_direction);
        use_overflow = true;
      }
    } else {
      overflow_rays.push_back(ray_direction);
    }
    ++num_projections;
  }

  if (num_projections > 0 &&
      sum_sq_reprojection_error / static_cast<double>(num_projections) >
          max_sq_reprojection_error) {
    return TrackCheck::BAD_REPROJECTION;
  }

  // The track will remain estimated if the reprojection errors were all good.
  // We then test that the track is properly constrained by having at least two
  // cameras view it with a sufficient viewing angle.
  const Eigen::Vector3d* rays =
      use_overflow ? overflow_rays.data() : stack_rays;
  if (!HasSufficientTriangulationAngle(rays, num_projections,
                                       cos_of_min_angle)) {
    return TrackCheck::BAD_ANGLE;
  }
  return TrackCheck::KEEP;
}

template <typename TrackContainer>
int SetOutlierTracksImpl(const TrackContainer& track_ids,
                         const double max_inlier_reprojection_error,
                         const double min_triangulation_angle_degrees,
                         const int num_threads,
                         Reconstruction* reconstruction) {
  const double max_sq_reprojection_error =
      max_inlier_reprojection_error * max_inlier_reprojection_error;
  const double cos_of_min_angle =
      std::cos(DegToRad(min_triangulation_angle_degrees));

  const std::vector<TrackId> ids(track_ids.begin(), track_ids.end());
  const int num_tracks = static_cast<int>(ids.size());
  std::vector<TrackCheck> checks(ids.size(), TrackCheck::KEEP);
  ParallelFor(
      std::max(1, num_threads), num_tracks, 1024,
      [&](const int begin, const int end, const int) {
        for (int i = begin; i < end; ++i) {
          const Track* track = reconstruction->Track(ids[i]);
          if (track == nullptr || !track->IsEstimated()) {
            continue;
          }
          checks[i] =
              CheckTrack(ids[i], *track, *reconstruction,
                         max_sq_reprojection_error, cos_of_min_angle);
        }
      });

  int num_bad_reprojections = 0;
  int num_insufficient_viewing_angles = 0;
  for (int i = 0; i < num_tracks; ++i) {
    if (checks[i] == TrackCheck::KEEP) {
      continue;
    }
    if (checks[i] == TrackCheck::BAD_REPROJECTION) {
      ++num_bad_reprojections;
    } else {
      ++num_insufficient_viewing_angles;
    }
    reconstruction->MutableTrack(ids[i])->SetEstimated(false);
  }

  LOG_IF(INFO, num_bad_reprojections > 0 || num_insufficient_viewing_angles > 0)
      << num_bad_reprojections
      << " points were removed because of bad reprojection errors. "
      << num_insufficient_viewing_angles
      << " points were removed because they had insufficient viewing angles "
         "and were poorly constrained.";

  return num_bad_reprojections + num_insufficient_viewing_angles;
}

}  // namespace

int SetOutlierTracksToUnestimated(const double max_inlier_reprojection_error,
                                  const double min_triangulation_angle_degrees,
                                  Reconstruction* reconstruction,
                                  const int num_threads) {
  const std::vector<TrackId> track_ids = reconstruction->TrackIds();
  return SetOutlierTracksImpl(track_ids,
                              max_inlier_reprojection_error,
                              min_triangulation_angle_degrees,
                              num_threads,
                              reconstruction);
}

int SetOutlierTracksToUnestimated(const std::unordered_set<TrackId>& track_ids,
                                  const double max_inlier_reprojection_error,
                                  const double min_triangulation_angle_degrees,
                                  Reconstruction* reconstruction,
                                  const int num_threads) {
  return SetOutlierTracksImpl(track_ids,
                              max_inlier_reprojection_error,
                              min_triangulation_angle_degrees,
                              num_threads,
                              reconstruction);
}

}  // namespace theia
