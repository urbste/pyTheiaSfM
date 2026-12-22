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

#include "theia/sfm/select_good_tracks_for_bundle_adjustment.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "theia/sfm/camera/camera.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/reconstruction_estimator_utils.h"
#include "theia/sfm/track.h"
#include "theia/sfm/types.h"
#include "theia/sfm/view.h"
#include "theia/util/hash.h"
#include "theia/util/map_util.h"

namespace theia {
namespace {
// Track statistics are the track length and mean reprojection error.
typedef std::pair<int, double> TrackStatistics;
typedef std::pair<TrackId, TrackStatistics> GridCellElement;

// Return the squared reprojection error of the track in the view.
inline double ComputeSqReprojectionError(const View& view,
                                         const Feature& feature,
                                         const Track& track) {
  Eigen::Vector2d reprojected_feature;
  view.Camera().ProjectPoint(track.Point(), &reprojected_feature);
  return (reprojected_feature - feature.point_).squaredNorm();
}

// Compute the reprojection error and truncated track length for this specific
// track.
TrackStatistics ComputeStatisticsForTrack(
    const Reconstruction& reconstruction,
    const TrackId track_id,
    const Track& track,
    const int long_track_length_threshold) {
  const auto& views_observing_track = track.ViewIds();

  double sq_reprojection_error_sum = 0.0;
  int num_valid_reprojections = 0;
  // Compute the sq reprojection error for each view that observes the track
  // and add it to the accumulating sum.
  for (const ViewId view_id : views_observing_track) {
    const View* view = reconstruction.View(view_id);
    if (view == nullptr || !view->IsEstimated()) {
      continue;
    }
    sq_reprojection_error_sum +=
        ComputeSqReprojectionError(*view, *view->GetFeature(track_id), track);
    ++num_valid_reprojections;
  }

  // Compute and return the track statistics.
  const int truncated_track_length =
      std::min(num_valid_reprojections, long_track_length_threshold);
  const double mean_sq_reprojection_error =
      sq_reprojection_error_sum / static_cast<double>(num_valid_reprojections);
  return TrackStatistics(truncated_track_length, mean_sq_reprojection_error);
}

// Compute the mean reprojection error and the truncated track length of each
// track. We truncate the track length based on the observation that while
// larger track lengths provide better constraints for bundle adjustment, larger
// tracks are also more likely to contain outliers in our experience. Truncating
// the track lengths enforces that the long tracks with the lowest reprojection
// error are chosen.
void ComputeTrackStatistics(
    const Reconstruction& reconstruction,
    const std::unordered_set<ViewId>& view_ids,
    const int long_track_length_threshold,
    std::unordered_map<TrackId, TrackStatistics>* track_statistics) {
  size_t max_possible_tracks = 0;
  for (const ViewId view_id : view_ids) {
    const View* view = reconstruction.View(view_id);
    if (view != nullptr) {
      max_possible_tracks += static_cast<size_t>(view->NumFeatures());
    }
  }
  track_statistics->reserve(
      std::min(max_possible_tracks,
               static_cast<size_t>(reconstruction.NumTracks())));

  // Iterate over all views and compute the track statistics for each track we
  // encounter.
  for (const ViewId view_id : view_ids) {
    const View* view = reconstruction.View(view_id);
    if (view == nullptr) {
      continue;
    }
    // Compute statistics for each track in this view that we have not already
    // computed statistics for.
    for (const auto& track_and_feature : view->Features()) {
      const TrackId track_id = track_and_feature.first;
      // Skip this track if the statistics were already computed, or if the
      // track has not been estimated.
      if (ContainsKey(*track_statistics, track_id)) {
        continue;
      }
      const Track* track = reconstruction.Track(track_id);
      if (track == nullptr || !track->IsEstimated()) {
        continue;
      }

      // Compute the track statistics and add it to the output map.
      track_statistics->emplace(
          track_id,
          ComputeStatisticsForTrack(
              reconstruction, track_id, *track, long_track_length_threshold));
    }
  }
}

// Select tracks from the image to ensure good spatial coverage of the image. To
// do this, we first bin the tracks into grid cells in an image grid. Then
// within each cell we find the best ranked track and add it to the list of
// tracks to optimize.
void SelectBestTracksFromEachImageGridCell(
    const View& view,
    const int grid_cell_size,
    const std::unordered_map<TrackId, TrackStatistics>& track_statistics,
    std::unordered_set<TrackId>* tracks_to_optimize,
    std::vector<GridCellElement>* flat_grid,
    std::vector<int>* occupied_cells) {
  const double inv_grid_cell_size = 1.0 / grid_cell_size;
  const int image_width = view.Camera().ImageWidth();
  const int image_height = view.Camera().ImageHeight();

  constexpr int64_t kMaxFlatGridCells = 65536;
  int grid_cols = 0;
  int grid_rows = 0;
  bool use_flat_grid = false;
  if (grid_cell_size > 0 && image_width > 0 && image_height > 0) {
    grid_cols = static_cast<int>(image_width * inv_grid_cell_size) + 1;
    grid_rows = static_cast<int>(image_height * inv_grid_cell_size) + 1;
    const int64_t num_cells =
        static_cast<int64_t>(grid_cols) * static_cast<int64_t>(grid_rows);
    if (num_cells > 0 && num_cells <= kMaxFlatGridCells) {
      use_flat_grid = true;
      if (static_cast<int64_t>(flat_grid->size()) < num_cells) {
        flat_grid->resize(
            static_cast<size_t>(num_cells),
            GridCellElement(kInvalidTrackId, TrackStatistics()));
      }
    }
  }
  occupied_cells->clear();

  // Fallback map for out-of-bounds features or views without valid image size.
  std::unordered_map<Eigen::Vector2i, GridCellElement> overflow_grid;

  // Bin each feature into a grid cell, keeping only the single best track per
  // cell (ordered by truncated track length first, then mean reprojection
  // error).
  for (const auto& [track_id, feature] : view.Features()) {
    const TrackStatistics* current_track_statistics =
        FindOrNull(track_statistics, track_id);
    if (current_track_statistics == nullptr) {
      continue;
    }

    const int cx = static_cast<int>(feature.point_.x() * inv_grid_cell_size);
    const int cy = static_cast<int>(feature.point_.y() * inv_grid_cell_size);

    if (use_flat_grid && cx >= 0 && cx < grid_cols && cy >= 0 &&
        cy < grid_rows) {
      const int cell_idx = cy * grid_cols + cx;
      GridCellElement& cell = (*flat_grid)[cell_idx];
      if (cell.first == kInvalidTrackId) {
        cell.first = track_id;
        cell.second = *current_track_statistics;
        occupied_cells->push_back(cell_idx);
      } else if (*current_track_statistics < cell.second) {
        cell.first = track_id;
        cell.second = *current_track_statistics;
      }
    } else {
      auto [it, inserted] = overflow_grid.emplace(
          Eigen::Vector2i(cx, cy),
          GridCellElement(track_id, *current_track_statistics));
      if (!inserted && *current_track_statistics < it->second.second) {
        it->second.first = track_id;
        it->second.second = *current_track_statistics;
      }
    }
  }

  // Add the best track from each occupied cell and reset the flat grid entries
  // for reuse by subsequent views.
  for (const int cell_idx : *occupied_cells) {
    tracks_to_optimize->emplace((*flat_grid)[cell_idx].first);
    (*flat_grid)[cell_idx].first = kInvalidTrackId;
  }
  for (const auto& cell_entry : overflow_grid) {
    tracks_to_optimize->emplace(cell_entry.second.first);
  }
}

// Selects the top ranked tracks that have not already been chosen until the
// view observes the minimum number of optimized tracks.
void SelectTopRankedTracksInView(
    const std::unordered_map<TrackId, TrackStatistics>& track_statistics,
    const View& view,
    const int min_num_optimized_tracks_per_view,
    std::unordered_set<TrackId>* tracks_to_optimize,
    std::vector<GridCellElement>* ranked_candidate_tracks) {
  int num_optimized_tracks = 0;
  int num_estimated_tracks = 0;

  ranked_candidate_tracks->clear();
  ranked_candidate_tracks->reserve(view.NumFeatures());
  for (const auto& track_and_feature : view.Features()) {
    const TrackId track_id = track_and_feature.first;
    const TrackStatistics* current_track_statistics =
        FindOrNull(track_statistics, track_id);
    if (current_track_statistics == nullptr) {
      continue;
    }
    // We only reach this point if the track is estimated.
    ++num_estimated_tracks;

    // If the track is already slated for optimization, increase the count of
    // optimized features.
    if (ContainsKey(*tracks_to_optimize, track_id)) {
      ++num_optimized_tracks;
      // If the number of optimized_tracks is greater than the minimum then we
      // can return early since we know that no more features need to added for
      // this view.
      if (num_optimized_tracks >= min_num_optimized_tracks_per_view) {
        return;
      }
    } else {
      // If the track is not already set to be optimized then add it to the list
      // of candidate tracks.
      ranked_candidate_tracks->emplace_back(track_id,
                                            *current_track_statistics);
    }
  }

  // We only reach this point if the number of optimized tracks is less than the
  // minimum. If that is the case then we add the top candidate features until
  // the minimum number of features observed is met.
  if (num_optimized_tracks != num_estimated_tracks) {
    // Select how many tracks to add. If we need more tracks than are estimated
    // then we simply add all remaining features.
    const int num_optimized_tracks_needed =
        std::min(min_num_optimized_tracks_per_view - num_optimized_tracks,
                 num_estimated_tracks - num_optimized_tracks);
    std::partial_sort(
        ranked_candidate_tracks->begin(),
        ranked_candidate_tracks->begin() + num_optimized_tracks_needed,
        ranked_candidate_tracks->end());
    // Add the candidate tracks to the list of tracks to be optimized.
    for (int i = 0; i < num_optimized_tracks_needed; i++) {
      tracks_to_optimize->emplace((*ranked_candidate_tracks)[i].first);
    }
  }
}

}  // namespace

// The efficiency of large scale bundle adjustment can be dramatically increased
// by choosing only a subset of 3d points to optimize, as the 3d points tend to
// have increasing scene redundancy. If the points are chosen in a way that
// properly constrains the nonlinear optimization, similar results in quality
// may be observed compared to optimized all tracks.
//
// The 3d points are chosen such that they fit the following criteria:
//    a) High confidence (i.e. low reprojection error).
//    b) Long tracks are preferred.
//    c) The tracks used for optimization provide a good spatial coverage in
//       each image.
bool SelectGoodTracksForBundleAdjustment(
    const Reconstruction& reconstruction,
    const int long_track_length_threshold,
    const int image_grid_cell_size_pixels,
    const int min_num_optimized_tracks_per_view,
    std::unordered_set<TrackId>* tracks_to_optimize) {
  std::unordered_set<ViewId> view_ids;
  GetEstimatedViewsFromReconstruction(reconstruction, &view_ids);
  return SelectGoodTracksForBundleAdjustment(reconstruction,
                                             view_ids,
                                             long_track_length_threshold,
                                             image_grid_cell_size_pixels,
                                             min_num_optimized_tracks_per_view,
                                             tracks_to_optimize);
}

bool SelectGoodTracksForBundleAdjustment(
    const Reconstruction& reconstruction,
    const std::unordered_set<ViewId>& view_ids,
    const int long_track_length_threshold,
    const int image_grid_cell_size_pixels,
    const int min_num_optimized_tracks_per_view,
    std::unordered_set<TrackId>* tracks_to_optimize) {
  // Compute the track mean reprojection errors.
  std::unordered_map<TrackId, TrackStatistics> track_statistics;
  ComputeTrackStatistics(
      reconstruction, view_ids, long_track_length_threshold, &track_statistics);

  // For each image, divide the image into a grid and choose the highest quality
  // tracks from each grid cell. This encourages good spatial coverage of tracks
  // within each image.
  std::vector<GridCellElement> flat_grid;
  std::vector<int> occupied_cells;
  for (const ViewId view_id : view_ids) {
    const View* view = reconstruction.View(view_id);
    if (view == nullptr) {
      continue;
    }

    // Select the best tracks from each grid cell in the image and add them to
    // the container of tracks to be optimized.
    SelectBestTracksFromEachImageGridCell(*view,
                                          image_grid_cell_size_pixels,
                                          track_statistics,
                                          tracks_to_optimize,
                                          &flat_grid,
                                          &occupied_cells);
  }

  // To this point, we have only added features that have as full spatial
  // coverage as possible within each image but we have not ensured that each
  // image is constrainted by at least K features. So, we cycle through all
  // views again and add the top M tracks that have not already been added.
  std::vector<GridCellElement> ranked_candidate_tracks;
  for (const ViewId view_id : view_ids) {
    const View* view = reconstruction.View(view_id);
    if (view == nullptr) {
      continue;
    }

    // If this view is not constrained by enough optimized tracks, add the top
    // ranked features until there are enough tracks constraining the view.
    SelectTopRankedTracksInView(track_statistics,
                                *view,
                                min_num_optimized_tracks_per_view,
                                tracks_to_optimize,
                                &ranked_candidate_tracks);
  }

  return true;
}

}  // namespace theia
