// Copyright (C) 2014 The Regents of the University of California (Regents).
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

#ifndef THEIA_SFM_TRACK_BUILDER_H_
#define THEIA_SFM_TRACK_BUILDER_H_

#include <cstddef>
#include <limits>
#include <stdint.h>
#include <unordered_map>
#include <utility>
#include <vector>

#include "theia/sfm/feature.h"
#include "theia/sfm/types.h"

namespace theia {

class Reconstruction;

// Build tracks from feature correspondences across multiple images. Tracks are
// created with the connected components algorithm and have a maximum allowable
// size. If there are multiple features from one image in a track, we do not do
// any intelligent selection and just arbitrarily choose a feature to drop so
// that the tracks are consistent.
class TrackBuilder {
 public:
  TrackBuilder(const int min_track_length, const int max_track_length);

  ~TrackBuilder();

  TrackBuilder(const TrackBuilder&) = delete;
  TrackBuilder& operator=(const TrackBuilder&) = delete;

  // Adds a feature correspondence between two views.
  void AddFeatureCorrespondence(const ViewId view_id1,
                                const Feature& feature1,
                                const ViewId view_id2,
                                const Feature& feature2);

  // Generates all tracks and adds them to the reconstruction.
  void BuildTracks(Reconstruction* reconstruction);

  // This function can be called incrementally for sequential reconstructions
  // It checks if connected components already exist
  void BuildTracksIncremental(Reconstruction* reconstruction);

 private:
  // Insert-only open-addressing hash table mapping (x, y) coordinates within a
  // single view to their dense feature ID.
  struct ViewFeatureTable {
    struct Slot {
      double x;
      double y;
      uint64_t id;
    };

    static constexpr uint64_t kEmpty = std::numeric_limits<uint64_t>::max();

    uint64_t FindOrInsert(const double x,
                          const double y,
                          const uint64_t new_id,
                          bool* inserted);
    void Grow(const size_t new_capacity);

    std::vector<Slot> slots;
    size_t size = 0;
  };

  struct ExtractedComponents {
    std::vector<uint64_t> valid_roots;
    std::vector<size_t> comp_ends;
    std::vector<uint64_t> members;
    int num_small_tracks = 0;
  };

  ViewFeatureTable* GetViewFeatureTable(const ViewId view_id,
                                        const int cache_slot);
  uint64_t FindOrInsert(const ViewId view_id,
                        const Feature& feature,
                        const int cache_slot);
  uint64_t FindRoot(uint64_t x);
  void Union(const uint64_t a, const uint64_t b);
  ExtractedComponents ExtractValidComponents();

  // Per-view feature coordinate -> dense feature ID lookup tables.
  std::unordered_map<ViewId, ViewFeatureTable> view_features_;
  // 2-slot cache of recently accessed per-view tables for pairwise match bursts.
  ViewId cached_view_id_[2] = {kInvalidViewId, kInvalidViewId};
  ViewFeatureTable* cached_view_table_[2] = {nullptr, nullptr};

  // Dense feature storage: feature_id -> (ViewId, Feature).
  std::vector<std::pair<ViewId, Feature>> id_to_feature_;

  // Flat union-find arrays indexed by dense feature_id.
  std::vector<uint64_t> parent_;
  std::vector<int> comp_size_;

  // For incremental mapping: root feature_id -> TrackId in the reconstruction.
  std::unordered_map<uint64_t, TrackId> connected_component_to_track_id_;

  uint64_t num_features_;
  const int min_track_length_;
  const int max_track_length_;
};

}  // namespace theia

#endif  // THEIA_SFM_TRACK_BUILDER_H_
