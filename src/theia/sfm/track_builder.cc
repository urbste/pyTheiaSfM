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

#include "theia/sfm/track_builder.h"

#include <glog/logging.h>
#include <stdint.h>

#include <cstddef>
#include <cstring>
#include <limits>
#include <unordered_set>
#include <utility>
#include <vector>

#include "theia/sfm/feature.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/track.h"
#include "theia/sfm/types.h"

namespace theia {
namespace {

constexpr size_t kLinearScanThreshold = 32;

inline uint64_t HashDouble(const double v) {
  // Normalize -0.0 to +0.0 so equal doubles always produce identical hashes.
  const double normalized = (v == 0.0) ? 0.0 : v;
  uint64_t bits = 0;
  std::memcpy(&bits, &normalized, sizeof(bits));
  // SplitMix64 finalizer.
  bits ^= bits >> 30;
  bits *= 0xbf58476d1ce4e5b9ULL;
  bits ^= bits >> 27;
  bits *= 0x94d049bb133111ebULL;
  bits ^= bits >> 31;
  return bits;
}

inline uint64_t HashFeatureCoords(const double x, const double y) {
  const uint64_t hx = HashDouble(x);
  const uint64_t hy = HashDouble(y);
  return hx ^ (hy + 0x9e3779b97f4a7c15ULL + (hx << 6) + (hx >> 2));
}

// Populates `track` with the deduplicated observations of a connected
// component, dropping any duplicate feature from the same view.
void BuildDeduplicatedTrack(
    const std::vector<std::pair<ViewId, Feature>>& id_to_feature,
    const std::vector<uint64_t>& members,
    const size_t begin,
    const size_t end,
    std::vector<std::pair<ViewId, Feature>>* track,
    std::vector<ViewId>* seen_views,
    std::unordered_set<ViewId>* seen_views_large,
    int* num_inconsistent_features) {
  const size_t comp_len = end - begin;
  track->clear();
  if (track->capacity() < comp_len) {
    track->reserve(comp_len);
  }

  if (comp_len <= kLinearScanThreshold) {
    seen_views->clear();
    for (size_t k = begin; k < end; ++k) {
      const auto& image_feature = id_to_feature[members[k]];
      const ViewId view_id = image_feature.first;
      bool duplicate = false;
      for (const ViewId seen : *seen_views) {
        if (seen == view_id) {
          duplicate = true;
          break;
        }
      }
      if (duplicate) {
        ++(*num_inconsistent_features);
        continue;
      }
      seen_views->push_back(view_id);
      track->emplace_back(image_feature);
    }
  } else {
    seen_views_large->clear();
    for (size_t k = begin; k < end; ++k) {
      const auto& image_feature = id_to_feature[members[k]];
      if (!seen_views_large->insert(image_feature.first).second) {
        ++(*num_inconsistent_features);
        continue;
      }
      track->emplace_back(image_feature);
    }
  }
}

}  // namespace

uint64_t TrackBuilder::ViewFeatureTable::FindOrInsert(const double x,
                                                      const double y,
                                                      const uint64_t new_id,
                                                      bool* inserted) {
  if (slots.empty()) {
    Grow(16);
  }

  const uint64_t hash = HashFeatureCoords(x, y);
  size_t mask = slots.size() - 1;
  size_t idx = static_cast<size_t>(hash) & mask;
  while (true) {
    Slot& slot = slots[idx];
    if (slot.id == kEmpty) {
      if ((size + 1) * 8 > slots.size() * 5) {
        Grow(slots.size() * 2);
        mask = slots.size() - 1;
        idx = static_cast<size_t>(hash) & mask;
        while (slots[idx].id != kEmpty) {
          idx = (idx + 1) & mask;
        }
      }
      slots[idx] = Slot{x, y, new_id};
      ++size;
      *inserted = true;
      return new_id;
    }
    if (slot.x == x && slot.y == y) {
      *inserted = false;
      return slot.id;
    }
    idx = (idx + 1) & mask;
  }
}

void TrackBuilder::ViewFeatureTable::Grow(const size_t new_capacity) {
  std::vector<Slot> new_slots(new_capacity, Slot{0.0, 0.0, kEmpty});
  const size_t mask = new_capacity - 1;
  for (const Slot& slot : slots) {
    if (slot.id != kEmpty) {
      size_t idx =
          static_cast<size_t>(HashFeatureCoords(slot.x, slot.y)) & mask;
      while (new_slots[idx].id != kEmpty) {
        idx = (idx + 1) & mask;
      }
      new_slots[idx] = slot;
    }
  }
  slots.swap(new_slots);
}

TrackBuilder::TrackBuilder(const int min_track_length,
                           const int max_track_length)
    : num_features_(0),
      min_track_length_(min_track_length),
      max_track_length_(max_track_length) {
  CHECK_GT(max_track_length_, 0);
}

TrackBuilder::~TrackBuilder() {}

TrackBuilder::ViewFeatureTable* TrackBuilder::GetViewFeatureTable(
    const ViewId view_id, const int cache_slot) {
  if (cached_view_table_[cache_slot] != nullptr &&
      cached_view_id_[cache_slot] == view_id) {
    return cached_view_table_[cache_slot];
  }
  const int other_slot = 1 - cache_slot;
  if (cached_view_table_[other_slot] != nullptr &&
      cached_view_id_[other_slot] == view_id) {
    return cached_view_table_[other_slot];
  }
  ViewFeatureTable* table = &view_features_[view_id];
  cached_view_id_[cache_slot] = view_id;
  cached_view_table_[cache_slot] = table;
  return table;
}

uint64_t TrackBuilder::FindOrInsert(const ViewId view_id,
                                    const Feature& feature,
                                    const int cache_slot) {
  ViewFeatureTable* table = GetViewFeatureTable(view_id, cache_slot);
  bool inserted = false;
  const uint64_t feature_id =
      table->FindOrInsert(feature.x(), feature.y(), num_features_, &inserted);
  if (inserted) {
    id_to_feature_.emplace_back(view_id, feature);
    parent_.push_back(feature_id);
    comp_size_.push_back(1);
    ++num_features_;
  }
  return feature_id;
}

uint64_t TrackBuilder::FindRoot(uint64_t x) {
  while (parent_[x] != x) {
    parent_[x] = parent_[parent_[x]];
    x = parent_[x];
  }
  return x;
}

void TrackBuilder::Union(const uint64_t a, const uint64_t b) {
  uint64_t ra = FindRoot(a);
  uint64_t rb = FindRoot(b);
  if (ra == rb || comp_size_[ra] > max_track_length_ - comp_size_[rb]) {
    return;
  }

  // Union by size: attach the smaller tree under the larger tree.
  if (comp_size_[ra] < comp_size_[rb]) {
    std::swap(ra, rb);
  }
  parent_[rb] = ra;
  comp_size_[ra] += comp_size_[rb];

  // Keep incremental root -> TrackId mapping attached to the surviving root.
  if (!connected_component_to_track_id_.empty()) {
    const auto rb_it = connected_component_to_track_id_.find(rb);
    if (rb_it != connected_component_to_track_id_.end()) {
      const TrackId rb_track_id = rb_it->second;
      connected_component_to_track_id_.erase(rb_it);
      if (connected_component_to_track_id_.find(ra) ==
          connected_component_to_track_id_.end()) {
        connected_component_to_track_id_.emplace(ra, rb_track_id);
      }
    }
  }
}

TrackBuilder::ExtractedComponents TrackBuilder::ExtractValidComponents() {
  ExtractedComponents extracted;
  const size_t n = static_cast<size_t>(num_features_);
  if (n == 0) {
    return extracted;
  }

  constexpr uint32_t kInvalidComp = std::numeric_limits<uint32_t>::max();
  std::vector<uint32_t> root_to_comp(n, kInvalidComp);
  std::vector<size_t> write_pos;

  // Pass 1: identify roots whose component size meets min_track_length_ and
  // compute prefix-sum offsets into the flat members buffer.
  size_t total_valid_features = 0;
  for (size_t i = 0; i < n; ++i) {
    if (parent_[i] != i) {
      continue;
    }
    if (comp_size_[i] < min_track_length_) {
      ++extracted.num_small_tracks;
      continue;
    }
    const uint32_t comp_idx =
        static_cast<uint32_t>(extracted.valid_roots.size());
    CHECK_NE(comp_idx, kInvalidComp);
    root_to_comp[i] = comp_idx;
    extracted.valid_roots.push_back(static_cast<uint64_t>(i));
    write_pos.push_back(total_valid_features);
    total_valid_features += static_cast<size_t>(comp_size_[i]);
  }

  if (extracted.valid_roots.empty()) {
    return extracted;
  }

  // Pass 2: scatter all feature IDs belonging to valid components into their
  // contiguous component slices.
  extracted.members.resize(total_valid_features);
  for (size_t i = 0; i < n; ++i) {
    const uint64_t root = FindRoot(static_cast<uint64_t>(i));
    const uint32_t comp = root_to_comp[static_cast<size_t>(root)];
    if (comp != kInvalidComp) {
      extracted.members[write_pos[comp]++] = static_cast<uint64_t>(i);
    }
  }

  extracted.comp_ends = std::move(write_pos);
  return extracted;
}

void TrackBuilder::AddFeatureCorrespondence(const ViewId view_id1,
                                            const Feature& feature1,
                                            const ViewId view_id2,
                                            const Feature& feature2) {
  CHECK_NE(view_id1, view_id2)
      << "Cannot add 2 features from the same image as a correspondence for "
         "track generation.";

  const uint64_t feature1_id = FindOrInsert(view_id1, feature1, 0);
  const uint64_t feature2_id = FindOrInsert(view_id2, feature2, 1);

  Union(feature1_id, feature2_id);
}

void TrackBuilder::BuildTracksIncremental(Reconstruction* reconstruction) {
  CHECK_NOTNULL(reconstruction);

  const ExtractedComponents extracted = ExtractValidComponents();
  const size_t num_valid_components = extracted.valid_roots.size();

  if (num_valid_components > connected_component_to_track_id_.size()) {
    reconstruction->ReserveTracks(
        reconstruction->NumTracks() +
        (num_valid_components - connected_component_to_track_id_.size()));
    connected_component_to_track_id_.reserve(num_valid_components);
  }

  int num_inconsistent_features = 0;
  std::vector<std::pair<ViewId, Feature>> track;
  std::vector<ViewId> seen_views;
  seen_views.reserve(kLinearScanThreshold);
  std::unordered_set<ViewId> seen_views_large;

  for (size_t c = 0; c < num_valid_components; ++c) {
    const uint64_t root = extracted.valid_roots[c];
    const size_t begin = (c == 0) ? 0 : extracted.comp_ends[c - 1];
    const size_t end = extracted.comp_ends[c];

    // Check if this connected component already has a track in the
    // reconstruction.
    const auto track_component = connected_component_to_track_id_.find(root);
    if (track_component != connected_component_to_track_id_.end()) {
      const Track* existing_track =
          reconstruction->Track(track_component->second);
      if (existing_track != nullptr) {
        const auto& view_ids = existing_track->ViewIds();
        for (size_t k = begin; k < end; ++k) {
          const auto& image_feature = id_to_feature_[extracted.members[k]];
          const ViewId v_id = image_feature.first;
          if (view_ids.find(v_id) == view_ids.end()) {
            reconstruction->AddObservation(
                v_id, track_component->second, image_feature.second);
          }
        }
        continue;
      }
    }

    // Initialize a new track.
    BuildDeduplicatedTrack(id_to_feature_,
                           extracted.members,
                           begin,
                           end,
                           &track,
                           &seen_views,
                           &seen_views_large,
                           &num_inconsistent_features);

    const TrackId new_track_id = reconstruction->AddTrack(track);
    CHECK_NE(new_track_id, kInvalidTrackId) << "Could not build tracks.";
    connected_component_to_track_id_[root] = new_track_id;
  }

  LOG(INFO)
      << reconstruction->NumTracks() << " tracks were created. "
      << num_inconsistent_features
      << " features were dropped because they formed inconsistent tracks, and "
      << extracted.num_small_tracks
      << " features were dropped because they did not have "
         "enough observations.";
}

void TrackBuilder::BuildTracks(Reconstruction* reconstruction) {
  CHECK_NOTNULL(reconstruction);

  const ExtractedComponents extracted = ExtractValidComponents();
  const size_t num_valid_components = extracted.valid_roots.size();

  if (num_valid_components > 0) {
    reconstruction->ReserveTracks(reconstruction->NumTracks() +
                                  num_valid_components);
  }

  int num_inconsistent_features = 0;
  std::vector<std::pair<ViewId, Feature>> track;
  std::vector<ViewId> seen_views;
  seen_views.reserve(kLinearScanThreshold);
  std::unordered_set<ViewId> seen_views_large;

  for (size_t c = 0; c < num_valid_components; ++c) {
    const size_t begin = (c == 0) ? 0 : extracted.comp_ends[c - 1];
    const size_t end = extracted.comp_ends[c];

    BuildDeduplicatedTrack(id_to_feature_,
                           extracted.members,
                           begin,
                           end,
                           &track,
                           &seen_views,
                           &seen_views_large,
                           &num_inconsistent_features);

    CHECK_NE(reconstruction->AddTrack(track), kInvalidTrackId)
        << "Could not build tracks.";
  }

  LOG(INFO)
      << reconstruction->NumTracks() << " tracks were created. "
      << num_inconsistent_features
      << " features were dropped because they formed inconsistent tracks, and "
      << extracted.num_small_tracks
      << " features were dropped because they did not have "
         "enough observations.";
}

}  // namespace theia
