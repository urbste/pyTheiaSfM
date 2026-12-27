// Copyright (C) 2015 The Regents of the University of California (Regents).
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

#ifndef THEIA_SFM_VIEW_H_
#define THEIA_SFM_VIEW_H_

#include <algorithm>
#include <cereal/access.hpp>
#include <cereal/cereal.hpp>
#include <cereal/types/string.hpp>
#include <cereal/types/unordered_map.hpp>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <limits>
#include <stdint.h>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "theia/sfm/camera/camera.h"
#include "theia/sfm/camera_intrinsics_prior.h"
#include "theia/sfm/feature.h"
#include "theia/sfm/types.h"

namespace theia {

namespace internal {
// Version 0 of View exists in two layouts: the orientation prior was added in
// August 2025 without a new version. ReadReconstruction sets this to read files
// written before that.
inline thread_local bool reading_views_without_orientation_prior = false;
}  // namespace internal

// Contiguous Structure-of-Arrays (SoA) open-addressing map from TrackId to
// Feature. Keeps keys_ (4 B) and values_ (64 B, 16 B aligned) in separate
// dense vectors with zero inter-field alignment padding and only 3 heap
// allocations per View. Serializes with Cereal using the exact same wire
// format as std::unordered_map<TrackId, Feature>.
class FlatTrackFeatureMap {
 public:
  using key_type = TrackId;
  using mapped_type = Feature;
  using value_type = std::pair<const TrackId, Feature>;
  using size_type = size_t;
  using difference_type = std::ptrdiff_t;

  class const_iterator {
   public:
    using iterator_category = std::random_access_iterator_tag;
    using value_type = std::pair<const TrackId, Feature>;
    using difference_type = std::ptrdiff_t;
    using reference = std::pair<TrackId, const Feature&>;

    struct ArrowProxy {
      reference pair;
      const reference* operator->() const noexcept { return &pair; }
    };
    using pointer = ArrowProxy;

    const_iterator() noexcept : keys_(nullptr), values_(nullptr), idx_(0) {}
    const_iterator(const TrackId* keys,
                   const Feature* values,
                   size_t idx) noexcept
        : keys_(keys), values_(values), idx_(idx) {}

    reference operator*() const noexcept {
      return reference(keys_[idx_], values_[idx_]);
    }
    pointer operator->() const noexcept { return ArrowProxy{**this}; }
    reference operator[](difference_type n) const noexcept {
      return reference(keys_[idx_ + n], values_[idx_ + n]);
    }

    const_iterator& operator++() noexcept {
      ++idx_;
      return *this;
    }
    const_iterator operator++(int) noexcept {
      const_iterator tmp(*this);
      ++idx_;
      return tmp;
    }
    const_iterator& operator--() noexcept {
      --idx_;
      return *this;
    }
    const_iterator operator--(int) noexcept {
      const_iterator tmp(*this);
      --idx_;
      return tmp;
    }
    const_iterator& operator+=(difference_type n) noexcept {
      idx_ = static_cast<size_t>(static_cast<difference_type>(idx_) + n);
      return *this;
    }
    const_iterator& operator-=(difference_type n) noexcept {
      idx_ = static_cast<size_t>(static_cast<difference_type>(idx_) - n);
      return *this;
    }
    friend const_iterator operator+(const_iterator it,
                                    difference_type n) noexcept {
      it += n;
      return it;
    }
    friend const_iterator operator+(difference_type n,
                                    const_iterator it) noexcept {
      it += n;
      return it;
    }
    friend const_iterator operator-(const_iterator it,
                                    difference_type n) noexcept {
      it -= n;
      return it;
    }
    friend difference_type operator-(const const_iterator& a,
                                     const const_iterator& b) noexcept {
      return static_cast<difference_type>(a.idx_) -
             static_cast<difference_type>(b.idx_);
    }

    bool operator==(const const_iterator& other) const noexcept {
      return idx_ == other.idx_ && keys_ == other.keys_;
    }
    bool operator!=(const const_iterator& other) const noexcept {
      return !(*this == other);
    }
    bool operator<(const const_iterator& other) const noexcept {
      return idx_ < other.idx_;
    }
    bool operator<=(const const_iterator& other) const noexcept {
      return idx_ <= other.idx_;
    }
    bool operator>(const const_iterator& other) const noexcept {
      return idx_ > other.idx_;
    }
    bool operator>=(const const_iterator& other) const noexcept {
      return idx_ >= other.idx_;
    }

   private:
    const TrackId* keys_;
    const Feature* values_;
    size_t idx_;
  };

  FlatTrackFeatureMap() = default;
  FlatTrackFeatureMap(const FlatTrackFeatureMap&) = default;
  FlatTrackFeatureMap& operator=(const FlatTrackFeatureMap&) = default;

  FlatTrackFeatureMap(FlatTrackFeatureMap&& other) noexcept
      : keys_(std::move(other.keys_)),
        values_(std::move(other.values_)),
        buckets_(std::move(other.buckets_)),
        num_tombstones_(other.num_tombstones_) {
    other.num_tombstones_ = 0;
  }

  FlatTrackFeatureMap& operator=(FlatTrackFeatureMap&& other) noexcept {
    if (this != &other) {
      keys_ = std::move(other.keys_);
      values_ = std::move(other.values_);
      buckets_ = std::move(other.buckets_);
      num_tombstones_ = other.num_tombstones_;
      other.num_tombstones_ = 0;
    }
    return *this;
  }

  size_t size() const noexcept { return keys_.size(); }
  bool empty() const noexcept { return keys_.empty(); }

  void clear() noexcept {
    keys_.clear();
    values_.clear();
    std::fill(buckets_.begin(), buckets_.end(), kEmpty);
    num_tombstones_ = 0;
  }

  void reserve(size_t n) {
    if (n == 0) {
      return;
    }
    keys_.reserve(n);
    values_.reserve(n);
    const size_t min_buckets = MinBucketsFor(n);
    if (min_buckets > buckets_.size()) {
      Rehash(min_buckets);
    }
  }

  const std::vector<TrackId>& Keys() const noexcept { return keys_; }
  const std::vector<Feature>& Values() const noexcept { return values_; }

  const Feature* Find(TrackId key) const noexcept {
    const uint32_t idx = FindIndex(key);
    return idx == kEmpty ? nullptr : &values_[idx];
  }

  Feature* FindMutable(TrackId key) noexcept {
    const uint32_t idx = FindIndex(key);
    return idx == kEmpty ? nullptr : &values_[idx];
  }

  const_iterator find(TrackId key) const noexcept {
    const uint32_t idx = FindIndex(key);
    return idx == kEmpty ? end()
                         : const_iterator(keys_.data(), values_.data(), idx);
  }

  size_t count(TrackId key) const noexcept {
    return FindIndex(key) != kEmpty ? 1 : 0;
  }

  void InsertOrAssign(TrackId key, const Feature& feat) {
    InsertOrAssignImpl(key, feat);
  }

  void InsertOrAssign(TrackId key, Feature&& feat) {
    InsertOrAssignImpl(key, std::move(feat));
  }

  bool Erase(TrackId key) noexcept {
    if (buckets_.empty()) {
      return false;
    }
    const size_t mask = buckets_.size() - 1;
    size_t slot = static_cast<size_t>(HashKey(key)) & mask;
    while (true) {
      const uint32_t idx = buckets_[slot];
      if (idx == kEmpty) {
        return false;
      }
      if (idx != kTombstone && keys_[idx] == key) {
        const uint32_t last_idx = static_cast<uint32_t>(keys_.size() - 1);
        buckets_[slot] = kTombstone;
        ++num_tombstones_;
        if (idx != last_idx) {
          const TrackId moved_key = keys_[last_idx];
          keys_[idx] = moved_key;
          values_[idx] = std::move(values_[last_idx]);
          size_t moved_slot = static_cast<size_t>(HashKey(moved_key)) & mask;
          while (buckets_[moved_slot] != last_idx) {
            moved_slot = (moved_slot + 1) & mask;
          }
          buckets_[moved_slot] = idx;
        }
        keys_.pop_back();
        values_.pop_back();
        return true;
      }
      slot = (slot + 1) & mask;
    }
  }

  const_iterator begin() const noexcept {
    return const_iterator(keys_.data(), values_.data(), 0);
  }
  const_iterator end() const noexcept {
    return const_iterator(keys_.data(), values_.data(), keys_.size());
  }
  const_iterator cbegin() const noexcept { return begin(); }
  const_iterator cend() const noexcept { return end(); }

 private:
  static constexpr uint32_t kEmpty = std::numeric_limits<uint32_t>::max();
  static constexpr uint32_t kTombstone =
      std::numeric_limits<uint32_t>::max() - 1;
  static constexpr size_t kNoSlot = std::numeric_limits<size_t>::max();
  static constexpr size_t kMinBuckets = 8;

  static inline uint32_t HashKey(TrackId key) noexcept {
    uint32_t x = static_cast<uint32_t>(key) + 0x9e3779b9u;
    x ^= x >> 16;
    x *= 0x85ebca6bu;
    x ^= x >> 13;
    x *= 0xc2b2ae35u;
    x ^= x >> 16;
    return x;
  }

  static size_t MinBucketsFor(size_t count) noexcept {
    if (count == 0) {
      return 0;
    }
    // Enforce max load factor <= 0.65 (13 / 20) with power-of-two capacity.
    const size_t min_needed = (count * 20 + 12) / 13;
    size_t cap = kMinBuckets;
    while (cap < min_needed) {
      cap <<= 1;
    }
    return cap;
  }

  uint32_t FindIndex(TrackId key) const noexcept {
    if (buckets_.empty()) {
      return kEmpty;
    }
    const size_t mask = buckets_.size() - 1;
    size_t slot = static_cast<size_t>(HashKey(key)) & mask;
    while (true) {
      const uint32_t idx = buckets_[slot];
      if (idx == kEmpty) {
        return kEmpty;
      }
      if (idx != kTombstone && keys_[idx] == key) {
        return idx;
      }
      slot = (slot + 1) & mask;
    }
  }

  void Rehash(size_t new_bucket_count) {
    buckets_.assign(new_bucket_count, kEmpty);
    num_tombstones_ = 0;
    const size_t mask = new_bucket_count - 1;
    const uint32_t n = static_cast<uint32_t>(keys_.size());
    for (uint32_t i = 0; i < n; ++i) {
      size_t slot = static_cast<size_t>(HashKey(keys_[i])) & mask;
      while (buckets_[slot] != kEmpty) {
        slot = (slot + 1) & mask;
      }
      buckets_[slot] = i;
    }
  }

  template <typename F>
  void InsertOrAssignImpl(TrackId key, F&& feat) {
    if (buckets_.empty()) {
      Rehash(kMinBuckets);
    }
    const size_t mask = buckets_.size() - 1;
    size_t slot = static_cast<size_t>(HashKey(key)) & mask;
    size_t first_tombstone = kNoSlot;
    while (true) {
      const uint32_t idx = buckets_[slot];
      if (idx == kEmpty) {
        break;
      }
      if (idx == kTombstone) {
        if (first_tombstone == kNoSlot) {
          first_tombstone = slot;
        }
      } else if (keys_[idx] == key) {
        values_[idx] = std::forward<F>(feat);
        return;
      }
      slot = (slot + 1) & mask;
    }

    const size_t new_used =
        keys_.size() + num_tombstones_ + (first_tombstone == kNoSlot ? 1 : 0);
    if (new_used * 20 > buckets_.size() * 13) {
      Rehash(std::max(buckets_.size(), MinBucketsFor(keys_.size() + 1)));
      const size_t new_mask = buckets_.size() - 1;
      size_t new_slot = static_cast<size_t>(HashKey(key)) & new_mask;
      while (buckets_[new_slot] != kEmpty) {
        new_slot = (new_slot + 1) & new_mask;
      }
      const uint32_t new_idx = static_cast<uint32_t>(keys_.size());
      keys_.push_back(key);
      values_.push_back(std::forward<F>(feat));
      buckets_[new_slot] = new_idx;
      return;
    }

    const size_t target_slot =
        (first_tombstone != kNoSlot) ? first_tombstone : slot;
    if (first_tombstone != kNoSlot) {
      --num_tombstones_;
    }
    const uint32_t new_idx = static_cast<uint32_t>(keys_.size());
    keys_.push_back(key);
    values_.push_back(std::forward<F>(feat));
    buckets_[target_slot] = new_idx;
  }

  friend class cereal::access;
  // Bit-for-bit wire-compatible with Cereal's std::unordered_map<TrackId,
  // Feature> serialization (size tag followed by key/value map items).
  template <class Archive>
  void save(Archive& ar) const {
    ar(cereal::make_size_tag(static_cast<cereal::size_type>(keys_.size())));
    for (size_t i = 0; i < keys_.size(); ++i) {
      ar(cereal::make_map_item(keys_[i], values_[i]));
    }
  }

  template <class Archive>
  void load(Archive& ar) {
    cereal::size_type count = 0;
    ar(cereal::make_size_tag(count));
    clear();
    // The size of a corrupt file must not cause a huge allocation.
    reserve(static_cast<size_t>(std::min<cereal::size_type>(count, 1 << 20)));
    for (cereal::size_type i = 0; i < count; ++i) {
      TrackId key;
      Feature value;
      ar(cereal::make_map_item(key, value));
      InsertOrAssign(key, std::move(value));
    }
  }

  std::vector<TrackId> keys_;
  std::vector<Feature> values_;
  std::vector<uint32_t> buckets_;
  size_t num_tombstones_ = 0;
};

// A View contains high level information about an image that has been
// captured. This includes the name, EXIF metadata, and track information that
// is found through feature matching.
class View {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  View();
  explicit View(const std::string& name);
  explicit View(const std::string& name, const double timestamp);

  ~View() = default;
  View(const View&) = default;
  View& operator=(const View&) = default;
  View(View&&) = default;
  View& operator=(View&&) = default;

  const std::string& Name() const;

  void SetEstimated(bool is_estimated);
  bool IsEstimated() const;

  const class Camera& Camera() const;
  class Camera* MutableCamera();

  const struct CameraIntrinsicsPrior& CameraIntrinsicsPrior() const;
  struct CameraIntrinsicsPrior* MutableCameraIntrinsicsPrior();
  void SetCameraIntrinsicsPrior(struct CameraIntrinsicsPrior prior);

  int NumFeatures() const;

  std::vector<TrackId> TrackIds() const;

  const FlatTrackFeatureMap& Features() const { return features_; }

  const Feature* GetFeature(const TrackId track_id) const;

  const TrackId GetTrack(const Feature& feature) const;

  void AddFeature(const TrackId track_id, const Feature& feature);
  void UpdateFeature(const TrackId track_id, const Feature& feature);
  bool RemoveFeature(const TrackId track_id);

  double GetTimestamp() const;
  void SetTimestamp(const double timestamp);

  // Prior
  void SetOrientationPrior(const Eigen::Vector3d& orientation_prior,
                        const Eigen::Matrix3d& orientation_prior_information);
  Eigen::Vector3d GetOrientationPrior() const;
  Eigen::Matrix3d GetOrientationPriorSqrtInformation() const;
  bool HasOrientationPrior() const;

  void SetPositionPrior(const Eigen::Vector3d& position_prior,
                        const Eigen::Matrix3d& position_prior_information);
  Eigen::Vector3d GetPositionPrior() const;
  Eigen::Matrix3d GetPositionPriorSqrtInformation() const;

  bool HasPositionPrior() const;

  void SetGravityPrior(const Eigen::Vector3d& gravity_prior,
                       const Eigen::Matrix3d& gravity_prior_information);
  Eigen::Vector3d GetGravityPrior() const;
  Eigen::Matrix3d GetGravityPriorSqrtInformation() const;
  bool HasGravityPrior() const;

 private:
  // Templated method for disk I/O with cereal. This method tells cereal which
  // data members should be used when reading/writing to/from disk.
  friend class cereal::access;
  template <class Archive>
  void serialize(Archive& ar, const std::uint32_t version) {  // NOLINT
    if (version == 0) {
      ar(name_,
         timestamp_,
         is_estimated_,
         camera_,
         camera_intrinsics_prior_,
         features_,
         features_to_tracks_.map,
         position_prior_,
         position_prior_sqrt_information_,
         has_position_prior_,
         gravity_prior_,
         gravity_prior_sqrt_information_,
         has_gravity_prior_);
      if (!internal::reading_views_without_orientation_prior) {
        ar(orientation_prior_,
           orientation_prior_sqrt_information_,
           has_orientation_prior_);
      }
      if constexpr (Archive::is_loading::value) {
        features_to_tracks_.Clear();
      }
      return;
    }
    // Version 1: features_to_tracks_ is not written. It is the inverse of
    // features_ and is rebuilt lazily on demand in GetTrack().
    ar(name_,
       timestamp_,
       is_estimated_,
       camera_,
       camera_intrinsics_prior_,
       features_,
       position_prior_,
       position_prior_sqrt_information_,
       has_position_prior_,
       gravity_prior_,
       gravity_prior_sqrt_information_,
       has_gravity_prior_,
       orientation_prior_,
       orientation_prior_sqrt_information_,
       has_orientation_prior_);
    if constexpr (Archive::is_loading::value) {
      features_to_tracks_.Clear();
    }
  }

  std::string name_;
  double timestamp_;
  bool is_estimated_;
  class Camera camera_;
  struct CameraIntrinsicsPrior camera_intrinsics_prior_;
  FlatTrackFeatureMap features_;
  // The inverse of features_, built by GetTrack() when needed. GetTrack() is
  // const, so it may run in several threads and has to lock while building. A
  // copy of a view starts with an empty cache, which means that copying never
  // reads a cache another thread is building.
  struct TrackIndex {
    TrackIndex() = default;
    TrackIndex(const TrackIndex&) {}
    TrackIndex& operator=(const TrackIndex&) {
      Clear();
      return *this;
    }
    void Clear() {
      std::unordered_map<Feature, TrackId>().swap(map);
      dirty = true;
    }
    std::unordered_map<Feature, TrackId> map;
    bool dirty = true;
  };
  mutable TrackIndex features_to_tracks_;

  // A prior on an absolute position (e.g. GPS)
  Eigen::Vector3d position_prior_{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d position_prior_sqrt_information_{Eigen::Matrix3d::Identity()};
  bool has_position_prior_{false};

  // A prior on gravity (in the image coordinate system, z-forward, y-down,
  // x-right)
  Eigen::Vector3d gravity_prior_{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d gravity_prior_sqrt_information_{Eigen::Matrix3d::Identity()};
  bool has_gravity_prior_{false};

  // A prior on orientation (world to camera transformation)
  Eigen::Vector3d orientation_prior_{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d orientation_prior_sqrt_information_{Eigen::Matrix3d::Identity()};
  bool has_orientation_prior_{false};
};

}  // namespace theia

CEREAL_CLASS_VERSION(theia::View, 1);

#endif  // THEIA_SFM_VIEW_H_
