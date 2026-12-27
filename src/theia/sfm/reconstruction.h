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

#ifndef THEIA_SFM_RECONSTRUCTION_H_
#define THEIA_SFM_RECONSTRUCTION_H_

#include <algorithm>
#include <cereal/access.hpp>
#include <cereal/cereal.hpp>
#include <cereal/types/string.hpp>
#include <cereal/types/unordered_map.hpp>
#include <cereal/types/unordered_set.hpp>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iterator>
#include <map>
#include <memory>
#include <new>
#include <stdint.h>
#include <string>
#include <tuple>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "theia/sfm/feature.h"
#include "theia/sfm/rig/camera_rig.h"
#include "theia/sfm/rig/rig_capture.h"
#include "theia/sfm/track.h"
#include "theia/sfm/types.h"
#include "theia/sfm/view.h"

namespace theia {

// Pointer-stable paged dense slot map from unsigned integer IDs (ViewId /
// TrackId) to ValueType. Dense sequential IDs are stored in fixed-size heap
// pages of (1 << kPageShift) slots for O(1) shift+index lookup without hashing
// or per-element heap allocations, while guaranteeing full pointer stability
// across insertions. Arbitrary large or sparse out-of-range IDs spill cleanly
// into an unordered_map overflow without excessive memory allocation.
// Serializes with Cereal using the exact same wire format as
// std::unordered_map<IdType, ValueType>.
template <typename IdType, typename ValueType, size_t kPageShift = 12>
class PagedIdMap {
  static_assert(std::is_unsigned<IdType>::value,
                "PagedIdMap requires an unsigned integer IdType.");

 public:
  static constexpr size_t kPageSize = size_t{1} << kPageShift;
  static constexpr size_t kPageMask = kPageSize - 1;
  static constexpr size_t kMaxPagedId = size_t{1} << 24;
  static constexpr size_t kMaxPageJump = 64;

  using key_type = IdType;
  using mapped_type = ValueType;
  using value_type = std::pair<const IdType, ValueType>;
  using size_type = size_t;
  using difference_type = std::ptrdiff_t;

 private:
  struct Page {
    alignas(ValueType) unsigned char storage[kPageSize * sizeof(ValueType)];
    uint8_t occupied[kPageSize];
    uint32_t count = 0;

    Page() noexcept { std::memset(occupied, 0, sizeof(occupied)); }

    ~Page() {
      if (count == 0) {
        return;
      }
      for (size_t i = 0; i < kPageSize; ++i) {
        if (occupied[i]) {
          ptr(i)->~ValueType();
        }
      }
    }

    Page(const Page&) = delete;
    Page& operator=(const Page&) = delete;

    void* raw_slot(size_t off) noexcept {
      return storage + off * sizeof(ValueType);
    }

    ValueType* ptr(size_t off) noexcept {
      return std::launder(
          reinterpret_cast<ValueType*>(storage + off * sizeof(ValueType)));
    }

    const ValueType* ptr(size_t off) const noexcept {
      return std::launder(reinterpret_cast<const ValueType*>(
          storage + off * sizeof(ValueType)));
    }
  };

  using OverflowMap = std::unordered_map<IdType, ValueType>;

 public:
  template <bool IsConst>
  class IteratorImpl {
    using MapPtr =
        typename std::conditional<IsConst, const PagedIdMap*, PagedIdMap*>::type;
    using ValRef =
        typename std::conditional<IsConst, const ValueType&, ValueType&>::type;
    using OverflowIter =
        typename std::conditional<IsConst,
                                  typename OverflowMap::const_iterator,
                                  typename OverflowMap::iterator>::type;

    friend class PagedIdMap;
    friend class IteratorImpl<true>;

   public:
    using iterator_category = std::forward_iterator_tag;
    using value_type = std::pair<const IdType, ValueType>;
    using difference_type = std::ptrdiff_t;
    using reference = std::pair<const IdType, ValRef>;

    struct ArrowProxy {
      reference pair;
      const reference* operator->() const noexcept { return &pair; }
    };
    using pointer = ArrowProxy;

    IteratorImpl() noexcept : map_(nullptr), page_idx_(0), slot_idx_(0) {}

    template <bool OtherConst,
              typename = typename std::enable_if<IsConst && !OtherConst>::type>
    IteratorImpl(const IteratorImpl<OtherConst>& other) noexcept
        : map_(other.map_),
          page_idx_(other.page_idx_),
          slot_idx_(other.slot_idx_),
          overflow_it_(other.overflow_it_) {}

    reference operator*() const noexcept {
      if (page_idx_ < map_->pages_.size()) {
        const IdType id =
            static_cast<IdType>((page_idx_ << kPageShift) | slot_idx_);
        return reference(id, *map_->pages_[page_idx_]->ptr(slot_idx_));
      }
      return reference(overflow_it_->first, overflow_it_->second);
    }

    pointer operator->() const noexcept { return ArrowProxy{**this}; }

    IteratorImpl& operator++() noexcept {
      if (page_idx_ < map_->pages_.size()) {
        ++slot_idx_;
        AdvanceToNextValid();
      } else {
        ++overflow_it_;
      }
      return *this;
    }

    IteratorImpl operator++(int) noexcept {
      IteratorImpl tmp(*this);
      ++(*this);
      return tmp;
    }

    bool operator==(const IteratorImpl& other) const noexcept {
      if (map_ != other.map_ || page_idx_ != other.page_idx_) {
        return false;
      }
      if (map_ == nullptr || page_idx_ < map_->pages_.size()) {
        return slot_idx_ == other.slot_idx_;
      }
      return overflow_it_ == other.overflow_it_;
    }

    bool operator!=(const IteratorImpl& other) const noexcept {
      return !(*this == other);
    }

   private:
    IteratorImpl(MapPtr map,
                 size_t page_idx,
                 size_t slot_idx,
                 OverflowIter overflow_it) noexcept
        : map_(map),
          page_idx_(page_idx),
          slot_idx_(slot_idx),
          overflow_it_(overflow_it) {}

    void AdvanceToNextValid() noexcept {
      const size_t num_pages = map_->pages_.size();
      while (page_idx_ < num_pages) {
        const Page* pg = map_->pages_[page_idx_].get();
        if (pg != nullptr && pg->count > 0) {
          while (slot_idx_ < kPageSize) {
            if (pg->occupied[slot_idx_]) {
              return;
            }
            ++slot_idx_;
          }
        }
        ++page_idx_;
        slot_idx_ = 0;
      }
      overflow_it_ = map_->overflow_.begin();
    }

    MapPtr map_;
    size_t page_idx_;
    size_t slot_idx_;
    OverflowIter overflow_it_;
  };

  using iterator = IteratorImpl<false>;
  using const_iterator = IteratorImpl<true>;

  PagedIdMap() = default;
  ~PagedIdMap() = default;

  PagedIdMap(const PagedIdMap& other)
      : overflow_(other.overflow_),
        size_(other.size_),
        reserved_pages_(other.reserved_pages_) {
    pages_.resize(other.pages_.size());
    for (size_t p = 0; p < other.pages_.size(); ++p) {
      const Page* src = other.pages_[p].get();
      if (src == nullptr || src->count == 0) {
        continue;
      }
      auto dst = std::make_unique<Page>();
      for (size_t i = 0; i < kPageSize; ++i) {
        if (src->occupied[i]) {
          ::new (dst->raw_slot(i)) ValueType(*src->ptr(i));
          dst->occupied[i] = 1;
          ++dst->count;
        }
      }
      pages_[p] = std::move(dst);
    }
  }

  PagedIdMap& operator=(const PagedIdMap& other) {
    if (this != &other) {
      PagedIdMap tmp(other);
      swap(tmp);
    }
    return *this;
  }

  PagedIdMap(PagedIdMap&& other) noexcept
      : pages_(std::move(other.pages_)),
        overflow_(std::move(other.overflow_)),
        size_(other.size_),
        reserved_pages_(other.reserved_pages_) {
    other.size_ = 0;
    other.reserved_pages_ = 0;
  }

  PagedIdMap& operator=(PagedIdMap&& other) noexcept {
    if (this != &other) {
      pages_ = std::move(other.pages_);
      overflow_ = std::move(other.overflow_);
      size_ = other.size_;
      reserved_pages_ = other.reserved_pages_;
      other.size_ = 0;
      other.reserved_pages_ = 0;
    }
    return *this;
  }

  void swap(PagedIdMap& other) noexcept {
    pages_.swap(other.pages_);
    overflow_.swap(other.overflow_);
    std::swap(size_, other.size_);
    std::swap(reserved_pages_, other.reserved_pages_);
  }

  size_t size() const noexcept { return size_; }
  bool empty() const noexcept { return size_ == 0; }

  void clear() noexcept {
    pages_.clear();
    overflow_.clear();
    size_ = 0;
    reserved_pages_ = 0;
  }

  void reserve(size_t n) {
    if (n == 0) {
      return;
    }
    const size_t capped = std::min(n, kMaxPagedId);
    const size_t needed_pages = (capped + kPageSize - 1) >> kPageShift;
    if (needed_pages > reserved_pages_) {
      reserved_pages_ = needed_pages;
    }
    if (needed_pages > pages_.capacity()) {
      pages_.reserve(needed_pages);
    }
  }

  const ValueType* Find(IdType id) const noexcept {
    const size_t uid = static_cast<size_t>(id);
    const size_t p = uid >> kPageShift;
    if (p < pages_.size()) {
      const Page* pg = pages_[p].get();
      if (pg != nullptr) {
        const size_t off = uid & kPageMask;
        if (pg->occupied[off]) {
          return pg->ptr(off);
        }
      }
    }
    if (overflow_.empty()) {
      return nullptr;
    }
    const auto it = overflow_.find(id);
    return it == overflow_.end() ? nullptr : &it->second;
  }

  ValueType* FindMutable(IdType id) noexcept {
    const size_t uid = static_cast<size_t>(id);
    const size_t p = uid >> kPageShift;
    if (p < pages_.size()) {
      Page* pg = pages_[p].get();
      if (pg != nullptr) {
        const size_t off = uid & kPageMask;
        if (pg->occupied[off]) {
          return pg->ptr(off);
        }
      }
    }
    if (overflow_.empty()) {
      return nullptr;
    }
    const auto it = overflow_.find(id);
    return it == overflow_.end() ? nullptr : &it->second;
  }

  template <typename... Args>
  std::pair<ValueType*, bool> Emplace(IdType id, Args&&... args) {
    if (ValueType* existing = FindMutable(id)) {
      return {existing, false};
    }
    const size_t uid = static_cast<size_t>(id);
    const size_t p = uid >> kPageShift;
    const size_t max_allowed_page =
        std::min(kMaxPagedId >> kPageShift,
                 std::max(pages_.size(), reserved_pages_) * 2 + kMaxPageJump);
    if (uid < kMaxPagedId && p <= max_allowed_page) {
      if (p >= pages_.size()) {
        pages_.resize(p + 1);
      }
      if (pages_[p] == nullptr) {
        pages_[p] = std::make_unique<Page>();
      }
      Page* pg = pages_[p].get();
      const size_t off = uid & kPageMask;
      ::new (pg->raw_slot(off)) ValueType(std::forward<Args>(args)...);
      pg->occupied[off] = 1;
      ++pg->count;
      ++size_;
      return {pg->ptr(off), true};
    }
    auto [it, inserted] =
        overflow_.emplace(std::piecewise_construct,
                          std::forward_as_tuple(id),
                          std::forward_as_tuple(std::forward<Args>(args)...));
    if (inserted) {
      ++size_;
    }
    return {&it->second, inserted};
  }

  ValueType* InsertOrAssign(IdType id, const ValueType& value) {
    if (ValueType* existing = FindMutable(id)) {
      *existing = value;
      return existing;
    }
    return Emplace(id, value).first;
  }

  ValueType* InsertOrAssign(IdType id, ValueType&& value) {
    if (ValueType* existing = FindMutable(id)) {
      *existing = std::move(value);
      return existing;
    }
    return Emplace(id, std::move(value)).first;
  }

  bool Erase(IdType id) {
    const size_t uid = static_cast<size_t>(id);
    const size_t p = uid >> kPageShift;
    if (p < pages_.size()) {
      Page* pg = pages_[p].get();
      if (pg != nullptr) {
        const size_t off = uid & kPageMask;
        if (pg->occupied[off]) {
          pg->ptr(off)->~ValueType();
          pg->occupied[off] = 0;
          --pg->count;
          --size_;
          if (pg->count == 0) {
            pages_[p].reset();
          }
          return true;
        }
      }
    }
    if (!overflow_.empty()) {
      const auto it = overflow_.find(id);
      if (it != overflow_.end()) {
        overflow_.erase(it);
        --size_;
        return true;
      }
    }
    return false;
  }

  iterator begin() noexcept {
    iterator it(this, 0, 0, overflow_.end());
    it.AdvanceToNextValid();
    return it;
  }

  iterator end() noexcept {
    return iterator(this, pages_.size(), 0, overflow_.end());
  }

  const_iterator begin() const noexcept {
    const_iterator it(this, 0, 0, overflow_.end());
    it.AdvanceToNextValid();
    return it;
  }

  const_iterator end() const noexcept {
    return const_iterator(this, pages_.size(), 0, overflow_.end());
  }

  const_iterator cbegin() const noexcept { return begin(); }
  const_iterator cend() const noexcept { return end(); }

 private:
  friend class cereal::access;
  // Bit-for-bit wire-compatible with Cereal's std::unordered_map<IdType,
  // ValueType> serialization (size tag followed by key/value map items).
  template <class Archive>
  void save(Archive& ar) const {
    ar(cereal::make_size_tag(static_cast<cereal::size_type>(size_)));
    for (size_t p = 0; p < pages_.size(); ++p) {
      const Page* pg = pages_[p].get();
      if (pg == nullptr || pg->count == 0) {
        continue;
      }
      const size_t base_id = p << kPageShift;
      for (size_t off = 0; off < kPageSize; ++off) {
        if (pg->occupied[off]) {
          const IdType id = static_cast<IdType>(base_id | off);
          ar(cereal::make_map_item(id, *pg->ptr(off)));
        }
      }
    }
    for (const auto& kv : overflow_) {
      ar(cereal::make_map_item(kv.first, kv.second));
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
      IdType key;
      ValueType value;
      ar(cereal::make_map_item(key, value));
      Emplace(key, std::move(value));
    }
  }

  std::vector<std::unique_ptr<Page>> pages_;
  OverflowMap overflow_;
  size_t size_ = 0;
  size_t reserved_pages_ = 0;
};

// A Reconstruction is the main object for structure from motion. It contains
// all the 3D and camera information as well as visibility constraints. That is,
// it contains Tracks and Views and the constraints between them.
//
// The API of this class is based on LibMV's Reconstruction:
// https://github.com/libmv/libmv/blob/master/src/libmv/reconstruction/reconstruction.h
//
// The main difference is that LibMV keeps the relationship between tracks and
// views in one large global map, whereas we maintain the view to track
// relationship within each view or track object.
class Reconstruction {
 public:
  Reconstruction();
  ~Reconstruction();
  Reconstruction(const Reconstruction&) = default;
  Reconstruction& operator=(const Reconstruction&) = default;
  Reconstruction(Reconstruction&&) = default;
  Reconstruction& operator=(Reconstruction&&) = default;

  // Returns the unique ViewId of the view name, or kInvalidViewId if the view
  // does not
  // exist.
  ViewId ViewIdFromName(const std::string& view_name) const;

  // Returns the unique ViewId of the view name, or kInvalidViewId if the view
  // does not
  // exist.
  ViewId ViewIdFromTimestamp(const double& timestamp_s) const;

  // Creates a new view and returns the view id.
  ViewId AddView(const std::string& view_name, const double timestamp);
  // Creates a new view and assigns it to the specified camera intrinsics group.
  ViewId AddView(const std::string& view_name,
                 const CameraIntrinsicsGroupId group_id,
                 const double timestamp);
  // Removes the view from the reconstruction and removes all references to the
  // view in the tracks. Any tracks that have zero views after this view is
  // removed are also removed.
  bool RemoveView(const ViewId view_id);
  int NumViews() const;

  // Returns the View or a nullptr if the track does not exist.
  const class View* View(const ViewId view_id) const;
  class View* MutableView(const ViewId view_id);

  // Return all ViewIds in the reconstruction.
  std::vector<ViewId> ViewIds() const;

  // Get the camera intrinsics group id for the view id.
  CameraIntrinsicsGroupId CameraIntrinsicsGroupIdFromViewId(
      const ViewId view_id) const;

  // Return all view ids with the given camera intrinsics group id. If an
  // invalid or non-existant group is chosen then an empty set will be returned.
  std::unordered_set<ViewId> GetViewsInCameraIntrinsicGroup(
      const CameraIntrinsicsGroupId group_id) const;
  int NumCameraIntrinsicGroups() const;

  // Returns all group ids.
  std::unordered_set<CameraIntrinsicsGroupId> CameraIntrinsicsGroupIds() const;

  // Adds an empty track to the reconstruction. Note that this assumes that the
  // user will manage the visibility of the track.
  TrackId AddTrack();

  // Reserve internal storage for tracks to avoid rehashing during bulk insert.
  void ReserveTracks(const size_t expected_total_num_tracks);

  // This can be dangerous. The user has to manage all track ids.
  void AddTrack(const theia::TrackId& track_id);

  // Adds an observation between the track and the view to the
  // reconstruction. Returns true upon successful insertion of the
  // observation. If the track already contains an observation to this view then
  // false is returned. If the view/track does not exist, or another failure is
  // encountered then a failure is thrown.
  // sigma squared is the approximated measurement accuracy of the image
  // observation We set it to 1.0 pixel in the standard case. However, if you
  // know, that you can measure the image points more accurately (e.g. aruco
  // markers) you can set this value here
  bool AddObservation(const ViewId view_id,
                      const TrackId track_id,
                      const Feature& feature);

  // Add a new track to the reconstruction. If successful, the new track id is
  // returned. Failure results when multiple features from the same image are
  // present, and kInvalidTrackId is returned.
  TrackId AddTrack(const std::vector<std::pair<ViewId, Feature> >& track);

  // Adds a new track and sets its properties in a single call for efficiency.
  // Returns the new track id.
  TrackId AddTrack(const Eigen::Vector4d& point,
                   const Eigen::Matrix<uint8_t, 3, 1>& color,
                   const bool is_estimated);

  // Removes the track from the reconstruction including the corresponding
  // features that are present in the view that observe it.
  bool RemoveTrack(const TrackId track_id);
  int NumTracks() const;

  // Returns the Track or a nullptr if the track does not exist.
  const class Track* Track(const TrackId track_id) const;
  class Track* MutableTrack(const TrackId track_id);

  // Return all TrackIds in the reconstruction.
  std::vector<TrackId> TrackIds() const;

  // Normalizes the reconstruction such that the "center" of the reconstruction
  // is moved to the origin and the reconstruction is scaled such that the
  // median distance of 3D points from the origin is 100.0. This does not affect
  // the reprojection error. A rotation is applied such that the x-z plane is
  // set to the dominating plane of the cameras.
  //
  // NOTE: This implementation is inspired by the BAL problem normalization in
  // Ceres Solver.
  void Normalize();

  // Obtain a sub-reconstruction which only contains the specified views and
  // corresponding tracks observed by those views. All views and tracks maintain
  // the same IDs as the original reconstruction.
  void GetSubReconstruction(const std::unordered_set<ViewId>& views_in_subset,
                            Reconstruction* subreconstruction) const;
                            
  // Initializes the inverse depth parametrization (reference view, unit
  // reference bearing vector and inverse depth = w / range) of all estimated
  // tracks from their 3D points. The inverse depth block is measured along the
  // bearing ray, so it is valid for central cameras with a field of view above
  // 180 degrees as well. Returns nothing; tracks that can not be represented
  // (no estimated observing view, point behind the reference ray, orthographic
  // reference camera) keep their previous state.
  void InitializeInverseDepth();

  // Same as InitializeInverseDepth() for a single track (estimated or not).
  // If the stored reference view is not an estimated observer a new one is
  // selected. Returns false if the track can not be represented.
  bool InitializeTrackInverseDepth(const TrackId track_id);

  // ---------------------------- Camera rigs ---------------------------- //
  // Adds a camera rig definition (abstract body + sensor extrinsics). The
  // returned RigId is unique within this reconstruction.
  RigId AddCameraRig(const CameraRig& camera_rig);
  const CameraRig* GetCameraRig(const RigId rig_id) const;
  CameraRig* MutableCameraRig(const RigId rig_id);
  std::vector<RigId> RigIds() const;
  int NumCameraRigs() const;

  // Creates an empty capture (body pose + timestamp) for |rig_id|. Timestamps
  // must be unique per rig. Member Views may share this timestamp.
  CaptureId AddCapture(const RigId rig_id, const double timestamp);

  // Creates a capture and Adds one View per entry in
  // |rig_camera_id_to_view_name|. Intrinsics groups are taken from each
  // RigSensor when set, otherwise a fresh group is allocated per sensor.
  CaptureId AddRigCapture(
      const RigId rig_id,
      const double timestamp,
      const std::map<RigCameraId, std::string>& rig_camera_id_to_view_name);

  bool SetViewRigMembership(const ViewId view_id,
                            const RigId rig_id,
                            const RigCameraId rig_camera_id,
                            const CaptureId capture_id);
  bool ViewHasRigMembership(const ViewId view_id) const;
  const ViewRigMembership* GetViewRigMembership(const ViewId view_id) const;

  const RigCapture* GetRigCapture(const CaptureId capture_id) const;
  RigCapture* MutableRigCapture(const CaptureId capture_id);
  std::vector<CaptureId> CaptureIds() const;
  std::vector<CaptureId> CaptureIdsForRig(const RigId rig_id) const;
  CaptureId CaptureIdFromRigAndTimestamp(const RigId rig_id,
                                         const double timestamp) const;
  int NumCaptures() const;

 private:
  // Templated method for disk I/O with cereal. This method tells cereal which
  // data members should be used when reading/writing to/from disk.
  friend class cereal::access;
  template <class Archive>
  void serialize(Archive& ar, const std::uint32_t version) {  // NOLINT
    ar(next_track_id_,
       next_view_id_,
       view_name_to_id_,
       view_timestamp_to_id_,
       views_,
       tracks_,
       view_id_to_camera_intrinsics_group_id_,
       camera_intrinsics_groups_);
    if (version >= 1) {
      ar(next_rig_id_,
         next_capture_id_,
         camera_rigs_,
         rig_captures_,
         view_id_to_rig_membership_,
         rig_timestamp_to_capture_id_);
    }
    if constexpr (Archive::is_loading::value) {
      // The next free group id is not part of the format.
      next_camera_intrinsics_group_id_ = 0;
      for (const auto& group : camera_intrinsics_groups_) {
        next_camera_intrinsics_group_id_ =
            std::max(next_camera_intrinsics_group_id_, group.first + 1);
      }
      // Version 2+ does not store Track::view_ids_; they are the inverse of the
      // views' feature maps and are rebuilt here.
      if (version >= 2) {
        RebuildTrackViewIds();
      }
    }
  }

  // Fills Track::view_ids_ for every track from the views' features.
  void RebuildTrackViewIds();

  // Helper used by AddRigCapture: like AddView but allows a shared timestamp
  // when the View will be attached to a RigCapture.
  ViewId AddViewWithSharedTimestamp(const std::string& view_name,
                                    const CameraIntrinsicsGroupId group_id,
                                    const double timestamp,
                                    const bool enforce_unique_timestamp);

  TrackId next_track_id_;
  ViewId next_view_id_;
  CameraIntrinsicsGroupId next_camera_intrinsics_group_id_;
  RigId next_rig_id_ = 0;
  CaptureId next_capture_id_ = 0;

  std::unordered_map<std::string, ViewId> view_name_to_id_;
  std::unordered_map<double, ViewId> view_timestamp_to_id_;
  PagedIdMap<ViewId, class View, 8> views_;
  PagedIdMap<TrackId, class Track, 12> tracks_;

  std::unordered_map<ViewId, CameraIntrinsicsGroupId>
      view_id_to_camera_intrinsics_group_id_;
  std::unordered_map<CameraIntrinsicsGroupId, std::unordered_set<ViewId> >
      camera_intrinsics_groups_;

  aligned_unordered_map<RigId, CameraRig> camera_rigs_;
  aligned_unordered_map<CaptureId, RigCapture> rig_captures_;
  std::unordered_map<ViewId, ViewRigMembership> view_id_to_rig_membership_;
  // Keyed as (rig_id, timestamp) via a string or pair hash — store nested map.
  std::unordered_map<RigId, std::unordered_map<double, CaptureId>>
      rig_timestamp_to_capture_id_;
};

}  // namespace theia

CEREAL_CLASS_VERSION(theia::Reconstruction, 2);

#endif  // THEIA_SFM_RECONSTRUCTION_H_
