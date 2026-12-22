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

#ifndef THEIA_SFM_TRACK_H_
#define THEIA_SFM_TRACK_H_

#include <Eigen/Core>
#include <algorithm>
#include <cereal/access.hpp>
#include <cereal/cereal.hpp>
#include <cereal/types/unordered_set.hpp>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdint.h>
#include <unordered_set>
#include <utility>

#include "theia/io/eigen_serializable.h"
#include "theia/sfm/types.h"

namespace theia {

// Compact, value-semantic, strictly sorted small-vector set of ViewIds.
// Stores up to kInlineCapacity (4) ViewIds inline with zero heap allocations,
// spilling to a single contiguous heap buffer with 2x growth for longer tracks.
// Layout: 16 B inline + 4 B size + 4 B capacity + 8 B heap_data = 32 bytes.
class SmallViewIdSet {
 public:
  static constexpr uint32_t kInlineCapacity = 4;

  using value_type = ViewId;
  using key_type = ViewId;
  using const_iterator = const ViewId*;
  using iterator = const ViewId*;
  using size_type = size_t;
  using difference_type = std::ptrdiff_t;

  SmallViewIdSet() noexcept
      : size_(0), capacity_(kInlineCapacity), heap_data_(nullptr) {}

  ~SmallViewIdSet() { delete[] heap_data_; }

  SmallViewIdSet(const SmallViewIdSet& other)
      : size_(other.size_), capacity_(kInlineCapacity), heap_data_(nullptr) {
    if (other.size_ > kInlineCapacity) {
      heap_data_ = new ViewId[other.size_];
      capacity_ = other.size_;
      std::copy(other.data(), other.data() + other.size_, heap_data_);
    } else if (other.size_ > 0) {
      std::copy(other.data(), other.data() + other.size_, inline_data_);
    }
  }

  SmallViewIdSet& operator=(const SmallViewIdSet& other) {
    if (this == &other) {
      return *this;
    }
    if (other.size_ <= kInlineCapacity) {
      delete[] heap_data_;
      heap_data_ = nullptr;
      capacity_ = kInlineCapacity;
      size_ = other.size_;
      if (size_ > 0) {
        std::copy(other.data(), other.data() + size_, inline_data_);
      }
    } else if (heap_data_ != nullptr && capacity_ >= other.size_) {
      size_ = other.size_;
      std::copy(other.data(), other.data() + size_, heap_data_);
    } else {
      ViewId* new_data = new ViewId[other.size_];
      std::copy(other.data(), other.data() + other.size_, new_data);
      delete[] heap_data_;
      heap_data_ = new_data;
      size_ = other.size_;
      capacity_ = other.size_;
    }
    return *this;
  }

  SmallViewIdSet(SmallViewIdSet&& other) noexcept
      : size_(other.size_),
        capacity_(other.capacity_),
        heap_data_(other.heap_data_) {
    if (heap_data_ == nullptr) {
      if (size_ > 0) {
        std::copy(other.inline_data_, other.inline_data_ + size_, inline_data_);
      }
    } else {
      other.heap_data_ = nullptr;
    }
    other.size_ = 0;
    other.capacity_ = kInlineCapacity;
  }

  SmallViewIdSet& operator=(SmallViewIdSet&& other) noexcept {
    if (this == &other) {
      return *this;
    }
    delete[] heap_data_;
    size_ = other.size_;
    capacity_ = other.capacity_;
    heap_data_ = other.heap_data_;
    if (heap_data_ == nullptr) {
      if (size_ > 0) {
        std::copy(other.inline_data_, other.inline_data_ + size_, inline_data_);
      }
    } else {
      other.heap_data_ = nullptr;
    }
    other.size_ = 0;
    other.capacity_ = kInlineCapacity;
    return *this;
  }

  const ViewId* data() const noexcept {
    return heap_data_ != nullptr ? heap_data_ : inline_data_;
  }
  const_iterator begin() const noexcept { return data(); }
  const_iterator end() const noexcept { return data() + size_; }
  const_iterator cbegin() const noexcept { return data(); }
  const_iterator cend() const noexcept { return data() + size_; }
  size_type size() const noexcept { return size_; }
  bool empty() const noexcept { return size_ == 0; }
  void clear() noexcept { size_ = 0; }

  const_iterator find(ViewId id) const noexcept {
    const ViewId* d = data();
    const ViewId* last = d + size_;
    if (size_ <= 16) {
      for (const ViewId* p = d; p != last; ++p) {
        if (*p == id) {
          return p;
        }
        if (*p > id) {
          return last;
        }
      }
      return last;
    }
    const ViewId* it = std::lower_bound(d, last, id);
    return (it != last && *it == id) ? it : last;
  }

  size_type count(ViewId id) const noexcept {
    return find(id) != end() ? 1 : 0;
  }

  std::pair<const_iterator, bool> insert(ViewId id) {
    ViewId* d = mutable_data();
    ViewId* last = d + size_;
    ViewId* pos;
    if (size_ > 0 && id > d[size_ - 1]) {
      pos = last;
    } else if (size_ <= 16) {
      pos = d;
      while (pos != last && *pos < id) {
        ++pos;
      }
    } else {
      pos = std::lower_bound(d, last, id);
    }
    if (pos != last && *pos == id) {
      return {pos, false};
    }
    const size_type idx = static_cast<size_type>(pos - d);
    if (size_ == capacity_) {
      const uint32_t new_cap = capacity_ * 2;
      ViewId* new_data = new ViewId[new_cap];
      if (idx > 0) {
        std::copy(d, d + idx, new_data);
      }
      new_data[idx] = id;
      if (idx < size_) {
        std::copy(d + idx, d + size_, new_data + idx + 1);
      }
      delete[] heap_data_;
      heap_data_ = new_data;
      capacity_ = new_cap;
      ++size_;
      return {heap_data_ + idx, true};
    }
    if (idx < size_) {
      std::move_backward(d + idx, d + size_, d + size_ + 1);
    }
    d[idx] = id;
    ++size_;
    return {d + idx, true};
  }

  size_type erase(ViewId id) noexcept {
    ViewId* d = mutable_data();
    const ViewId* it = find(id);
    const ViewId* last = d + size_;
    if (it == last) {
      return 0;
    }
    const size_type idx = static_cast<size_type>(it - d);
    if (idx + 1 < size_) {
      std::move(d + idx + 1, d + size_, d + idx);
    }
    --size_;
    return 1;
  }

  bool operator==(const SmallViewIdSet& other) const noexcept {
    return size_ == other.size_ &&
           std::equal(data(), data() + size_, other.data());
  }

  bool operator!=(const SmallViewIdSet& other) const noexcept {
    return !(*this == other);
  }

  operator std::unordered_set<ViewId>() const {
    return std::unordered_set<ViewId>(begin(), end());
  }

 private:
  ViewId* mutable_data() noexcept {
    return heap_data_ != nullptr ? heap_data_ : inline_data_;
  }

  ViewId inline_data_[kInlineCapacity];
  uint32_t size_;
  uint32_t capacity_;
  ViewId* heap_data_;
};

static_assert(sizeof(SmallViewIdSet) == 32,
              "SmallViewIdSet should remain 32 bytes.");

// A track contains information about a 3D point and the views that observe the
// point. This is based off of LibMV's Structure class:
// https://github.com/libmv/libmv/blob/master/src/libmv/multiview/structure.h
class Track {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Track();
  ~Track() = default;
  Track(const Track& other);
  Track& operator=(const Track& other);
  Track(Track&& other) noexcept = default;
  Track& operator=(Track&& other) noexcept = default;

  int NumViews() const;

  void SetEstimated(const bool is_estimated);
  bool IsEstimated() const;

  const Eigen::Vector4d& Point() const;
  Eigen::Vector4d* MutablePoint();
  void SetPoint(const Eigen::Vector4d& point);

  const Eigen::Matrix<uint8_t, 3, 1>& Color() const;
  Eigen::Matrix<uint8_t, 3, 1>* MutableColor();
  void SetColor(const Eigen::Matrix<uint8_t, 3, 1>& color);

  void AddView(const ViewId view_id);
  bool RemoveView(const ViewId view_id);

  const SmallViewIdSet& ViewIds() const;

  ViewId ReferenceViewId() const;
  // Sets the view that anchors the inverse depth parametrization. The view
  // should observe the track; the reference bearing vector and inverse depth
  // must be re-initialized afterwards (Reconstruction::InitializeTrackInverseDepth).
  void SetReferenceViewId(const ViewId view_id);

  const double& InverseDepth() const;
  double* MutableInverseDepth();
  void SetInverseDepth(const double& inverse_depth);

  void SetReferenceBearingVector(const Eigen::Vector3d& ref_bearing);
  const Eigen::Vector3d& ReferenceBearingVector() const;

  void SetReferenceDescriptor(const Eigen::VectorXf& descriptor);
  const Eigen::VectorXf& ReferenceDescriptor() const;

  // Optional prior on the 3D position of the track (e.g. a ground control point
  // or a LiDAR point). When present and BundleAdjustmentOptions::
  // use_point_priors is set, bundle adjustment adds the residual
  // sqrt_information * (X - position) for optimized tracks. The position is in
  // the same units as the reconstruction (e.g. meters).
  //
  // The sqrt information S satisfies S^T S = Sigma^-1 (Sigma: covariance of the
  // position). The residual is whitened by S, so a larger S means a tighter
  // prior.
  void SetPositionPrior(const Eigen::Vector3d& position,
                        const Eigen::Matrix3d& sqrt_information);
  // Same as SetPositionPrior() but takes the 3x3 covariance of the position
  // and computes the sqrt information from its inverse. Returns false (and
  // leaves the track unchanged) if the covariance is not symmetric positive
  // definite.
  bool SetPositionPriorCovariance(const Eigen::Vector3d& position,
                                  const Eigen::Matrix3d& covariance);
  bool HasPositionPrior() const;
  const Eigen::Vector3d& PositionPrior() const;
  const Eigen::Matrix3d& PositionPriorSqrtInformation() const;
  void RemovePositionPrior();

 private:
  // Rarely-used optional per-track attributes allocated out-of-line on demand
  // so standard tracks stay compact (96 bytes inline).
  struct TrackExtras {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Eigen::Vector3d reference_bearing = Eigen::Vector3d::Zero();
    Eigen::VectorXf reference_descriptor;
    bool has_position_prior = false;
    Eigen::Vector3d position_prior = Eigen::Vector3d::Zero();
    Eigen::Matrix3d position_prior_sqrt_information =
        Eigen::Matrix3d::Identity();

    bool IsEmpty() const {
      return !has_position_prior && reference_descriptor.size() == 0 &&
             reference_bearing == Eigen::Vector3d::Zero();
    }
  };

  TrackExtras* EnsureExtras() {
    if (extras_ == nullptr) {
      extras_.reset(new TrackExtras());
    }
    return extras_.get();
  }

  void MaybeReleaseExtras() {
    if (extras_ != nullptr && extras_->IsEmpty()) {
      extras_.reset();
    }
  }

  // Templated method for disk I/O with cereal. This method tells cereal which
  // data members should be used when reading/writing to/from disk.
  friend class cereal::access;
  // Version 1 does NOT write view_ids_: a Track only knows its views through
  // the Reconstruction, which rebuilds view_ids_ from the views on load (see
  // Reconstruction::serialize, version >= 2). A version 1 Track therefore only
  // round-trips inside a Reconstruction archive; serialized on its own it loads
  // with an empty view_ids_.
  template <class Archive>
  void serialize(Archive& ar, const std::uint32_t version) {  // NOLINT
    if (version == 0) {
      if constexpr (Archive::is_saving::value) {
        std::unordered_set<ViewId> view_ids_set(view_ids_.begin(),
                                                view_ids_.end());
        static const Eigen::Vector3d kZeroBearing = Eigen::Vector3d::Zero();
        static const Eigen::VectorXf kEmptyDescriptor;
        const Eigen::Vector3d& bearing =
            extras_ != nullptr ? extras_->reference_bearing : kZeroBearing;
        const Eigen::VectorXf& descriptor =
            extras_ != nullptr ? extras_->reference_descriptor
                               : kEmptyDescriptor;
        ar(is_estimated_,
           view_ids_set,
           reference_view_id_,
           inverse_depth_,
           point_,
           color_,
           bearing,
           descriptor);
      } else {
        std::unordered_set<ViewId> view_ids_set;
        Eigen::Vector3d bearing = Eigen::Vector3d::Zero();
        Eigen::VectorXf descriptor;
        ar(is_estimated_,
           view_ids_set,
           reference_view_id_,
           inverse_depth_,
           point_,
           color_,
           bearing,
           descriptor);
        view_ids_.clear();
        for (const ViewId vid : view_ids_set) {
          view_ids_.insert(vid);
        }
        extras_.reset();
        if (bearing != Eigen::Vector3d::Zero() || descriptor.size() > 0) {
          TrackExtras* extras = EnsureExtras();
          extras->reference_bearing = bearing;
          extras->reference_descriptor = std::move(descriptor);
        }
      }
      return;
    }

    if constexpr (Archive::is_saving::value) {
      static const Eigen::Vector3d kZeroBearing = Eigen::Vector3d::Zero();
      static const Eigen::VectorXf kEmptyDescriptor;
      const Eigen::Vector3d& bearing =
          extras_ != nullptr ? extras_->reference_bearing : kZeroBearing;
      const Eigen::VectorXf& descriptor =
          extras_ != nullptr ? extras_->reference_descriptor : kEmptyDescriptor;
      ar(is_estimated_,
         reference_view_id_,
         inverse_depth_,
         cereal::binary_data(point_.data(), 4 * sizeof(double)),
         cereal::binary_data(color_.data(), 3 * sizeof(uint8_t)),
         cereal::binary_data(bearing.data(), 3 * sizeof(double)),
         descriptor);
      // Version 2 appends the optional position prior: a flag, followed by the
      // prior only if it is set (so tracks without a prior stay compact).
      // Version 1 archives (e.g. existing .recon files) do not contain these
      // fields and load without a prior.
      if (version >= 2) {
        const bool has_prior =
            extras_ != nullptr && extras_->has_position_prior;
        ar(has_prior);
        if (has_prior) {
          ar(cereal::binary_data(extras_->position_prior.data(),
                                 3 * sizeof(double)),
             cereal::binary_data(
                 extras_->position_prior_sqrt_information.data(),
                 9 * sizeof(double)));
        }
      }
    } else {
      Eigen::Vector3d bearing = Eigen::Vector3d::Zero();
      Eigen::VectorXf descriptor;
      ar(is_estimated_,
         reference_view_id_,
         inverse_depth_,
         cereal::binary_data(point_.data(), 4 * sizeof(double)),
         cereal::binary_data(color_.data(), 3 * sizeof(uint8_t)),
         cereal::binary_data(bearing.data(), 3 * sizeof(double)),
         descriptor);
      extras_.reset();
      if (bearing != Eigen::Vector3d::Zero() || descriptor.size() > 0) {
        TrackExtras* extras = EnsureExtras();
        extras->reference_bearing = bearing;
        extras->reference_descriptor = std::move(descriptor);
      }
      if (version >= 2) {
        bool has_prior = false;
        ar(has_prior);
        if (has_prior) {
          TrackExtras* extras = EnsureExtras();
          extras->has_position_prior = true;
          ar(cereal::binary_data(extras->position_prior.data(),
                                 3 * sizeof(double)),
             cereal::binary_data(
                 extras->position_prior_sqrt_information.data(),
                 9 * sizeof(double)));
        }
      }
    }
  }

  Eigen::Vector4d point_;
  double inverse_depth_;
  SmallViewIdSet view_ids_;
  std::unique_ptr<TrackExtras> extras_;
  ViewId reference_view_id_;
  Eigen::Matrix<uint8_t, 3, 1> color_;
  bool is_estimated_;
};

}  // namespace theia

CEREAL_CLASS_VERSION(theia::Track, 2);

#endif  // THEIA_SFM_TRACK_H_
