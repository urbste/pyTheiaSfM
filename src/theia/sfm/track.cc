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

#include "theia/sfm/track.h"

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <memory>
#include <utility>

namespace theia {

using Eigen::Vector3d;
using Eigen::Vector4d;

Track::Track()
    : point_(Vector4d::Zero()),
      inverse_depth_(0.0),
      reference_view_id_(theia::kInvalidViewId),
      color_(Eigen::Matrix<uint8_t, 3, 1>::Zero()),
      is_estimated_(false) {}

Track::Track(const Track& other)
    : point_(other.point_),
      inverse_depth_(other.inverse_depth_),
      view_ids_(other.view_ids_),
      extras_(other.extras_ ? new TrackExtras(*other.extras_) : nullptr),
      reference_view_id_(other.reference_view_id_),
      color_(other.color_),
      is_estimated_(other.is_estimated_) {}

Track& Track::operator=(const Track& other) {
  if (this == &other) {
    return *this;
  }
  std::unique_ptr<TrackExtras> new_extras(
      other.extras_ ? new TrackExtras(*other.extras_) : nullptr);
  SmallViewIdSet new_view_ids(other.view_ids_);
  point_ = other.point_;
  inverse_depth_ = other.inverse_depth_;
  view_ids_ = std::move(new_view_ids);
  extras_ = std::move(new_extras);
  reference_view_id_ = other.reference_view_id_;
  color_ = other.color_;
  is_estimated_ = other.is_estimated_;
  return *this;
}

int Track::NumViews() const { return static_cast<int>(view_ids_.size()); }

void Track::SetEstimated(const bool is_estimated) {
  is_estimated_ = is_estimated;
}

bool Track::IsEstimated() const { return is_estimated_; }

const Eigen::Vector4d& Track::Point() const { return point_; }

Vector4d* Track::MutablePoint() { return &point_; }

void Track::SetPoint(const Eigen::Vector4d& point) { point_ = point; }

const Eigen::Matrix<uint8_t, 3, 1>& Track::Color() const { return color_; }

Eigen::Matrix<uint8_t, 3, 1>* Track::MutableColor() { return &color_; }

void Track::SetColor(const Eigen::Matrix<uint8_t, 3, 1>& color) {
  color_ = color;
}

void Track::AddView(const ViewId view_id) {
  view_ids_.insert(view_id);
  if (reference_view_id_ == theia::kInvalidViewId) {
    reference_view_id_ = view_id;
  }
}

bool Track::RemoveView(const ViewId view_id) {
  const bool successfull_removed = view_ids_.erase(view_id) > 0;
  if (!successfull_removed) {
    // Removing a view that does not observe the track must not touch the
    // reference view.
    return false;
  }
  if (view_ids_.empty()) {
    reference_view_id_ = theia::kInvalidViewId;
  } else if (reference_view_id_ == view_id ||
             view_ids_.count(reference_view_id_) == 0) {
    // Only re-select the reference view if the removed view was the reference.
    // view_ids_ is strictly sorted, so *begin() is the smallest ViewId in O(1).
    reference_view_id_ = *view_ids_.begin();
  }
  return true;
}

const SmallViewIdSet& Track::ViewIds() const { return view_ids_; }

ViewId Track::ReferenceViewId() const { return reference_view_id_; }

void Track::SetReferenceViewId(const ViewId view_id) {
  reference_view_id_ = view_id;
}

const double& Track::InverseDepth() const { return inverse_depth_; }

double* Track::MutableInverseDepth() { return &inverse_depth_; }

void Track::SetInverseDepth(const double& inverse_depth) {
  inverse_depth_ = inverse_depth;
}

void Track::SetReferenceBearingVector(const Vector3d& ref_bearing) {
  if (extras_ == nullptr && ref_bearing == Vector3d::Zero()) {
    return;
  }
  EnsureExtras()->reference_bearing = ref_bearing;
  MaybeReleaseExtras();
}

const Vector3d& Track::ReferenceBearingVector() const {
  if (extras_ != nullptr) {
    return extras_->reference_bearing;
  }
  static const Vector3d kZero = Vector3d::Zero();
  return kZero;
}

void Track::SetReferenceDescriptor(const Eigen::VectorXf& descriptor) {
  if (extras_ == nullptr && descriptor.size() == 0) {
    return;
  }
  EnsureExtras()->reference_descriptor = descriptor;
  MaybeReleaseExtras();
}

const Eigen::VectorXf& Track::ReferenceDescriptor() const {
  if (extras_ != nullptr) {
    return extras_->reference_descriptor;
  }
  static const Eigen::VectorXf kEmpty;
  return kEmpty;
}

void Track::SetPositionPrior(const Vector3d& position,
                             const Eigen::Matrix3d& sqrt_information) {
  TrackExtras* extras = EnsureExtras();
  extras->position_prior = position;
  extras->position_prior_sqrt_information = sqrt_information;
  extras->has_position_prior = true;
}

bool Track::SetPositionPriorCovariance(const Vector3d& position,
                                       const Eigen::Matrix3d& covariance) {
  // Check that the covariance is symmetric positive definite before inverting.
  const Eigen::Matrix3d symmetric_covariance =
      0.5 * (covariance + covariance.transpose());
  Eigen::LLT<Eigen::Matrix3d> cov_llt(symmetric_covariance);
  if (cov_llt.info() != Eigen::Success) {
    return false;
  }
  const Eigen::Matrix3d information = symmetric_covariance.inverse();
  // Information = L * L^T, so S = L^T satisfies S^T * S = Information.
  Eigen::LLT<Eigen::Matrix3d> info_llt(
      0.5 * (information + information.transpose()));
  if (info_llt.info() != Eigen::Success) {
    return false;
  }
  SetPositionPrior(position, info_llt.matrixU());
  return true;
}

bool Track::HasPositionPrior() const {
  return extras_ != nullptr && extras_->has_position_prior;
}

const Vector3d& Track::PositionPrior() const {
  if (extras_ != nullptr) {
    return extras_->position_prior;
  }
  static const Vector3d kZero = Vector3d::Zero();
  return kZero;
}

const Eigen::Matrix3d& Track::PositionPriorSqrtInformation() const {
  if (extras_ != nullptr) {
    return extras_->position_prior_sqrt_information;
  }
  static const Eigen::Matrix3d kIdentity = Eigen::Matrix3d::Identity();
  return kIdentity;
}

void Track::RemovePositionPrior() {
  if (extras_ == nullptr) {
    return;
  }
  extras_->has_position_prior = false;
  extras_->position_prior.setZero();
  extras_->position_prior_sqrt_information.setIdentity();
  MaybeReleaseExtras();
}

}  // namespace theia
