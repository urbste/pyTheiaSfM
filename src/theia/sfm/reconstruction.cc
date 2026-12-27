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

#include "theia/sfm/reconstruction.h"

#include <Eigen/Core>
#include <Eigen/SVD>
#include <glog/logging.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "theia/sfm/feature.h"
#include "theia/sfm/pose/util.h"
#include "theia/sfm/track.h"
#include "theia/sfm/transformation/transform_reconstruction.h"
#include "theia/sfm/types.h"
#include "theia/sfm/view.h"
#include "theia/util/map_util.h"
#include "theia/util/util.h"

namespace theia {

namespace {

// Return whether the track contains the same view twice.
bool DuplicateViewsExistInTrack(
    const std::vector<std::pair<ViewId, Feature> >& track) {
  std::vector<ViewId> view_ids;
  view_ids.reserve(track.size());
  for (const auto& feature : track) {
    view_ids.push_back(feature.first);
  }
  std::sort(view_ids.begin(), view_ids.end());
  return (std::adjacent_find(view_ids.begin(), view_ids.end()) !=
          view_ids.end());
}

double Median(std::vector<double>* data) {
  int n = data->size();
  std::vector<double>::iterator mid_point = data->begin() + n / 2;
  std::nth_element(data->begin(), mid_point, data->end());
  return *mid_point;
}

}  // namespace

Reconstruction::Reconstruction()
    : next_track_id_(0),
      next_view_id_(0),
      next_camera_intrinsics_group_id_(0) {}

Reconstruction::~Reconstruction() {}

void Reconstruction::RebuildTrackViewIds() {
  bool warned_missing_track = false;
  for (const auto& [view_id, view] : views_) {
    for (const auto& track_and_feature : view.Features()) {
      const TrackId track_id = track_and_feature.first;
      class Track* track = tracks_.FindMutable(track_id);
      if (track == nullptr) {
        if (!warned_missing_track) {
          LOG(WARNING) << "View " << view_id << " references track " << track_id
                       << " which is not in the reconstruction; skipping.";
          warned_missing_track = true;
        }
        continue;
      }
      track->AddView(view_id);
    }
  }
}

ViewId Reconstruction::ViewIdFromName(const std::string& view_name) const {
  return FindWithDefault(view_name_to_id_, view_name, kInvalidViewId);
}

ViewId Reconstruction::ViewIdFromTimestamp(const double& timestamp_s) const {
  return FindWithDefault(view_timestamp_to_id_, timestamp_s, kInvalidViewId);
}

ViewId Reconstruction::AddView(const std::string& view_name,
                               const double timestamp) {
  return AddView(view_name, next_camera_intrinsics_group_id_, timestamp);
}

ViewId Reconstruction::AddView(const std::string& view_name,
                               const CameraIntrinsicsGroupId group_id,
                               const double timestamp) {
  return AddViewWithSharedTimestamp(
      view_name, group_id, timestamp, /*enforce_unique_timestamp=*/true);
}

ViewId Reconstruction::AddViewWithSharedTimestamp(
    const std::string& view_name,
    const CameraIntrinsicsGroupId group_id,
    const double timestamp,
    const bool enforce_unique_timestamp) {
  if (ContainsKey(view_name_to_id_, view_name)) {
    LOG(WARNING) << "Could not add view with the name " << view_name
                 << " because that name already exists in the reconstruction.";
    return kInvalidViewId;
  }

  if (enforce_unique_timestamp &&
      ContainsKey(view_timestamp_to_id_, timestamp)) {
    LOG(WARNING)
        << "Could not add view with the timestamp " << timestamp
        << " because that timestamp already exists in the reconstruction.";
    return kInvalidViewId;
  }

  if (view_name.empty()) {
    LOG(WARNING)
        << "View name was empty. Could not add view to reconstruction.";
    return kInvalidViewId;
  }

  class View new_view(view_name, timestamp);

  // If the camera intrinsics group already exists, set the internal intrinsics
  // of each camera to point to the same underlying intrinsics.
  if (camera_intrinsics_groups_[group_id].size() > 0) {
    const ViewId view_id_in_intrinsics_group =
        *camera_intrinsics_groups_[group_id].begin();
    const Camera& intrinsics_group_camera =
        CHECK_NOTNULL(views_.Find(view_id_in_intrinsics_group))->Camera();

    // Set the shared_ptr objects to point to the same place so that the
    // intrinsics are truly shared.
    new_view.MutableCamera()->MutableCameraIntrinsics() =
        intrinsics_group_camera.CameraIntrinsics();
  }
  new_view.SetTimestamp(timestamp);
  // Add the view to the reconstruction.
  views_.Emplace(next_view_id_, std::move(new_view));
  view_name_to_id_.emplace(view_name, next_view_id_);
  // Only the first view at a given timestamp is indexed for monocular lookup.
  if (!ContainsKey(view_timestamp_to_id_, timestamp)) {
    view_timestamp_to_id_.emplace(timestamp, next_view_id_);
  }
  // Add this view to the camera intrinsics group, and vice versa.
  view_id_to_camera_intrinsics_group_id_.emplace(next_view_id_, group_id);
  camera_intrinsics_groups_[group_id].emplace(next_view_id_);
  // A view added without a group must not join a group chosen by the caller.
  next_camera_intrinsics_group_id_ =
      std::max(next_camera_intrinsics_group_id_, group_id + 1);

  ++next_view_id_;
  return next_view_id_ - 1;
}

bool Reconstruction::RemoveView(const ViewId view_id) {
  class View* view = views_.FindMutable(view_id);
  if (view == nullptr) {
    LOG(WARNING)
        << "Could not remove the view from the reconstruction because the view "
           "does not exist.";
    return false;
  }

  for (const auto& track_and_feature : view->Features()) {
    const TrackId track_id = track_and_feature.first;
    class Track* track = MutableTrack(track_id);
    if (track == nullptr) {
      LOG(WARNING) << "Could not remove the view from the track because the "
                      "track does not exist";
      return false;
    }

    if (!track->RemoveView(view_id)) {
      LOG(WARNING) << "Could not remove the view from the track";
      return false;
    }

    // Remove the track if it no longer contains any views.
    if (track->NumViews() == 0) {
      RemoveTrack(track_id);
    }
  }

  // Remove the view name.
  const std::string& view_name = view->Name();
  view_name_to_id_.erase(view_name);
  const double& timestamp_s = view->GetTimestamp();
  view_timestamp_to_id_.erase(timestamp_s);

  // Remove the view from the camera intrinsics groups.
  const CameraIntrinsicsGroupId group_id =
      CameraIntrinsicsGroupIdFromViewId(view_id);
  view_id_to_camera_intrinsics_group_id_.erase(view_id);
  std::unordered_set<ViewId>& camera_intrinsics_group =
      FindOrDie(camera_intrinsics_groups_, group_id);
  camera_intrinsics_group.erase(view_id);
  if (camera_intrinsics_group.size() == 0) {
    camera_intrinsics_groups_.erase(group_id);
  }

  // Remove the view.
  views_.Erase(view_id);
  return true;
}

int Reconstruction::NumViews() const { return static_cast<int>(views_.size()); }

const class View* Reconstruction::View(const ViewId view_id) const {
  return views_.Find(view_id);
}

class View* Reconstruction::MutableView(const ViewId view_id) {
  return views_.FindMutable(view_id);
}

std::vector<ViewId> Reconstruction::ViewIds() const {
  std::vector<ViewId> view_ids;
  view_ids.reserve(views_.size());
  for (const auto& view : views_) {
    view_ids.push_back(view.first);
  }
  return view_ids;
}

// Get the camera intrinsics group id for the view id.
CameraIntrinsicsGroupId Reconstruction::CameraIntrinsicsGroupIdFromViewId(
    const ViewId view_id) const {
  return FindWithDefault(view_id_to_camera_intrinsics_group_id_,
                         view_id,
                         kInvalidCameraIntrinsicsGroupId);
}

// Return all view ids with the given camera intrinsics group id. If an
// invalid or non-existant group is chosen then an empty set will be returned.
std::unordered_set<ViewId> Reconstruction::GetViewsInCameraIntrinsicGroup(
    const CameraIntrinsicsGroupId group_id) const {
  return FindWithDefault(
      camera_intrinsics_groups_, group_id, std::unordered_set<ViewId>());
}

std::unordered_set<CameraIntrinsicsGroupId>
Reconstruction::CameraIntrinsicsGroupIds() const {
  std::unordered_set<CameraIntrinsicsGroupId> group_ids;
  group_ids.reserve(camera_intrinsics_groups_.size());
  for (const auto& groups : camera_intrinsics_groups_) {
    group_ids.emplace(groups.first);
  }
  return group_ids;
}

int Reconstruction::NumCameraIntrinsicGroups() const {
  return camera_intrinsics_groups_.size();
}

TrackId Reconstruction::AddTrack() {
  const TrackId new_track_id = next_track_id_;
  CHECK(tracks_.Find(new_track_id) == nullptr)
      << "The reconstruction already contains a track with id: "
      << new_track_id;

  tracks_.Emplace(new_track_id);
  ++next_track_id_;
  return new_track_id;
}

void Reconstruction::ReserveTracks(const size_t expected_total_num_tracks) {
  // Only reserve when it can grow capacity to avoid unnecessary churn.
  if (expected_total_num_tracks > tracks_.size()) {
    tracks_.reserve(expected_total_num_tracks);
  }
}

void Reconstruction::AddTrack(const theia::TrackId& track_id) {
  CHECK(tracks_.Find(track_id) == nullptr)
      << "The reconstruction already contains a track with id: " << track_id;

  tracks_.Emplace(track_id);
}

bool Reconstruction::AddObservation(const ViewId view_id,
                                    const TrackId track_id,
                                    const Feature& feature) {
  class View* view = views_.FindMutable(view_id);
  CHECK(view != nullptr)
      << "View does not exist. AddObservation may only be used to add "
         "observations to an existing view.";
  class Track* track = tracks_.FindMutable(track_id);
  CHECK(track != nullptr)
      << "Track does not exist. AddObservation may only be used to add "
         "observations to an existing track.";

  if (view->GetFeature(track_id) != nullptr) {
    LOG(WARNING)
        << "Cannot add a new observation of track " << track_id
        << " because the view already contains an observation of the track.";
    return false;
  }

  const auto& views_observing_track = track->ViewIds();
  if (ContainsKey(views_observing_track, view_id)) {
    LOG(WARNING) << "Cannot add a new observation of track " << track_id
                 << " because the track is already observed by view "
                 << view_id;
    return false;
  }

  view->AddFeature(track_id, feature);
  track->AddView(view_id);
  return true;
}

TrackId Reconstruction::AddTrack(
    const std::vector<std::pair<ViewId, Feature> >& track) {
  if (track.size() < 2) {
    LOG(WARNING) << "Tracks must have at least 2 observations (" << track.size()
                 << " were given). Cannot add track to the reconstruction";
    return kInvalidTrackId;
  }

  if (DuplicateViewsExistInTrack(track)) {
    LOG(WARNING) << "Cannot add a track that contains the same view twice to "
                    "the reconstruction.";
    return kInvalidTrackId;
  }

  const TrackId new_track_id = next_track_id_;
  CHECK(tracks_.Find(new_track_id) == nullptr)
      << "The reconstruction already contains a track with id: "
      << new_track_id;

  class Track new_track;
  for (const auto& observation : track) {
    // Make sure the view exists in the model.
    class View* view = views_.FindMutable(observation.first);
    CHECK(view != nullptr)
        << "Cannot add a track with containing an observation in view id "
        << observation.first << " because the view does not exist.";

    // Add view to track.
    new_track.AddView(observation.first);

    // Add track to view.
    view->AddFeature(new_track_id, observation.second);
  }

  tracks_.Emplace(new_track_id, std::move(new_track));
  ++next_track_id_;
  return new_track_id;
}

TrackId Reconstruction::AddTrack(const Eigen::Vector4d& point,
                                 const Eigen::Matrix<uint8_t, 3, 1>& color,
                                 const bool is_estimated) {
  const TrackId new_track_id = next_track_id_;
  CHECK(tracks_.Find(new_track_id) == nullptr)
      << "The reconstruction already contains a track with id: "
      << new_track_id;

  auto [new_track, inserted] = tracks_.Emplace(new_track_id);
  new_track->SetPoint(point);
  new_track->SetColor(color);
  new_track->SetEstimated(is_estimated);
  ++next_track_id_;
  return new_track_id;
}

bool Reconstruction::RemoveTrack(const TrackId track_id) {
  class Track* track = tracks_.FindMutable(track_id);
  if (track == nullptr) {
    LOG(WARNING) << "Cannot remove a track that does not exist";
    return false;
  }

  // Remove track from views.
  for (const ViewId view_id : track->ViewIds()) {
    class View* view = views_.FindMutable(view_id);
    if (view == nullptr) {
      LOG(WARNING) << "Could not remove a track from the view because the view "
                      "does not exist";
      return false;
    }

    if (!view->RemoveFeature(track_id)) {
      LOG(WARNING) << "Could not remove the track from the view because the "
                      "track is not observed by the view.";
      return false;
    }
  }

  // Delete from the reconstruction.
  tracks_.Erase(track_id);
  return true;
}

int Reconstruction::NumTracks() const {
  return static_cast<int>(tracks_.size());
}

const class Track* Reconstruction::Track(const TrackId track_id) const {
  return tracks_.Find(track_id);
}

class Track* Reconstruction::MutableTrack(const TrackId track_id) {
  return tracks_.FindMutable(track_id);
}

std::vector<TrackId> Reconstruction::TrackIds() const {
  std::vector<TrackId> track_ids;
  track_ids.reserve(tracks_.size());
  for (const auto& track : tracks_) {
    track_ids.push_back(track.first);
  }
  return track_ids;
}

void Reconstruction::Normalize() {
  // First normalize the position so that the marginal median of the camera
  // positions is at the origin.
  std::vector<std::vector<double> > camera_positions(3);
  Eigen::Vector3d median_camera_position;
  const auto& view_ids = ViewIds();
  for (const ViewId view_id : view_ids) {
    const class View* view = View(view_id);
    if (view == nullptr || !view->IsEstimated()) {
      continue;
    }

    const Eigen::Vector3d point = view->Camera().GetPosition();
    camera_positions[0].push_back(point[0]);
    camera_positions[1].push_back(point[1]);
    camera_positions[2].push_back(point[2]);
  }
  median_camera_position(0) = Median(&camera_positions[0]);
  median_camera_position(1) = Median(&camera_positions[1]);
  median_camera_position(2) = Median(&camera_positions[2]);
  TransformReconstruction(
      Eigen::Matrix3d::Identity(), -median_camera_position, 1.0, this);

  // Get the estimated track ids.
  const auto& temp_track_ids = TrackIds();
  std::vector<TrackId> track_ids;
  track_ids.reserve(temp_track_ids.size());
  for (const TrackId track_id : temp_track_ids) {
    const class Track* track = Track(track_id);
    if (track == nullptr || !track->IsEstimated()) {
      continue;
    }
    track_ids.emplace_back(track_id);
  }

  if (track_ids.size() == 0) {
    return;
  }

  // Compute the marginal median of the 3D points.
  std::vector<std::vector<double> > points(3);
  Eigen::Vector3d median;
  for (const TrackId track_id : track_ids) {
    const class Track* track = Track(track_id);
    const Eigen::Vector3d point = track->Point().hnormalized();
    points[0].push_back(point[0]);
    points[1].push_back(point[1]);
    points[2].push_back(point[2]);
  }
  median(0) = Median(&points[0]);
  median(1) = Median(&points[1]);
  median(2) = Median(&points[2]);

  // Find the median absolute deviation of the points from the median.
  std::vector<double> distance_to_median;
  distance_to_median.reserve(track_ids.size());
  for (const TrackId track_id : track_ids) {
    const class Track* track = Track(track_id);
    const Eigen::Vector3d point = track->Point().hnormalized();
    distance_to_median.emplace_back((point - median).lpNorm<1>());
  }
  // This will scale the reconstruction so that the median absolute deviation of
  // the points is 100.
  const double scale = 100.0 / Median(&distance_to_median);
  TransformReconstruction(
      Eigen::Matrix3d::Identity(), Eigen::Vector3d::Zero(), scale, this);

  // Most images are taken relatively upright with the x-direction of the image
  // parallel to the ground plane. We can solve for the transformation that
  // tries to best align the x-directions to the ground plane by finding the
  // null vector of the covariance matrix of per-camera x-directions.
  Eigen::Matrix3d correlation;
  correlation.setZero();
  for (const ViewId view_id : view_ids) {
    const class View* view = View(view_id);
    if (view == nullptr || !view->IsEstimated()) {
      continue;
    }
    const Camera& camera = View(view_id)->Camera();
    const Eigen::Vector3d x =
        camera.GetOrientationAsRotationMatrix().transpose() *
        Eigen::Vector3d(1.0, 0.0, 0.0);
    correlation += x * x.transpose();
  }

  // The up-direction is computed as the null vector of the covariance matrix.
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(correlation, Eigen::ComputeFullV);
  const Eigen::Vector3d plane_normal = svd.matrixV().rightCols<1>();

  // We want the coordinate system to be such that the cameras lie on the x-z
  // plane with the y vector pointing up. Thus, the plane normal should be equal
  // to the positive y-direction.
  Eigen::Matrix3d rotation =
      Eigen::Quaterniond::FromTwoVectors(plane_normal, Eigen::Vector3d(0, 1, 0))
          .toRotationMatrix();
  TransformReconstruction(rotation, Eigen::Vector3d::Zero(), 1.0, this);
}

void Reconstruction::GetSubReconstruction(
    const std::unordered_set<ViewId>& views_in_subset,
    Reconstruction* subreconstruction) const {
  CHECK_NOTNULL(subreconstruction);

  // Copy the "next" ids.
  subreconstruction->next_track_id_ = next_track_id_;
  subreconstruction->next_view_id_ = next_view_id_;
  subreconstruction->next_camera_intrinsics_group_id_ =
      next_camera_intrinsics_group_id_;

  // Copy the view information. Also store the tracks in each view so that we
  // may easily retreive them below.
  subreconstruction->views_.reserve(views_in_subset.size());
  subreconstruction->view_name_to_id_.reserve(views_in_subset.size());
  subreconstruction->view_timestamp_to_id_.reserve(views_in_subset.size());
  std::unordered_set<TrackId> tracks_in_views;
  for (const ViewId view_id : views_in_subset) {
    const class View* view = views_.Find(view_id);
    // Skip this view id if it does not exist in the reconstruction.
    if (view == nullptr) {
      continue;
    }

    // Set the view information.
    subreconstruction->views_.InsertOrAssign(view_id, *view);
    subreconstruction->view_name_to_id_[view->Name()] = view_id;
    subreconstruction->view_timestamp_to_id_[view->GetTimestamp()] = view_id;
    // Set the intrinsics group id information.
    const CameraIntrinsicsGroupId& intrinsics_group_id =
        FindOrDie(view_id_to_camera_intrinsics_group_id_, view_id);
    subreconstruction->view_id_to_camera_intrinsics_group_id_[view_id] =
        intrinsics_group_id;
    subreconstruction->camera_intrinsics_groups_[intrinsics_group_id].emplace(
        view_id);

    // Add the tracks from this view to our track container.
    for (const auto& track_and_feature : view->Features()) {
      tracks_in_views.emplace(track_and_feature.first);
    }
  }

  // Copy the tracks.
  subreconstruction->tracks_.reserve(tracks_in_views.size());
  for (const TrackId track_id : tracks_in_views) {
    const class Track* track = tracks_.Find(track_id);
    // Skip this track if it somehow is not present in the reconstruction.
    if (track == nullptr) {
      continue;
    }

    // Create the new track by copying the values of the old track.
    class Track new_track;
    new_track.SetEstimated(track->IsEstimated());
    *new_track.MutablePoint() = track->Point();
    *new_track.MutableColor() = track->Color();

    // The new track should only contain observations from views in the
    // subreconstruction. We perform a set intersection to find these views.
    const auto& views_observing_track = track->ViewIds();
    std::unordered_set<ViewId> common_views;
    ContainerIntersection(
        views_in_subset, views_observing_track, &common_views);

    // Add the common views to the new track.
    for (const ViewId view_id : common_views) {
      new_track.AddView(view_id);
    }

    // Set the track in the subreconstruction.
    subreconstruction->tracks_.Emplace(track_id, std::move(new_track));
  }
}

bool Reconstruction::InitializeTrackInverseDepth(const TrackId track_id) {
  class Track* track = MutableTrack(track_id);
  if (track == nullptr || track->NumViews() == 0) {
    return false;
  }

  // The reference view must be an estimated view that observes the track.
  // Otherwise fall back to the estimated observer with the smallest view id.
  const auto is_valid_reference = [&](const ViewId view_id) {
    const class View* view = View(view_id);
    return view != nullptr && view->IsEstimated() &&
           view->GetFeature(track_id) != nullptr;
  };
  ViewId ref_view_id = track->ReferenceViewId();
  if (ref_view_id == kInvalidViewId || !track->ViewIds().count(ref_view_id) ||
      !is_valid_reference(ref_view_id)) {
    ref_view_id = kInvalidViewId;
    for (const ViewId view_id : track->ViewIds()) {
      if (is_valid_reference(view_id) &&
          (ref_view_id == kInvalidViewId || view_id < ref_view_id)) {
        ref_view_id = view_id;
      }
    }
    if (ref_view_id == kInvalidViewId) {
      return false;
    }
    track->SetReferenceViewId(ref_view_id);
  }

  const class View* ref_view = View(ref_view_id);
  const Camera& ref_cam = ref_view->Camera();
  // An orthographic camera has no viewing ray through the camera center.
  if (ref_cam.GetCameraIntrinsicsModelType() ==
      CameraIntrinsicsModelType::ORTHOGRAPHIC) {
    return false;
  }

  // Unit bearing vector of the reference observation.
  Eigen::Vector3d bearing =
      ref_cam.PixelToNormalizedCoordinates(ref_view->GetFeature(track_id)->point_);
  if (!bearing.allFinite() || bearing.norm() < 1e-12) {
    return false;
  }
  bearing.normalize();

  // The inverse depth is w / ||R (X - w c)||, i.e. the inverse of the distance
  // between the camera center and the point along the bearing ray. For finite
  // points (w = 1) this is 1 / range; points at infinity have w = 0.
  Eigen::Vector4d point = track->Point();
  if (!point.allFinite()) {
    return false;
  }
  if (point[3] < 0.0) {
    point = -point;
  }
  const Eigen::Vector3d p_cam =
      ref_cam.GetOrientationAsRotationMatrix() *
      (point.head<3>() - point[3] * ref_cam.GetPosition());
  const double range = p_cam.norm();
  if (!std::isfinite(range) || range < 1e-12) {
    return false;
  }
  // The point has to lie in front of the reference ray (it can not be
  // represented as a positive depth along the bearing otherwise).
  if (p_cam.dot(bearing) <= 0.0) {
    return false;
  }

  track->SetReferenceBearingVector(bearing);
  track->SetInverseDepth(point[3] / range);
  return true;
}

void Reconstruction::InitializeInverseDepth() {
  for (const auto& track_id : TrackIds()) {
    const class Track* track = this->Track(track_id);
    if (track == nullptr || !track->IsEstimated()) {
      continue;
    }
    if (!InitializeTrackInverseDepth(track_id)) {
      LOG(WARNING) << "Could not initialize the inverse depth of track "
                   << track_id << ".";
    }
  }
}

RigId Reconstruction::AddCameraRig(const CameraRig& camera_rig) {
  const RigId rig_id = next_rig_id_++;
  camera_rigs_[rig_id] = camera_rig;
  return rig_id;
}

const CameraRig* Reconstruction::GetCameraRig(const RigId rig_id) const {
  return FindOrNull(camera_rigs_, rig_id);
}

CameraRig* Reconstruction::MutableCameraRig(const RigId rig_id) {
  return FindOrNull(camera_rigs_, rig_id);
}

std::vector<RigId> Reconstruction::RigIds() const {
  std::vector<RigId> ids;
  ids.reserve(camera_rigs_.size());
  for (const auto& entry : camera_rigs_) {
    ids.push_back(entry.first);
  }
  return ids;
}

int Reconstruction::NumCameraRigs() const {
  return static_cast<int>(camera_rigs_.size());
}

CaptureId Reconstruction::AddCapture(const RigId rig_id,
                                     const double timestamp) {
  if (!ContainsKey(camera_rigs_, rig_id)) {
    LOG(WARNING) << "Could not add capture because rig " << rig_id
                 << " does not exist.";
    return kInvalidCaptureId;
  }
  if (ContainsKey(rig_timestamp_to_capture_id_[rig_id], timestamp)) {
    LOG(WARNING) << "Could not add capture because timestamp " << timestamp
                 << " already exists for rig " << rig_id;
    return kInvalidCaptureId;
  }

  const CaptureId capture_id = next_capture_id_++;
  rig_captures_.emplace(capture_id, RigCapture(rig_id, timestamp));
  rig_timestamp_to_capture_id_[rig_id][timestamp] = capture_id;
  return capture_id;
}

CaptureId Reconstruction::AddRigCapture(
    const RigId rig_id,
    const double timestamp,
    const std::map<RigCameraId, std::string>& rig_camera_id_to_view_name) {
  if (GetCameraRig(rig_id) == nullptr) {
    LOG(WARNING) << "Could not add rig capture because rig " << rig_id
                 << " does not exist.";
    return kInvalidCaptureId;
  }
  if (rig_camera_id_to_view_name.empty()) {
    LOG(WARNING) << "AddRigCapture requires at least one view name.";
    return kInvalidCaptureId;
  }

  const CaptureId capture_id = AddCapture(rig_id, timestamp);
  if (capture_id == kInvalidCaptureId) {
    return kInvalidCaptureId;
  }

  CameraRig* rig = MutableCameraRig(rig_id);
  for (const auto& sensor_and_name : rig_camera_id_to_view_name) {
    const RigCameraId rig_camera_id = sensor_and_name.first;
    const std::string& view_name = sensor_and_name.second;
    RigSensor* sensor = rig->MutableSensor(rig_camera_id);
    if (sensor == nullptr) {
      LOG(WARNING) << "Rig " << rig_id << " has no sensor " << rig_camera_id;
      continue;
    }

    CameraIntrinsicsGroupId group_id = sensor->intrinsics_group_id;
    if (group_id == kInvalidCameraIntrinsicsGroupId) {
      group_id = next_camera_intrinsics_group_id_++;
      sensor->intrinsics_group_id = group_id;
    }

    const ViewId view_id = AddViewWithSharedTimestamp(
        view_name, group_id, timestamp, /*enforce_unique_timestamp=*/false);
    if (view_id == kInvalidViewId) {
      LOG(WARNING) << "Failed to add view " << view_name
                   << " for rig capture.";
      continue;
    }
    SetViewRigMembership(view_id, rig_id, rig_camera_id, capture_id);
  }
  return capture_id;
}

bool Reconstruction::SetViewRigMembership(const ViewId view_id,
                                          const RigId rig_id,
                                          const RigCameraId rig_camera_id,
                                          const CaptureId capture_id) {
  if (views_.Find(view_id) == nullptr) {
    return false;
  }
  RigCapture* capture = MutableRigCapture(capture_id);
  const CameraRig* rig = GetCameraRig(rig_id);
  if (capture == nullptr || rig == nullptr || !rig->HasSensor(rig_camera_id)) {
    return false;
  }
  if (capture->GetRigId() != rig_id) {
    return false;
  }
  if (!capture->AddView(rig_camera_id, view_id) &&
      capture->ViewIdForCamera(rig_camera_id) != view_id) {
    return false;
  }

  ViewRigMembership membership;
  membership.rig_id = rig_id;
  membership.rig_camera_id = rig_camera_id;
  membership.capture_id = capture_id;
  view_id_to_rig_membership_[view_id] = membership;
  return true;
}

bool Reconstruction::ViewHasRigMembership(const ViewId view_id) const {
  return ContainsKey(view_id_to_rig_membership_, view_id);
}

const ViewRigMembership* Reconstruction::GetViewRigMembership(
    const ViewId view_id) const {
  return FindOrNull(view_id_to_rig_membership_, view_id);
}

const RigCapture* Reconstruction::GetRigCapture(
    const CaptureId capture_id) const {
  return FindOrNull(rig_captures_, capture_id);
}

RigCapture* Reconstruction::MutableRigCapture(const CaptureId capture_id) {
  return FindOrNull(rig_captures_, capture_id);
}

std::vector<CaptureId> Reconstruction::CaptureIds() const {
  std::vector<CaptureId> ids;
  ids.reserve(rig_captures_.size());
  for (const auto& entry : rig_captures_) {
    ids.push_back(entry.first);
  }
  return ids;
}

std::vector<CaptureId> Reconstruction::CaptureIdsForRig(
    const RigId rig_id) const {
  std::vector<CaptureId> ids;
  for (const auto& entry : rig_captures_) {
    if (entry.second.GetRigId() == rig_id) {
      ids.push_back(entry.first);
    }
  }
  return ids;
}

CaptureId Reconstruction::CaptureIdFromRigAndTimestamp(
    const RigId rig_id, const double timestamp) const {
  const auto* timestamp_map = FindOrNull(rig_timestamp_to_capture_id_, rig_id);
  if (timestamp_map == nullptr) {
    return kInvalidCaptureId;
  }
  return FindWithDefault(*timestamp_map, timestamp, kInvalidCaptureId);
}

int Reconstruction::NumCaptures() const {
  return static_cast<int>(rig_captures_.size());
}

}  // namespace theia
