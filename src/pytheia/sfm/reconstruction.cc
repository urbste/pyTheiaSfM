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
// Author: Steffen Urban (urbse@googlemail.com), Shengyu Yin

#include "pytheia/sfm/sfm.h"

#include <string>
#include <vector>

#include "theia/sfm/colorize_reconstruction.h"
#include "theia/sfm/find_common_tracks_in_views.h"
#include "theia/sfm/find_common_views_by_name.h"
#include "theia/sfm/localize_view_to_reconstruction.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/reconstruction_estimator_utils.h"
#include "theia/sfm/rig/camera_rig.h"
#include "theia/sfm/rig/rig_capture.h"
#include "theia/sfm/rig/rig_edge_scales.h"
#include "theia/sfm/rig/rig_utils.h"
#include "theia/sfm/select_good_tracks_for_bundle_adjustment.h"
#include "theia/sfm/set_camera_intrinsics_from_priors.h"
#include "theia/sfm/set_outlier_tracks_to_unestimated.h"
#include "theia/sfm/sfm_wrapper.h"
#include "theia/sfm/view_graph/view_graph.h"

namespace pytheia {
namespace sfm {

void BindReconstruction(py::module& m) {
  m.attr("kInvalidTrackId") = theia::kInvalidTrackId;
  m.attr("kInvalidViewId") = theia::kInvalidViewId;

  // Reconstruction class
  py::class_<theia::Reconstruction>(m, "Reconstruction")
      .def(py::init<>())
      .def("NumViews", &theia::Reconstruction::NumViews)
      .def("ViewIdFromName",
           &theia::Reconstruction::ViewIdFromName,
           py::arg("view_name"))
      .def("AddView",
           (theia::ViewId(theia::Reconstruction::*)(const std::string&,
                                                    const double)) &
               theia::Reconstruction::AddView,
           py::arg("view_name"),
           py::arg("timestamp"),
           py::return_value_policy::reference_internal)
      .def("AddView",
           (theia::ViewId(theia::Reconstruction::*)(
               const std::string&,
               const theia::CameraIntrinsicsGroupId,
               const double)) &
               theia::Reconstruction::AddView,
           py::arg("view_name"),
           py::arg("group_id"),
           py::arg("timestamp"),
           py::return_value_policy::reference_internal)
      .def("RemoveView", &theia::Reconstruction::RemoveView, py::arg("view_id"))
      .def("ViewIds", &theia::Reconstruction::ViewIds)
      .def("NumTracks", &theia::Reconstruction::NumTracks)
      .def("AddTrack",
           static_cast<theia::TrackId (theia::Reconstruction::*)()>(
               &theia::Reconstruction::AddTrack))
      .def("AddTrack",
           static_cast<void (theia::Reconstruction::*)(const theia::TrackId&)>(
               &theia::Reconstruction::AddTrack),
           py::arg("track_id"))
      .def("AddTrack",
           static_cast<theia::TrackId (theia::Reconstruction::*)(
               const std::vector<std::pair<theia::ViewId, theia::Feature>>&)>(
               &theia::Reconstruction::AddTrack),
           py::arg("track"))
      .def("RemoveTrack",
           &theia::Reconstruction::RemoveTrack,
           py::arg("track_id"))
      .def("TrackIds", &theia::Reconstruction::TrackIds)
      .def("AddObservation",
           &theia::Reconstruction::AddObservation,
           py::arg("view_id"),
           py::arg("track_id"),
           py::arg("feature"))
      .def("NumCameraIntrinsicGroups",
           &theia::Reconstruction::NumCameraIntrinsicGroups)
      .def("Normalize", &theia::Reconstruction::Normalize)
      .def("CameraIntrinsicsGroupIdFromViewId",
           &theia::Reconstruction::CameraIntrinsicsGroupIdFromViewId,
           py::arg("view_id"))
      .def("CameraIntrinsicsGroupIds",
           &theia::Reconstruction::CameraIntrinsicsGroupIds)
      .def("View",
           &theia::Reconstruction::View,
           py::arg("view_id"),
           py::return_value_policy::reference_internal)
      .def("MutableView",
           &theia::Reconstruction::MutableView,
           py::arg("view_id"),
           py::return_value_policy::reference_internal)
      .def("Track",
           &theia::Reconstruction::Track,
           py::arg("track_id"),
           py::return_value_policy::reference_internal)
      .def("MutableTrack",
           &theia::Reconstruction::MutableTrack,
           py::arg("track_id"),
           py::return_value_policy::reference_internal)
      .def("GetViewsInCameraIntrinsicGroup",
           &theia::Reconstruction::GetViewsInCameraIntrinsicGroup,
           py::arg("group_id"))
      .def("InitializeInverseDepth",
           &theia::Reconstruction::InitializeInverseDepth)
      .def("InitializeTrackInverseDepth",
           &theia::Reconstruction::InitializeTrackInverseDepth,
           py::arg("track_id"))
      .def("AddCameraRig",
           &theia::Reconstruction::AddCameraRig,
           py::arg("camera_rig"))
      .def("GetCameraRig",
           &theia::Reconstruction::GetCameraRig,
           py::arg("rig_id"),
           py::return_value_policy::reference_internal)
      .def("MutableCameraRig",
           &theia::Reconstruction::MutableCameraRig,
           py::arg("rig_id"),
           py::return_value_policy::reference_internal)
      .def("RigIds", &theia::Reconstruction::RigIds)
      .def("NumCameraRigs", &theia::Reconstruction::NumCameraRigs)
      .def("AddCapture",
           &theia::Reconstruction::AddCapture,
           py::arg("rig_id"),
           py::arg("timestamp"))
      .def("AddRigCapture",
           &theia::Reconstruction::AddRigCapture,
           py::arg("rig_id"),
           py::arg("timestamp"),
           py::arg("rig_camera_id_to_view_name"))
      .def("SetViewRigMembership",
           &theia::Reconstruction::SetViewRigMembership,
           py::arg("view_id"),
           py::arg("rig_id"),
           py::arg("rig_camera_id"),
           py::arg("capture_id"))
      .def("ViewHasRigMembership",
           &theia::Reconstruction::ViewHasRigMembership,
           py::arg("view_id"))
      .def("GetViewRigMembership",
           &theia::Reconstruction::GetViewRigMembership,
           py::arg("view_id"),
           py::return_value_policy::reference_internal)
      .def("GetRigCapture",
           &theia::Reconstruction::GetRigCapture,
           py::arg("capture_id"),
           py::return_value_policy::reference_internal)
      .def("MutableRigCapture",
           &theia::Reconstruction::MutableRigCapture,
           py::arg("capture_id"),
           py::return_value_policy::reference_internal)
      .def("CaptureIds", &theia::Reconstruction::CaptureIds)
      .def("CaptureIdsForRig",
           &theia::Reconstruction::CaptureIdsForRig,
           py::arg("rig_id"))
      .def("CaptureIdFromRigAndTimestamp",
           &theia::Reconstruction::CaptureIdFromRigAndTimestamp,
           py::arg("rig_id"),
           py::arg("timestamp"))
      .def("NumCaptures", &theia::Reconstruction::NumCaptures);

  py::class_<theia::RigSensor>(m, "RigSensor")
      .def(py::init<>())
      .def_readwrite("name", &theia::RigSensor::name)
      .def_readwrite("position", &theia::RigSensor::position)
      .def_readwrite("orientation", &theia::RigSensor::orientation)
      .def_readwrite("optimize_extrinsics",
                     &theia::RigSensor::optimize_extrinsics)
      .def_readwrite("intrinsics_group_id",
                     &theia::RigSensor::intrinsics_group_id)
      .def("GetOrientationAsRotationMatrix",
           &theia::RigSensor::GetOrientationAsRotationMatrix)
      .def("SetOrientationFromRotationMatrix",
           &theia::RigSensor::SetOrientationFromRotationMatrix,
           py::arg("rotation"))
      .def("SetOrientationFromAngleAxis",
           &theia::RigSensor::SetOrientationFromAngleAxis,
           py::arg("angle_axis"))
      .def("SetPosition",
           &theia::RigSensor::SetPosition,
           py::arg("position_in_rig"));

  py::class_<theia::CameraRig>(m, "CameraRig")
      .def(py::init<>())
      .def(py::init<const std::string&>(), py::arg("name"))
      .def("Name", &theia::CameraRig::Name)
      .def("SetName", &theia::CameraRig::SetName, py::arg("name"))
      .def("AddSensor",
           (theia::RigCameraId(theia::CameraRig::*)(
               const std::string&,
               const Eigen::Vector3d&,
               const Eigen::Vector3d&)) &
               theia::CameraRig::AddSensor,
           py::arg("sensor_name"),
           py::arg("position_in_rig"),
           py::arg("orientation_rig_to_cam"))
      .def("AddSensor",
           (theia::RigCameraId(theia::CameraRig::*)(const theia::RigSensor&)) &
               theia::CameraRig::AddSensor,
           py::arg("sensor"))
      .def("HasSensor",
           &theia::CameraRig::HasSensor,
           py::arg("rig_camera_id"))
      .def("GetSensor",
           &theia::CameraRig::GetSensor,
           py::arg("rig_camera_id"),
           py::return_value_policy::reference_internal)
      .def("MutableSensor",
           &theia::CameraRig::MutableSensor,
           py::arg("rig_camera_id"),
           py::return_value_policy::reference_internal)
      .def("SensorIds", &theia::CameraRig::SensorIds)
      .def("NumSensors", &theia::CameraRig::NumSensors);

  py::class_<theia::ViewRigMembership>(m, "ViewRigMembership")
      .def(py::init<>())
      .def_readwrite("rig_id", &theia::ViewRigMembership::rig_id)
      .def_readwrite("rig_camera_id", &theia::ViewRigMembership::rig_camera_id)
      .def_readwrite("capture_id", &theia::ViewRigMembership::capture_id);

  py::class_<theia::RigCapture>(m, "RigCapture")
      .def(py::init<>())
      .def(py::init<theia::RigId, double>(),
           py::arg("rig_id"),
           py::arg("timestamp"))
      .def("GetRigId", &theia::RigCapture::GetRigId)
      .def("GetTimestamp", &theia::RigCapture::GetTimestamp)
      .def("SetTimestamp",
           &theia::RigCapture::SetTimestamp,
           py::arg("timestamp"))
      .def("SetEstimated",
           &theia::RigCapture::SetEstimated,
           py::arg("is_estimated"))
      .def("IsEstimated", &theia::RigCapture::IsEstimated)
      .def("SetPosition",
           &theia::RigCapture::SetPosition,
           py::arg("position"))
      .def("GetPosition", &theia::RigCapture::GetPosition)
      .def("SetOrientationFromRotationMatrix",
           &theia::RigCapture::SetOrientationFromRotationMatrix,
           py::arg("rotation"))
      .def("SetOrientationFromAngleAxis",
           &theia::RigCapture::SetOrientationFromAngleAxis,
           py::arg("angle_axis"))
      .def("GetOrientationAsRotationMatrix",
           &theia::RigCapture::GetOrientationAsRotationMatrix)
      .def("GetOrientationAsAngleAxis",
           &theia::RigCapture::GetOrientationAsAngleAxis)
      .def("ViewIdForCamera",
           &theia::RigCapture::ViewIdForCamera,
           py::arg("rig_camera_id"))
      .def("GetViewIds", &theia::RigCapture::GetViewIds)
      .def("NumViews", &theia::RigCapture::NumViews);

  py::class_<theia::LocalizeViewToReconstructionOptions>(
      m, "LocalizeViewToReconstructionOptions")
      .def(py::init<>())
      .def_readwrite("reprojection_error_threshold_pixels",
                     &theia::LocalizeViewToReconstructionOptions::
                         reprojection_error_threshold_pixels)
      .def_readwrite(
          "assume_known_orientation",
          &theia::LocalizeViewToReconstructionOptions::assume_known_orientation)
      .def_readwrite("ransac_params",
                     &theia::LocalizeViewToReconstructionOptions::ransac_params)
      .def_readwrite(
          "bundle_adjust_view",
          &theia::LocalizeViewToReconstructionOptions::bundle_adjust_view)
      .def_readwrite("ba_options",
                     &theia::LocalizeViewToReconstructionOptions::ba_options)
      .def_readwrite(
          "min_num_inliers",
          &theia::LocalizeViewToReconstructionOptions::min_num_inliers)
      .def_readwrite("pnp_type",
                     &theia::LocalizeViewToReconstructionOptions::pnp_type);

  // The C++ implementation was a stub (image loading was removed from Theia and
  // the body never assigned colors), so it silently left all tracks black.
  // Fail loudly instead; set colors with Track.SetColor from your own image
  // loader (see pyexamples/eth3d for a pixel sampling example).
  m.def("ColorizeReconstruction",
        [](const std::string&, const int, theia::Reconstruction*) {
          throw py::value_error(
              "ColorizeReconstruction is not implemented (Theia has no image "
              "I/O). Sample pixel colors in Python and call Track.SetColor.");
        },
        py::arg("image_directory"),
        py::arg("num_threads"),
        py::arg("reconstruction"));
  m.def("LocalizeViewToReconstruction",
        theia::LocalizeViewToReconstruction,
        py::arg("view_to_localize"),
        py::arg("options"),
        py::arg("reconstruction"),
        py::arg("summary"));
  m.def("SelectGoodTracksForBundleAdjustment",
        theia::SelectGoodTracksForBundleAdjustmentWrapper,
        py::arg("reconstruction"),
        py::arg("view_ids"),
        py::arg("long_track_length_threshold"),
        py::arg("image_grid_cell_size_pixels"),
        py::arg("min_num_optimized_tracks_per_view"));
  m.def("SetOutlierTracksToUnestimated",
        theia::SetOutlierTracksToUnestimatedWrapper,
        py::arg("tracks"),
        py::arg("max_inlier_reprojection_error"),
        py::arg("min_triangulation_angle_degrees"),
        py::arg("reconstruction"));
  m.def("ComputeMeanReprojectionError",
        theia::ComputeMeanReprojectionErrorWrapper,
        py::arg("reconstruction"),
        "Mean L2 pixel reprojection error over estimated views and tracks.");
  m.def("SetCameraIntrinsicsFromPriors",
        theia::SetCameraIntrinsicsFromPriors,
        py::arg("reconstruction"));
  m.def("FindCommonViewsByName",
        theia::FindCommonViewsByName,
        py::arg("reconstruction1"),
        py::arg("reconstruction2"));
  m.def("FindCommonTracksInViews",
        theia::FindCommonTracksInViews,
        py::arg("reconstruction"),
        py::arg("views"));
  m.def("UpdateFeaturesInView",
        theia::UpdateFeaturesInViewWrapper,
        py::arg("view_id"),
        py::arg("track_ids"),
        py::arg("new_features"),
        py::arg("covariances"),
        py::arg("reconstruction"));
  m.def("FindCommonTracksByFeatureInReconstructions", 
        theia::FindCommonTracksByFeatureInReconstructionsWrapper,
        py::arg("reconstruction_ref"),
        py::arg("reconstruction_qry"),
        py::arg("view_graph_matches_ref_qry"));
  m.def("AddObservations",
        theia::AddObservationsWrapper,
        py::arg("view_id"),
        py::arg("track_ids"),
        py::arg("features"),
        py::arg("reconstruction"));
  m.def("AddTracks",
        theia::AddTracksWrapper,
        py::arg("tracks"),
        py::arg("colors"),
        py::arg("reconstruction"));

  m.def("PropagateCameraPosesForCapture",
        &theia::PropagateCameraPosesForCapture,
        py::arg("capture_id"),
        py::arg("reconstruction"),
        py::arg("update_view_estimated") = true);
  m.def("EstimateMetricEdgeScales",
        &theia::EstimateMetricEdgeScales,
        py::arg("reconstruction"),
        py::arg("view_graph"),
        py::arg("min_points") = 10,
        "Sets TwoViewInfo.scale_estimate on same-sensor capture edges from "
        "rig geometry. Returns the number of edges that received a scale.");
  m.def("PropagateAllEstimatedCapturePoses",
        &theia::PropagateAllEstimatedCapturePoses,
        py::arg("reconstruction"));

  // Reconstruction Estimator Helpers
  m.def("SetUnderconstrainedTracksToUnestimated",
        &theia::SetUnderconstrainedTracksToUnestimated,
        py::arg("reconstruction"));
  m.def("SetUnderconstrainedViewsToUnestimated",
        &theia::SetUnderconstrainedViewsToUnestimated,
        py::arg("reconstruction"));
  m.def("NumEstimatedViews",
        &theia::NumEstimatedViews,
        py::arg("reconstruction"));
  m.def("NumEstimatedTracks",
        &theia::NumEstimatedTracks,
        py::arg("reconstruction"));
  m.def("SetReconstructionFromEstimatedPoses",
        &theia::SetReconstructionFromEstimatedPoses,
        py::arg("orientations"),
        py::arg("positions"),
        py::arg("reconstruction"));
  m.def("CreateEstimatedSubreconstruction",
        &theia::CreateEstimatedSubreconstruction,
        py::arg("input_reconstruction"),
        py::arg("estimated_reconstruction"));
  m.def("RelativeRotationsFromViewGraph",
        &theia::RelativeRotationsFromViewGraph,
        py::arg("view_graph"));
  m.def("GetEstimatedViewsFromReconstruction",
        &theia::GetEstimatedViewsFromReconstructionWrapper,
        py::arg("reconstruction"));
  m.def("GetEstimatedTracksFromReconstruction",
        &theia::GetEstimatedTracksFromReconstructionWrapper,
        py::arg("reconstruction"));
}

}  // namespace sfm
}  // namespace pytheia
