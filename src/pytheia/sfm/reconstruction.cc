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

void BindReconstruction(nb::module_& m) {
  m.attr("kInvalidTrackId") = theia::kInvalidTrackId;
  m.attr("kInvalidViewId") = theia::kInvalidViewId;

  // Reconstruction class
  nb::class_<theia::Reconstruction>(m, "Reconstruction")
      .def(nb::init<>())
      .def("NumViews", &theia::Reconstruction::NumViews)
      .def("ViewIdFromName",
           &theia::Reconstruction::ViewIdFromName,
           nb::arg("view_name"))
      .def("AddView",
           (theia::ViewId(theia::Reconstruction::*)(const std::string&,
                                                    const double)) &
               theia::Reconstruction::AddView,
           nb::arg("view_name"),
           nb::arg("timestamp"),
           nb::rv_policy::reference_internal)
      .def("AddView",
           (theia::ViewId(theia::Reconstruction::*)(
               const std::string&,
               const theia::CameraIntrinsicsGroupId,
               const double)) &
               theia::Reconstruction::AddView,
           nb::arg("view_name"),
           nb::arg("group_id"),
           nb::arg("timestamp"),
           nb::rv_policy::reference_internal)
      .def("RemoveView",
           &theia::Reconstruction::RemoveView,
           nb::arg("view_id"),
           "Removes the view. References returned earlier by View() or MutableView()\n"
           "for this view are invalid afterwards: do not use them again.")
      .def("ViewIds", &theia::Reconstruction::ViewIds)
      .def("NumTracks", &theia::Reconstruction::NumTracks)
      .def("AddTrack",
           static_cast<theia::TrackId (theia::Reconstruction::*)()>(
               &theia::Reconstruction::AddTrack))
      .def("AddTrack",
           static_cast<void (theia::Reconstruction::*)(const theia::TrackId&)>(
               &theia::Reconstruction::AddTrack),
           nb::arg("track_id"))
      .def("AddTrack",
           static_cast<theia::TrackId (theia::Reconstruction::*)(
               const std::vector<std::pair<theia::ViewId, theia::Feature>>&)>(
               &theia::Reconstruction::AddTrack),
           nb::arg("track"))
      .def("RemoveTrack",
           &theia::Reconstruction::RemoveTrack,
           nb::arg("track_id"),
           "Removes the track. References returned earlier by Track() or MutableTrack()\n"
           "for this track are invalid afterwards: do not use them again.")
      .def("TrackIds", &theia::Reconstruction::TrackIds)
      .def("AddObservation",
           &theia::Reconstruction::AddObservation,
           nb::arg("view_id"),
           nb::arg("track_id"),
           nb::arg("feature"))
      .def("NumCameraIntrinsicGroups",
           &theia::Reconstruction::NumCameraIntrinsicGroups)
      .def("Normalize", &theia::Reconstruction::Normalize, ReleaseGil())
      .def("CameraIntrinsicsGroupIdFromViewId",
           &theia::Reconstruction::CameraIntrinsicsGroupIdFromViewId,
           nb::arg("view_id"))
      .def("CameraIntrinsicsGroupIds",
           &theia::Reconstruction::CameraIntrinsicsGroupIds)
      .def("View",
           &theia::Reconstruction::View,
           nb::arg("view_id"),
           nb::rv_policy::reference_internal,
           "Returns a reference into the reconstruction, not a copy. It is invalid\n"
           "after RemoveView() of this view: using it then crashes the interpreter.")
      .def("MutableView",
           &theia::Reconstruction::MutableView,
           nb::arg("view_id"),
           nb::rv_policy::reference_internal,
           "Returns a reference into the reconstruction, not a copy. It is invalid\n"
           "after RemoveView() of this view: using it then crashes the interpreter.")
      .def("Track",
           &theia::Reconstruction::Track,
           nb::arg("track_id"),
           nb::rv_policy::reference_internal,
           "Returns a reference into the reconstruction, not a copy. It is invalid\n"
           "after RemoveTrack() of this track: using it then crashes the interpreter.")
      .def("MutableTrack",
           &theia::Reconstruction::MutableTrack,
           nb::arg("track_id"),
           nb::rv_policy::reference_internal,
           "Returns a reference into the reconstruction, not a copy. It is invalid\n"
           "after RemoveTrack() of this track: using it then crashes the interpreter.")
      .def("GetViewsInCameraIntrinsicGroup",
           &theia::Reconstruction::GetViewsInCameraIntrinsicGroup,
           nb::arg("group_id"))
      .def("InitializeInverseDepth",
           &theia::Reconstruction::InitializeInverseDepth, ReleaseGil())
      .def("InitializeTrackInverseDepth",
           &theia::Reconstruction::InitializeTrackInverseDepth,
           nb::arg("track_id"))
      .def("AddCameraRig",
           &theia::Reconstruction::AddCameraRig,
           nb::arg("camera_rig"))
      .def("GetCameraRig",
           &theia::Reconstruction::GetCameraRig,
           nb::arg("rig_id"),
           nb::rv_policy::reference_internal)
      .def("MutableCameraRig",
           &theia::Reconstruction::MutableCameraRig,
           nb::arg("rig_id"),
           nb::rv_policy::reference_internal)
      .def("RigIds", &theia::Reconstruction::RigIds)
      .def("NumCameraRigs", &theia::Reconstruction::NumCameraRigs)
      .def("AddCapture",
           &theia::Reconstruction::AddCapture,
           nb::arg("rig_id"),
           nb::arg("timestamp"))
      .def("AddRigCapture",
           &theia::Reconstruction::AddRigCapture,
           nb::arg("rig_id"),
           nb::arg("timestamp"),
           nb::arg("rig_camera_id_to_view_name"))
      .def("SetViewRigMembership",
           &theia::Reconstruction::SetViewRigMembership,
           nb::arg("view_id"),
           nb::arg("rig_id"),
           nb::arg("rig_camera_id"),
           nb::arg("capture_id"))
      .def("ViewHasRigMembership",
           &theia::Reconstruction::ViewHasRigMembership,
           nb::arg("view_id"))
      .def("GetViewRigMembership",
           &theia::Reconstruction::GetViewRigMembership,
           nb::arg("view_id"),
           nb::rv_policy::reference_internal)
      .def("GetRigCapture",
           &theia::Reconstruction::GetRigCapture,
           nb::arg("capture_id"),
           nb::rv_policy::reference_internal)
      .def("MutableRigCapture",
           &theia::Reconstruction::MutableRigCapture,
           nb::arg("capture_id"),
           nb::rv_policy::reference_internal)
      .def("CaptureIds", &theia::Reconstruction::CaptureIds)
      .def("CaptureIdsForRig",
           &theia::Reconstruction::CaptureIdsForRig,
           nb::arg("rig_id"))
      .def("CaptureIdFromRigAndTimestamp",
           &theia::Reconstruction::CaptureIdFromRigAndTimestamp,
           nb::arg("rig_id"),
           nb::arg("timestamp"))
      .def("NumCaptures", &theia::Reconstruction::NumCaptures);

  nb::class_<theia::RigSensor>(m, "RigSensor")
      .def(nb::init<>())
      .def_rw("name", &theia::RigSensor::name)
      .def_rw("position", &theia::RigSensor::position)
      .def_rw("orientation", &theia::RigSensor::orientation)
      .def_prop_rw("optimize_extrinsics",
                   BoolGetter(&theia::RigSensor::optimize_extrinsics),
                   BoolSetter(&theia::RigSensor::optimize_extrinsics))
      .def_rw("intrinsics_group_id",
                     &theia::RigSensor::intrinsics_group_id)
      .def("GetOrientationAsRotationMatrix",
           &theia::RigSensor::GetOrientationAsRotationMatrix)
      .def("SetOrientationFromRotationMatrix",
           &theia::RigSensor::SetOrientationFromRotationMatrix,
           nb::arg("rotation"))
      .def("SetOrientationFromAngleAxis",
           &theia::RigSensor::SetOrientationFromAngleAxis,
           nb::arg("angle_axis"))
      .def("SetPosition",
           &theia::RigSensor::SetPosition,
           nb::arg("position_in_rig"));

  nb::class_<theia::CameraRig>(m, "CameraRig")
      .def(nb::init<>())
      .def(nb::init<const std::string&>(), nb::arg("name"))
      .def("Name", &theia::CameraRig::Name)
      .def("SetName", &theia::CameraRig::SetName, nb::arg("name"))
      .def("AddSensor",
           (theia::RigCameraId(theia::CameraRig::*)(
               const std::string&,
               const Eigen::Vector3d&,
               const Eigen::Vector3d&)) &
               theia::CameraRig::AddSensor,
           nb::arg("sensor_name"),
           nb::arg("position_in_rig"),
           nb::arg("orientation_rig_to_cam"))
      .def("AddSensor",
           (theia::RigCameraId(theia::CameraRig::*)(const theia::RigSensor&)) &
               theia::CameraRig::AddSensor,
           nb::arg("sensor"))
      .def("HasSensor",
           &theia::CameraRig::HasSensor,
           nb::arg("rig_camera_id"))
      .def("GetSensor",
           &theia::CameraRig::GetSensor,
           nb::arg("rig_camera_id"),
           nb::rv_policy::reference_internal)
      .def("MutableSensor",
           &theia::CameraRig::MutableSensor,
           nb::arg("rig_camera_id"),
           nb::rv_policy::reference_internal)
      .def("SensorIds", &theia::CameraRig::SensorIds)
      .def("NumSensors", &theia::CameraRig::NumSensors);

  nb::class_<theia::ViewRigMembership>(m, "ViewRigMembership")
      .def(nb::init<>())
      .def_rw("rig_id", &theia::ViewRigMembership::rig_id)
      .def_rw("rig_camera_id", &theia::ViewRigMembership::rig_camera_id)
      .def_rw("capture_id", &theia::ViewRigMembership::capture_id);

  nb::class_<theia::RigCapture>(m, "RigCapture")
      .def(nb::init<>())
      .def(nb::init<theia::RigId, double>(),
           nb::arg("rig_id"),
           nb::arg("timestamp"))
      .def("GetRigId", &theia::RigCapture::GetRigId)
      .def("GetTimestamp", &theia::RigCapture::GetTimestamp)
      .def("SetTimestamp",
           &theia::RigCapture::SetTimestamp,
           nb::arg("timestamp"))
      .def("SetEstimated",
           [](theia::RigCapture& self, Bool is_estimated) {
             self.SetEstimated(is_estimated);
           },
           nb::arg("is_estimated"))
      .def("IsEstimated", &theia::RigCapture::IsEstimated)
      .def("SetPosition",
           &theia::RigCapture::SetPosition,
           nb::arg("position"))
      .def("GetPosition", &theia::RigCapture::GetPosition)
      .def("SetOrientationFromRotationMatrix",
           &theia::RigCapture::SetOrientationFromRotationMatrix,
           nb::arg("rotation"))
      .def("SetOrientationFromAngleAxis",
           &theia::RigCapture::SetOrientationFromAngleAxis,
           nb::arg("angle_axis"))
      .def("GetOrientationAsRotationMatrix",
           &theia::RigCapture::GetOrientationAsRotationMatrix)
      .def("GetOrientationAsAngleAxis",
           &theia::RigCapture::GetOrientationAsAngleAxis)
      .def("ViewIdForCamera",
           &theia::RigCapture::ViewIdForCamera,
           nb::arg("rig_camera_id"))
      .def("GetViewIds", &theia::RigCapture::GetViewIds)
      .def("NumViews", &theia::RigCapture::NumViews);

  nb::class_<theia::LocalizeViewToReconstructionOptions>(
      m, "LocalizeViewToReconstructionOptions")
      .def(nb::init<>())
      .def_rw("reprojection_error_threshold_pixels",
                     &theia::LocalizeViewToReconstructionOptions::
                         reprojection_error_threshold_pixels)
      .def_prop_rw("assume_known_orientation",
                   BoolGetter(&theia::LocalizeViewToReconstructionOptions::assume_known_orientation),
                   BoolSetter(&theia::LocalizeViewToReconstructionOptions::assume_known_orientation))
      .def_rw("ransac_params",
                     &theia::LocalizeViewToReconstructionOptions::ransac_params)
      .def_prop_rw("bundle_adjust_view",
                   BoolGetter(&theia::LocalizeViewToReconstructionOptions::bundle_adjust_view),
                   BoolSetter(&theia::LocalizeViewToReconstructionOptions::bundle_adjust_view))
      .def_rw("ba_options",
                     &theia::LocalizeViewToReconstructionOptions::ba_options)
      .def_rw(
          "min_num_inliers",
          &theia::LocalizeViewToReconstructionOptions::min_num_inliers)
      .def_rw("pnp_type",
                     &theia::LocalizeViewToReconstructionOptions::pnp_type);

  // The C++ implementation was a stub (image loading was removed from Theia and
  // the body never assigned colors), so it silently left all tracks black.
  // Fail loudly instead; set colors with Track.SetColor from your own image
  // loader (see pyexamples/eth3d for a pixel sampling example).
  m.def("ColorizeReconstruction",
        [](const std::string&, const int, theia::Reconstruction*) {
          throw nb::value_error(
              "ColorizeReconstruction is not implemented (Theia has no image "
              "I/O). Sample pixel colors in Python and call Track.SetColor.");
        },
        nb::arg("image_directory"),
        nb::arg("num_threads"),
        nb::arg("reconstruction"));
  m.def("LocalizeViewToReconstruction",
        theia::LocalizeViewToReconstruction,
        nb::arg("view_to_localize"),
        nb::arg("options"),
        nb::arg("reconstruction"),
        nb::arg("summary"), ReleaseGil());
  m.def("SelectGoodTracksForBundleAdjustment",
        theia::SelectGoodTracksForBundleAdjustmentWrapper,
        nb::arg("reconstruction"),
        nb::arg("view_ids"),
        nb::arg("long_track_length_threshold"),
        nb::arg("image_grid_cell_size_pixels"),
        nb::arg("min_num_optimized_tracks_per_view"), ReleaseGil());
  m.def("SetOutlierTracksToUnestimated",
        theia::SetOutlierTracksToUnestimatedWrapper,
        nb::arg("tracks"),
        nb::arg("max_inlier_reprojection_error"),
        nb::arg("min_triangulation_angle_degrees"),
        nb::arg("reconstruction"), ReleaseGil());
  m.def("ComputeMeanReprojectionError",
        theia::ComputeMeanReprojectionErrorWrapper,
        nb::arg("reconstruction"),
        "Mean L2 pixel reprojection error over estimated views and tracks.", ReleaseGil());
  m.def("SetCameraIntrinsicsFromPriors",
        theia::SetCameraIntrinsicsFromPriors,
        nb::arg("reconstruction"));
  m.def("FindCommonViewsByName",
        theia::FindCommonViewsByName,
        nb::arg("reconstruction1"),
        nb::arg("reconstruction2"));
  m.def("FindCommonTracksInViews",
        theia::FindCommonTracksInViews,
        nb::arg("reconstruction"),
        nb::arg("views"));
  m.def("UpdateFeaturesInView",
        theia::UpdateFeaturesInViewWrapper,
        nb::arg("view_id"),
        nb::arg("track_ids"),
        nb::arg("new_features"),
        nb::arg("covariances"),
        nb::arg("reconstruction"));
  m.def("FindCommonTracksByFeatureInReconstructions", 
        theia::FindCommonTracksByFeatureInReconstructionsWrapper,
        nb::arg("reconstruction_ref"),
        nb::arg("reconstruction_qry"),
        nb::arg("view_graph_matches_ref_qry"), ReleaseGil());
  m.def("AddObservations",
        theia::AddObservationsWrapper,
        nb::arg("view_id"),
        nb::arg("track_ids"),
        nb::arg("features"),
        nb::arg("reconstruction"));
  m.def("AddTracks",
        theia::AddTracksWrapper,
        nb::arg("tracks"),
        nb::arg("colors"),
        nb::arg("reconstruction"));

  m.def("PropagateCameraPosesForCapture",
        [](theia::CaptureId capture_id,
           theia::Reconstruction* reconstruction,
           Bool update_view_estimated) {
          return theia::PropagateCameraPosesForCapture(
              capture_id, reconstruction, update_view_estimated);
        },
        nb::arg("capture_id"),
        nb::arg("reconstruction"),
        nb::arg("update_view_estimated") = true);
  m.def("EstimateMetricEdgeScales",
        &theia::EstimateMetricEdgeScales,
        nb::arg("reconstruction"),
        nb::arg("view_graph"),
        nb::arg("min_points") = 10,
        "Sets TwoViewInfo.scale_estimate on same-sensor capture edges from "
        "rig geometry. Returns the number of edges that received a scale.", ReleaseGil());
  m.def("PropagateAllEstimatedCapturePoses",
        &theia::PropagateAllEstimatedCapturePoses,
        nb::arg("reconstruction"));

  // Reconstruction Estimator Helpers
  m.def("SetUnderconstrainedTracksToUnestimated",
        &theia::SetUnderconstrainedTracksToUnestimated,
        nb::arg("reconstruction"), ReleaseGil());
  m.def("SetUnderconstrainedViewsToUnestimated",
        &theia::SetUnderconstrainedViewsToUnestimated,
        nb::arg("reconstruction"), ReleaseGil());
  m.def("NumEstimatedViews",
        &theia::NumEstimatedViews,
        nb::arg("reconstruction"));
  m.def("NumEstimatedTracks",
        &theia::NumEstimatedTracks,
        nb::arg("reconstruction"));
  m.def("SetReconstructionFromEstimatedPoses",
        &theia::SetReconstructionFromEstimatedPoses,
        nb::arg("orientations"),
        nb::arg("positions"),
        nb::arg("reconstruction"));
  m.def("CreateEstimatedSubreconstruction",
        &theia::CreateEstimatedSubreconstruction,
        nb::arg("input_reconstruction"),
        nb::arg("estimated_reconstruction"), ReleaseGil());
  m.def("RelativeRotationsFromViewGraph",
        &theia::RelativeRotationsFromViewGraph,
        nb::arg("view_graph"));
  m.def("GetEstimatedViewsFromReconstruction",
        &theia::GetEstimatedViewsFromReconstructionWrapper,
        nb::arg("reconstruction"));
  m.def("GetEstimatedTracksFromReconstruction",
        &theia::GetEstimatedTracksFromReconstructionWrapper,
        nb::arg("reconstruction"));
}

}  // namespace sfm
}  // namespace pytheia
