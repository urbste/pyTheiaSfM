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
#include <unordered_set>

#include "theia/sfm/camera/camera.h"
#include "theia/sfm/camera_intrinsics_prior.h"
#include "theia/sfm/feature.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/sfm_wrapper.h"
#include "theia/sfm/track.h"
#include "theia/sfm/track_builder.h"
#include "theia/sfm/view.h"
#include "theia/sfm/view_graph/view_graph.h"
#include "theia/sfm/visibility_pyramid.h"

namespace pytheia {
namespace sfm {

void BindViewTrack(py::module& m) {
  py::class_<theia::Feature>(m, "Feature")
      .def(py::init<>())
      .def(py::init<double, double>(), py::arg("x"), py::arg("y"))
      .def(py::init<double, double, double>(), py::arg("x"), py::arg("y"),
           py::arg("depth_prior"))
      .def(py::init<Eigen::Vector2d>(), py::arg("point"))
      .def(py::init<Eigen::Vector2d, double>(), py::arg("point"),
           py::arg("depth_prior"))
      .def(py::init<Eigen::Vector2d, Eigen::Matrix2d>(), py::arg("point"),
           py::arg("covariance"))
      .def(py::init<Eigen::Vector2d, Eigen::Matrix2d, double, double>(),
           py::arg("point"), py::arg("covariance"), py::arg("depth_prior"),
           py::arg("depth_prior_variance"))
      .def_readwrite("point", &theia::Feature::point_)
      .def_readwrite("covariance", &theia::Feature::covariance_)
      .def_readwrite("depth_prior", &theia::Feature::depth_prior_)
      .def_readwrite("depth_prior_variance",
                     &theia::Feature::depth_prior_variance_)
      .def("set_isotropic_sigma", &theia::Feature::SetIsotropicSigma,
           py::arg("sigma"),
           "Sets covariance = sigma^2 * I (sigma in pixels). Used to weight "
           "the feature in bundle adjustment.")
      .def("sqrt_information", &theia::Feature::SqrtInformation,
           "W with W^T W = covariance^-1.")
      .def("x", &theia::Feature::x)
      .def("y", &theia::Feature::y)
      .def("get_depth_prior", &theia::Feature::depth_prior)
      .def("get_depth_prior_variance", &theia::Feature::depth_prior_variance);

  m.def("AddFeatureCorrespondencesToTrackBuilder",
        theia::AddFeatureCorrespondencesToTrackBuilderWrapper,
        py::arg("view_id1"),
        py::arg("features1"),
        py::arg("view_id2"),
        py::arg("features2"),
        py::arg("track_builder"));
  m.def("AddFullFeatureCorrespondencesToTrackBuilder",
        theia::AddFullFeatureCorrespondencesToTrackBuilderWrapper,
        py::arg("view_id1"),
        py::arg("features1"),
        py::arg("view_id2"),
        py::arg("features2"),
        py::arg("track_builder"));
  m.def("BulkAddViewGraphEdgesAndCorrespondences",
        theia::BulkAddViewGraphEdgesAndCorrespondencesWrapper,
        py::arg("view_graph"),
        py::arg("track_builder"),
        py::arg("view_ids1"),
        py::arg("view_ids2"),
        py::arg("twoview_infos"),
        py::arg("features1"),
        py::arg("features2"));

  // View class
  py::class_<theia::View>(m, "View")
      .def(py::init<>())
      .def(py::init<std::string>(), py::arg("name"))
      .def("Name", &theia::View::Name)
      .def("IsEstimated", &theia::View::IsEstimated)
      .def("SetIsEstimated", &theia::View::SetEstimated, py::arg("is_estimated"))
      .def("NumFeatures", &theia::View::NumFeatures)
      .def("AddFeature",
           &theia::View::AddFeature,
           py::arg("track_id"),
           py::arg("feature"))
      .def("UpdateFeature",
           &theia::View::UpdateFeature,
           py::arg("track_id"),
           py::arg("feature"))
      .def("RemoveFeature", &theia::View::RemoveFeature, py::arg("track_id"))
      .def("TrackIds", &theia::View::TrackIds)
      .def("GetFeature",
           &theia::View::GetFeature,
           py::arg("track_id"),
           // Copy: features live in a packed array, so a reference would dangle
           // (or alias another track) once a feature is added or removed.
           py::return_value_policy::copy,
           "Returns a copy of the feature observed for track_id, or None. Use "
           "UpdateFeature to modify the feature stored in the view.")
      .def("GetTrack", &theia::View::GetTrack, py::arg("feature"))
      .def("GetTimestamp", &theia::View::GetTimestamp)
      .def("Camera", &theia::View::Camera, "Camera class object")
      .def("CameraIntrinsicsPrior", &theia::View::CameraIntrinsicsPrior)
      .def("SetCameraIntrinsicsPrior",
           &theia::View::SetCameraIntrinsicsPrior,
           py::arg("prior"))
      .def("MutableCameraIntrinsicsPrior",
           &theia::View::MutableCameraIntrinsicsPrior,
           py::return_value_policy::reference_internal)
      .def("MutableCamera",
           &theia::View::MutableCamera,
           py::return_value_policy::reference_internal)
      .def("GetPositionPrior", &theia::View::GetPositionPrior)
      .def("GetPositionPriorSqrtInformation",
           &theia::View::GetPositionPriorSqrtInformation)
      .def("SetPositionPrior",
           &theia::View::SetPositionPrior,
           py::arg("position_prior"),
           py::arg("position_prior_information"),
           "Set the position prior. NOTE: despite its name, the matrix argument is "
           "the SQUARE ROOT of the information matrix (e.g. np.eye(3) / sigma), "
           "which bundle adjustment uses directly as the residual weight.")
      .def("HasPositionPrior", &theia::View::HasPositionPrior)
      .def("GetGravityPrior", &theia::View::GetGravityPrior)
      .def("GetGravityPriorSqrtInformation",
           &theia::View::GetGravityPriorSqrtInformation)
      .def("SetGravityPrior",
           &theia::View::SetGravityPrior,
           py::arg("gravity_prior"),
           py::arg("gravity_prior_information"),
           "Set the gravity prior. NOTE: despite its name, the matrix argument is "
           "the SQUARE ROOT of the information matrix (e.g. np.eye(3) / sigma), "
           "which bundle adjustment uses directly as the residual weight.")
      .def("HasGravityPrior", &theia::View::HasGravityPrior)
      .def("GetOrientationPrior", &theia::View::GetOrientationPrior)
      .def("GetOrientationPriorSqrtInformation",
           &theia::View::GetOrientationPriorSqrtInformation)
      .def("SetOrientationPrior",
           &theia::View::SetOrientationPrior,
           py::arg("orientation_prior"),
           py::arg("orientation_prior_information"),
           "Set the orientation prior. NOTE: despite its name, the matrix argument is "
           "the SQUARE ROOT of the information matrix (e.g. np.eye(3) / sigma), "
           "which bundle adjustment uses directly as the residual weight.")
      .def("HasOrientationPrior", &theia::View::HasOrientationPrior);

  // Visibility pyramid
  py::class_<theia::VisibilityPyramid>(m, "VisibilityPyramid")
      .def(py::init<int, int, int>(),
           py::arg("width"),
           py::arg("height"),
           py::arg("num_pyramid_levels"))
      .def("AddPoint", &theia::VisibilityPyramid::AddPoint, py::arg("point"))
      .def("ComputeScore", &theia::VisibilityPyramid::ComputeScore);

  // Track class
  py::class_<theia::Track>(m, "Track")
      .def(py::init<>())
      .def("SetIsEstimated", &theia::Track::SetEstimated, py::arg("is_estimated"))
      .def("IsEstimated", &theia::Track::IsEstimated)
      .def("NumViews", &theia::Track::NumViews)
      .def("AddView", &theia::Track::AddView, py::arg("view_id"))
      .def("RemoveView", &theia::Track::RemoveView, py::arg("view_id"))
      .def("ViewIds",
           [](const theia::Track& t) {
             return std::unordered_set<theia::ViewId>(t.ViewIds().begin(),
                                                      t.ViewIds().end());
           })
      .def("Point", &theia::Track::Point)
      .def("SetPoint", &theia::Track::SetPoint, py::arg("point"))
      .def("Color", &theia::Track::Color)
      .def("SetColor", &theia::Track::SetColor, py::arg("color"))
      .def("ReferenceViewId", &theia::Track::ReferenceViewId)
      .def("SetReferenceViewId",
           &theia::Track::SetReferenceViewId,
           py::arg("view_id"))
      .def("InverseDepth", &theia::Track::InverseDepth)
      .def("SetInverseDepth", &theia::Track::SetInverseDepth, py::arg("inverse_depth"))
      .def("SetReferenceBearingVector",
           &theia::Track::SetReferenceBearingVector,
           py::arg("ref_bearing"))
      .def("ReferenceBearingVector", &theia::Track::ReferenceBearingVector)
      .def("SetReferenceDescriptor", &theia::Track::SetReferenceDescriptor, py::arg("descriptor"))
      .def("ReferenceDescriptor", &theia::Track::ReferenceDescriptor)
      .def("SetPositionPrior",
           &theia::Track::SetPositionPrior,
           py::arg("position"),
           py::arg("sqrt_information"))
      .def("SetPositionPriorCovariance",
           &theia::Track::SetPositionPriorCovariance,
           py::arg("position"),
           py::arg("covariance"))
      .def("HasPositionPrior", &theia::Track::HasPositionPrior)
      .def("PositionPrior", &theia::Track::PositionPrior)
      .def("PositionPriorSqrtInformation",
           &theia::Track::PositionPriorSqrtInformation)
      .def("RemovePositionPrior", &theia::Track::RemovePositionPrior);

  // Track builder class
  py::class_<theia::TrackBuilder>(m, "TrackBuilder")
      .def(py::init<int, int>(),
           py::arg("min_track_length"),
           py::arg("max_track_length"))
      .def("AddFeatureCorrespondence",
           &theia::TrackBuilder::AddFeatureCorrespondence,
           py::arg("view_id1"),
           py::arg("feature1"),
           py::arg("view_id2"),
           py::arg("feature2"))
      .def("BuildTracks",
           &theia::TrackBuilder::BuildTracks,
           py::arg("reconstruction"))
      .def("BuildTracksIncremental",
           &theia::TrackBuilder::BuildTracksIncremental,
           py::arg("reconstruction"));
}

}  // namespace sfm
}  // namespace pytheia
