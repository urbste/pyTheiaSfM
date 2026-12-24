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

namespace {

// An (N, 2) array of pixel coordinates.
using PointArray = nb::ndarray<const double,
                               nb::shape<-1, 2>,
                               nb::c_contig,
                               nb::device::cpu>;

}  // namespace

void BindViewTrack(nb::module_& m) {
  nb::class_<theia::Feature>(m, "Feature")
      .def(nb::init<>())
      .def(nb::init<double, double>(), nb::arg("x"), nb::arg("y"))
      .def(nb::init<double, double, double>(), nb::arg("x"), nb::arg("y"),
           nb::arg("depth_prior"))
      .def(nb::init<Eigen::Vector2d>(), nb::arg("point"))
      .def(nb::init<Eigen::Vector2d, double>(), nb::arg("point"),
           nb::arg("depth_prior"))
      .def(nb::init<Eigen::Vector2d, Eigen::Matrix2d>(), nb::arg("point"),
           nb::arg("covariance"))
      .def(nb::init<Eigen::Vector2d, Eigen::Matrix2d, double, double>(),
           nb::arg("point"), nb::arg("covariance"), nb::arg("depth_prior"),
           nb::arg("depth_prior_variance"))
      .def_rw("point", &theia::Feature::point_)
      .def_rw("covariance", &theia::Feature::covariance_)
      .def_rw("depth_prior", &theia::Feature::depth_prior_)
      .def_rw("depth_prior_variance",
                     &theia::Feature::depth_prior_variance_)
      .def("set_isotropic_sigma", &theia::Feature::SetIsotropicSigma,
           nb::arg("sigma"),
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
        nb::arg("view_id1"),
        nb::arg("features1"),
        nb::arg("view_id2"),
        nb::arg("features2"),
        nb::arg("track_builder"), ReleaseGil());
  m.def("AddFullFeatureCorrespondencesToTrackBuilder",
        theia::AddFullFeatureCorrespondencesToTrackBuilderWrapper,
        nb::arg("view_id1"),
        nb::arg("features1"),
        nb::arg("view_id2"),
        nb::arg("features2"),
        nb::arg("track_builder"), ReleaseGil());
  m.def("BulkAddViewGraphEdgesAndCorrespondences",
        theia::BulkAddViewGraphEdgesAndCorrespondencesWrapper,
        nb::arg("view_graph"),
        nb::arg("track_builder"),
        nb::arg("view_ids1"),
        nb::arg("view_ids2"),
        nb::arg("twoview_infos"),
        nb::arg("features1"),
        nb::arg("features2"), ReleaseGil());

  // View class
  nb::class_<theia::View>(m, "View")
      .def(nb::init<>())
      .def(nb::init<std::string>(), nb::arg("name"))
      .def("Name", &theia::View::Name)
      .def("IsEstimated", &theia::View::IsEstimated)
      .def("SetIsEstimated",
           [](theia::View& self, Bool is_estimated) {
             self.SetEstimated(is_estimated);
           },
           nb::arg("is_estimated"))
      .def("NumFeatures", &theia::View::NumFeatures)
      .def("AddFeature",
           &theia::View::AddFeature,
           nb::arg("track_id"),
           nb::arg("feature"))
      .def("UpdateFeature",
           &theia::View::UpdateFeature,
           nb::arg("track_id"),
           nb::arg("feature"))
      .def("RemoveFeature", &theia::View::RemoveFeature, nb::arg("track_id"))
      .def("TrackIds", &theia::View::TrackIds)
      .def("GetFeature",
           &theia::View::GetFeature,
           nb::arg("track_id"),
           // Copy: features live in a packed array, so a reference would dangle
           // (or alias another track) once a feature is added or removed.
           nb::rv_policy::copy,
           "Returns a copy of the feature observed for track_id, or None. Use "
           "UpdateFeature to modify the feature stored in the view.")
      .def("GetTrack", &theia::View::GetTrack, nb::arg("feature"))
      .def("GetTimestamp", &theia::View::GetTimestamp)
      .def("Camera", &theia::View::Camera, "Camera class object")
      .def("CameraIntrinsicsPrior", &theia::View::CameraIntrinsicsPrior)
      .def("SetCameraIntrinsicsPrior",
           &theia::View::SetCameraIntrinsicsPrior,
           nb::arg("prior"))
      .def("MutableCameraIntrinsicsPrior",
           &theia::View::MutableCameraIntrinsicsPrior,
           nb::rv_policy::reference_internal)
      .def("MutableCamera",
           &theia::View::MutableCamera,
           nb::rv_policy::reference_internal)
      .def("GetPositionPrior", &theia::View::GetPositionPrior)
      .def("GetPositionPriorSqrtInformation",
           &theia::View::GetPositionPriorSqrtInformation)
      .def("SetPositionPrior",
           &theia::View::SetPositionPrior,
           nb::arg("position_prior"),
           nb::arg("position_prior_information"),
           "Set the position prior. NOTE: despite its name, the matrix argument is "
           "the SQUARE ROOT of the information matrix (e.g. np.eye(3) / sigma), "
           "which bundle adjustment uses directly as the residual weight.")
      .def("HasPositionPrior", &theia::View::HasPositionPrior)
      .def("GetGravityPrior", &theia::View::GetGravityPrior)
      .def("GetGravityPriorSqrtInformation",
           &theia::View::GetGravityPriorSqrtInformation)
      .def("SetGravityPrior",
           &theia::View::SetGravityPrior,
           nb::arg("gravity_prior"),
           nb::arg("gravity_prior_information"),
           "Set the gravity prior. NOTE: despite its name, the matrix argument is "
           "the SQUARE ROOT of the information matrix (e.g. np.eye(3) / sigma), "
           "which bundle adjustment uses directly as the residual weight.")
      .def("HasGravityPrior", &theia::View::HasGravityPrior)
      .def("GetOrientationPrior", &theia::View::GetOrientationPrior)
      .def("GetOrientationPriorSqrtInformation",
           &theia::View::GetOrientationPriorSqrtInformation)
      .def("SetOrientationPrior",
           &theia::View::SetOrientationPrior,
           nb::arg("orientation_prior"),
           nb::arg("orientation_prior_information"),
           "Set the orientation prior. NOTE: despite its name, the matrix argument is "
           "the SQUARE ROOT of the information matrix (e.g. np.eye(3) / sigma), "
           "which bundle adjustment uses directly as the residual weight.")
      .def("HasOrientationPrior", &theia::View::HasOrientationPrior);

  // Visibility pyramid
  nb::class_<theia::VisibilityPyramid>(m, "VisibilityPyramid")
      .def(nb::init<int, int, int>(),
           nb::arg("width"),
           nb::arg("height"),
           nb::arg("num_pyramid_levels"))
      .def("AddPoint", &theia::VisibilityPyramid::AddPoint, nb::arg("point"))
      .def("ComputeScore", &theia::VisibilityPyramid::ComputeScore);

  // Track class
  nb::class_<theia::Track>(m, "Track")
      .def(nb::init<>())
      .def("SetIsEstimated",
           [](theia::Track& self, Bool is_estimated) {
             self.SetEstimated(is_estimated);
           },
           nb::arg("is_estimated"))
      .def("IsEstimated", &theia::Track::IsEstimated)
      .def("NumViews", &theia::Track::NumViews)
      .def("AddView", &theia::Track::AddView, nb::arg("view_id"))
      .def("RemoveView", &theia::Track::RemoveView, nb::arg("view_id"))
      .def("ViewIds",
           [](const theia::Track& t) {
             return std::unordered_set<theia::ViewId>(t.ViewIds().begin(),
                                                      t.ViewIds().end());
           })
      .def("Point", &theia::Track::Point)
      .def("SetPoint", &theia::Track::SetPoint, nb::arg("point"))
      .def("Color", &theia::Track::Color)
      .def("SetColor", &theia::Track::SetColor, nb::arg("color"))
      .def("ReferenceViewId", &theia::Track::ReferenceViewId)
      .def("SetReferenceViewId",
           &theia::Track::SetReferenceViewId,
           nb::arg("view_id"))
      .def("InverseDepth", &theia::Track::InverseDepth)
      .def("SetInverseDepth", &theia::Track::SetInverseDepth, nb::arg("inverse_depth"))
      .def("SetReferenceBearingVector",
           &theia::Track::SetReferenceBearingVector,
           nb::arg("ref_bearing"))
      .def("ReferenceBearingVector", &theia::Track::ReferenceBearingVector)
      .def("SetReferenceDescriptor", &theia::Track::SetReferenceDescriptor, nb::arg("descriptor"))
      .def("ReferenceDescriptor", &theia::Track::ReferenceDescriptor)
      .def("SetPositionPrior",
           &theia::Track::SetPositionPrior,
           nb::arg("position"),
           nb::arg("sqrt_information"))
      .def("SetPositionPriorCovariance",
           &theia::Track::SetPositionPriorCovariance,
           nb::arg("position"),
           nb::arg("covariance"))
      .def("HasPositionPrior", &theia::Track::HasPositionPrior)
      .def("PositionPrior", &theia::Track::PositionPrior)
      .def("PositionPriorSqrtInformation",
           &theia::Track::PositionPriorSqrtInformation)
      .def("RemovePositionPrior", &theia::Track::RemovePositionPrior);

  // Track builder class
  nb::class_<theia::TrackBuilder>(m, "TrackBuilder")
      .def(nb::init<int, int>(),
           nb::arg("min_track_length"),
           nb::arg("max_track_length"))
      .def("AddFeatureCorrespondence",
           &theia::TrackBuilder::AddFeatureCorrespondence,
           nb::arg("view_id1"),
           nb::arg("feature1"),
           nb::arg("view_id2"),
           nb::arg("feature2"))
      .def(
          "AddFeatureCorrespondences",
          [](theia::TrackBuilder& builder,
             const theia::ViewId view_id1,
             const theia::ViewId view_id2,
             PointArray points1,
             PointArray points2) {
            if (view_id1 == view_id2) {
              throw nb::value_error("view_id1 and view_id2 must differ");
            }
            if (points1.shape(0) != points2.shape(0)) {
              throw nb::value_error(
                  "points1 and points2 must have the same number of rows");
            }
            const double* p1 = points1.data();
            const double* p2 = points2.data();
            const size_t n = points1.shape(0);
            nb::gil_scoped_release release;
            for (size_t i = 0; i < n; ++i) {
              builder.AddFeatureCorrespondence(
                  view_id1,
                  theia::Feature(p1[2 * i], p1[2 * i + 1]),
                  view_id2,
                  theia::Feature(p2[2 * i], p2[2 * i + 1]));
            }
          },
          nb::arg("view_id1"),
          nb::arg("view_id2"),
          nb::arg("points1"),
          nb::arg("points2"),
          "Adds one correspondence per row of two (N, 2) arrays of pixel "
          "coordinates: points1[i] in view_id1 matches points2[i] in view_id2. "
          "The same as AddFeatureCorrespondence with Feature(points1[i]) and "
          "Feature(points2[i]) for every i, in one call.")
      .def("BuildTracks",
           &theia::TrackBuilder::BuildTracks,
           nb::arg("reconstruction"), ReleaseGil())
      .def("BuildTracksIncremental",
           &theia::TrackBuilder::BuildTracksIncremental,
           nb::arg("reconstruction"), ReleaseGil());
}

}  // namespace sfm
}  // namespace pytheia
