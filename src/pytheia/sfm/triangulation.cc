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

#include "theia/matching/feature_correspondence.h"
#include "theia/sfm/estimate_track.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/triangulation/triangulation.h"
#include "theia/sfm/triangulation/triangulation_wrapper.h"

namespace pytheia {
namespace sfm {

void BindTriangulation(nb::module_& m) {
  // triangulation
  m.def("Triangulate", theia::TriangulateWrapper,
        nb::arg("pose1"), nb::arg("pose2"), nb::arg("point1"),
        nb::arg("point2"));
  m.def("TriangulateMidpoint", theia::TriangulateMidpointWrapper,
        nb::arg("origins"), nb::arg("ray_directions"));
  m.def("TriangulateDLT", theia::TriangulateDLTWrapper,
        nb::arg("pose1"), nb::arg("pose2"), nb::arg("point1"),
        nb::arg("point2"));
  m.def("TriangulateNViewSVD", theia::TriangulateNViewSVDWrapper,
        nb::arg("poses"), nb::arg("points"));
  m.def("TriangulateNView", theia::TriangulateNViewWrapper,
        nb::arg("poses"), nb::arg("points"));
  m.def("IsTriangulatedPointInFrontOfCameras",
        theia::IsTriangulatedPointInFrontOfCameras,
        nb::arg("correspondence"), nb::arg("rotation"), nb::arg("position"));
  m.def("SufficientTriangulationAngle", theia::SufficientTriangulationAngle,
        nb::arg("ray_directions"), nb::arg("min_triangulation_angle_degrees"));

  // Reconstruction Options
  MakeEnum<theia::TriangulationMethodType>(m, "TriangulationMethodType")
      .value("MIDPOINT", theia::TriangulationMethodType::MIDPOINT)
      .value("SVD", theia::TriangulationMethodType::SVD)
      .value("L2_MINIMIZATION", theia::TriangulationMethodType::L2_MINIMIZATION)
      .export_values();

  // Track Estimator Options
  nb::class_<theia::TrackEstimator::Options>(m, "TrackEstimatorOptions")
      .def(nb::init<>())
      .def_rw("num_threads",
                     &theia::TrackEstimator::Options::num_threads)
      .def_rw("max_acceptable_reprojection_error_pixels",
                     &theia::TrackEstimator::Options::
                         max_acceptable_reprojection_error_pixels)
      .def_rw(
          "min_triangulation_angle_degrees",
          &theia::TrackEstimator::Options::min_triangulation_angle_degrees)
      .def_prop_rw("bundle_adjustment",
                   BoolGetter(&theia::TrackEstimator::Options::bundle_adjustment),
                   BoolSetter(&theia::TrackEstimator::Options::bundle_adjustment))
      .def_rw("multithreaded_step_size",
                     &theia::TrackEstimator::Options::multithreaded_step_size)
      .def_rw("triangulation_method",
                     &theia::TrackEstimator::Options::triangulation_method);

  // Track Estimator Summary
  nb::class_<theia::TrackEstimator::Summary>(m, "TrackEstimatorSummary")
      .def_rw(
          "input_num_estimated_tracks",
          &theia::TrackEstimator::Summary::input_num_estimated_tracks)
      .def_rw(
          "num_triangulation_attempts",
          &theia::TrackEstimator::Summary::num_triangulation_attempts)
      .def_rw("estimated_tracks",
                     &theia::TrackEstimator::Summary::estimated_tracks);

  // Track Estimator class
  nb::class_<theia::TrackEstimator>(m, "TrackEstimator")
      .def(nb::init<const theia::TrackEstimator::Options&,
                    theia::Reconstruction*>(),
           nb::keep_alive<1, 3>(),
           nb::arg("options"),
           nb::arg("reconstruction"))
      .def("EstimateAllTracks", &theia::TrackEstimator::EstimateAllTracks, ReleaseGil())
      .def("EstimateTracks",
           &theia::TrackEstimator::EstimateTracks,
           nb::arg("track_ids"), ReleaseGil());
}

}  // namespace sfm
}  // namespace pytheia
