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

void BindTriangulation(py::module& m) {
  // triangulation
  m.def("Triangulate", theia::TriangulateWrapper,
        py::arg("pose1"), py::arg("pose2"), py::arg("point1"),
        py::arg("point2"));
  m.def("TriangulateMidpoint", theia::TriangulateMidpointWrapper,
        py::arg("origins"), py::arg("ray_directions"));
  m.def("TriangulateDLT", theia::TriangulateDLTWrapper,
        py::arg("pose1"), py::arg("pose2"), py::arg("point1"),
        py::arg("point2"));
  m.def("TriangulateNViewSVD", theia::TriangulateNViewSVDWrapper,
        py::arg("poses"), py::arg("points"));
  m.def("TriangulateNView", theia::TriangulateNViewWrapper,
        py::arg("poses"), py::arg("points"));
  m.def("IsTriangulatedPointInFrontOfCameras",
        theia::IsTriangulatedPointInFrontOfCameras,
        py::arg("correspondence"), py::arg("rotation"), py::arg("position"));
  m.def("SufficientTriangulationAngle", theia::SufficientTriangulationAngle,
        py::arg("ray_directions"), py::arg("min_triangulation_angle_degrees"));

  // Reconstruction Options
  py::enum_<theia::TriangulationMethodType>(m, "TriangulationMethodType")
      .value("MIDPOINT", theia::TriangulationMethodType::MIDPOINT)
      .value("SVD", theia::TriangulationMethodType::SVD)
      .value("L2_MINIMIZATION", theia::TriangulationMethodType::L2_MINIMIZATION)
      .export_values();

  // Track Estimator Options
  py::class_<theia::TrackEstimator::Options>(m, "TrackEstimatorOptions")
      .def(py::init<>())
      .def_readwrite("num_threads",
                     &theia::TrackEstimator::Options::num_threads)
      .def_readwrite("max_acceptable_reprojection_error_pixels",
                     &theia::TrackEstimator::Options::
                         max_acceptable_reprojection_error_pixels)
      .def_readwrite(
          "min_triangulation_angle_degrees",
          &theia::TrackEstimator::Options::min_triangulation_angle_degrees)
      .def_readwrite("bundle_adjustment",
                     &theia::TrackEstimator::Options::bundle_adjustment)
      .def_readwrite("multithreaded_step_size",
                     &theia::TrackEstimator::Options::multithreaded_step_size)
      .def_readwrite("triangulation_method",
                     &theia::TrackEstimator::Options::triangulation_method);

  // Track Estimator Summary
  py::class_<theia::TrackEstimator::Summary>(m, "TrackEstimatorSummary")
      .def_readwrite(
          "input_num_estimated_tracks",
          &theia::TrackEstimator::Summary::input_num_estimated_tracks)
      .def_readwrite(
          "num_triangulation_attempts",
          &theia::TrackEstimator::Summary::num_triangulation_attempts)
      .def_readwrite("estimated_tracks",
                     &theia::TrackEstimator::Summary::estimated_tracks);

  // Track Estimator class
  py::class_<theia::TrackEstimator>(m, "TrackEstimator")
      .def(py::init<const theia::TrackEstimator::Options&,
                    theia::Reconstruction*>(),
           py::arg("options"),
           py::arg("reconstruction"))
      .def("EstimateAllTracks", &theia::TrackEstimator::EstimateAllTracks)
      .def("EstimateTracks",
           &theia::TrackEstimator::EstimateTracks,
           py::arg("track_ids"));
}

}  // namespace sfm
}  // namespace pytheia
