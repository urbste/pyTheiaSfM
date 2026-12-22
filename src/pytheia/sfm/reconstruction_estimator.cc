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

#include <memory>

#include "theia/sfm/global_reconstruction_estimator.h"
#include "theia/sfm/global_rig_reconstructor.h"
#include "theia/sfm/hybrid_reconstruction_estimator.h"
#include "theia/sfm/incremental_reconstruction_estimator.h"
#include "theia/sfm/incremental_rig_reconstructor.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/reconstruction_estimator.h"
#include "theia/sfm/rig/capture_view_graph.h"
#include "theia/sfm/view_graph/view_graph.h"

namespace pytheia {
namespace sfm {

void BindReconstructionEstimator(py::module& m) {
  // ReconstructionEstimatorSummary
  py::class_<theia::ReconstructionEstimatorSummary>(
      m, "ReconstructionEstimatorSummary")
      .def_readwrite("success", &theia::ReconstructionEstimatorSummary::success)
      .def_readwrite("estimated_tracks",
                     &theia::ReconstructionEstimatorSummary::estimated_tracks)
      .def_readwrite("estimated_views",
                     &theia::ReconstructionEstimatorSummary::estimated_views)
      .def_readwrite("camera_intrinsics_calibration_time",
                     &theia::ReconstructionEstimatorSummary::
                         camera_intrinsics_calibration_time)
      .def_readwrite(
          "pose_estimation_time",
          &theia::ReconstructionEstimatorSummary::pose_estimation_time)
      .def_readwrite("triangulation_time",
                     &theia::ReconstructionEstimatorSummary::triangulation_time)
      .def_readwrite(
          "bundle_adjustment_time",
          &theia::ReconstructionEstimatorSummary::bundle_adjustment_time)
      .def_readwrite("total_time",
                     &theia::ReconstructionEstimatorSummary::total_time)
      .def_readwrite("message",
                     &theia::ReconstructionEstimatorSummary::message);

  // Reconstruction Estimator class (unique_ptr holder: Create transfers ownership)
  py::class_<theia::ReconstructionEstimator,
             std::unique_ptr<theia::ReconstructionEstimator>>(
      m, "ReconstructionEstimator")
      .def_static("Create",
                  &theia::ReconstructionEstimator::Create,
                  py::arg("options"));

  py::class_<theia::GlobalReconstructionEstimator,
             theia::ReconstructionEstimator,
             std::unique_ptr<theia::GlobalReconstructionEstimator>>(
      m, "GlobalReconstructionEstimator")
      .def(py::init<theia::ReconstructionEstimatorOptions>(),
           py::arg("options"))
      .def("Estimate",
           &theia::GlobalReconstructionEstimator::Estimate,
           py::arg("view_graph"),
           py::arg("reconstruction"));

  py::class_<theia::IncrementalReconstructionEstimator,
             theia::ReconstructionEstimator,
             std::unique_ptr<theia::IncrementalReconstructionEstimator>>(
      m, "IncrementalReconstructionEstimator")
      .def(py::init<theia::ReconstructionEstimatorOptions>(),
           py::arg("options"))
      .def("Estimate",
           &theia::IncrementalReconstructionEstimator::Estimate,
           py::arg("view_graph"),
           py::arg("reconstruction"));

  py::class_<theia::IncrementalRigReconstructorOptions>(
      m, "IncrementalRigReconstructorOptions")
      .def(py::init<>())
      .def_readwrite("min_num_abs_pose_features",
                     &theia::IncrementalRigReconstructorOptions::
                         min_num_abs_pose_features)
      .def_readwrite("min_num_inliers_for_localization",
                     &theia::IncrementalRigReconstructorOptions::
                         min_num_inliers_for_localization)
      .def_readwrite("max_reprojection_error_in_pixels",
                     &theia::IncrementalRigReconstructorOptions::
                         max_reprojection_error_in_pixels)
      .def_readwrite("min_triangulation_angle_degrees",
                     &theia::IncrementalRigReconstructorOptions::
                         min_triangulation_angle_degrees)
      .def_readwrite("bundle_adjust_after_localize",
                     &theia::IncrementalRigReconstructorOptions::
                         bundle_adjust_after_localize)
      .def_readwrite("bundle_adjust_every_n_captures",
                     &theia::IncrementalRigReconstructorOptions::
                         bundle_adjust_every_n_captures)
      .def_readwrite("num_seed_candidates",
                     &theia::IncrementalRigReconstructorOptions::
                         num_seed_candidates)
      .def_readwrite("use_generalized_localization",
                     &theia::IncrementalRigReconstructorOptions::
                         use_generalized_localization)
      .def_readwrite("use_rig_constrained_ba",
                     &theia::IncrementalRigReconstructorOptions::
                         use_rig_constrained_ba)
      .def_readwrite(
          "ba_options",
          &theia::IncrementalRigReconstructorOptions::ba_options);

  py::class_<theia::IncrementalRigReconstructor>(
      m, "IncrementalRigReconstructor")
      .def(py::init<theia::IncrementalRigReconstructorOptions>(),
           py::arg("options"))
      .def("Estimate",
           &theia::IncrementalRigReconstructor::Estimate,
           py::arg("view_graph"),
           py::arg("reconstruction"));

  py::class_<theia::BuildCaptureViewGraphOptions>(
      m, "BuildCaptureViewGraphOptions")
      .def(py::init<>())
      .def_readwrite(
          "use_metric_relative_rig_pose",
          &theia::BuildCaptureViewGraphOptions::use_metric_relative_rig_pose)
      .def_readwrite(
          "fallback_to_twoview_strip",
          &theia::BuildCaptureViewGraphOptions::fallback_to_twoview_strip)
      .def_readwrite(
          "relative_rig_ransac",
          &theia::BuildCaptureViewGraphOptions::relative_rig_ransac);

  py::class_<theia::GlobalRigReconstructorOptions>(
      m, "GlobalRigReconstructorOptions")
      .def(py::init<>())
      .def_readwrite("sfm_options",
                     &theia::GlobalRigReconstructorOptions::sfm_options)
      .def_readwrite(
          "capture_graph_options",
          &theia::GlobalRigReconstructorOptions::capture_graph_options)
      .def_readwrite(
          "rescale_positions_to_metric_edges",
          &theia::GlobalRigReconstructorOptions::
              rescale_positions_to_metric_edges)
      .def_readwrite(
          "use_rig_constraints_in_position_estimation",
          &theia::GlobalRigReconstructorOptions::
              use_rig_constraints_in_position_estimation)
      .def_readwrite("use_rig_constrained_ba",
                     &theia::GlobalRigReconstructorOptions::
                         use_rig_constrained_ba)
      .def_readwrite("use_rig_edge_scales",
                     &theia::GlobalRigReconstructorOptions::
                         use_rig_edge_scales);

  py::class_<theia::GlobalRigReconstructor>(m, "GlobalRigReconstructor")
      .def(py::init<theia::GlobalRigReconstructorOptions>(),
           py::arg("options"))
      .def("Estimate",
           &theia::GlobalRigReconstructor::Estimate,
           py::arg("view_graph"),
           py::arg("reconstruction"));

  m.def("BuildCaptureViewGraph",
        [](const theia::Reconstruction& reconstruction,
           const theia::ViewGraph& view_graph,
           theia::ViewGraph& capture_view_graph) {
          return theia::BuildCaptureViewGraph(
              reconstruction, view_graph, &capture_view_graph);
        },
        py::arg("reconstruction"),
        py::arg("view_graph"),
        py::arg("capture_view_graph"));
  m.def("BuildCaptureViewGraph",
        [](const theia::Reconstruction& reconstruction,
           const theia::ViewGraph& view_graph,
           theia::ViewGraph& capture_view_graph,
           const theia::BuildCaptureViewGraphOptions& options) {
          return theia::BuildCaptureViewGraph(
              reconstruction, view_graph, &capture_view_graph, options);
        },
        py::arg("reconstruction"),
        py::arg("view_graph"),
        py::arg("capture_view_graph"),
        py::arg("options"));

  py::class_<theia::HybridReconstructionEstimator,
             theia::ReconstructionEstimator,
             std::unique_ptr<theia::HybridReconstructionEstimator>>(
      m, "HybridReconstructionEstimator")
      .def(py::init<theia::ReconstructionEstimatorOptions>(),
           py::arg("options"))
      .def("Estimate",
           &theia::HybridReconstructionEstimator::Estimate,
           py::arg("view_graph"),
           py::arg("reconstruction"));
}

}  // namespace sfm
}  // namespace pytheia
