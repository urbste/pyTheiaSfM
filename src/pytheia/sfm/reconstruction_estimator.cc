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

void BindReconstructionEstimator(nb::module_& m) {
  // ReconstructionEstimatorSummary
  nb::class_<theia::ReconstructionEstimatorSummary>(
      m, "ReconstructionEstimatorSummary")
      .def_prop_rw("success",
                   BoolGetter(&theia::ReconstructionEstimatorSummary::success),
                   BoolSetter(&theia::ReconstructionEstimatorSummary::success))
      .def_rw("estimated_tracks",
                     &theia::ReconstructionEstimatorSummary::estimated_tracks)
      .def_rw("estimated_views",
                     &theia::ReconstructionEstimatorSummary::estimated_views)
      .def_rw("camera_intrinsics_calibration_time",
                     &theia::ReconstructionEstimatorSummary::
                         camera_intrinsics_calibration_time)
      .def_rw(
          "pose_estimation_time",
          &theia::ReconstructionEstimatorSummary::pose_estimation_time)
      .def_rw("triangulation_time",
                     &theia::ReconstructionEstimatorSummary::triangulation_time)
      .def_rw(
          "bundle_adjustment_time",
          &theia::ReconstructionEstimatorSummary::bundle_adjustment_time)
      .def_rw("total_time",
                     &theia::ReconstructionEstimatorSummary::total_time)
      .def_rw("message",
                     &theia::ReconstructionEstimatorSummary::message);

  // Reconstruction Estimator class (unique_ptr holder: Create transfers ownership)
  nb::class_<theia::ReconstructionEstimator>(
      m, "ReconstructionEstimator")
      .def_static("Create",
                  &theia::ReconstructionEstimator::Create,
                  nb::arg("options"));

  nb::class_<theia::GlobalReconstructionEstimator,
             theia::ReconstructionEstimator>(
      m, "GlobalReconstructionEstimator")
      .def(nb::init<theia::ReconstructionEstimatorOptions>(),
           nb::arg("options"))
      .def("Estimate",
           &theia::GlobalReconstructionEstimator::Estimate,
           nb::arg("view_graph"),
           nb::arg("reconstruction"), ReleaseGil());

  nb::class_<theia::IncrementalReconstructionEstimator,
             theia::ReconstructionEstimator>(
      m, "IncrementalReconstructionEstimator")
      .def(nb::init<theia::ReconstructionEstimatorOptions>(),
           nb::arg("options"))
      .def("Estimate",
           &theia::IncrementalReconstructionEstimator::Estimate,
           nb::arg("view_graph"),
           nb::arg("reconstruction"), ReleaseGil());

  nb::class_<theia::IncrementalRigReconstructorOptions>(
      m, "IncrementalRigReconstructorOptions")
      .def(nb::init<>())
      .def_rw("min_num_abs_pose_features",
                     &theia::IncrementalRigReconstructorOptions::
                         min_num_abs_pose_features)
      .def_rw("min_num_inliers_for_localization",
                     &theia::IncrementalRigReconstructorOptions::
                         min_num_inliers_for_localization)
      .def_rw("max_reprojection_error_in_pixels",
                     &theia::IncrementalRigReconstructorOptions::
                         max_reprojection_error_in_pixels)
      .def_rw("min_triangulation_angle_degrees",
                     &theia::IncrementalRigReconstructorOptions::
                         min_triangulation_angle_degrees)
      .def_prop_rw("bundle_adjust_after_localize",
                   BoolGetter(&theia::IncrementalRigReconstructorOptions::
                                  bundle_adjust_after_localize),
                   BoolSetter(&theia::IncrementalRigReconstructorOptions::
                                  bundle_adjust_after_localize))
      .def_rw("bundle_adjust_every_n_captures",
                     &theia::IncrementalRigReconstructorOptions::
                         bundle_adjust_every_n_captures)
      .def_rw("num_seed_candidates",
                     &theia::IncrementalRigReconstructorOptions::
                         num_seed_candidates)
      .def_prop_rw("use_generalized_localization",
                   BoolGetter(&theia::IncrementalRigReconstructorOptions::
                                  use_generalized_localization),
                   BoolSetter(&theia::IncrementalRigReconstructorOptions::
                                  use_generalized_localization))
      .def_prop_rw("use_rig_constrained_ba",
                   BoolGetter(&theia::IncrementalRigReconstructorOptions::
                                  use_rig_constrained_ba),
                   BoolSetter(&theia::IncrementalRigReconstructorOptions::
                                  use_rig_constrained_ba))
      .def_rw(
          "ba_options",
          &theia::IncrementalRigReconstructorOptions::ba_options);

  nb::class_<theia::IncrementalRigReconstructor>(
      m, "IncrementalRigReconstructor")
      .def(nb::init<theia::IncrementalRigReconstructorOptions>(),
           nb::arg("options"))
      .def("Estimate",
           &theia::IncrementalRigReconstructor::Estimate,
           nb::arg("view_graph"),
           nb::arg("reconstruction"), ReleaseGil());

  nb::class_<theia::BuildCaptureViewGraphOptions>(
      m, "BuildCaptureViewGraphOptions")
      .def(nb::init<>())
      .def_prop_rw("use_metric_relative_rig_pose",
                   BoolGetter(&theia::BuildCaptureViewGraphOptions::use_metric_relative_rig_pose),
                   BoolSetter(&theia::BuildCaptureViewGraphOptions::use_metric_relative_rig_pose))
      .def_prop_rw("fallback_to_twoview_strip",
                   BoolGetter(&theia::BuildCaptureViewGraphOptions::fallback_to_twoview_strip),
                   BoolSetter(&theia::BuildCaptureViewGraphOptions::fallback_to_twoview_strip))
      .def_rw(
          "relative_rig_ransac",
          &theia::BuildCaptureViewGraphOptions::relative_rig_ransac);

  nb::class_<theia::GlobalRigReconstructorOptions>(
      m, "GlobalRigReconstructorOptions")
      .def(nb::init<>())
      .def_rw("sfm_options",
                     &theia::GlobalRigReconstructorOptions::sfm_options)
      .def_rw(
          "capture_graph_options",
          &theia::GlobalRigReconstructorOptions::capture_graph_options)
      .def_prop_rw("rescale_positions_to_metric_edges",
                   BoolGetter(&theia::GlobalRigReconstructorOptions::
                                  rescale_positions_to_metric_edges),
                   BoolSetter(&theia::GlobalRigReconstructorOptions::
                                  rescale_positions_to_metric_edges))
      .def_prop_rw("use_rig_constraints_in_position_estimation",
                   BoolGetter(&theia::GlobalRigReconstructorOptions::
                                  use_rig_constraints_in_position_estimation),
                   BoolSetter(&theia::GlobalRigReconstructorOptions::
                                  use_rig_constraints_in_position_estimation))
      .def_prop_rw("use_rig_constrained_ba",
                   BoolGetter(&theia::GlobalRigReconstructorOptions::
                                  use_rig_constrained_ba),
                   BoolSetter(&theia::GlobalRigReconstructorOptions::
                                  use_rig_constrained_ba))
      .def_prop_rw("use_rig_edge_scales",
                   BoolGetter(&theia::GlobalRigReconstructorOptions::
                                  use_rig_edge_scales),
                   BoolSetter(&theia::GlobalRigReconstructorOptions::
                                  use_rig_edge_scales));

  nb::class_<theia::GlobalRigReconstructor>(m, "GlobalRigReconstructor")
      .def(nb::init<theia::GlobalRigReconstructorOptions>(),
           nb::arg("options"))
      .def("Estimate",
           &theia::GlobalRigReconstructor::Estimate,
           nb::arg("view_graph"),
           nb::arg("reconstruction"), ReleaseGil());

  m.def("BuildCaptureViewGraph",
        [](const theia::Reconstruction& reconstruction,
           const theia::ViewGraph& view_graph,
           theia::ViewGraph& capture_view_graph) {
          return theia::BuildCaptureViewGraph(
              reconstruction, view_graph, &capture_view_graph);
        },
        nb::arg("reconstruction"),
        nb::arg("view_graph"),
        nb::arg("capture_view_graph"), ReleaseGil());
  m.def("BuildCaptureViewGraph",
        [](const theia::Reconstruction& reconstruction,
           const theia::ViewGraph& view_graph,
           theia::ViewGraph& capture_view_graph,
           const theia::BuildCaptureViewGraphOptions& options) {
          return theia::BuildCaptureViewGraph(
              reconstruction, view_graph, &capture_view_graph, options);
        },
        nb::arg("reconstruction"),
        nb::arg("view_graph"),
        nb::arg("capture_view_graph"),
        nb::arg("options"), ReleaseGil());

  nb::class_<theia::HybridReconstructionEstimator,
             theia::ReconstructionEstimator>(
      m, "HybridReconstructionEstimator")
      .def(nb::init<theia::ReconstructionEstimatorOptions>(),
           nb::arg("options"))
      .def("Estimate",
           &theia::HybridReconstructionEstimator::Estimate,
           nb::arg("view_graph"),
           nb::arg("reconstruction"), ReleaseGil());
}

}  // namespace sfm
}  // namespace pytheia
