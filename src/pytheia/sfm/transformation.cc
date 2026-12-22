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

#include <Sophus/sophus/sim3.hpp>

#include "theia/sfm/gps_converter.h"
#include "theia/sfm/rigid_transformation.h"
#include "theia/sfm/similarity_transformation.h"
#include "theia/sfm/transformation/align_point_clouds.h"
#include "theia/sfm/transformation/align_reconstructions.h"
#include "theia/sfm/transformation/cross_reconstruction_pose_graph_types.h"
#include "theia/sfm/transformation/cross_reconstruction_sim3_pose_graph_optimizer.h"
#include "theia/sfm/transformation/gdls_similarity_transform.h"
#include "theia/sfm/transformation/transformation_wrapper.h"

namespace pytheia {
namespace sfm {

void BindTransformation(py::module& m) {
  // transformation
  m.def("AlignPointCloudsUmeyama", theia::AlignPointCloudsUmeyamaWrapper,
        py::arg("left"), py::arg("right"));
  m.def("AlignPointCloudsUmeyamaWithWeights",
        theia::AlignPointCloudsUmeyamaWithWeightsWrapper,
        py::arg("left"), py::arg("right"), py::arg("weights"));
  m.def("GdlsSimilarityTransform", theia::GdlsSimilarityTransformWrapper,
        py::arg("ray_origin"), py::arg("ray_direction"),
        py::arg("world_point"));
  m.def("AlignRotations", theia::AlignRotationsWrapper,
        py::arg("gt_rotation"));
  m.def("AlignReconstructions", theia::AlignReconstructionsWrapper,
        py::arg("fixed_reconstruction"), py::arg("variable_reconstruction"));
  m.def("AlignReconstructionsRobust", theia::AlignReconstructionsRobustWrapper,
        py::arg("robust_error_threshold"), py::arg("fixed_reconstruction"),
        py::arg("variable_reconstruction"));
  m.def("TransformReconstruction", theia::TransformReconstructionWrapper,
        py::arg("reconstruction"), py::arg("rotation"), py::arg("translation"),
        py::arg("scale"));
  m.def("TransformReconstruction4", theia::TransformReconstructionWrapper4,
        py::arg("reconstruction"), py::arg("transformation"));

  // SIM3 Point Cloud Alignment
  py::enum_<theia::Sim3AlignmentType>(m, "Sim3AlignmentType")
      .value("POINT_TO_POINT", theia::Sim3AlignmentType::POINT_TO_POINT)
      .value("ROBUST_POINT_TO_POINT", theia::Sim3AlignmentType::ROBUST_POINT_TO_POINT)
      .value("POINT_TO_PLANE", theia::Sim3AlignmentType::POINT_TO_PLANE)
      .export_values();

  py::class_<theia::Sim3AlignmentOptions>(m, "Sim3AlignmentOptions")
      .def(py::init<>())
      .def_readwrite("alignment_type", &theia::Sim3AlignmentOptions::alignment_type)
      .def_readwrite("point_weight", &theia::Sim3AlignmentOptions::point_weight)
      .def_readwrite("huber_threshold", &theia::Sim3AlignmentOptions::huber_threshold)
      .def_readwrite("outlier_threshold", &theia::Sim3AlignmentOptions::outlier_threshold)
      .def_readwrite("max_iterations", &theia::Sim3AlignmentOptions::max_iterations)
      .def_readwrite("perform_optimization", &theia::Sim3AlignmentOptions::perform_optimization)
      .def_readwrite("verbose", &theia::Sim3AlignmentOptions::verbose)
      .def("set_initial_sim3_params", &theia::Sim3AlignmentOptions::SetInitialSim3Params,
           py::arg("params"), "Set initial SIM3 parameters")
      .def("set_target_normals", &theia::Sim3AlignmentOptions::SetTargetNormals,
           py::arg("normals"), "Set target normals for point-to-plane alignment")
      .def("set_point_weights", &theia::Sim3AlignmentOptions::SetPointWeights,
           py::arg("weights"), "Set point weights")
      .def("clear_initial_sim3_params", &theia::Sim3AlignmentOptions::ClearInitialSim3Params,
           "Clear initial SIM3 parameters")
      .def("clear_target_normals", &theia::Sim3AlignmentOptions::ClearTargetNormals,
           "Clear target normals")
      .def("clear_point_weights", &theia::Sim3AlignmentOptions::ClearPointWeights,
           "Clear point weights");

  py::class_<theia::Sim3AlignmentSummary>(m, "Sim3AlignmentSummary")
      .def(py::init<>())
      .def_readwrite("success", &theia::Sim3AlignmentSummary::success)
      .def_readwrite("sim3_params", &theia::Sim3AlignmentSummary::sim3_params)
      .def_readwrite("alignment_error", &theia::Sim3AlignmentSummary::alignment_error)
      .def_readwrite("num_iterations", &theia::Sim3AlignmentSummary::num_iterations)
      .def_readwrite("final_cost", &theia::Sim3AlignmentSummary::final_cost);

  m.def("OptimizeAlignmentSim3", theia::OptimizeAlignmentSim3Wrapper,
        py::arg("source_points"), py::arg("target_points"), py::arg("options"));
  m.def("Sim3FromRotationTranslationScale", theia::Sim3FromRotationTranslationScaleWrapper,
        py::arg("rotation"), py::arg("translation"), py::arg("scale"));
  m.def("Sim3ToRotationTranslationScale", theia::Sim3ToRotationTranslationScaleWrapper,
        py::arg("sim3_params"));
  m.def("Sim3ToHomogeneousMatrix", theia::Sim3ToHomogeneousMatrixWrapper,
        py::arg("sim3_params"));

  // Cross-reconstruction Sim(3) pose graph alignment
  py::class_<theia::CrossReconstructionPoseGraphOptions>(
      m, "CrossReconstructionPoseGraphOptions")
      .def(py::init<>())
      .def_readwrite("sequential_weight",
                     &theia::CrossReconstructionPoseGraphOptions::
                         sequential_weight)
      .def_readwrite("anchor_weight",
                     &theia::CrossReconstructionPoseGraphOptions::anchor_weight)
      .def_readwrite("sequential_translation_magnitude_weight",
                     &theia::CrossReconstructionPoseGraphOptions::
                         sequential_translation_magnitude_weight)
      .def_readwrite("scale_smooth_weight",
                     &theia::CrossReconstructionPoseGraphOptions::
                         scale_smooth_weight)
      .def_readwrite("huber_delta_anchor",
                     &theia::CrossReconstructionPoseGraphOptions::
                         huber_delta_anchor)
      .def_readwrite("auto_scale_smoothness",
                     &theia::CrossReconstructionPoseGraphOptions::
                         auto_scale_smoothness)
      .def_readwrite("max_num_iterations",
                     &theia::CrossReconstructionPoseGraphOptions::
                         max_num_iterations)
      .def_readwrite("verbose",
                     &theia::CrossReconstructionPoseGraphOptions::verbose)
      .def_readwrite("debug_cost_breakdown",
                     &theia::CrossReconstructionPoseGraphOptions::
                         debug_cost_breakdown);

  py::class_<theia::CrossReconstructionPoseGraphSummary>(
      m, "CrossReconstructionPoseGraphSummary")
      .def(py::init<>())
      .def_readwrite("success",
                     &theia::CrossReconstructionPoseGraphSummary::success)
      .def_readwrite("initial_cost",
                     &theia::CrossReconstructionPoseGraphSummary::initial_cost)
      .def_readwrite("final_cost",
                     &theia::CrossReconstructionPoseGraphSummary::final_cost)
      .def_readwrite("num_iterations",
                     &theia::CrossReconstructionPoseGraphSummary::
                         num_iterations)
      .def_readwrite("poses_finite_before",
                     &theia::CrossReconstructionPoseGraphSummary::
                         poses_finite_before)
      .def_readwrite("poses_finite_after",
                     &theia::CrossReconstructionPoseGraphSummary::
                         poses_finite_after)
      .def_readwrite("sequential_residual_cost",
                     &theia::CrossReconstructionPoseGraphSummary::
                         sequential_residual_cost)
      .def_readwrite("anchor_residual_cost",
                     &theia::CrossReconstructionPoseGraphSummary::
                         anchor_residual_cost)
      .def_readwrite("scale_smooth_residual_cost",
                     &theia::CrossReconstructionPoseGraphSummary::
                         scale_smooth_residual_cost);

  py::class_<theia::SequentialSim3Edge>(m, "SequentialSim3Edge")
      .def(py::init<>())
      .def_readwrite("view_id_i", &theia::SequentialSim3Edge::view_id_i)
      .def_readwrite("view_id_j", &theia::SequentialSim3Edge::view_id_j)
      .def_property(
          "measured_S_ji_log",
          [](const theia::SequentialSim3Edge& e) {
            return e.measured_S_ji.log();
          },
          [](theia::SequentialSim3Edge& e, const Eigen::Matrix<double, 7, 1>& v) {
            e.measured_S_ji = Sophus::Sim3d::exp(v);
          },
          "Relative Sim3 S_ji as 7-vector lie algebra log")
      .def_readwrite("sqrt_information",
                     &theia::SequentialSim3Edge::sqrt_information,
                     "7x7 sqrt-information for the relative Sim3 residual; "
                     "tangent order [translation(3), rotation(3), scale(1)]");

  py::class_<theia::CrossViewAnchorEdge>(m, "CrossViewAnchorEdge")
      .def(py::init<>())
      .def_readwrite("variable_view_id",
                     &theia::CrossViewAnchorEdge::variable_view_id)
      .def_property(
          "measured_S_run_in_seg_log",
          [](const theia::CrossViewAnchorEdge& e) {
            return e.measured_S_run_in_seg.log();
          },
          [](theia::CrossViewAnchorEdge& e, const Eigen::Matrix<double, 7, 1>& v) {
            e.measured_S_run_in_seg = Sophus::Sim3d::exp(v);
          },
          "PnP Sim3 pose of run camera in segment world (7-vector lie log)")
      .def_readwrite("weight", &theia::CrossViewAnchorEdge::weight);

  py::class_<theia::RelativePoseConstraint>(m, "RelativePoseConstraint")
      .def(py::init<>())
      .def_readwrite("view_id_i", &theia::RelativePoseConstraint::view_id_i)
      .def_readwrite("view_id_j", &theia::RelativePoseConstraint::view_id_j)
      .def_readwrite("translation_sqrt_weight",
                     &theia::RelativePoseConstraint::translation_sqrt_weight)
      .def_readwrite("rotation_sqrt_weight",
                     &theia::RelativePoseConstraint::rotation_sqrt_weight)
      .def_readwrite("scale_invariant_translation",
                     &theia::RelativePoseConstraint::scale_invariant_translation)
      .def_readwrite("translation_direction_sqrt_weight",
                     &theia::RelativePoseConstraint::
                         translation_direction_sqrt_weight)
      .def_readwrite("translation_magnitude_sqrt_weight",
                     &theia::RelativePoseConstraint::
                         translation_magnitude_sqrt_weight);

  py::class_<theia::CrossReconstructionConstraints>(
      m, "CrossReconstructionConstraints")
      .def(py::init<>())
      .def_readwrite("variable_keyframe_view_ids",
                     &theia::CrossReconstructionConstraints::
                         variable_keyframe_view_ids)
      .def_readwrite("fixed_anchor_view_ids",
                     &theia::CrossReconstructionConstraints::
                         fixed_anchor_view_ids)
      .def_readwrite("sequential_edges",
                     &theia::CrossReconstructionConstraints::sequential_edges)
      .def_readwrite("cross_view_edges",
                     &theia::CrossReconstructionConstraints::cross_view_edges);

  py::class_<theia::CrossReconstructionSim3PoseGraphOptimizer>(
      m, "CrossReconstructionSim3PoseGraphOptimizer")
      .def(py::init<const theia::CrossReconstructionPoseGraphOptions&>(),
           py::arg("options") = theia::CrossReconstructionPoseGraphOptions())
      .def("set_fixed_reconstruction",
           &theia::CrossReconstructionSim3PoseGraphOptimizer::
               SetFixedReconstruction,
           py::arg("fixed_reconstruction"), py::arg("anchor_view_ids"))
      .def("set_variable_reconstruction",
           &theia::CrossReconstructionSim3PoseGraphOptimizer::
               SetVariableReconstruction,
           py::arg("variable_reconstruction"), py::arg("keyframe_view_ids"))
      .def(
          "set_initial_variable_poses",
          [](theia::CrossReconstructionSim3PoseGraphOptimizer& optimizer,
             py::dict poses_dict) {
            theia::Sim3LieMap poses;
            for (auto item : poses_dict) {
              const theia::ViewId view_id =
                  py::cast<theia::ViewId>(item.first);
              poses[view_id] =
                  py::cast<Eigen::Matrix<double, 7, 1>>(item.second);
            }
            optimizer.SetInitialVariablePoses(poses);
          },
          py::arg("initial_poses"),
          "Override initial optimizer poses (view_id -> 7-vector lie) without "
          "mutating the reconstruction.")
      .def("add_sequential_edge",
           &theia::CrossReconstructionSim3PoseGraphOptimizer::AddSequentialEdge,
           py::arg("edge"))
      .def("add_cross_view_edge",
           &theia::CrossReconstructionSim3PoseGraphOptimizer::AddCrossViewEdge,
           py::arg("edge"))
      .def("add_scale_smoothness_edge",
           &theia::CrossReconstructionSim3PoseGraphOptimizer::AddScaleSmoothnessEdge,
           py::arg("view_id_i"), py::arg("view_id_j"), py::arg("weight"))
      .def("set_constraints",
           &theia::CrossReconstructionSim3PoseGraphOptimizer::SetConstraints,
           py::arg("constraints"))
      .def("optimize",
           &theia::CrossReconstructionSim3PoseGraphOptimizerOptimizeWrapper,
           "Run Ceres pose-graph optimization; returns (ok, summary).")
      .def("apply_to_variable_reconstruction",
           &theia::CrossReconstructionSim3PoseGraphOptimizer::
               ApplyToVariableReconstruction,
           py::arg("variable_reconstruction"),
           py::arg("transform_tracks") = true)
      .def("variable_poses",
           &theia::CrossReconstructionSim3PoseGraphOptimizer::variable_poses,
           py::return_value_policy::reference_internal);

  m.def("AlignReconstructionsWithPoseGraph",
        &theia::AlignReconstructionsWithPoseGraphWrapper,
        py::arg("fixed_reconstruction"),
        py::arg("variable_reconstruction"),
        py::arg("constraints"),
        py::arg("options") = theia::CrossReconstructionPoseGraphOptions(),
        py::arg("apply_to_variable_reconstruction") = true,
        "Align variable_reconstruction to fixed via Sim(3) pose graph; "
        "returns (ok, CrossReconstructionPoseGraphSummary).");

  m.def("GetSim3LieFromView", &theia::GetSim3LieFromViewWrapper, py::arg("view"),
        "Sim(3) camera pose as 7-vector lie algebra log (Sophus convention).");
  m.def("RelativeSim3BetweenViews", &theia::RelativeSim3BetweenViewsWrapper,
        py::arg("view_i"), py::arg("view_j"),
        "Relative Sim(3) S_i^{-1} S_j as 7-vector lie log.");

  py::class_<theia::SimilarityTransformation>(m, "SimilarityTransformation")
      .def(py::init<>())
      .def_readwrite("rotation", &theia::SimilarityTransformation::rotation)
      .def_readwrite("translation",
                     &theia::SimilarityTransformation::translation)
      .def_readwrite("scale", &theia::SimilarityTransformation::scale);

  py::class_<theia::RigidTransformation>(m, "RigidTransformation")
      .def(py::init<>())
      .def_readwrite("rotation", &theia::RigidTransformation::rotation)
      .def_readwrite("translation", &theia::RigidTransformation::translation);

  // GPS converter
  py::class_<theia::GPSConverter>(m, "GPSConverter")
      .def(py::init<>())
      .def_static("ECEFToLLA",
                  theia::GPSConverter::ECEFToLLA,
                  py::arg("ecef"))
      .def_static("LLAToECEF",
                  theia::GPSConverter::LLAToECEF,
                  py::arg("lla"));
}

}  // namespace sfm
}  // namespace pytheia
