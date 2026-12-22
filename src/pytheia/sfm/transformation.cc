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

void BindTransformation(nb::module_& m) {
  // transformation
  m.def("AlignPointCloudsUmeyama", theia::AlignPointCloudsUmeyamaWrapper,
        nb::arg("left"), nb::arg("right"));
  m.def("AlignPointCloudsUmeyamaWithWeights",
        theia::AlignPointCloudsUmeyamaWithWeightsWrapper,
        nb::arg("left"), nb::arg("right"), nb::arg("weights"));
  m.def("GdlsSimilarityTransform", theia::GdlsSimilarityTransformWrapper,
        nb::arg("ray_origin"), nb::arg("ray_direction"),
        nb::arg("world_point"), ReleaseGil());
  m.def("AlignRotations", theia::AlignRotationsWrapper,
        nb::arg("gt_rotation"), ReleaseGil());
  m.def("AlignReconstructions", theia::AlignReconstructionsWrapper,
        nb::arg("fixed_reconstruction"), nb::arg("variable_reconstruction"), ReleaseGil());
  m.def("AlignReconstructionsRobust", theia::AlignReconstructionsRobustWrapper,
        nb::arg("robust_error_threshold"), nb::arg("fixed_reconstruction"),
        nb::arg("variable_reconstruction"), ReleaseGil());
  m.def("TransformReconstruction", theia::TransformReconstructionWrapper,
        nb::arg("reconstruction"), nb::arg("rotation"), nb::arg("translation"),
        nb::arg("scale"), ReleaseGil());
  m.def("TransformReconstruction4", theia::TransformReconstructionWrapper4,
        nb::arg("reconstruction"), nb::arg("transformation"), ReleaseGil());

  // SIM3 Point Cloud Alignment
  MakeEnum<theia::Sim3AlignmentType>(m, "Sim3AlignmentType")
      .value("POINT_TO_POINT", theia::Sim3AlignmentType::POINT_TO_POINT)
      .value("ROBUST_POINT_TO_POINT", theia::Sim3AlignmentType::ROBUST_POINT_TO_POINT)
      .value("POINT_TO_PLANE", theia::Sim3AlignmentType::POINT_TO_PLANE)
      .export_values();

  nb::class_<theia::Sim3AlignmentOptions>(m, "Sim3AlignmentOptions")
      .def(nb::init<>())
      .def_rw("alignment_type", &theia::Sim3AlignmentOptions::alignment_type)
      .def_rw("point_weight", &theia::Sim3AlignmentOptions::point_weight)
      .def_rw("huber_threshold", &theia::Sim3AlignmentOptions::huber_threshold)
      .def_rw("outlier_threshold", &theia::Sim3AlignmentOptions::outlier_threshold)
      .def_rw("max_iterations", &theia::Sim3AlignmentOptions::max_iterations)
      .def_prop_rw("perform_optimization",
                   BoolGetter(&theia::Sim3AlignmentOptions::perform_optimization),
                   BoolSetter(&theia::Sim3AlignmentOptions::perform_optimization))
      .def_prop_rw("verbose",
                   BoolGetter(&theia::Sim3AlignmentOptions::verbose),
                   BoolSetter(&theia::Sim3AlignmentOptions::verbose))
      .def("set_initial_sim3_params", &theia::Sim3AlignmentOptions::SetInitialSim3Params,
           nb::arg("params"), "Set initial SIM3 parameters")
      .def("set_target_normals", &theia::Sim3AlignmentOptions::SetTargetNormals,
           nb::arg("normals"), "Set target normals for point-to-plane alignment")
      .def("set_point_weights", &theia::Sim3AlignmentOptions::SetPointWeights,
           nb::arg("weights"), "Set point weights")
      .def("clear_initial_sim3_params", &theia::Sim3AlignmentOptions::ClearInitialSim3Params,
           "Clear initial SIM3 parameters")
      .def("clear_target_normals", &theia::Sim3AlignmentOptions::ClearTargetNormals,
           "Clear target normals")
      .def("clear_point_weights", &theia::Sim3AlignmentOptions::ClearPointWeights,
           "Clear point weights");

  nb::class_<theia::Sim3AlignmentSummary>(m, "Sim3AlignmentSummary")
      .def(nb::init<>())
      .def_prop_rw("success",
                   BoolGetter(&theia::Sim3AlignmentSummary::success),
                   BoolSetter(&theia::Sim3AlignmentSummary::success))
      .def_rw("sim3_params", &theia::Sim3AlignmentSummary::sim3_params)
      .def_rw("alignment_error", &theia::Sim3AlignmentSummary::alignment_error)
      .def_rw("num_iterations", &theia::Sim3AlignmentSummary::num_iterations)
      .def_rw("final_cost", &theia::Sim3AlignmentSummary::final_cost);

  m.def("OptimizeAlignmentSim3", theia::OptimizeAlignmentSim3Wrapper,
        nb::arg("source_points"), nb::arg("target_points"), nb::arg("options"), ReleaseGil());
  m.def("Sim3FromRotationTranslationScale", theia::Sim3FromRotationTranslationScaleWrapper,
        nb::arg("rotation"), nb::arg("translation"), nb::arg("scale"));
  m.def("Sim3ToRotationTranslationScale", theia::Sim3ToRotationTranslationScaleWrapper,
        nb::arg("sim3_params"));
  m.def("Sim3ToHomogeneousMatrix", theia::Sim3ToHomogeneousMatrixWrapper,
        nb::arg("sim3_params"));

  // Cross-reconstruction Sim(3) pose graph alignment
  nb::class_<theia::CrossReconstructionPoseGraphOptions>(
      m, "CrossReconstructionPoseGraphOptions")
      .def(nb::init<>())
      .def_rw("sequential_weight",
                     &theia::CrossReconstructionPoseGraphOptions::
                         sequential_weight)
      .def_rw("anchor_weight",
                     &theia::CrossReconstructionPoseGraphOptions::anchor_weight)
      .def_rw("sequential_translation_magnitude_weight",
                     &theia::CrossReconstructionPoseGraphOptions::
                         sequential_translation_magnitude_weight)
      .def_rw("scale_smooth_weight",
                     &theia::CrossReconstructionPoseGraphOptions::
                         scale_smooth_weight)
      .def_rw("huber_delta_anchor",
                     &theia::CrossReconstructionPoseGraphOptions::
                         huber_delta_anchor)
      .def_prop_rw("auto_scale_smoothness",
                   BoolGetter(&theia::CrossReconstructionPoseGraphOptions::
                                  auto_scale_smoothness),
                   BoolSetter(&theia::CrossReconstructionPoseGraphOptions::
                                  auto_scale_smoothness))
      .def_rw("max_num_iterations",
                     &theia::CrossReconstructionPoseGraphOptions::
                         max_num_iterations)
      .def_prop_rw("verbose",
                   BoolGetter(&theia::CrossReconstructionPoseGraphOptions::verbose),
                   BoolSetter(&theia::CrossReconstructionPoseGraphOptions::verbose))
      .def_prop_rw("debug_cost_breakdown",
                   BoolGetter(&theia::CrossReconstructionPoseGraphOptions::
                                  debug_cost_breakdown),
                   BoolSetter(&theia::CrossReconstructionPoseGraphOptions::
                                  debug_cost_breakdown));

  nb::class_<theia::CrossReconstructionPoseGraphSummary>(
      m, "CrossReconstructionPoseGraphSummary")
      .def(nb::init<>())
      .def_prop_rw("success",
                   BoolGetter(&theia::CrossReconstructionPoseGraphSummary::success),
                   BoolSetter(&theia::CrossReconstructionPoseGraphSummary::success))
      .def_rw("initial_cost",
                     &theia::CrossReconstructionPoseGraphSummary::initial_cost)
      .def_rw("final_cost",
                     &theia::CrossReconstructionPoseGraphSummary::final_cost)
      .def_rw("num_iterations",
                     &theia::CrossReconstructionPoseGraphSummary::
                         num_iterations)
      .def_prop_rw("poses_finite_before",
                   BoolGetter(&theia::CrossReconstructionPoseGraphSummary::
                                  poses_finite_before),
                   BoolSetter(&theia::CrossReconstructionPoseGraphSummary::
                                  poses_finite_before))
      .def_prop_rw("poses_finite_after",
                   BoolGetter(&theia::CrossReconstructionPoseGraphSummary::
                                  poses_finite_after),
                   BoolSetter(&theia::CrossReconstructionPoseGraphSummary::
                                  poses_finite_after))
      .def_rw("sequential_residual_cost",
                     &theia::CrossReconstructionPoseGraphSummary::
                         sequential_residual_cost)
      .def_rw("anchor_residual_cost",
                     &theia::CrossReconstructionPoseGraphSummary::
                         anchor_residual_cost)
      .def_rw("scale_smooth_residual_cost",
                     &theia::CrossReconstructionPoseGraphSummary::
                         scale_smooth_residual_cost);

  nb::class_<theia::SequentialSim3Edge>(m, "SequentialSim3Edge")
      .def(nb::init<>())
      .def_rw("view_id_i", &theia::SequentialSim3Edge::view_id_i)
      .def_rw("view_id_j", &theia::SequentialSim3Edge::view_id_j)
      .def_prop_rw(
          "measured_S_ji_log",
          [](const theia::SequentialSim3Edge& e) {
            return e.measured_S_ji.log();
          },
          [](theia::SequentialSim3Edge& e, const Eigen::Matrix<double, 7, 1>& v) {
            e.measured_S_ji = Sophus::Sim3d::exp(v);
          },
          "Relative Sim3 S_ji as 7-vector lie algebra log")
      .def_rw("sqrt_information",
                     &theia::SequentialSim3Edge::sqrt_information,
                     "7x7 sqrt-information for the relative Sim3 residual; "
                     "tangent order [translation(3), rotation(3), scale(1)]");

  nb::class_<theia::CrossViewAnchorEdge>(m, "CrossViewAnchorEdge")
      .def(nb::init<>())
      .def_rw("variable_view_id",
                     &theia::CrossViewAnchorEdge::variable_view_id)
      .def_prop_rw(
          "measured_S_run_in_seg_log",
          [](const theia::CrossViewAnchorEdge& e) {
            return e.measured_S_run_in_seg.log();
          },
          [](theia::CrossViewAnchorEdge& e, const Eigen::Matrix<double, 7, 1>& v) {
            e.measured_S_run_in_seg = Sophus::Sim3d::exp(v);
          },
          "PnP Sim3 pose of run camera in segment world (7-vector lie log)")
      .def_rw("weight", &theia::CrossViewAnchorEdge::weight);

  nb::class_<theia::RelativePoseConstraint>(m, "RelativePoseConstraint")
      .def(nb::init<>())
      .def_rw("view_id_i", &theia::RelativePoseConstraint::view_id_i)
      .def_rw("view_id_j", &theia::RelativePoseConstraint::view_id_j)
      .def_rw("translation_sqrt_weight",
                     &theia::RelativePoseConstraint::translation_sqrt_weight)
      .def_rw("rotation_sqrt_weight",
                     &theia::RelativePoseConstraint::rotation_sqrt_weight)
      .def_prop_rw("scale_invariant_translation",
                   BoolGetter(&theia::RelativePoseConstraint::scale_invariant_translation),
                   BoolSetter(&theia::RelativePoseConstraint::scale_invariant_translation))
      .def_rw("translation_direction_sqrt_weight",
                     &theia::RelativePoseConstraint::
                         translation_direction_sqrt_weight)
      .def_rw("translation_magnitude_sqrt_weight",
                     &theia::RelativePoseConstraint::
                         translation_magnitude_sqrt_weight);

  nb::class_<theia::CrossReconstructionConstraints>(
      m, "CrossReconstructionConstraints")
      .def(nb::init<>())
      .def_rw("variable_keyframe_view_ids",
                     &theia::CrossReconstructionConstraints::
                         variable_keyframe_view_ids)
      .def_rw("fixed_anchor_view_ids",
                     &theia::CrossReconstructionConstraints::
                         fixed_anchor_view_ids)
      .def_rw("sequential_edges",
                     &theia::CrossReconstructionConstraints::sequential_edges)
      .def_rw("cross_view_edges",
                     &theia::CrossReconstructionConstraints::cross_view_edges);

  nb::class_<theia::CrossReconstructionSim3PoseGraphOptimizer>(
      m, "CrossReconstructionSim3PoseGraphOptimizer")
      .def(nb::init<const theia::CrossReconstructionPoseGraphOptions&>(),
           nb::arg("options") = theia::CrossReconstructionPoseGraphOptions())
      .def("set_fixed_reconstruction",
           &theia::CrossReconstructionSim3PoseGraphOptimizer::
               SetFixedReconstruction,
           nb::arg("fixed_reconstruction"), nb::arg("anchor_view_ids"))
      .def("set_variable_reconstruction",
           &theia::CrossReconstructionSim3PoseGraphOptimizer::
               SetVariableReconstruction,
           nb::arg("variable_reconstruction"), nb::arg("keyframe_view_ids"))
      .def(
          "set_initial_variable_poses",
          [](theia::CrossReconstructionSim3PoseGraphOptimizer& optimizer,
             nb::dict poses_dict) {
            theia::Sim3LieMap poses;
            for (auto item : poses_dict) {
              const theia::ViewId view_id =
                  nb::cast<theia::ViewId>(item.first);
              poses[view_id] =
                  nb::cast<Eigen::Matrix<double, 7, 1>>(item.second);
            }
            optimizer.SetInitialVariablePoses(poses);
          },
          nb::arg("initial_poses"),
          "Override initial optimizer poses (view_id -> 7-vector lie) without "
          "mutating the reconstruction.")
      .def("add_sequential_edge",
           &theia::CrossReconstructionSim3PoseGraphOptimizer::AddSequentialEdge,
           nb::arg("edge"))
      .def("add_cross_view_edge",
           &theia::CrossReconstructionSim3PoseGraphOptimizer::AddCrossViewEdge,
           nb::arg("edge"))
      .def("add_scale_smoothness_edge",
           &theia::CrossReconstructionSim3PoseGraphOptimizer::AddScaleSmoothnessEdge,
           nb::arg("view_id_i"), nb::arg("view_id_j"), nb::arg("weight"))
      .def("set_constraints",
           &theia::CrossReconstructionSim3PoseGraphOptimizer::SetConstraints,
           nb::arg("constraints"))
      .def("optimize",
           &theia::CrossReconstructionSim3PoseGraphOptimizerOptimizeWrapper,
           "Run Ceres pose-graph optimization; returns (ok, summary).", ReleaseGil())
      .def("apply_to_variable_reconstruction",
           [](theia::CrossReconstructionSim3PoseGraphOptimizer& self,
              theia::Reconstruction* variable_reconstruction,
              Bool transform_tracks) {
             self.ApplyToVariableReconstruction(variable_reconstruction,
                                                transform_tracks);
           },
           nb::arg("variable_reconstruction"),
           nb::arg("transform_tracks") = true, ReleaseGil())
      .def(
          "variable_poses",
          [](nb::handle self) {
            // The values are read-only views into the optimizer.
            const auto& poses = nb::cast<
                const theia::CrossReconstructionSim3PoseGraphOptimizer&>(self)
                                    .variable_poses();
            nb::dict out;
            for (const auto& [view_id, pose] : poses) {
              out[nb::cast(view_id)] = nb::cast(
                  nb::ndarray<nb::numpy, const double, nb::shape<7>>(
                      pose.data(), {7}, self),
                  nb::rv_policy::reference);
            }
            return out;
          },
          nb::sig("def variable_poses(self) -> "
                  "dict[int, numpy.typing.NDArray[numpy.float64]]"));

  m.def("AlignReconstructionsWithPoseGraph",
        [](const theia::Reconstruction& fixed_reconstruction,
           theia::Reconstruction& variable_reconstruction,
           const theia::CrossReconstructionConstraints& constraints,
           const theia::CrossReconstructionPoseGraphOptions& options,
           Bool apply_to_variable_reconstruction) {
          return theia::AlignReconstructionsWithPoseGraphWrapper(
              fixed_reconstruction,
              variable_reconstruction,
              constraints,
              options,
              apply_to_variable_reconstruction);
        },
        nb::arg("fixed_reconstruction"),
        nb::arg("variable_reconstruction"),
        nb::arg("constraints"),
        nb::arg("options") = theia::CrossReconstructionPoseGraphOptions(),
        nb::arg("apply_to_variable_reconstruction") = true,
        "Align variable_reconstruction to fixed via Sim(3) pose graph; "
        "returns (ok, CrossReconstructionPoseGraphSummary).", ReleaseGil());

  m.def("GetSim3LieFromView", &theia::GetSim3LieFromViewWrapper, nb::arg("view"),
        "Sim(3) camera pose as 7-vector lie algebra log (Sophus convention).");
  m.def("RelativeSim3BetweenViews", &theia::RelativeSim3BetweenViewsWrapper,
        nb::arg("view_i"), nb::arg("view_j"),
        "Relative Sim(3) S_i^{-1} S_j as 7-vector lie log.");

  nb::class_<theia::SimilarityTransformation>(m, "SimilarityTransformation")
      .def(nb::init<>())
      .def_rw("rotation", &theia::SimilarityTransformation::rotation)
      .def_rw("translation",
                     &theia::SimilarityTransformation::translation)
      .def_rw("scale", &theia::SimilarityTransformation::scale);

  nb::class_<theia::RigidTransformation>(m, "RigidTransformation")
      .def(nb::init<>())
      .def_rw("rotation", &theia::RigidTransformation::rotation)
      .def_rw("translation", &theia::RigidTransformation::translation);

  // GPS converter
  nb::class_<theia::GPSConverter>(m, "GPSConverter")
      .def(nb::init<>())
      .def_static("ECEFToLLA",
                  theia::GPSConverter::ECEFToLLA,
                  nb::arg("ecef"))
      .def_static("LLAToECEF",
                  theia::GPSConverter::LLAToECEF,
                  nb::arg("lla"));
}

}  // namespace sfm
}  // namespace pytheia
