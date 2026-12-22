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

#include "theia/sfm/reconstruction_estimator_options.h"

namespace pytheia {
namespace sfm {

void BindReconstructionEstimatorOptions(py::module& m) {
  // Both rotation and position types export NONLINEAR, and both estimator and
  // rotation types export HYBRID: the last registration wins at module scope,
  // so the order of these enums matters.
  py::enum_<theia::ReconstructionEstimatorType>(m,
                                                "ReconstructionEstimatorType")
      .value("GLOBAL", theia::ReconstructionEstimatorType::GLOBAL)
      .value("INCREMENTAL", theia::ReconstructionEstimatorType::INCREMENTAL)
      .value("HYBRID", theia::ReconstructionEstimatorType::HYBRID)
      .value("INIT_FREE", theia::ReconstructionEstimatorType::INIT_FREE)
      .export_values();

  py::enum_<theia::GlobalPositionEstimatorType>(m,
                                                "GlobalPositionEstimatorType")
      .value("NONLINEAR", theia::GlobalPositionEstimatorType::NONLINEAR)
      .value("LINEAR_TRIPLET",
             theia::GlobalPositionEstimatorType::LINEAR_TRIPLET)
      .value("LEAST_UNSQUARED_DEVIATION",
             theia::GlobalPositionEstimatorType::LEAST_UNSQUARED_DEVIATION)
      .value("LIGT", theia::GlobalPositionEstimatorType::LIGT)
      .value("GLOMAP", theia::GlobalPositionEstimatorType::GLOMAP)
      .value("ART", theia::GlobalPositionEstimatorType::ART)
      .export_values();

  py::enum_<theia::GlobalRotationEstimatorType>(m,
                                                "GlobalRotationEstimatorType")
      .value("ROBUST_L1L2", theia::GlobalRotationEstimatorType::ROBUST_L1L2)
      .value("NONLINEAR", theia::GlobalRotationEstimatorType::NONLINEAR)
      .value("LINEAR", theia::GlobalRotationEstimatorType::LINEAR)
      .value("LAGRANGE_DUAL", theia::GlobalRotationEstimatorType::LAGRANGE_DUAL)
      .value("HYBRID", theia::GlobalRotationEstimatorType::HYBRID)
      .export_values();

  // ReconstructionEstimatorOptions
  py::class_<theia::ReconstructionEstimatorOptions>(
      m, "ReconstructionEstimatorOptions")
      .def(py::init<>())

      .def_readwrite(
          "reconstruction_estimator_type",
          &theia::ReconstructionEstimatorOptions::reconstruction_estimator_type)
      .def_readwrite("global_position_estimator_type",
                     &theia::ReconstructionEstimatorOptions::
                         global_position_estimator_type)
      .def_readwrite("global_rotation_estimator_type",
                     &theia::ReconstructionEstimatorOptions::
                         global_rotation_estimator_type)
      .def_readwrite("num_threads",
                     &theia::ReconstructionEstimatorOptions::num_threads)
      .def_readwrite("max_reprojection_error_in_pixels",
                     &theia::ReconstructionEstimatorOptions::
                         max_reprojection_error_in_pixels)
      .def_readwrite(
          "min_num_two_view_inliers",
          &theia::ReconstructionEstimatorOptions::min_num_two_view_inliers)
      .def_readwrite("ransac_confidence",
                     &theia::ReconstructionEstimatorOptions::ransac_confidence)
      .def_readwrite(
          "ransac_min_iterations",
          &theia::ReconstructionEstimatorOptions::ransac_min_iterations)
      .def_readwrite(
          "ransac_max_iterations",
          &theia::ReconstructionEstimatorOptions::ransac_max_iterations)
      .def_readwrite("ransac_use_mle",
                     &theia::ReconstructionEstimatorOptions::ransac_use_mle)
      .def_readwrite("ransac_use_lo",
                     &theia::ReconstructionEstimatorOptions::ransac_use_lo)
      .def_readwrite("ransac_lo_start_iterations",
                        &theia::ReconstructionEstimatorOptions::ransac_lo_start_iterations)
      .def_readwrite("rotation_filtering_max_difference_degrees",
                     &theia::ReconstructionEstimatorOptions::
                         rotation_filtering_max_difference_degrees)
      .def_readwrite("refine_relative_translations_after_rotation_estimation",
                     &theia::ReconstructionEstimatorOptions::
                         refine_relative_translations_after_rotation_estimation)
      .def_readwrite("extract_maximal_rigid_subgraph",
                     &theia::ReconstructionEstimatorOptions::
                         extract_maximal_rigid_subgraph)
      .def_readwrite("filter_relative_translations_with_1dsfm",
                     &theia::ReconstructionEstimatorOptions::
                         filter_relative_translations_with_1dsfm)
      .def_readwrite("translation_filtering_num_iterations",
                     &theia::ReconstructionEstimatorOptions::
                         translation_filtering_num_iterations)
      .def_readwrite("view_graph_min_relative_inliers",
                     &theia::ReconstructionEstimatorOptions::
                         view_graph_min_relative_inliers)
      .def_readwrite("view_graph_max_cycle_rotation_error_degrees",
                     &theia::ReconstructionEstimatorOptions::
                         view_graph_max_cycle_rotation_error_degrees)
      .def_readwrite("translation_filtering_projection_tolerance",
                     &theia::ReconstructionEstimatorOptions::
                         translation_filtering_projection_tolerance)
      .def_readwrite("rotation_estimation_robust_loss_scale",
                     &theia::ReconstructionEstimatorOptions::
                         rotation_estimation_robust_loss_scale)
      .def_readwrite("nonlinear_position_estimator_options",
                     &theia::ReconstructionEstimatorOptions::
                         nonlinear_position_estimator_options)
      .def_readwrite("linear_triplet_position_estimator_options",
                     &theia::ReconstructionEstimatorOptions::
                         linear_triplet_position_estimator_options)
      .def_readwrite("ligt_position_estimator_options",
                     &theia::ReconstructionEstimatorOptions::
                         ligt_position_estimator_options)
      .def_readwrite("art_position_estimator_options",
                     &theia::ReconstructionEstimatorOptions::
                         art_position_estimator_options)
      .def_readwrite("refine_rotations_with_rotation_only_error",
                     &theia::ReconstructionEstimatorOptions::
                         refine_rotations_with_rotation_only_error)
      .def_readwrite("rotation_only_refiner_options",
                     &theia::ReconstructionEstimatorOptions::
                         rotation_only_refiner_options)
      .def_readwrite("glomap_position_estimator_options",
                     &theia::ReconstructionEstimatorOptions::
                         glomap_position_estimator_options)
      .def_readwrite("least_unsquared_deviation_position_estimator_options",
                     &theia::ReconstructionEstimatorOptions::
                         least_unsquared_deviation_position_estimator_options)
      .def_readwrite(
          "refine_camera_positions_and_points_after_position_estimation",
          &theia::ReconstructionEstimatorOptions::
              refine_camera_positions_and_points_after_position_estimation)
      .def_readwrite("multiple_view_localization_ratio",
                     &theia::ReconstructionEstimatorOptions::
                         multiple_view_localization_ratio)
      .def_readwrite("absolute_pose_reprojection_error_threshold",
                     &theia::ReconstructionEstimatorOptions::
                         absolute_pose_reprojection_error_threshold)
      .def_readwrite(
          "min_num_absolute_pose_inliers",
          &theia::ReconstructionEstimatorOptions::min_num_absolute_pose_inliers)
      .def_readwrite("full_bundle_adjustment_growth_percent",
                     &theia::ReconstructionEstimatorOptions::
                         full_bundle_adjustment_growth_percent)
      .def_readwrite("partial_bundle_adjustment_num_views",
                     &theia::ReconstructionEstimatorOptions::
                         partial_bundle_adjustment_num_views)
      .def_readwrite("relative_position_estimation_max_sampson_error_pixels",
                     &theia::ReconstructionEstimatorOptions::
                         relative_position_estimation_max_sampson_error_pixels)
      .def_readwrite("min_triangulation_angle_degrees",
                     &theia::ReconstructionEstimatorOptions::
                         min_triangulation_angle_degrees)
      .def_readwrite(
          "triangulation_max_reprojection_error_in_pixels",
          &theia::ReconstructionEstimatorOptions::
              triangulation_max_reprojection_error_in_pixels)
      .def_readwrite(
          "bundle_adjust_tracks",
          &theia::ReconstructionEstimatorOptions::bundle_adjust_tracks)
      .def_readwrite(
          "triangulation_method",
          &theia::ReconstructionEstimatorOptions::triangulation_method)
      .def_readwrite("num_retriangulation_iterations",
                     &theia::ReconstructionEstimatorOptions::
                         num_retriangulation_iterations)
      .def_readwrite("bundle_adjustment_loss_function_type",
                     &theia::ReconstructionEstimatorOptions::
                         bundle_adjustment_loss_function_type)
      .def_readwrite("bundle_adjustment_robust_loss_width",
                     &theia::ReconstructionEstimatorOptions::
                         bundle_adjustment_robust_loss_width)
      .def_readwrite("min_cameras_for_iterative_solver",
                     &theia::ReconstructionEstimatorOptions::
                         min_cameras_for_iterative_solver)
      .def_readwrite("intrinsics_to_optimize",
          &theia::ReconstructionEstimatorOptions::intrinsics_to_optimize)
      .def_readwrite("subsample_tracks_for_bundle_adjustment",
                     &theia::ReconstructionEstimatorOptions::
                         subsample_tracks_for_bundle_adjustment)
      .def_readwrite("track_subset_selection_long_track_length_threshold",
                     &theia::ReconstructionEstimatorOptions::
                         track_subset_selection_long_track_length_threshold)
      .def_readwrite("track_selection_image_grid_cell_size_pixels",
                     &theia::ReconstructionEstimatorOptions::
                         track_selection_image_grid_cell_size_pixels)
      .def_readwrite("min_num_optimized_tracks_per_view",
                     &theia::ReconstructionEstimatorOptions::
                         min_num_optimized_tracks_per_view)
      .def_readwrite("track_parametrization_type",
          &theia::ReconstructionEstimatorOptions::track_parametrization_type)
      .def_readwrite("localization_pnp_type",
                     &theia::ReconstructionEstimatorOptions::localization_pnp_type)
      .def_readwrite("dense_linear_algebra_library_type",
                     &theia::ReconstructionEstimatorOptions::dense_linear_algebra_library_type)
      .def_readwrite("sparse_linear_algebra_library_type",
                     &theia::ReconstructionEstimatorOptions::sparse_linear_algebra_library_type)
      .def_readwrite("linear_solver_type",
                     &theia::ReconstructionEstimatorOptions::linear_solver_type)
      .def_readwrite("preconditioner_type",
                     &theia::ReconstructionEstimatorOptions::preconditioner_type)
      .def_readwrite("visibility_clustering_type",
                     &theia::ReconstructionEstimatorOptions::visibility_clustering_type)
      .def_readwrite("use_inner_iterations",
                     &theia::ReconstructionEstimatorOptions::use_inner_iterations)
      .def_readwrite("max_num_iterations",
                     &theia::ReconstructionEstimatorOptions::max_num_iterations)
      .def_readwrite("optimize_for_forward_facing_trajectory",
                     &theia::ReconstructionEstimatorOptions::optimize_for_forward_facing_trajectory)
      .def_readwrite("bundle_adjustment_backend",
                     &theia::ReconstructionEstimatorOptions::bundle_adjustment_backend)
      .def_readwrite("fast_ba_max_avg_bandwidth",
                     &theia::ReconstructionEstimatorOptions::fast_ba_max_avg_bandwidth)
      .def_readwrite("use_mixed_precision_solves",
                     &theia::ReconstructionEstimatorOptions::use_mixed_precision_solves)
      .def_readwrite("init_free_options",
                     &theia::ReconstructionEstimatorOptions::init_free_options);
}

}  // namespace sfm
}  // namespace pytheia
