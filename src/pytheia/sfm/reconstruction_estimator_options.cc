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

void BindReconstructionEstimatorOptions(nb::module_& m) {
  // Both rotation and position types export NONLINEAR, and both estimator and
  // rotation types export HYBRID: the last registration wins at module scope,
  // so the order of these enums matters.
  MakeEnum<theia::ReconstructionEstimatorType>(m,
                                                "ReconstructionEstimatorType")
      .value("GLOBAL", theia::ReconstructionEstimatorType::GLOBAL)
      .value("INCREMENTAL", theia::ReconstructionEstimatorType::INCREMENTAL)
      .value("HYBRID", theia::ReconstructionEstimatorType::HYBRID)
      .value("INIT_FREE", theia::ReconstructionEstimatorType::INIT_FREE)
      .export_values();

  MakeEnum<theia::GlobalPositionEstimatorType>(m,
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

  MakeEnum<theia::GlobalRotationEstimatorType>(m,
                                                "GlobalRotationEstimatorType")
      .value("ROBUST_L1L2", theia::GlobalRotationEstimatorType::ROBUST_L1L2)
      .value("NONLINEAR", theia::GlobalRotationEstimatorType::NONLINEAR)
      .value("LINEAR", theia::GlobalRotationEstimatorType::LINEAR)
      .value("LAGRANGE_DUAL", theia::GlobalRotationEstimatorType::LAGRANGE_DUAL)
      .value("HYBRID", theia::GlobalRotationEstimatorType::HYBRID)
      .export_values();

  // ReconstructionEstimatorOptions
  nb::class_<theia::ReconstructionEstimatorOptions>(
      m, "ReconstructionEstimatorOptions")
      .def(nb::init<>())

      .def_rw(
          "reconstruction_estimator_type",
          &theia::ReconstructionEstimatorOptions::reconstruction_estimator_type)
      .def_rw("global_position_estimator_type",
                     &theia::ReconstructionEstimatorOptions::
                         global_position_estimator_type)
      .def_rw("global_rotation_estimator_type",
                     &theia::ReconstructionEstimatorOptions::
                         global_rotation_estimator_type)
      .def_rw("num_threads",
                     &theia::ReconstructionEstimatorOptions::num_threads)
      .def_rw("max_reprojection_error_in_pixels",
                     &theia::ReconstructionEstimatorOptions::
                         max_reprojection_error_in_pixels)
      .def_rw(
          "min_num_two_view_inliers",
          &theia::ReconstructionEstimatorOptions::min_num_two_view_inliers)
      .def_rw("ransac_confidence",
                     &theia::ReconstructionEstimatorOptions::ransac_confidence)
      .def_rw(
          "ransac_min_iterations",
          &theia::ReconstructionEstimatorOptions::ransac_min_iterations)
      .def_rw(
          "ransac_max_iterations",
          &theia::ReconstructionEstimatorOptions::ransac_max_iterations)
      .def_prop_rw("ransac_use_mle",
                   BoolGetter(&theia::ReconstructionEstimatorOptions::ransac_use_mle),
                   BoolSetter(&theia::ReconstructionEstimatorOptions::ransac_use_mle))
      .def_prop_rw("ransac_use_lo",
                   BoolGetter(&theia::ReconstructionEstimatorOptions::ransac_use_lo),
                   BoolSetter(&theia::ReconstructionEstimatorOptions::ransac_use_lo))
      .def_rw("ransac_lo_start_iterations",
                        &theia::ReconstructionEstimatorOptions::ransac_lo_start_iterations)
      .def_rw("rotation_filtering_max_difference_degrees",
                     &theia::ReconstructionEstimatorOptions::
                         rotation_filtering_max_difference_degrees)
      .def_prop_rw("refine_relative_translations_after_rotation_estimation",
                   BoolGetter(&theia::ReconstructionEstimatorOptions::
                                  refine_relative_translations_after_rotation_estimation),
                   BoolSetter(&theia::ReconstructionEstimatorOptions::
                                  refine_relative_translations_after_rotation_estimation))
      .def_rw("min_loose_view_fraction_for_tracks",
              &theia::ReconstructionEstimatorOptions::
                  min_loose_view_fraction_for_tracks)
      .def_prop_rw(
          "use_tracks_for_non_rigid_view_graph",
          BoolGetter(&theia::ReconstructionEstimatorOptions::
                         use_tracks_for_non_rigid_view_graph),
          BoolSetter(&theia::ReconstructionEstimatorOptions::
                         use_tracks_for_non_rigid_view_graph))
      .def_prop_rw(
          "localize_views_with_few_correspondences",
          BoolGetter(&theia::ReconstructionEstimatorOptions::
                         localize_views_with_few_correspondences),
          BoolSetter(&theia::ReconstructionEstimatorOptions::
                         localize_views_with_few_correspondences))
      .def_prop_rw("extract_maximal_rigid_subgraph",
                   BoolGetter(&theia::ReconstructionEstimatorOptions::
                                  extract_maximal_rigid_subgraph),
                   BoolSetter(&theia::ReconstructionEstimatorOptions::
                                  extract_maximal_rigid_subgraph))
      .def_prop_rw("filter_relative_translations_with_1dsfm",
                   BoolGetter(&theia::ReconstructionEstimatorOptions::
                                  filter_relative_translations_with_1dsfm),
                   BoolSetter(&theia::ReconstructionEstimatorOptions::
                                  filter_relative_translations_with_1dsfm))
      .def_rw("translation_filtering_num_iterations",
                     &theia::ReconstructionEstimatorOptions::
                         translation_filtering_num_iterations)
      .def_rw("view_graph_min_relative_inliers",
                     &theia::ReconstructionEstimatorOptions::
                         view_graph_min_relative_inliers)
      .def_rw("view_graph_max_cycle_rotation_error_degrees",
                     &theia::ReconstructionEstimatorOptions::
                         view_graph_max_cycle_rotation_error_degrees)
      .def_rw("translation_filtering_projection_tolerance",
                     &theia::ReconstructionEstimatorOptions::
                         translation_filtering_projection_tolerance)
      .def_rw("rotation_estimation_robust_loss_scale",
                     &theia::ReconstructionEstimatorOptions::
                         rotation_estimation_robust_loss_scale)
      .def_rw("nonlinear_position_estimator_options",
                     &theia::ReconstructionEstimatorOptions::
                         nonlinear_position_estimator_options)
      .def_rw("linear_triplet_position_estimator_options",
                     &theia::ReconstructionEstimatorOptions::
                         linear_triplet_position_estimator_options)
      .def_rw("ligt_position_estimator_options",
                     &theia::ReconstructionEstimatorOptions::
                         ligt_position_estimator_options)
      .def_rw("art_position_estimator_options",
                     &theia::ReconstructionEstimatorOptions::
                         art_position_estimator_options)
      .def_prop_rw("refine_rotations_with_rotation_only_error",
                   BoolGetter(&theia::ReconstructionEstimatorOptions::
                                  refine_rotations_with_rotation_only_error),
                   BoolSetter(&theia::ReconstructionEstimatorOptions::
                                  refine_rotations_with_rotation_only_error))
      .def_rw("rotation_only_refiner_options",
                     &theia::ReconstructionEstimatorOptions::
                         rotation_only_refiner_options)
      .def_rw("glomap_position_estimator_options",
                     &theia::ReconstructionEstimatorOptions::
                         glomap_position_estimator_options)
      .def_rw("least_unsquared_deviation_position_estimator_options",
                     &theia::ReconstructionEstimatorOptions::
                         least_unsquared_deviation_position_estimator_options)
      .def_prop_rw("refine_camera_positions_and_points_after_position_estimation",
                   BoolGetter(&theia::ReconstructionEstimatorOptions::
                                  refine_camera_positions_and_points_after_position_estimation),
                   BoolSetter(&theia::ReconstructionEstimatorOptions::
                                  refine_camera_positions_and_points_after_position_estimation))
      .def_rw("multiple_view_localization_ratio",
                     &theia::ReconstructionEstimatorOptions::
                         multiple_view_localization_ratio)
      .def_rw("absolute_pose_reprojection_error_threshold",
                     &theia::ReconstructionEstimatorOptions::
                         absolute_pose_reprojection_error_threshold)
      .def_rw("min_initial_pair_triangulation_angle_degrees",
              &theia::ReconstructionEstimatorOptions::
                  min_initial_pair_triangulation_angle_degrees)
      .def_rw(
          "min_num_absolute_pose_inliers",
          &theia::ReconstructionEstimatorOptions::min_num_absolute_pose_inliers)
      .def_rw("full_bundle_adjustment_growth_percent",
                     &theia::ReconstructionEstimatorOptions::
                         full_bundle_adjustment_growth_percent)
      .def_rw("partial_bundle_adjustment_num_views",
                     &theia::ReconstructionEstimatorOptions::
                         partial_bundle_adjustment_num_views)
      .def_rw("intermediate_bundle_adjustment_function_tolerance",
              &theia::ReconstructionEstimatorOptions::
                  intermediate_bundle_adjustment_function_tolerance)
      .def_rw("intermediate_bundle_adjustment_max_num_iterations",
              &theia::ReconstructionEstimatorOptions::
                  intermediate_bundle_adjustment_max_num_iterations)
      .def_rw("relative_position_estimation_max_sampson_error_pixels",
                     &theia::ReconstructionEstimatorOptions::
                         relative_position_estimation_max_sampson_error_pixels)
      .def_rw("min_triangulation_angle_degrees",
                     &theia::ReconstructionEstimatorOptions::
                         min_triangulation_angle_degrees)
      .def_rw(
          "triangulation_max_reprojection_error_in_pixels",
          &theia::ReconstructionEstimatorOptions::
              triangulation_max_reprojection_error_in_pixels)
      .def_prop_rw("bundle_adjust_tracks",
                   BoolGetter(&theia::ReconstructionEstimatorOptions::bundle_adjust_tracks),
                   BoolSetter(&theia::ReconstructionEstimatorOptions::bundle_adjust_tracks))
      .def_rw(
          "triangulation_method",
          &theia::ReconstructionEstimatorOptions::triangulation_method)
      .def_rw("num_retriangulation_iterations",
                     &theia::ReconstructionEstimatorOptions::
                         num_retriangulation_iterations)
      .def_rw("bundle_adjustment_loss_function_type",
                     &theia::ReconstructionEstimatorOptions::
                         bundle_adjustment_loss_function_type)
      .def_rw("bundle_adjustment_robust_loss_width",
                     &theia::ReconstructionEstimatorOptions::
                         bundle_adjustment_robust_loss_width)
      .def_rw("min_cameras_for_iterative_solver",
                     &theia::ReconstructionEstimatorOptions::
                         min_cameras_for_iterative_solver)
      .def_rw("intrinsics_to_optimize",
          &theia::ReconstructionEstimatorOptions::intrinsics_to_optimize)
      .def_prop_rw("subsample_tracks_for_bundle_adjustment",
                   BoolGetter(&theia::ReconstructionEstimatorOptions::
                                  subsample_tracks_for_bundle_adjustment),
                   BoolSetter(&theia::ReconstructionEstimatorOptions::
                                  subsample_tracks_for_bundle_adjustment))
      .def_rw("track_subset_selection_long_track_length_threshold",
                     &theia::ReconstructionEstimatorOptions::
                         track_subset_selection_long_track_length_threshold)
      .def_rw("track_selection_image_grid_cell_size_pixels",
                     &theia::ReconstructionEstimatorOptions::
                         track_selection_image_grid_cell_size_pixels)
      .def_rw("min_num_optimized_tracks_per_view",
                     &theia::ReconstructionEstimatorOptions::
                         min_num_optimized_tracks_per_view)
      .def_rw("track_parametrization_type",
          &theia::ReconstructionEstimatorOptions::track_parametrization_type)
      .def_rw("localization_pnp_type",
                     &theia::ReconstructionEstimatorOptions::localization_pnp_type)
      .def_rw("dense_linear_algebra_library_type",
                     &theia::ReconstructionEstimatorOptions::dense_linear_algebra_library_type)
      .def_rw("sparse_linear_algebra_library_type",
                     &theia::ReconstructionEstimatorOptions::sparse_linear_algebra_library_type)
      .def_rw("linear_solver_type",
                     &theia::ReconstructionEstimatorOptions::linear_solver_type)
      .def_rw("preconditioner_type",
                     &theia::ReconstructionEstimatorOptions::preconditioner_type)
      .def_rw("visibility_clustering_type",
                     &theia::ReconstructionEstimatorOptions::visibility_clustering_type)
      .def_rw("use_inner_iterations",
                     &theia::ReconstructionEstimatorOptions::use_inner_iterations)
      .def_rw("max_num_iterations",
                     &theia::ReconstructionEstimatorOptions::max_num_iterations)
      .def_prop_rw("optimize_for_forward_facing_trajectory",
                   BoolGetter(&theia::ReconstructionEstimatorOptions::optimize_for_forward_facing_trajectory),
                   BoolSetter(&theia::ReconstructionEstimatorOptions::optimize_for_forward_facing_trajectory))
      .def_rw("bundle_adjustment_backend",
                     &theia::ReconstructionEstimatorOptions::bundle_adjustment_backend)
      .def_rw("fast_ba_max_avg_bandwidth",
                     &theia::ReconstructionEstimatorOptions::fast_ba_max_avg_bandwidth)
      .def_prop_rw("use_mixed_precision_solves",
                   BoolGetter(&theia::ReconstructionEstimatorOptions::use_mixed_precision_solves),
                   BoolSetter(&theia::ReconstructionEstimatorOptions::use_mixed_precision_solves))
      .def_rw("init_free_options",
                     &theia::ReconstructionEstimatorOptions::init_free_options);
}

}  // namespace sfm
}  // namespace pytheia
