// Copyright (C) 2026, Steffen Urban
// All rights reserved.

#include "pytheia/sfm/sfm.h"

#include "theia/sfm/init_free/dose_refinement.h"
#include "theia/sfm/init_free/init_free_options.h"
#include "theia/sfm/init_free/metric_upgrade.h"
#include "theia/sfm/init_free/ose_formulation.h"
#include "theia/sfm/init_free/projective_refinement.h"
#include "theia/sfm/init_free/reduced_camera_solver.h"
#include "theia/sfm/init_free/rotation_weighting.h"
#include "theia/sfm/init_free/varpro_solver.h"

namespace pytheia {
namespace sfm {

void BindInitFreeOptions(nb::module_& m) {
  // The enums are not exported to module scope: names like LINEAR, NONE and
  // NORMAL already exist there for other enums.
  MakeEnum<theia::OseFormulationType>(m, "OseFormulationType")
      .value("POSE", theia::OseFormulationType::POSE)
      .value("ROSE", theia::OseFormulationType::ROSE)
      .value("RPOSE", theia::OseFormulationType::RPOSE)
      .value("EXPOSE", theia::OseFormulationType::EXPOSE)
      .value("POSE_ROT", theia::OseFormulationType::POSE_ROT)
      .value("DOSE", theia::OseFormulationType::DOSE);

  MakeEnum<theia::OseObservationNormalization>(m,
                                                "OseObservationNormalization")
      .value("CALIBRATED_RAYS",
             theia::OseObservationNormalization::CALIBRATED_RAYS)
      .value("PIXEL_ISOTROPIC",
             theia::OseObservationNormalization::PIXEL_ISOTROPIC);

  MakeEnum<theia::InitFreeCameraInitType>(m, "InitFreeCameraInitType")
      .value("NORMAL", theia::InitFreeCameraInitType::NORMAL)
      .value("UNIFORM", theia::InitFreeCameraInitType::UNIFORM)
      .value("UNIT_CIRCLE", theia::InitFreeCameraInitType::UNIT_CIRCLE)
      .value("EUCLIDEAN_RANDOM",
             theia::InitFreeCameraInitType::EUCLIDEAN_RANDOM);

  MakeEnum<theia::ReducedCameraSolverType>(m, "ReducedCameraSolverType")
      .value("DENSE_CHOLESKY", theia::ReducedCameraSolverType::DENSE_CHOLESKY)
      .value("CUDA_DENSE_CHOLESKY",
             theia::ReducedCameraSolverType::CUDA_DENSE_CHOLESKY)
      .value("SPARSE_CHOLESKY", theia::ReducedCameraSolverType::SPARSE_CHOLESKY)
      .value("POWER_SERIES", theia::ReducedCameraSolverType::POWER_SERIES)
      .value("CUDA_POWER_SERIES",
             theia::ReducedCameraSolverType::CUDA_POWER_SERIES);

  MakeEnum<theia::RotationWeightingType>(m, "RotationWeightingType")
      .value("SCALAR", theia::RotationWeightingType::SCALAR)
      .value("TWO_VIEW_INFORMATION",
             theia::RotationWeightingType::TWO_VIEW_INFORMATION);

  MakeEnum<theia::InitFreeRestartSelection>(m, "InitFreeRestartSelection")
      .value("OSE_COST", theia::InitFreeRestartSelection::OSE_COST)
      .value("REPROJECTION_ERROR",
             theia::InitFreeRestartSelection::REPROJECTION_ERROR);

  MakeEnum<theia::VarProRobustLossType>(m, "VarProRobustLossType")
      .value("NONE", theia::VarProRobustLossType::NONE)
      .value("CAUCHY", theia::VarProRobustLossType::CAUCHY);

  MakeEnum<theia::MetricUpgradeType>(m, "MetricUpgradeType")
      .value("NONE", theia::MetricUpgradeType::NONE)
      .value("LINEAR", theia::MetricUpgradeType::LINEAR)
      .value("LINEAR_AND_NONLINEAR",
             theia::MetricUpgradeType::LINEAR_AND_NONLINEAR);

  using VO = theia::VarProOptions;
  nb::class_<VO>(m, "VarProOptions")
      .def(nb::init<>())
      .def_rw("max_num_iterations", &VO::max_num_iterations)
      .def_rw("function_tolerance", &VO::function_tolerance)
      .def_rw("parameter_tolerance", &VO::parameter_tolerance)
      .def_rw("initial_lambda", &VO::initial_lambda)
      .def_rw("min_lambda", &VO::min_lambda)
      .def_rw("max_lambda", &VO::max_lambda)
      .def_rw("lambda_decrease_factor", &VO::lambda_decrease_factor)
      .def_rw("lambda_increase_factor", &VO::lambda_increase_factor)
      .def_rw("linear_solver_type", &VO::linear_solver_type)
      .def_rw("power_series_max_iterations",
                     &VO::power_series_max_iterations)
      .def_rw("power_series_tolerance", &VO::power_series_tolerance)
      .def_rw("robust_loss_type", &VO::robust_loss_type)
      .def_rw("robust_loss_scale", &VO::robust_loss_scale)
      .def_rw("num_threads", &VO::num_threads)
      .def_rw("point_ridge", &VO::point_ridge)
      .def_prop_rw("verbose",
                   BoolGetter(&VO::verbose),
                   BoolSetter(&VO::verbose));

  using PRO = theia::ProjectiveRefinementOptions;
  nb::class_<PRO>(m, "ProjectiveRefinementOptions")
      .def(nb::init<>())
      .def_rw("max_num_iterations", &PRO::max_num_iterations)
      .def_rw("function_tolerance", &PRO::function_tolerance)
      .def_rw("robust_loss_width", &PRO::robust_loss_width)
      .def_rw("loss_function_type", &PRO::loss_function_type)
      .def_rw("outlier_rejection_rounds",
                     &PRO::outlier_rejection_rounds)
      .def_rw("outlier_threshold", &PRO::outlier_threshold)
      .def_prop_rw("deterministic",
                   BoolGetter(&PRO::deterministic),
                   BoolSetter(&PRO::deterministic))
      .def_prop_rw("verbose",
                   BoolGetter(&PRO::verbose),
                   BoolSetter(&PRO::verbose));

  using DRO = theia::DoseRefinementOptions;
  nb::class_<DRO>(m, "DoseRefinementOptions")
      .def(nb::init<>())
      .def_rw("max_num_iterations", &DRO::max_num_iterations)
      .def_rw("function_tolerance", &DRO::function_tolerance)
      .def_rw("parameter_tolerance", &DRO::parameter_tolerance)
      .def_rw("image_huber_width_px", &DRO::image_huber_width_px)
      .def_rw("depth_weight", &DRO::depth_weight)
      .def_rw("depth_huber_width", &DRO::depth_huber_width)
      .def_prop_rw("optimize_depth_scales",
                   BoolGetter(&DRO::optimize_depth_scales),
                   BoolSetter(&DRO::optimize_depth_scales))
      .def_prop_rw("log_ratio_depth_residual",
                   BoolGetter(&DRO::log_ratio_depth_residual),
                   BoolSetter(&DRO::log_ratio_depth_residual))
      .def_prop_rw("reprojection_image_residual",
                   BoolGetter(&DRO::reprojection_image_residual),
                   BoolSetter(&DRO::reprojection_image_residual))
      .def_prop_rw("image_residual_uses_depth_scale",
                   BoolGetter(&DRO::image_residual_uses_depth_scale),
                   BoolSetter(&DRO::image_residual_uses_depth_scale))
      .def_rw("rotation_weight", &DRO::rotation_weight)
      .def_rw("translation_direction_weight",
                     &DRO::translation_direction_weight)
      .def_rw("cheirality_tau", &DRO::cheirality_tau)
      .def_rw("cheirality_weight", &DRO::cheirality_weight)
      .def_rw("scale_regularization_weight",
                     &DRO::scale_regularization_weight)
      .def_rw("outlier_threshold_px", &DRO::outlier_threshold_px)
      .def_prop_rw("verbose",
                   BoolGetter(&DRO::verbose),
                   BoolSetter(&DRO::verbose));

  using IO = theia::InitFreeOptions;
  nb::class_<IO>(m, "InitFreeOptions")
      .def(nb::init<>())
      .def_rw("formulation", &IO::formulation)
      .def_rw("alpha", &IO::alpha)
      .def_rw("rotation_weight", &IO::rotation_weight)
      .def_rw("rotation_weighting", &IO::rotation_weighting)
      .def_rw("rotation_normal_weight", &IO::rotation_normal_weight)
      .def_rw("min_rotation_information_points",
                     &IO::min_rotation_information_points)
      .def_rw("expose_warmup_iterations",
                     &IO::expose_warmup_iterations)
      .def_rw("dose_depth_weight", &IO::dose_depth_weight)
      .def_rw("dose_depth_huber_width", &IO::dose_depth_huber_width)
      .def_rw("dose_depth_weight_schedule",
                     &IO::dose_depth_weight_schedule)
      .def_rw("dose_iterations_per_stage",
                     &IO::dose_iterations_per_stage)
      .def_rw("dose_robust_from_stage", &IO::dose_robust_from_stage)
      .def_prop_rw("include_self_rotation_terms",
                   BoolGetter(&IO::include_self_rotation_terms),
                   BoolSetter(&IO::include_self_rotation_terms))
      .def_rw("observation_normalization",
                     &IO::observation_normalization)
      .def_rw("min_track_length", &IO::min_track_length)
      .def_rw("min_observations_per_view",
                     &IO::min_observations_per_view)
      .def_rw("camera_init", &IO::camera_init)
      .def_rw("num_random_restarts", &IO::num_random_restarts)
      .def_rw("seed", &IO::seed)
      .def_rw("varpro", &IO::varpro)
      .def_rw("projective_refinement", &IO::projective_refinement)
      .def_rw("dose_refinement", &IO::dose_refinement)
      .def_prop_rw("dose_check_before_refinement",
                   BoolGetter(&IO::dose_check_before_refinement),
                   BoolSetter(&IO::dose_check_before_refinement))
      .def_rw("restart_selection", &IO::restart_selection)
      .def_rw("min_fraction_in_front", &IO::min_fraction_in_front)
      .def_rw("max_mean_orthogonality_error",
                     &IO::max_mean_orthogonality_error)
      .def_rw("min_upgrade_conditioning",
                     &IO::min_upgrade_conditioning)
      .def_prop_rw("upgrade_unrefined_fallback",
                   BoolGetter(&IO::upgrade_unrefined_fallback),
                   BoolSetter(&IO::upgrade_unrefined_fallback))
      .def_rw("max_camera_orthogonality_error",
                     &IO::max_camera_orthogonality_error)
      .def_rw("max_fraction_dropped_cameras",
                     &IO::max_fraction_dropped_cameras)
      .def_rw("max_relative_rotation_error_deg",
                     &IO::max_relative_rotation_error_deg)
      .def_rw("max_translation_direction_error_deg",
                     &IO::max_translation_direction_error_deg)
      .def_rw("num_threads", &IO::num_threads)
      .def_rw("metric_upgrade", &IO::metric_upgrade)
      .def_prop_rw("shared_focal_length",
                   BoolGetter(&IO::shared_focal_length),
                   BoolSetter(&IO::shared_focal_length))
      .def_prop_rw("run_metric_bundle_adjustment",
                   BoolGetter(&IO::run_metric_bundle_adjustment),
                   BoolSetter(&IO::run_metric_bundle_adjustment));
}

}  // namespace sfm
}  // namespace pytheia
