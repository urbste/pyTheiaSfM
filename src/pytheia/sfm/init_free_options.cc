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

void BindInitFreeOptions(py::module& m) {
  // The enums are not exported to module scope: names like LINEAR, NONE and
  // NORMAL already exist there for other enums.
  py::enum_<theia::OseFormulationType>(m, "OseFormulationType")
      .value("POSE", theia::OseFormulationType::POSE)
      .value("ROSE", theia::OseFormulationType::ROSE)
      .value("RPOSE", theia::OseFormulationType::RPOSE)
      .value("EXPOSE", theia::OseFormulationType::EXPOSE)
      .value("POSE_ROT", theia::OseFormulationType::POSE_ROT)
      .value("DOSE", theia::OseFormulationType::DOSE);

  py::enum_<theia::OseObservationNormalization>(m,
                                                "OseObservationNormalization")
      .value("CALIBRATED_RAYS",
             theia::OseObservationNormalization::CALIBRATED_RAYS)
      .value("PIXEL_ISOTROPIC",
             theia::OseObservationNormalization::PIXEL_ISOTROPIC);

  py::enum_<theia::InitFreeCameraInitType>(m, "InitFreeCameraInitType")
      .value("NORMAL", theia::InitFreeCameraInitType::NORMAL)
      .value("UNIFORM", theia::InitFreeCameraInitType::UNIFORM)
      .value("UNIT_CIRCLE", theia::InitFreeCameraInitType::UNIT_CIRCLE)
      .value("EUCLIDEAN_RANDOM",
             theia::InitFreeCameraInitType::EUCLIDEAN_RANDOM);

  py::enum_<theia::ReducedCameraSolverType>(m, "ReducedCameraSolverType")
      .value("DENSE_CHOLESKY", theia::ReducedCameraSolverType::DENSE_CHOLESKY)
      .value("CUDA_DENSE_CHOLESKY",
             theia::ReducedCameraSolverType::CUDA_DENSE_CHOLESKY)
      .value("SPARSE_CHOLESKY", theia::ReducedCameraSolverType::SPARSE_CHOLESKY)
      .value("POWER_SERIES", theia::ReducedCameraSolverType::POWER_SERIES)
      .value("CUDA_POWER_SERIES",
             theia::ReducedCameraSolverType::CUDA_POWER_SERIES);

  py::enum_<theia::RotationWeightingType>(m, "RotationWeightingType")
      .value("SCALAR", theia::RotationWeightingType::SCALAR)
      .value("TWO_VIEW_INFORMATION",
             theia::RotationWeightingType::TWO_VIEW_INFORMATION);

  py::enum_<theia::InitFreeRestartSelection>(m, "InitFreeRestartSelection")
      .value("OSE_COST", theia::InitFreeRestartSelection::OSE_COST)
      .value("REPROJECTION_ERROR",
             theia::InitFreeRestartSelection::REPROJECTION_ERROR);

  py::enum_<theia::VarProRobustLossType>(m, "VarProRobustLossType")
      .value("NONE", theia::VarProRobustLossType::NONE)
      .value("CAUCHY", theia::VarProRobustLossType::CAUCHY);

  py::enum_<theia::MetricUpgradeType>(m, "MetricUpgradeType")
      .value("NONE", theia::MetricUpgradeType::NONE)
      .value("LINEAR", theia::MetricUpgradeType::LINEAR)
      .value("LINEAR_AND_NONLINEAR",
             theia::MetricUpgradeType::LINEAR_AND_NONLINEAR);

  using VO = theia::VarProOptions;
  py::class_<VO>(m, "VarProOptions")
      .def(py::init<>())
      .def_readwrite("max_num_iterations", &VO::max_num_iterations)
      .def_readwrite("function_tolerance", &VO::function_tolerance)
      .def_readwrite("parameter_tolerance", &VO::parameter_tolerance)
      .def_readwrite("initial_lambda", &VO::initial_lambda)
      .def_readwrite("min_lambda", &VO::min_lambda)
      .def_readwrite("max_lambda", &VO::max_lambda)
      .def_readwrite("lambda_decrease_factor", &VO::lambda_decrease_factor)
      .def_readwrite("lambda_increase_factor", &VO::lambda_increase_factor)
      .def_readwrite("linear_solver_type", &VO::linear_solver_type)
      .def_readwrite("power_series_max_iterations",
                     &VO::power_series_max_iterations)
      .def_readwrite("power_series_tolerance", &VO::power_series_tolerance)
      .def_readwrite("robust_loss_type", &VO::robust_loss_type)
      .def_readwrite("robust_loss_scale", &VO::robust_loss_scale)
      .def_readwrite("num_threads", &VO::num_threads)
      .def_readwrite("point_ridge", &VO::point_ridge)
      .def_readwrite("verbose", &VO::verbose);

  using PRO = theia::ProjectiveRefinementOptions;
  py::class_<PRO>(m, "ProjectiveRefinementOptions")
      .def(py::init<>())
      .def_readwrite("max_num_iterations", &PRO::max_num_iterations)
      .def_readwrite("function_tolerance", &PRO::function_tolerance)
      .def_readwrite("robust_loss_width", &PRO::robust_loss_width)
      .def_readwrite("loss_function_type", &PRO::loss_function_type)
      .def_readwrite("outlier_rejection_rounds",
                     &PRO::outlier_rejection_rounds)
      .def_readwrite("outlier_threshold", &PRO::outlier_threshold)
      .def_readwrite("deterministic", &PRO::deterministic)
      .def_readwrite("verbose", &PRO::verbose);

  using DRO = theia::DoseRefinementOptions;
  py::class_<DRO>(m, "DoseRefinementOptions")
      .def(py::init<>())
      .def_readwrite("max_num_iterations", &DRO::max_num_iterations)
      .def_readwrite("function_tolerance", &DRO::function_tolerance)
      .def_readwrite("parameter_tolerance", &DRO::parameter_tolerance)
      .def_readwrite("image_huber_width_px", &DRO::image_huber_width_px)
      .def_readwrite("depth_weight", &DRO::depth_weight)
      .def_readwrite("depth_huber_width", &DRO::depth_huber_width)
      .def_readwrite("optimize_depth_scales", &DRO::optimize_depth_scales)
      .def_readwrite("log_ratio_depth_residual", &DRO::log_ratio_depth_residual)
      .def_readwrite("reprojection_image_residual", &DRO::reprojection_image_residual)
      .def_readwrite("image_residual_uses_depth_scale",
                     &DRO::image_residual_uses_depth_scale)
      .def_readwrite("rotation_weight", &DRO::rotation_weight)
      .def_readwrite("translation_direction_weight",
                     &DRO::translation_direction_weight)
      .def_readwrite("cheirality_tau", &DRO::cheirality_tau)
      .def_readwrite("cheirality_weight", &DRO::cheirality_weight)
      .def_readwrite("scale_regularization_weight",
                     &DRO::scale_regularization_weight)
      .def_readwrite("outlier_threshold_px", &DRO::outlier_threshold_px)
      .def_readwrite("verbose", &DRO::verbose);

  using IO = theia::InitFreeOptions;
  py::class_<IO>(m, "InitFreeOptions")
      .def(py::init<>())
      .def_readwrite("formulation", &IO::formulation)
      .def_readwrite("alpha", &IO::alpha)
      .def_readwrite("rotation_weight", &IO::rotation_weight)
      .def_readwrite("rotation_weighting", &IO::rotation_weighting)
      .def_readwrite("rotation_normal_weight", &IO::rotation_normal_weight)
      .def_readwrite("min_rotation_information_points",
                     &IO::min_rotation_information_points)
      .def_readwrite("expose_warmup_iterations",
                     &IO::expose_warmup_iterations)
      .def_readwrite("dose_depth_weight", &IO::dose_depth_weight)
      .def_readwrite("dose_depth_huber_width", &IO::dose_depth_huber_width)
      .def_readwrite("dose_depth_weight_schedule",
                     &IO::dose_depth_weight_schedule)
      .def_readwrite("dose_iterations_per_stage",
                     &IO::dose_iterations_per_stage)
      .def_readwrite("dose_robust_from_stage", &IO::dose_robust_from_stage)
      .def_readwrite("include_self_rotation_terms",
                     &IO::include_self_rotation_terms)
      .def_readwrite("observation_normalization",
                     &IO::observation_normalization)
      .def_readwrite("min_track_length", &IO::min_track_length)
      .def_readwrite("min_observations_per_view",
                     &IO::min_observations_per_view)
      .def_readwrite("camera_init", &IO::camera_init)
      .def_readwrite("num_random_restarts", &IO::num_random_restarts)
      .def_readwrite("seed", &IO::seed)
      .def_readwrite("varpro", &IO::varpro)
      .def_readwrite("projective_refinement", &IO::projective_refinement)
      .def_readwrite("dose_refinement", &IO::dose_refinement)
      .def_readwrite("dose_check_before_refinement",
                     &IO::dose_check_before_refinement)
      .def_readwrite("restart_selection", &IO::restart_selection)
      .def_readwrite("min_fraction_in_front", &IO::min_fraction_in_front)
      .def_readwrite("max_mean_orthogonality_error",
                     &IO::max_mean_orthogonality_error)
      .def_readwrite("min_upgrade_conditioning",
                     &IO::min_upgrade_conditioning)
      .def_readwrite("upgrade_unrefined_fallback",
                     &IO::upgrade_unrefined_fallback)
      .def_readwrite("max_camera_orthogonality_error",
                     &IO::max_camera_orthogonality_error)
      .def_readwrite("max_fraction_dropped_cameras",
                     &IO::max_fraction_dropped_cameras)
      .def_readwrite("max_relative_rotation_error_deg",
                     &IO::max_relative_rotation_error_deg)
      .def_readwrite("max_translation_direction_error_deg",
                     &IO::max_translation_direction_error_deg)
      .def_readwrite("num_threads", &IO::num_threads)
      .def_readwrite("metric_upgrade", &IO::metric_upgrade)
      .def_readwrite("shared_focal_length", &IO::shared_focal_length)
      .def_readwrite("run_metric_bundle_adjustment",
                     &IO::run_metric_bundle_adjustment);
}

}  // namespace sfm
}  // namespace pytheia
