// Copyright (C) 2026, Steffen Urban
// All rights reserved.

#include "pytheia/sfm/sfm.h"

#include <Eigen/Geometry>

#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "theia/sfm/init_free/camera_sampler.h"
#include "theia/sfm/init_free/dose_refinement.h"
#include "theia/sfm/init_free/init_free_options.h"
#include "theia/sfm/init_free/init_free_reconstruction_estimator.h"
#include "theia/sfm/init_free/metric_upgrade.h"
#include "theia/sfm/init_free/ose_formulation.h"
#include "theia/sfm/init_free/ose_problem.h"
#include "theia/sfm/init_free/projective_refinement.h"
#include "theia/sfm/init_free/reduced_camera_solver.h"
#include "theia/sfm/init_free/rotation_weighting.h"
#include "theia/sfm/init_free/varpro_solver.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/view_graph/view_graph.h"

namespace pytheia {
namespace sfm {

namespace {

std::vector<Eigen::Matrix<double, 3, 4>> ToList(
    const theia::OseCameraVector& cameras) {
  return {cameras.begin(), cameras.end()};
}

theia::OseCameraVector FromList(
    const std::vector<Eigen::Matrix<double, 3, 4>>& cameras) {
  return {cameras.begin(), cameras.end()};
}

// Accepts 3 x N Cartesian or 4 x N homogeneous points.
Eigen::Matrix4Xd ToHomogeneous(const Eigen::MatrixXd& points) {
  if (points.rows() == 4) {
    return points;
  }
  if (points.rows() == 3) {
    return points.colwise().homogeneous();
  }
  throw std::invalid_argument("points must be 3 x N or 4 x N.");
}

}  // namespace

void BindInitFree(nb::module_& m) {
  nb::class_<theia::OseRotationTerm>(m, "OseRotationTerm")
      .def(nb::init<>())
      .def_rw("camera_a", &theia::OseRotationTerm::camera_a)
      .def_rw("camera_b", &theia::OseRotationTerm::camera_b)
      .def_rw("relative_rotation",
                     &theia::OseRotationTerm::relative_rotation)
      .def_rw("weight", &theia::OseRotationTerm::weight)
      .def_rw("sqrt_weight_matrix",
                     &theia::OseRotationTerm::sqrt_weight_matrix);

  using TVW = theia::TwoViewRotationWeight;
  nb::class_<TVW>(m, "TwoViewRotationWeight")
      .def(nb::init<>())
      .def_prop_ro("sqrt_weight", ReadOnlyField(&TVW::sqrt_weight))
      .def_prop_ro("rotation_information", ReadOnlyField(&TVW::rotation_information))
      .def_prop_ro("translation", ReadOnlyField(&TVW::translation))
      .def_prop_ro("num_points", ReadOnlyField(&TVW::num_points));

  m.def(
      "ComputeTwoViewRotationWeight",
      [](const Eigen::Matrix2Xd& m_a,
         const Eigen::Matrix2Xd& m_b,
         const Eigen::Matrix3d& R_ab,
         const Eigen::Vector3d& t_ab,
         double normal_weight,
         int min_points) {
        if (m_a.cols() != m_b.cols()) {
          throw std::invalid_argument("m_a and m_b need the same size.");
        }
        std::vector<Eigen::Vector2d, Eigen::aligned_allocator<Eigen::Vector2d>>
            a, b;
        for (int k = 0; k < m_a.cols(); ++k) {
          a.push_back(m_a.col(k));
          b.push_back(m_b.col(k));
        }
        TVW weight;
        const bool ok = theia::ComputeTwoViewRotationWeight(
            a, b, R_ab, t_ab, normal_weight, min_points, &weight);
        return std::make_tuple(ok, weight);
      },
      nb::arg("m_a"),
      nb::arg("m_b"),
      nb::arg("R_ab"),
      nb::arg("t_ab"),
      nb::arg("normal_weight") = 1.0,
      nb::arg("min_points") = 10,
      "9x9 rotation weight of Olsson & Nilsson for one view pair with "
      "x_a = R_ab x_b + t_ab (2 x N normalized observations; t_ab = 0 "
      "estimates the translation direction). Returns (success, weight).");

  using OP = theia::OseProblem;
  nb::class_<OP>(m, "OseProblem")
      .def(nb::init<>())
      .def("NumCameras", &OP::NumCameras)
      .def("NumPoints", &OP::NumPoints)
      .def("NumObservations", &OP::NumObservations)
      .def_prop_ro("view_ids", ReadOnlyField(&OP::view_ids))
      .def_prop_ro("track_ids", ReadOnlyField(&OP::track_ids))
      .def_prop_ro("observation_camera", ReadOnlyField(&OP::observation_camera))
      .def_prop_ro("observation_point", ReadOnlyField(&OP::observation_point))
      .def_prop_ro("observations", ReadOnlyField(&OP::observations))
      .def_prop_ro("point_offsets", ReadOnlyField(&OP::point_offsets))
      .def_prop_ro("normalizations", ReadOnlyField(&OP::normalizations))
      .def_prop_ro("normalization", ReadOnlyField(&OP::normalization))
      .def_prop_ro("observation_depths", ReadOnlyField(&OP::observation_depths))
      .def_prop_ro("focal_lengths", ReadOnlyField(&OP::focal_lengths))
      .def_prop_ro("rotation_terms", ReadOnlyField(&OP::rotation_terms));

  m.def(
      "BuildOseProblem",
      [](const theia::Reconstruction& reconstruction,
         const theia::ViewGraph* view_graph,
         const theia::InitFreeOptions& options) {
        theia::OseProblem problem;
        std::string error;
        const bool ok = theia::BuildOseProblem(
            reconstruction, view_graph, options, &problem, &error);
        return std::make_tuple(ok, problem, error);
      },
      nb::arg("reconstruction"),
      nb::arg("view_graph").none(),
      nb::arg("options"),
      "Builds an OseProblem. view_graph may be None (not for POSE_ROT or "
      "DOSE). DOSE needs a positive depth prior on at least one observation "
      "(Feature(pixel, depth)). Returns (success, problem, error).", ReleaseGil());

  using OS = theia::OseSolution;
  nb::class_<OS>(m, "OseSolution")
      .def(nb::init<>())
      .def_prop_ro("cameras",
                             [](const OS& s) { return ToList(s.cameras); })
      .def_prop_ro("points", ReadOnlyField(&OS::points))
      .def_prop_ro("initial_cost", ReadOnlyField(&OS::initial_cost))
      .def_prop_ro("final_cost", ReadOnlyField(&OS::final_cost))
      .def_prop_ro("cost_history", ReadOnlyField(&OS::cost_history))
      .def_prop_ro("num_iterations", ReadOnlyField(&OS::num_iterations))
      .def_prop_ro("converged", ReadOnlyField(&OS::converged))
      .def_prop_ro("solve_time_seconds", ReadOnlyField(&OS::solve_time_seconds))
      .def_prop_ro("message", ReadOnlyField(&OS::message));

  m.def(
      "SampleInitialCameras",
      [](int num_cameras, theia::InitFreeCameraInitType type,
         unsigned int seed) {
        return ToList(theia::SampleInitialCameras(num_cameras, type, seed));
      },
      nb::arg("num_cameras"),
      nb::arg("type"),
      nb::arg("seed"));

  m.def(
      "SolveOse",
      [](const theia::OseProblem& problem,
         const theia::InitFreeOptions& options,
         const std::vector<Eigen::Matrix<double, 3, 4>>& initial_cameras) {
        std::string error;
        auto formulation = theia::CreateOseFormulation(options, &error);
        theia::OseSolution solution;
        if (formulation == nullptr) {
          solution.message = error;
          return std::make_tuple(false, solution);
        }
        nb::gil_scoped_release release;
        bool ok;
        if (options.formulation == theia::OseFormulationType::DOSE) {
          ok = theia::SolveDoseVarPro(problem,
                                      options,
                                      theia::ResolvedVarProOptions(options),
                                      FromList(initial_cameras),
                                      &solution);
        } else {
          ok = theia::SolveOseVarPro(problem,
                                     *formulation,
                                     theia::ResolvedVarProOptions(options),
                                     FromList(initial_cameras),
                                     &solution);
        }
        return std::make_tuple(ok, solution);
      },
      nb::arg("problem"),
      nb::arg("options"),
      nb::arg("initial_cameras"),
      "Runs VarPro from the given 3x4 cameras. For DOSE it runs the staged "
      "depth-weight continuation (dose_depth_weight_schedule, "
      "dose_iterations_per_stage) and returns the last stage. Returns "
      "(success, solution).");

  m.def(
      "EvaluateOseCost",
      [](const theia::OseProblem& problem,
         const theia::InitFreeOptions& options,
         const std::vector<Eigen::Matrix<double, 3, 4>>& cameras) {
        std::string error;
        auto formulation = theia::CreateOseFormulation(options, &error);
        if (formulation == nullptr) {
          throw std::invalid_argument(error);
        }
        Eigen::Matrix3Xd points;
        const double cost = theia::EvaluateOseCost(problem,
                                                   *formulation,
                                                   FromList(cameras),
                                                   options.varpro.point_ridge,
                                                   &points);
        return std::make_tuple(cost, points);
      },
      nb::arg("problem"),
      nb::arg("options"),
      nb::arg("cameras"),
      "Solves the points for fixed cameras. Returns (cost, points).", ReleaseGil());

  using RD = theia::InitFreeRestartDiagnostics;
  nb::class_<RD>(m, "InitFreeRestartDiagnostics")
      .def(nb::init<>())
      .def_prop_ro("seed", ReadOnlyField(&RD::seed))
      .def_prop_ro("initial_cost", ReadOnlyField(&RD::initial_cost))
      .def_prop_ro("final_cost", ReadOnlyField(&RD::final_cost))
      .def_prop_ro("num_iterations", ReadOnlyField(&RD::num_iterations))
      .def_prop_ro("converged", ReadOnlyField(&RD::converged))
      .def_prop_ro("solve_time_seconds", ReadOnlyField(&RD::solve_time_seconds))
      .def_prop_ro("message", ReadOnlyField(&RD::message))
      .def_prop_ro("ose_rms_error", ReadOnlyField(&RD::ose_rms_error))
      .def_prop_ro("refined_rms_error", ReadOnlyField(&RD::refined_rms_error))
      .def_prop_ro("refined_num_outlier_observations", ReadOnlyField(&RD::refined_num_outlier_observations))
      .def_prop_ro("refined_truncated_rms_error", ReadOnlyField(&RD::refined_truncated_rms_error))
      .def_prop_ro("refinement_iterations", ReadOnlyField(&RD::refinement_iterations))
      .def_prop_ro("refinement_time_seconds", ReadOnlyField(&RD::refinement_time_seconds))
      .def_prop_ro("upgrade_attempted", ReadOnlyField(&RD::upgrade_attempted))
      .def_prop_ro("upgrade_success", ReadOnlyField(&RD::upgrade_success))
      .def_prop_ro("upgrade_fraction_in_front", ReadOnlyField(&RD::upgrade_fraction_in_front))
      .def_prop_ro("upgrade_mean_orthogonality_error", ReadOnlyField(&RD::upgrade_mean_orthogonality_error))
      .def_prop_ro("upgrade_conditioning", ReadOnlyField(&RD::upgrade_conditioning))
      .def_prop_ro("upgrade_num_dropped_cameras", ReadOnlyField(&RD::upgrade_num_dropped_cameras))
      .def_prop_ro("upgrade_relative_rotation_error_deg", ReadOnlyField(&RD::upgrade_relative_rotation_error_deg))
      .def_prop_ro("upgrade_translation_direction_error_deg", ReadOnlyField(&RD::upgrade_translation_direction_error_deg))
      .def_prop_ro("upgrade_message", ReadOnlyField(&RD::upgrade_message))
      .def_prop_ro("unrefined_upgrade_attempted", ReadOnlyField(&RD::unrefined_upgrade_attempted))
      .def_prop_ro("unrefined_upgrade_success", ReadOnlyField(&RD::unrefined_upgrade_success))
      .def_prop_ro("unrefined_upgrade_message", ReadOnlyField(&RD::unrefined_upgrade_message))
      .def_prop_ro("pre_refinement_check_message", ReadOnlyField(&RD::pre_refinement_check_message));

  using ID = theia::InitFreeDiagnostics;
  nb::class_<ID>(m, "InitFreeDiagnostics")
      .def(nb::init<>())
      .def_prop_ro("num_cameras", ReadOnlyField(&ID::num_cameras))
      .def_prop_ro("num_points", ReadOnlyField(&ID::num_points))
      .def_prop_ro("num_observations", ReadOnlyField(&ID::num_observations))
      .def_prop_ro("num_rotation_terms", ReadOnlyField(&ID::num_rotation_terms))
      .def_prop_ro("restarts", ReadOnlyField(&ID::restarts))
      .def_prop_ro("best_restart", ReadOnlyField(&ID::best_restart))
      .def_prop_ro("metric_upgrade_success", ReadOnlyField(&ID::metric_upgrade_success))
      .def_prop_ro("used_unrefined_fallback", ReadOnlyField(&ID::used_unrefined_fallback))
      .def_prop_ro("dropped_view_ids", ReadOnlyField(&ID::dropped_view_ids))
      .def_prop_ro("dose_depth_scales", ReadOnlyField(&ID::dose_depth_scales))
      .def_prop_ro("dose_rms_reprojection_error_px", ReadOnlyField(&ID::dose_rms_reprojection_error_px))
      .def_prop_ro("dose_median_relative_depth_error", ReadOnlyField(&ID::dose_median_relative_depth_error))
      .def_prop_ro("fraction_in_front", ReadOnlyField(&ID::fraction_in_front))
      .def_prop_ro("mean_orthogonality_error", ReadOnlyField(&ID::mean_orthogonality_error))
      .def_prop_ro("linear_mean_orthogonality_error", ReadOnlyField(&ID::linear_mean_orthogonality_error))
      .def_prop_ro("focal_lengths", ReadOnlyField(&ID::focal_lengths))
      .def_prop_ro("problem_build_time", ReadOnlyField(&ID::problem_build_time))
      .def_prop_ro("ose_time", ReadOnlyField(&ID::ose_time))
      .def_prop_ro("metric_upgrade_time", ReadOnlyField(&ID::metric_upgrade_time))
      .def_prop_ro("bundle_adjustment_time", ReadOnlyField(&ID::bundle_adjustment_time));

  nb::class_<theia::ProjectiveReconstruction>(m, "ProjectiveReconstruction")
      .def(nb::init<>())
      .def_prop_ro("cameras",
                             [](const theia::ProjectiveReconstruction& r) {
                               return ToList(r.cameras);
                             })
      .def_prop_ro("points", ReadOnlyField(&theia::ProjectiveReconstruction::points));

  m.def(
      "RunProjectiveStages",
      [](const theia::OseProblem& problem,
         const theia::InitFreeOptions& options) {
        theia::ProjectiveReconstruction best;
        theia::InitFreeDiagnostics diagnostics;
        std::string error;
        bool ok;
        {
          nb::gil_scoped_release release;
          ok = theia::RunProjectiveStages(
              problem, options, &best, &diagnostics, &error);
        }
        return std::make_tuple(ok, best, diagnostics, error);
      },
      nb::arg("problem"),
      nb::arg("options"),
      "Runs options.num_random_restarts random starts of the OSE stage and "
      "(if enabled) projective refinement. Returns (success, best, "
      "diagnostics, error); best.points are homogeneous (4 x N).");

  using PRR = theia::ProjectiveRefinementResult;
  nb::class_<PRR>(m, "ProjectiveRefinementResult")
      .def(nb::init<>())
      .def_prop_ro("cameras",
                             [](const PRR& r) { return ToList(r.cameras); })
      .def_prop_ro("points", ReadOnlyField(&PRR::points))
      .def_prop_ro("initial_rms_error", ReadOnlyField(&PRR::initial_rms_error))
      .def_prop_ro("final_rms_error", ReadOnlyField(&PRR::final_rms_error))
      .def_prop_ro("observation_inlier", ReadOnlyField(&PRR::observation_inlier))
      .def_prop_ro("num_outlier_observations", ReadOnlyField(&PRR::num_outlier_observations))
      .def_prop_ro("num_rejection_rounds", ReadOnlyField(&PRR::num_rejection_rounds))
      .def_prop_ro("final_inlier_rms_error", ReadOnlyField(&PRR::final_inlier_rms_error))
      .def_prop_ro("final_truncated_rms_error", ReadOnlyField(&PRR::final_truncated_rms_error))
      .def_prop_ro("num_iterations", ReadOnlyField(&PRR::num_iterations))
      .def_prop_ro("converged", ReadOnlyField(&PRR::converged))
      .def_prop_ro("solve_time_seconds", ReadOnlyField(&PRR::solve_time_seconds))
      .def_prop_ro("message", ReadOnlyField(&PRR::message));

  m.def(
      "RefineProjectiveReconstruction",
      [](const theia::OseProblem& problem,
         const std::vector<Eigen::Matrix<double, 3, 4>>& cameras,
         const Eigen::MatrixXd& points,
         const theia::ProjectiveRefinementOptions& options,
         int num_threads) {
        const Eigen::Matrix4Xd homogeneous = ToHomogeneous(points);
        theia::ProjectiveRefinementResult result;
        bool ok;
        {
          nb::gil_scoped_release release;
          ok = theia::RefineProjectiveReconstruction(problem,
                                                     FromList(cameras),
                                                     homogeneous,
                                                     options,
                                                     num_threads,
                                                     &result);
        }
        return std::make_tuple(ok, result);
      },
      nb::arg("problem"),
      nb::arg("cameras"),
      nb::arg("points"),
      nb::arg("options"),
      nb::arg("num_threads") = 1,
      "Projective bundle adjustment. points: 3 x N (Cartesian) or 4 x N "
      "(homogeneous). Returns (success, result).");

  using DRR = theia::DoseRefinementResult;
  nb::class_<DRR>(m, "DoseRefinementResult")
      .def(nb::init<>())
      .def_prop_ro("rotations", ReadOnlyField(&DRR::rotations))
      .def_prop_ro("translations", ReadOnlyField(&DRR::translations))
      .def_prop_ro("points", ReadOnlyField(&DRR::points))
      .def_prop_ro("depth_scales", ReadOnlyField(&DRR::depth_scales))
      .def_prop_ro("initial_cost", ReadOnlyField(&DRR::initial_cost))
      .def_prop_ro("final_cost", ReadOnlyField(&DRR::final_cost))
      .def_prop_ro("num_iterations", ReadOnlyField(&DRR::num_iterations))
      .def_prop_ro("rms_reprojection_error_px", ReadOnlyField(&DRR::rms_reprojection_error_px))
      .def_prop_ro("median_reprojection_error_px", ReadOnlyField(&DRR::median_reprojection_error_px))
      .def_prop_ro("median_relative_depth_error", ReadOnlyField(&DRR::median_relative_depth_error))
      .def_prop_ro(
          "observation_inlier",
          [](const DRR& r) {
            return std::vector<bool>(r.observation_inlier.begin(),
                                     r.observation_inlier.end());
          })
      .def_prop_ro("num_outlier_observations", ReadOnlyField(&DRR::num_outlier_observations))
      .def_prop_ro("solve_time_seconds", ReadOnlyField(&DRR::solve_time_seconds))
      .def_prop_ro("message", ReadOnlyField(&DRR::message));

  m.def(
      "RefineDoseReconstruction",
      [](const theia::OseProblem& problem,
         const std::vector<Eigen::Matrix<double, 3, 4>>& cameras,
         const Eigen::Matrix3Xd& points,
         const theia::DoseRefinementOptions& options,
         int num_threads) {
        theia::DoseRefinementResult result;
        bool ok;
        {
          nb::gil_scoped_release release;
          ok = theia::RefineDoseReconstruction(problem,
                                               FromList(cameras),
                                               points,
                                               options,
                                               num_threads,
                                               &result);
        }
        return std::make_tuple(ok, result);
      },
      nb::arg("problem"),
      nb::arg("cameras"),
      nb::arg("points"),
      nb::arg("options"),
      nb::arg("num_threads") = 1,
      "Joint metric refinement after DOSE with per-image depth scales "
      "(Euclidean cameras, camera 0 fixed). cameras: 3x4 [R | t] per problem "
      "camera; points: 3 x N Cartesian. Requires problem.focal_lengths and "
      "problem.observation_depths. Returns (success, result); result.depth_scales "
      "are the alpha_i with D = alpha_i * d_ij, result.observation_inlier marks "
      "observations with reprojection error <= outlier_threshold_px.");

  m.def(
      "ProjectiveRmsError",
      [](const theia::OseProblem& problem,
         const std::vector<Eigen::Matrix<double, 3, 4>>& cameras,
         const Eigen::MatrixXd& points) {
        return theia::ProjectiveRmsError(
            problem, FromList(cameras), ToHomogeneous(points));
      },
      nb::arg("problem"),
      nb::arg("cameras"),
      nb::arg("points"));

  using MU = theia::MetricUpgradeResult;
  nb::class_<MU>(m, "MetricUpgradeResult")
      .def(nb::init<>())
      .def_prop_ro("H", ReadOnlyField(&MU::H))
      .def_prop_ro("rotations", ReadOnlyField(&MU::rotations))
      .def_prop_ro("translations", ReadOnlyField(&MU::translations))
      .def_prop_ro("points", ReadOnlyField(&MU::points))
      .def_prop_ro(
          "point_valid",
          [](const MU& r) {
            return std::vector<bool>(r.point_valid.begin(),
                                     r.point_valid.end());
          })
      .def_prop_ro("fraction_in_front", ReadOnlyField(&MU::fraction_in_front))
      .def_prop_ro("mean_orthogonality_error", ReadOnlyField(&MU::mean_orthogonality_error))
      .def_prop_ro("linear_mean_orthogonality_error", ReadOnlyField(&MU::linear_mean_orthogonality_error))
      .def_prop_ro("conditioning", ReadOnlyField(&MU::conditioning))
      .def_prop_ro("camera_orthogonality_errors", ReadOnlyField(&MU::camera_orthogonality_errors))
      .def_prop_ro("focal_lengths", ReadOnlyField(&MU::focal_lengths))
      .def_prop_ro("nonlinear_refinement_run", ReadOnlyField(&MU::nonlinear_refinement_run));

  using MUO = theia::MetricUpgradeOptions;
  nb::class_<MUO>(m, "MetricUpgradeOptions")
      .def(nb::init<>())
      .def_prop_rw("nonlinear_refinement",
                   BoolGetter(&MUO::nonlinear_refinement),
                   BoolSetter(&MUO::nonlinear_refinement))
      .def_prop_rw("shared_focal_length",
                   BoolGetter(&MUO::shared_focal_length),
                   BoolSetter(&MUO::shared_focal_length))
      .def_prop_rw("radial_cameras",
                   BoolGetter(&MUO::radial_cameras),
                   BoolSetter(&MUO::radial_cameras))
      .def_rw("max_num_iterations", &MUO::max_num_iterations)
      .def_rw("camera_mask", &MUO::camera_mask);

  m.def(
      "UpgradeToMetric",
      [](const theia::OseProblem& problem,
         const std::vector<Eigen::Matrix<double, 3, 4>>& cameras,
         const Eigen::MatrixXd& points,
         const theia::MetricUpgradeOptions& options) {
        theia::MetricUpgradeResult result;
        std::string error;
        const bool ok = theia::UpgradeToMetric(problem,
                                               FromList(cameras),
                                               ToHomogeneous(points),
                                               options,
                                               &result,
                                               &error);
        return std::make_tuple(ok, result, error);
      },
      nb::arg("problem"),
      nb::arg("cameras"),
      nb::arg("points"),
      nb::arg("options") = theia::MetricUpgradeOptions(),
      "Metric upgrade by self-calibration: K = I for CALIBRATED_RAYS, one "
      "focal length per camera (in observation units) for PIXEL_ISOTROPIC. "
      "points: 3 x N or 4 x N. Returns (success, result, error).", ReleaseGil());

  m.def(
      "UpgradeToMetricCalibrated",
      [](const theia::OseProblem& problem,
         const std::vector<Eigen::Matrix<double, 3, 4>>& cameras,
         const Eigen::MatrixXd& points) {
        theia::MetricUpgradeResult result;
        std::string error;
        const bool ok = theia::UpgradeToMetricCalibrated(
            problem, FromList(cameras), ToHomogeneous(points), &result, &error);
        return std::make_tuple(ok, result, error);
      },
      nb::arg("problem"),
      nb::arg("cameras"),
      nb::arg("points"),
      "Linear metric upgrade for normalized (calibrated) observations. "
      "points: 3 x N (Cartesian) or 4 x N (homogeneous). "
      "Returns (success, result, error).", ReleaseGil());

  m.def("CudaReducedCameraSolverAvailable",
        &theia::CudaReducedCameraSolverAvailable,
        "True if pytheia was built with -DTHEIA_WITH_CUDA_SOLVERS=ON and a "
        "CUDA device is visible.");

  nb::class_<theia::InitFreeReconstructionEstimator,
             theia::ReconstructionEstimator>(
      m, "InitFreeReconstructionEstimator")
      .def(nb::init<theia::ReconstructionEstimatorOptions>(),
           nb::arg("options"))
      .def("Estimate",
           &theia::InitFreeReconstructionEstimator::Estimate,
           nb::arg("view_graph"),
           nb::arg("reconstruction"), ReleaseGil())
      .def("Diagnostics",
           &theia::InitFreeReconstructionEstimator::Diagnostics);
}

}  // namespace sfm
}  // namespace pytheia
