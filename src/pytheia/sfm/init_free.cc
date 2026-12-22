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

void BindInitFree(py::module& m) {
  py::class_<theia::OseRotationTerm>(m, "OseRotationTerm")
      .def(py::init<>())
      .def_readwrite("camera_a", &theia::OseRotationTerm::camera_a)
      .def_readwrite("camera_b", &theia::OseRotationTerm::camera_b)
      .def_readwrite("relative_rotation",
                     &theia::OseRotationTerm::relative_rotation)
      .def_readwrite("weight", &theia::OseRotationTerm::weight)
      .def_readwrite("sqrt_weight_matrix",
                     &theia::OseRotationTerm::sqrt_weight_matrix);

  using TVW = theia::TwoViewRotationWeight;
  py::class_<TVW>(m, "TwoViewRotationWeight")
      .def(py::init<>())
      .def_readonly("sqrt_weight", &TVW::sqrt_weight)
      .def_readonly("rotation_information", &TVW::rotation_information)
      .def_readonly("translation", &TVW::translation)
      .def_readonly("num_points", &TVW::num_points);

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
      py::arg("m_a"),
      py::arg("m_b"),
      py::arg("R_ab"),
      py::arg("t_ab"),
      py::arg("normal_weight") = 1.0,
      py::arg("min_points") = 10,
      "9x9 rotation weight of Olsson & Nilsson for one view pair with "
      "x_a = R_ab x_b + t_ab (2 x N normalized observations; t_ab = 0 "
      "estimates the translation direction). Returns (success, weight).");

  using OP = theia::OseProblem;
  py::class_<OP>(m, "OseProblem")
      .def(py::init<>())
      .def("NumCameras", &OP::NumCameras)
      .def("NumPoints", &OP::NumPoints)
      .def("NumObservations", &OP::NumObservations)
      .def_readonly("view_ids", &OP::view_ids)
      .def_readonly("track_ids", &OP::track_ids)
      .def_readonly("observation_camera", &OP::observation_camera)
      .def_readonly("observation_point", &OP::observation_point)
      .def_readonly("observations", &OP::observations)
      .def_readonly("point_offsets", &OP::point_offsets)
      .def_readonly("normalizations", &OP::normalizations)
      .def_readonly("normalization", &OP::normalization)
      .def_readonly("observation_depths", &OP::observation_depths)
      .def_readonly("focal_lengths", &OP::focal_lengths)
      .def_readonly("rotation_terms", &OP::rotation_terms);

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
      py::arg("reconstruction"),
      py::arg("view_graph"),
      py::arg("options"),
      "Builds an OseProblem. view_graph may be None (not for POSE_ROT or "
      "DOSE). DOSE needs a positive depth prior on at least one observation "
      "(Feature(pixel, depth)). Returns (success, problem, error).");

  using OS = theia::OseSolution;
  py::class_<OS>(m, "OseSolution")
      .def(py::init<>())
      .def_property_readonly("cameras",
                             [](const OS& s) { return ToList(s.cameras); })
      .def_readonly("points", &OS::points)
      .def_readonly("initial_cost", &OS::initial_cost)
      .def_readonly("final_cost", &OS::final_cost)
      .def_readonly("cost_history", &OS::cost_history)
      .def_readonly("num_iterations", &OS::num_iterations)
      .def_readonly("converged", &OS::converged)
      .def_readonly("solve_time_seconds", &OS::solve_time_seconds)
      .def_readonly("message", &OS::message);

  m.def(
      "SampleInitialCameras",
      [](int num_cameras, theia::InitFreeCameraInitType type,
         unsigned int seed) {
        return ToList(theia::SampleInitialCameras(num_cameras, type, seed));
      },
      py::arg("num_cameras"),
      py::arg("type"),
      py::arg("seed"));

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
        py::gil_scoped_release release;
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
      py::arg("problem"),
      py::arg("options"),
      py::arg("initial_cameras"),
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
      py::arg("problem"),
      py::arg("options"),
      py::arg("cameras"),
      "Solves the points for fixed cameras. Returns (cost, points).");

  using RD = theia::InitFreeRestartDiagnostics;
  py::class_<RD>(m, "InitFreeRestartDiagnostics")
      .def(py::init<>())
      .def_readonly("seed", &RD::seed)
      .def_readonly("initial_cost", &RD::initial_cost)
      .def_readonly("final_cost", &RD::final_cost)
      .def_readonly("num_iterations", &RD::num_iterations)
      .def_readonly("converged", &RD::converged)
      .def_readonly("solve_time_seconds", &RD::solve_time_seconds)
      .def_readonly("message", &RD::message)
      .def_readonly("ose_rms_error", &RD::ose_rms_error)
      .def_readonly("refined_rms_error", &RD::refined_rms_error)
      .def_readonly("refined_num_outlier_observations",
                    &RD::refined_num_outlier_observations)
      .def_readonly("refined_truncated_rms_error",
                    &RD::refined_truncated_rms_error)
      .def_readonly("refinement_iterations", &RD::refinement_iterations)
      .def_readonly("refinement_time_seconds",
                    &RD::refinement_time_seconds)
      .def_readonly("upgrade_attempted", &RD::upgrade_attempted)
      .def_readonly("upgrade_success", &RD::upgrade_success)
      .def_readonly("upgrade_fraction_in_front",
                    &RD::upgrade_fraction_in_front)
      .def_readonly("upgrade_mean_orthogonality_error",
                    &RD::upgrade_mean_orthogonality_error)
      .def_readonly("upgrade_conditioning", &RD::upgrade_conditioning)
      .def_readonly("upgrade_num_dropped_cameras",
                    &RD::upgrade_num_dropped_cameras)
      .def_readonly("upgrade_relative_rotation_error_deg",
                    &RD::upgrade_relative_rotation_error_deg)
      .def_readonly("upgrade_translation_direction_error_deg",
                    &RD::upgrade_translation_direction_error_deg)
      .def_readonly("upgrade_message", &RD::upgrade_message)
      .def_readonly("unrefined_upgrade_attempted",
                    &RD::unrefined_upgrade_attempted)
      .def_readonly("unrefined_upgrade_success",
                    &RD::unrefined_upgrade_success)
      .def_readonly("unrefined_upgrade_message",
                    &RD::unrefined_upgrade_message)
      .def_readonly("pre_refinement_check_message",
                    &RD::pre_refinement_check_message);

  using ID = theia::InitFreeDiagnostics;
  py::class_<ID>(m, "InitFreeDiagnostics")
      .def(py::init<>())
      .def_readonly("num_cameras", &ID::num_cameras)
      .def_readonly("num_points", &ID::num_points)
      .def_readonly("num_observations", &ID::num_observations)
      .def_readonly("num_rotation_terms", &ID::num_rotation_terms)
      .def_readonly("restarts", &ID::restarts)
      .def_readonly("best_restart", &ID::best_restart)
      .def_readonly("metric_upgrade_success", &ID::metric_upgrade_success)
      .def_readonly("used_unrefined_fallback", &ID::used_unrefined_fallback)
      .def_readonly("dropped_view_ids", &ID::dropped_view_ids)
      .def_readonly("dose_depth_scales", &ID::dose_depth_scales)
      .def_readonly("dose_rms_reprojection_error_px",
                    &ID::dose_rms_reprojection_error_px)
      .def_readonly("dose_median_relative_depth_error",
                    &ID::dose_median_relative_depth_error)
      .def_readonly("fraction_in_front", &ID::fraction_in_front)
      .def_readonly("mean_orthogonality_error", &ID::mean_orthogonality_error)
      .def_readonly("linear_mean_orthogonality_error",
                    &ID::linear_mean_orthogonality_error)
      .def_readonly("focal_lengths", &ID::focal_lengths)
      .def_readonly("problem_build_time", &ID::problem_build_time)
      .def_readonly("ose_time", &ID::ose_time)
      .def_readonly("metric_upgrade_time", &ID::metric_upgrade_time)
      .def_readonly("bundle_adjustment_time", &ID::bundle_adjustment_time);

  py::class_<theia::ProjectiveReconstruction>(m, "ProjectiveReconstruction")
      .def(py::init<>())
      .def_property_readonly("cameras",
                             [](const theia::ProjectiveReconstruction& r) {
                               return ToList(r.cameras);
                             })
      .def_readonly("points", &theia::ProjectiveReconstruction::points);

  m.def(
      "RunProjectiveStages",
      [](const theia::OseProblem& problem,
         const theia::InitFreeOptions& options) {
        theia::ProjectiveReconstruction best;
        theia::InitFreeDiagnostics diagnostics;
        std::string error;
        bool ok;
        {
          py::gil_scoped_release release;
          ok = theia::RunProjectiveStages(
              problem, options, &best, &diagnostics, &error);
        }
        return std::make_tuple(ok, best, diagnostics, error);
      },
      py::arg("problem"),
      py::arg("options"),
      "Runs options.num_random_restarts random starts of the OSE stage and "
      "(if enabled) projective refinement. Returns (success, best, "
      "diagnostics, error); best.points are homogeneous (4 x N).");

  using PRR = theia::ProjectiveRefinementResult;
  py::class_<PRR>(m, "ProjectiveRefinementResult")
      .def(py::init<>())
      .def_property_readonly("cameras",
                             [](const PRR& r) { return ToList(r.cameras); })
      .def_readonly("points", &PRR::points)
      .def_readonly("initial_rms_error", &PRR::initial_rms_error)
      .def_readonly("final_rms_error", &PRR::final_rms_error)
      .def_readonly("observation_inlier", &PRR::observation_inlier)
      .def_readonly("num_outlier_observations",
                    &PRR::num_outlier_observations)
      .def_readonly("num_rejection_rounds", &PRR::num_rejection_rounds)
      .def_readonly("final_inlier_rms_error", &PRR::final_inlier_rms_error)
      .def_readonly("final_truncated_rms_error",
                    &PRR::final_truncated_rms_error)
      .def_readonly("num_iterations", &PRR::num_iterations)
      .def_readonly("converged", &PRR::converged)
      .def_readonly("solve_time_seconds", &PRR::solve_time_seconds)
      .def_readonly("message", &PRR::message);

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
          py::gil_scoped_release release;
          ok = theia::RefineProjectiveReconstruction(problem,
                                                     FromList(cameras),
                                                     homogeneous,
                                                     options,
                                                     num_threads,
                                                     &result);
        }
        return std::make_tuple(ok, result);
      },
      py::arg("problem"),
      py::arg("cameras"),
      py::arg("points"),
      py::arg("options"),
      py::arg("num_threads") = 1,
      "Projective bundle adjustment. points: 3 x N (Cartesian) or 4 x N "
      "(homogeneous). Returns (success, result).");

  using DRR = theia::DoseRefinementResult;
  py::class_<DRR>(m, "DoseRefinementResult")
      .def(py::init<>())
      .def_readonly("rotations", &DRR::rotations)
      .def_readonly("translations", &DRR::translations)
      .def_readonly("points", &DRR::points)
      .def_readonly("depth_scales", &DRR::depth_scales)
      .def_readonly("initial_cost", &DRR::initial_cost)
      .def_readonly("final_cost", &DRR::final_cost)
      .def_readonly("num_iterations", &DRR::num_iterations)
      .def_readonly("rms_reprojection_error_px",
                    &DRR::rms_reprojection_error_px)
      .def_readonly("median_reprojection_error_px",
                    &DRR::median_reprojection_error_px)
      .def_readonly("median_relative_depth_error",
                    &DRR::median_relative_depth_error)
      .def_property_readonly(
          "observation_inlier",
          [](const DRR& r) {
            return std::vector<bool>(r.observation_inlier.begin(),
                                     r.observation_inlier.end());
          })
      .def_readonly("num_outlier_observations",
                    &DRR::num_outlier_observations)
      .def_readonly("solve_time_seconds", &DRR::solve_time_seconds)
      .def_readonly("message", &DRR::message);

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
          py::gil_scoped_release release;
          ok = theia::RefineDoseReconstruction(problem,
                                               FromList(cameras),
                                               points,
                                               options,
                                               num_threads,
                                               &result);
        }
        return std::make_tuple(ok, result);
      },
      py::arg("problem"),
      py::arg("cameras"),
      py::arg("points"),
      py::arg("options"),
      py::arg("num_threads") = 1,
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
      py::arg("problem"),
      py::arg("cameras"),
      py::arg("points"));

  using MU = theia::MetricUpgradeResult;
  py::class_<MU>(m, "MetricUpgradeResult")
      .def(py::init<>())
      .def_readonly("H", &MU::H)
      .def_readonly("rotations", &MU::rotations)
      .def_readonly("translations", &MU::translations)
      .def_readonly("points", &MU::points)
      .def_property_readonly(
          "point_valid",
          [](const MU& r) {
            return std::vector<bool>(r.point_valid.begin(),
                                     r.point_valid.end());
          })
      .def_readonly("fraction_in_front", &MU::fraction_in_front)
      .def_readonly("mean_orthogonality_error",
                    &MU::mean_orthogonality_error)
      .def_readonly("linear_mean_orthogonality_error",
                    &MU::linear_mean_orthogonality_error)
      .def_readonly("conditioning", &MU::conditioning)
      .def_readonly("camera_orthogonality_errors",
                    &MU::camera_orthogonality_errors)
      .def_readonly("focal_lengths", &MU::focal_lengths)
      .def_readonly("nonlinear_refinement_run",
                    &MU::nonlinear_refinement_run);

  using MUO = theia::MetricUpgradeOptions;
  py::class_<MUO>(m, "MetricUpgradeOptions")
      .def(py::init<>())
      .def_readwrite("nonlinear_refinement", &MUO::nonlinear_refinement)
      .def_readwrite("shared_focal_length", &MUO::shared_focal_length)
      .def_readwrite("radial_cameras", &MUO::radial_cameras)
      .def_readwrite("max_num_iterations", &MUO::max_num_iterations)
      .def_readwrite("camera_mask", &MUO::camera_mask);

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
      py::arg("problem"),
      py::arg("cameras"),
      py::arg("points"),
      py::arg("options") = theia::MetricUpgradeOptions(),
      "Metric upgrade by self-calibration: K = I for CALIBRATED_RAYS, one "
      "focal length per camera (in observation units) for PIXEL_ISOTROPIC. "
      "points: 3 x N or 4 x N. Returns (success, result, error).");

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
      py::arg("problem"),
      py::arg("cameras"),
      py::arg("points"),
      "Linear metric upgrade for normalized (calibrated) observations. "
      "points: 3 x N (Cartesian) or 4 x N (homogeneous). "
      "Returns (success, result, error).");

  m.def("CudaReducedCameraSolverAvailable",
        &theia::CudaReducedCameraSolverAvailable,
        "True if pytheia was built with -DTHEIA_WITH_CUDA_SOLVERS=ON and a "
        "CUDA device is visible.");

  py::class_<theia::InitFreeReconstructionEstimator,
             theia::ReconstructionEstimator,
             std::unique_ptr<theia::InitFreeReconstructionEstimator>>(
      m, "InitFreeReconstructionEstimator")
      .def(py::init<theia::ReconstructionEstimatorOptions>(),
           py::arg("options"))
      .def("Estimate",
           &theia::InitFreeReconstructionEstimator::Estimate,
           py::arg("view_graph"),
           py::arg("reconstruction"))
      .def("Diagnostics",
           &theia::InitFreeReconstructionEstimator::Diagnostics);
}

}  // namespace sfm
}  // namespace pytheia
