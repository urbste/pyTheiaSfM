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
// Author: Chris Sweeney (cmsweeney@cs.ucsb.edu)

#include "theia/sfm/bundle_adjustment/bundle_adjust_two_views.h"
#include "theia/sfm/bundle_adjustment/analytic_reprojection_error.h"

#include <Eigen/Core>
#include <numeric>
#include <vector>

#include "theia/opt/cost_function.h"
#include "theia/opt/loss_function.h"
#include "theia/opt/manifold.h"
#include "theia/opt/problem.h"
#include "theia/opt/solver.h"
#include "theia/opt/solver_types.h"

#include "theia/matching/feature_correspondence.h"
#include "theia/sfm/bundle_adjustment/angular_epipolar_error.h"
#include "theia/sfm/bundle_adjustment/bundle_adjustment.h"
#include "theia/sfm/bundle_adjustment/unit_norm_three_vector_parameterization.h"
#include "theia/sfm/bundle_adjustment/fundamental_matrix_parameterization.h"
#include "theia/sfm/bundle_adjustment/homography_error.h"
#include "theia/sfm/bundle_adjustment/sampson_error.h"
#include "theia/sfm/camera/camera.h"
#include "theia/sfm/camera/create_reprojection_error_cost_function.h"
#include "theia/sfm/camera_intrinsics_prior.h"
#include "theia/sfm/triangulation/triangulation.h"
#include "theia/sfm/twoview_info.h"
#include "theia/sfm/types.h"
#include "theia/util/timer.h"

namespace theia {

namespace {

void SetSolverOptions(const BundleAdjustmentOptions& options,
                      theia::opt::Solver::Options* solver_options) {
  CHECK_NOTNULL(solver_options);
  solver_options->linear_solver_type = theia::opt::DENSE_SCHUR;
  solver_options->visibility_clustering_type = theia::opt::CANONICAL_VIEWS;
  solver_options->logging_type = theia::opt::SILENT;
  solver_options->num_threads = options.num_threads;
  solver_options->max_num_iterations = options.max_num_iterations;
  // Solver options takes ownership of the ordering so that we can order the BA
  // problem by points and cameras.
  solver_options->linear_solver_ordering.reset(
      new theia::opt::ParameterBlockOrdering);
}

// The only intrinsic parameter we want to optimize is the focal length, so we
// keep all intrinsics constant except for focal length by default.
void AddCameraParametersToProblem(const bool constant_extrinsic_parameters,
                                  const bool constant_intrinsic_parameters,
                                  Camera* camera,
                                  theia::opt::Problem* problem) {
  double* camera_extrinsics = camera->mutable_extrinsics();
  double* camera_intrinsics = camera->mutable_intrinsics();
  const int num_intrinsics = camera->CameraIntrinsics()->NumParameters();

  // Add extrinsics to problem
  problem->AddParameterBlock(camera_extrinsics, Camera::kExtrinsicsSize);
  if (constant_extrinsic_parameters) {
    problem->SetParameterBlockConstant(camera_extrinsics);
  }

  // Keep the intrinsics constant if desired.
  if (constant_intrinsic_parameters) {
    problem->AddParameterBlock(camera_intrinsics, num_intrinsics);
    problem->SetParameterBlockConstant(camera_intrinsics);
  } else {
    // NOTE: We start at index 1 because the focal length is considered
    // variable.
    std::vector<int> constant_intrinsics(num_intrinsics - 1);
    std::iota(constant_intrinsics.begin(), constant_intrinsics.end(), 1);

    theia::opt::SubsetManifold* subset_parameterization =
        new theia::opt::SubsetManifold(num_intrinsics, constant_intrinsics);
    problem->AddParameterBlock(
        camera_intrinsics, num_intrinsics, subset_parameterization);
  }
}

}  // namespace

// Triangulates all 3d points and performs standard bundle adjustment on the
// points and cameras.
BundleAdjustmentSummary BundleAdjustTwoViews(
    const TwoViewBundleAdjustmentOptions& options,
    const std::vector<FeatureCorrespondence>& correspondences,
    Camera* camera1,
    Camera* camera2,
    std::vector<Eigen::Vector4d>* points3d) {
  CHECK_NOTNULL(camera1);
  CHECK_NOTNULL(camera2);
  CHECK_NOTNULL(points3d);
  CHECK_EQ(points3d->size(), correspondences.size());

  BundleAdjustmentSummary summary;

  // Start setup timer.
  Timer timer;

  // Set problem options.
  theia::opt::Problem::Options problem_options;
  theia::opt::Problem problem(problem_options);

  // Set solver options.
  theia::opt::Solver::Options solver_options;
  SetSolverOptions(options.ba_options, &solver_options);
  theia::opt::ParameterBlockOrdering* parameter_ordering =
      solver_options.linear_solver_ordering.get();

  // Add the two cameras as parameter blocks.
  AddCameraParametersToProblem(
      true, options.constant_camera1_intrinsics, camera1, &problem);
  AddCameraParametersToProblem(
      false, options.constant_camera2_intrinsics, camera2, &problem);
  parameter_ordering->AddElementToGroup(camera1->mutable_extrinsics(), 2);
  parameter_ordering->AddElementToGroup(camera1->mutable_intrinsics(), 1);

  parameter_ordering->AddElementToGroup(camera2->mutable_extrinsics(), 2);
  parameter_ordering->AddElementToGroup(camera2->mutable_intrinsics(), 1);

  const bool analytic = options.ba_options.analytic_jacobians;
  auto MakeCost = [analytic](const CameraIntrinsicsModelType& type,
                             const Feature& feature) {
    theia::opt::CostFunction* cf =
        analytic ? CreateAnalyticReprojectionErrorCostFunction(type, feature)
                 : nullptr;
    return cf != nullptr ? cf : CreateReprojectionErrorCostFunction(type, feature);
  };

  // Add triangulated points to the problem.
  for (int i = 0; i < points3d->size(); i++) {
    problem.AddResidualBlock(MakeCost(
                                 camera1->GetCameraIntrinsicsModelType(),
                                 correspondences[i].feature1),
                             NULL,
                             camera1->mutable_extrinsics(),
                             camera1->mutable_intrinsics(),
                             points3d->at(i).data());
    problem.AddResidualBlock(MakeCost(
                                 camera2->GetCameraIntrinsicsModelType(),
                                 correspondences[i].feature2),
                             NULL,
                             camera2->mutable_extrinsics(),
                             camera2->mutable_intrinsics(),
                             points3d->at(i).data());

    parameter_ordering->AddElementToGroup(points3d->at(i).data(), 0);
  }

  // End setup time.
  summary.setup_time_in_seconds = timer.ElapsedTimeInSeconds();

  // Solve the problem.
  theia::opt::Solver::Summary solver_summary;
  theia::opt::Solve(solver_options, &problem, &solver_summary);
  LOG_IF(INFO, options.ba_options.verbose) << solver_summary.FullReport();

  // Set the BundleAdjustmentSummary.
  summary.solve_time_in_seconds = solver_summary.total_time_in_seconds;
  summary.initial_cost = solver_summary.initial_cost;
  summary.final_cost = solver_summary.final_cost;

  // This only indicates whether the optimization was successfully run and makes
  // no guarantees on the quality or convergence.
  summary.success = solver_summary.termination_type != theia::opt::FAILURE;

  return summary;
}

BundleAdjustmentSummary BundleAdjustTwoViewsAngular(
    const BundleAdjustmentOptions& options,
    const std::vector<FeatureCorrespondence>& correspondences,
    TwoViewInfo* info) {
  CHECK_NOTNULL(info);

  BundleAdjustmentSummary summary;

  // Start setup timer.
  Timer timer;

  // Set problem options.
  theia::opt::Problem::Options problem_options;
  problem_options.loss_function_ownership = theia::opt::DO_NOT_TAKE_OWNERSHIP;
  theia::opt::Problem problem(problem_options);

  // Set solver options.
  theia::opt::Solver::Options solver_options;
  SetSolverOptions(options, &solver_options);
  // Allow the solver to determine the ordering.
  solver_options.linear_solver_ordering.reset();

  // Add the relative rotation as a parameter block.
  const int kParameterBlockSize = 3;
  problem.AddParameterBlock(info->rotation_2.data(), kParameterBlockSize);
  // Add the position as a parameter block, ensuring that the norm is 1.
  theia::opt::Manifold* position_parameterization =
      new theia::opt::SphereManifold<3>();
  problem.AddParameterBlock(
      info->position_2.data(), kParameterBlockSize, position_parameterization);

  // Add all the epipolar constraints from feature matches.
  std::unique_ptr<theia::opt::LossFunction> loss =
      CreateLossFunction(options.loss_function_type, options.robust_loss_width);
  for (const FeatureCorrespondence& match : correspondences) {
    problem.AddResidualBlock(AngularEpipolarError::Create(
                                 match.feature1.point_, match.feature2.point_),
                             loss.get(),
                             info->rotation_2.data(),
                             info->position_2.data());
  }
  // End setup time.
  summary.setup_time_in_seconds = timer.ElapsedTimeInSeconds();

  // Solve the problem.
  theia::opt::Solver::Summary solver_summary;
  theia::opt::Solve(solver_options, &problem, &solver_summary);
  LOG_IF(INFO, options.verbose) << solver_summary.FullReport();

  // Set the BundleAdjustmentSummary.
  summary.solve_time_in_seconds = solver_summary.total_time_in_seconds;
  summary.initial_cost = solver_summary.initial_cost;
  summary.final_cost = solver_summary.final_cost;

  // This only indicates whether the optimization was successfully run and makes
  // no guarantees on the quality or convergence.
  summary.success = solver_summary.termination_type != theia::opt::FAILURE;
  return summary;
}

BundleAdjustmentSummary OptimizeFundamentalMatrix(
    const BundleAdjustmentOptions& options,
    const std::vector<FeatureCorrespondence>& correspondences,
    Eigen::Matrix3d* fundamental_matrix) {
  CHECK_NOTNULL(fundamental_matrix);

  BundleAdjustmentSummary summary;

  // Start setup timer.
  Timer timer;

  // Set problem options.
  theia::opt::Problem::Options problem_options;

  theia::opt::Problem problem(problem_options);

  // Set solver options.
  theia::opt::Solver::Options solver_options;
  SetSolverOptions(options, &solver_options);
  // Allow the solver to determine the ordering.
  solver_options.linear_solver_ordering.reset();

  // Add the fundamental matrix as a parameter block.
  theia::opt::Manifold* fundamental_manifold =
      new theia::opt::AutoDiffManifold<FundamentalMatrixParametrization, 9, 7>;
  problem.AddParameterBlock(fundamental_matrix->data(), 9, fundamental_manifold);

  // Add all the epipolar constraints from feature matches.
  for (const FeatureCorrespondence& match : correspondences) {
    problem.AddResidualBlock(SampsonError::Create(
                             match.feature1.point_, match.feature2.point_),
                             NULL,
                             fundamental_matrix->data());
  }
  // End setup time.
  summary.setup_time_in_seconds = timer.ElapsedTimeInSeconds();

  // Solve the problem.
  theia::opt::Solver::Summary solver_summary;
  theia::opt::Solve(solver_options, &problem, &solver_summary);
  LOG_IF(INFO, options.verbose) << solver_summary.FullReport();

  // Set the BundleAdjustmentSummary.
  summary.solve_time_in_seconds = solver_summary.total_time_in_seconds;
  summary.initial_cost = solver_summary.initial_cost;
  summary.final_cost = solver_summary.final_cost;

  // This only indicates whether the optimization was successfully run and makes
  // no guarantees on the quality or convergence.
  summary.success = solver_summary.termination_type != theia::opt::FAILURE;
  return summary;
}

BundleAdjustmentSummary OptimizeHomography(
    const BundleAdjustmentOptions& options,
    const std::vector<FeatureCorrespondence>& correspondences,
    Eigen::Matrix3d* homography) {
  CHECK_NOTNULL(homography);

  BundleAdjustmentSummary summary;

  // Start setup timer.
  Timer timer;

  // Set problem options.
  theia::opt::Problem::Options problem_options;
  problem_options.loss_function_ownership = theia::opt::DO_NOT_TAKE_OWNERSHIP;
  theia::opt::Problem problem(problem_options);

  // Set solver options.
  theia::opt::Solver::Options solver_options;
  SetSolverOptions(options, &solver_options);
  // Allow the solver to determine the ordering.
  solver_options.linear_solver_ordering.reset();

  std::unique_ptr<theia::opt::LossFunction> loss =
      CreateLossFunction(options.loss_function_type, options.robust_loss_width);
  for (const FeatureCorrespondence& match : correspondences) {
    auto* homography_symmetric_geometric_cost_function =
        new HomographySymmetricGeometricCostFunctor(
          match.feature1.point_, match.feature2.point_);

    problem.AddResidualBlock(
        new theia::opt::AutoDiffCostFunction<
            HomographySymmetricGeometricCostFunctor,
            4,  // num_residuals
            9>(
            homography_symmetric_geometric_cost_function),
        loss.get(),
        homography->data());
  }

  // End setup time.
  summary.setup_time_in_seconds = timer.ElapsedTimeInSeconds();

  // Solve the problem.
  theia::opt::Solver::Summary solver_summary;
  theia::opt::Solve(solver_options, &problem, &solver_summary);
  LOG_IF(INFO, options.verbose) << solver_summary.FullReport();

  // Set the BundleAdjustmentSummary.
  summary.solve_time_in_seconds = solver_summary.total_time_in_seconds;
  summary.initial_cost = solver_summary.initial_cost;
  summary.final_cost = solver_summary.final_cost;

  // This only indicates whether the optimization was successfully run and makes
  // no guarantees on the quality or convergence.
  summary.success = solver_summary.termination_type != theia::opt::FAILURE;
  (*homography) /= (*homography)(2, 2);
  return summary;

}
}  // namespace theia
