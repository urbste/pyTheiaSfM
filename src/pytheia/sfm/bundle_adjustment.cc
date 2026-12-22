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

#include <optional>
#include <string>
#include <unordered_set>

#include "theia/opt/solver_types.h"
#include "theia/sfm/bundle_adjustment/bundle_adjust_two_views.h"
#include "theia/sfm/bundle_adjustment/bundle_adjuster.h"
#include "theia/sfm/bundle_adjustment/bundle_adjustment.h"
#include "theia/sfm/bundle_adjustment/bundle_adjustment_wrapper.h"
#include "theia/sfm/bundle_adjustment/create_loss_function.h"
#include "theia/sfm/bundle_adjustment/fast_bal_solver.h"
#include "theia/sfm/bundle_adjustment/optimize_relative_position_with_known_rotation.h"
#include "theia/sfm/pose/pose_wrapper.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/reconstruction_estimator_options.h"

namespace pytheia {
namespace sfm {

void BindBundleAdjustment(py::module& m) {
  py::enum_<theia::BundleAdjustmentBackend>(m, "BundleAdjustmentBackend")
      .value("GENERAL", theia::BundleAdjustmentBackend::GENERAL)
      .value("CERES", theia::BundleAdjustmentBackend::CERES)
      .value("FAST_NATIVE", theia::BundleAdjustmentBackend::FAST_NATIVE)
      .value("AUTO", theia::BundleAdjustmentBackend::AUTO)
      .export_values();

  py::class_<theia::BundleAdjustmentOptions>(m, "BundleAdjustmentOptions")
      .def(py::init<>())
      .def_readwrite("loss_function_type",
                     &theia::BundleAdjustmentOptions::loss_function_type)
      .def_readwrite("robust_loss_width",
                     &theia::BundleAdjustmentOptions::robust_loss_width)
      .def_readwrite("linear_solver_type",
                     &theia::BundleAdjustmentOptions::linear_solver_type)
      .def_readwrite("preconditioner_type",
                     &theia::BundleAdjustmentOptions::preconditioner_type)
      .def_readwrite("visibility_clustering_type",
                     &theia::BundleAdjustmentOptions::visibility_clustering_type)
      .def_readwrite("verbose", &theia::BundleAdjustmentOptions::verbose)
      .def_readwrite(
          "constant_camera_orientation",
          &theia::BundleAdjustmentOptions::constant_camera_orientation)
      .def_readwrite("constant_camera_position",
                     &theia::BundleAdjustmentOptions::constant_camera_position)
      .def_readwrite("intrinsics_to_optimize",
                     &theia::BundleAdjustmentOptions::intrinsics_to_optimize)
      .def_readwrite("num_threads",
                     &theia::BundleAdjustmentOptions::num_threads)
      .def_readwrite("max_num_iterations",
                     &theia::BundleAdjustmentOptions::max_num_iterations)
      .def_readwrite(
          "max_solver_time_in_seconds",
          &theia::BundleAdjustmentOptions::max_solver_time_in_seconds)
      .def_readwrite("use_inner_iterations",
                     &theia::BundleAdjustmentOptions::use_inner_iterations)
      .def_readwrite("function_tolerance",
                     &theia::BundleAdjustmentOptions::function_tolerance)
      .def_readwrite("gradient_tolerance",
                     &theia::BundleAdjustmentOptions::gradient_tolerance)
      .def_readwrite("parameter_tolerance",
                     &theia::BundleAdjustmentOptions::parameter_tolerance)
      .def_readwrite("max_trust_region_radius",
                     &theia::BundleAdjustmentOptions::max_trust_region_radius)
      .def_readwrite("use_position_priors",
                     &theia::BundleAdjustmentOptions::use_position_priors)
      .def_readwrite("use_orientation_priors",
                     &theia::BundleAdjustmentOptions::use_orientation_priors)
      .def_readwrite("use_gravity_priors",
                     &theia::BundleAdjustmentOptions::use_gravity_priors)
      .def_readwrite("gravity_prior_error_type",
                     &theia::BundleAdjustmentOptions::gravity_prior_error_type)
      .def_readwrite("gravity_world_direction",
                     &theia::BundleAdjustmentOptions::gravity_world_direction)
      .def_readwrite("use_depth_priors",
                     &theia::BundleAdjustmentOptions::use_depth_priors)
      .def_readwrite("orthographic_camera",
                     &theia::BundleAdjustmentOptions::orthographic_camera)
      .def_readwrite("analytic_jacobians",
                     &theia::BundleAdjustmentOptions::analytic_jacobians)
      .def_readwrite("use_homogeneous_point_parametrization",
                     &theia::BundleAdjustmentOptions::
                         use_homogeneous_point_parametrization)
      .def_readwrite("robust_loss_width_depth_prior",
                     &theia::BundleAdjustmentOptions::robust_loss_width_depth_prior)
      .def_readwrite("use_point_priors",
                     &theia::BundleAdjustmentOptions::use_point_priors)
      .def_readwrite("robust_loss_width_point_prior",
                     &theia::BundleAdjustmentOptions::
                         robust_loss_width_point_prior)
      .def_readwrite(
          "use_inverse_depth_parametrization",
          &theia::BundleAdjustmentOptions::use_inverse_depth_parametrization)
      .def_readwrite("use_mixed_precision_solves",
                     &theia::BundleAdjustmentOptions::use_mixed_precision_solves)
      .def_readwrite("max_num_refinement_iterations",
                     &theia::BundleAdjustmentOptions::max_num_refinement_iterations)
      .def_readwrite("dense_linear_algebra_library_type",
                     &theia::BundleAdjustmentOptions::dense_linear_algebra_library_type)
      .def_readwrite("sparse_linear_algebra_library_type",
                     &theia::BundleAdjustmentOptions::sparse_linear_algebra_library_type)
      .def_readwrite("optimize_for_forward_facing_trajectory",
                     &theia::BundleAdjustmentOptions::optimize_for_forward_facing_trajectory)
      .def_readwrite("backend", &theia::BundleAdjustmentOptions::backend)
      .def_readwrite("fast_ba_max_avg_bandwidth",
                     &theia::BundleAdjustmentOptions::fast_ba_max_avg_bandwidth);

  // Bundle Adjustment
  // Expose native optimization solver enums to configure solver from Python.
  py::enum_<theia::opt::LinearSolverType>(m, "LinearSolverType")
      .value("DENSE_QR", theia::opt::LinearSolverType::DENSE_QR)
      .value("DENSE_NORMAL_CHOLESKY", theia::opt::LinearSolverType::DENSE_NORMAL_CHOLESKY)
      .value("DENSE_SCHUR", theia::opt::LinearSolverType::DENSE_SCHUR)
      .value("SPARSE_NORMAL_CHOLESKY", theia::opt::LinearSolverType::SPARSE_NORMAL_CHOLESKY)
      .value("SPARSE_SCHUR", theia::opt::LinearSolverType::SPARSE_SCHUR)
      .value("ITERATIVE_SCHUR", theia::opt::LinearSolverType::ITERATIVE_SCHUR)
      .value("CGNR", theia::opt::LinearSolverType::CGNR)
      .export_values();

  py::enum_<theia::opt::PreconditionerType>(m, "PreconditionerType")
      .value("IDENTITY", theia::opt::PreconditionerType::IDENTITY)
      .value("JACOBI", theia::opt::PreconditionerType::JACOBI)
      .value("SCHUR_JACOBI", theia::opt::PreconditionerType::SCHUR_JACOBI)
      .value("CLUSTER_JACOBI", theia::opt::PreconditionerType::CLUSTER_JACOBI)
      .value("CLUSTER_TRIDIAGONAL", theia::opt::PreconditionerType::CLUSTER_TRIDIAGONAL)
      .export_values();

  py::enum_<theia::opt::VisibilityClusteringType>(m, "VisibilityClusteringType")
      .value("SINGLE_LINKAGE", theia::opt::VisibilityClusteringType::SINGLE_LINKAGE)
      .value("CANONICAL_VIEWS", theia::opt::VisibilityClusteringType::CANONICAL_VIEWS)
      .export_values();

  py::enum_<theia::opt::DenseLinearAlgebraLibraryType>(m, "DenseLinearAlgebraLibraryType")
      .value("EIGEN", theia::opt::DenseLinearAlgebraLibraryType::EIGEN)
      .value("LAPACK", theia::opt::DenseLinearAlgebraLibraryType::LAPACK)
      .export_values();

  py::enum_<theia::opt::SparseLinearAlgebraLibraryType>(m, "SparseLinearAlgebraLibraryType")
      .value("SUITE_SPARSE", theia::opt::SparseLinearAlgebraLibraryType::SUITE_SPARSE)
      .value("EIGEN_SPARSE", theia::opt::SparseLinearAlgebraLibraryType::EIGEN_SPARSE)
      .value("ACCELERATE_SPARSE", theia::opt::SparseLinearAlgebraLibraryType::ACCELERATE_SPARSE)
      .export_values();

  py::enum_<theia::OptimizeIntrinsicsType>(m, "OptimizeIntrinsicsType")
      .value("NONE", theia::OptimizeIntrinsicsType::NONE)
      .value("FOCAL_LENGTH", theia::OptimizeIntrinsicsType::FOCAL_LENGTH)
      .value("ASPECT_RATIO", theia::OptimizeIntrinsicsType::ASPECT_RATIO)
      .value("SKEW", theia::OptimizeIntrinsicsType::SKEW)
      .value("PRINCIPAL_POINTS",
             theia::OptimizeIntrinsicsType::PRINCIPAL_POINTS)
      .value("RADIAL_DISTORTION",
             theia::OptimizeIntrinsicsType::RADIAL_DISTORTION)
      .value("TANGENTIAL_DISTORTION",
             theia::OptimizeIntrinsicsType::TANGENTIAL_DISTORTION)
      .value("DISTORTION", theia::OptimizeIntrinsicsType::DISTORTION)
      .value("FOCAL_LENGTH_DISTORTION",
             theia::OptimizeIntrinsicsType::FOCAL_LENGTH_DISTORTION)
      .value("FOCAL_LENGTH_RADIAL_DISTORTION",
             theia::OptimizeIntrinsicsType::FOCAL_LENGTH_RADIAL_DISTORTION)
      .value("ALL", theia::OptimizeIntrinsicsType::ALL)
      .export_values();

  py::enum_<theia::GravityPriorErrorType>(m, "GravityPriorErrorType")
      .value("VECTOR_DIFF", theia::GravityPriorErrorType::VECTOR_DIFF)
      .value("DIRECTION_CROSS", theia::GravityPriorErrorType::DIRECTION_CROSS)
      .export_values();

  py::enum_<theia::LossFunctionType>(m, "LossFunctionType")
      .value("TRIVIAL", theia::LossFunctionType::TRIVIAL)
      .value("HUBER", theia::LossFunctionType::HUBER)
      .value("SOFTLONE", theia::LossFunctionType::SOFTLONE)
      .value("CAUCHY", theia::LossFunctionType::CAUCHY)
      .value("ARCTAN", theia::LossFunctionType::ARCTAN)
      .value("TUKEY", theia::LossFunctionType::TUKEY)
      .export_values();

  py::enum_<theia::TrackParametrizationType>(m, "TrackParametrizationType")
      .value("XYZW", theia::TrackParametrizationType::XYZW)
      .value("XYZW_MANIFOLD", theia::TrackParametrizationType::XYZW_MANIFOLD)
      .value("INVERSE_DEPTH", theia::TrackParametrizationType::INVERSE_DEPTH)
      .export_values();

  // TwoViewBundleAdjustmentOptions
  py::class_<theia::TwoViewBundleAdjustmentOptions>(
      m, "TwoViewBundleAdjustmentOptions")
      .def(py::init<>())
      .def_readwrite("ba_options",
                     &theia::TwoViewBundleAdjustmentOptions::ba_options)
      .def_readwrite(
          "constant_camera1_intrinsics",
          &theia::TwoViewBundleAdjustmentOptions::constant_camera1_intrinsics)
      .def_readwrite(
          "constant_camera2_intrinsics",
          &theia::TwoViewBundleAdjustmentOptions::constant_camera2_intrinsics);

  py::class_<theia::BundleAdjustmentSummary>(m, "BundleAdjustmentSummary")
      .def(py::init<>())
      .def_readwrite("success", &theia::BundleAdjustmentSummary::success)
      .def_readwrite("initial_cost",
                     &theia::BundleAdjustmentSummary::initial_cost)
      .def_readwrite("final_cost", &theia::BundleAdjustmentSummary::final_cost)
      .def_readwrite("setup_time_in_seconds",
                     &theia::BundleAdjustmentSummary::setup_time_in_seconds)
      .def_readwrite("solve_time_in_seconds",
                     &theia::BundleAdjustmentSummary::solve_time_in_seconds);

  m.def("BundleAdjustPartialReconstruction",
        theia::BundleAdjustPartialReconstructionWrapper,
        py::arg("options"),
        py::arg("views_to_optimize"),
        py::arg("tracks_to_optimize"),
        py::arg("reconstruction"));
  m.def("BundleAdjustPartialViewsConstant",
        theia::BundleAdjustPartialViewsConstantWrapper,
        py::arg("options"),
        py::arg("var_view_ids"),
        py::arg("const_view_ids"),
        py::arg("reconstruction"));
  m.def("BundleAdjustReconstructionWithConstantTracks",
        theia::BundleAdjustReconstructionWithConstantTracksWrapper,
        py::arg("options"),
        py::arg("constant_track_ids"),
        py::arg("reconstruction"));
  m.def("BundleAdjustReconstructionWithRelativePoseEdges",
        theia::BundleAdjustReconstructionWithRelativePoseEdgesWrapper,
        py::arg("options"),
        py::arg("relative_pose_constraints"),
        py::arg("reconstruction"));
  m.def("BundleAdjustPartialViewsConstantWithRelativePoseEdges",
        theia::BundleAdjustPartialViewsConstantWithRelativePoseEdgesWrapper,
        py::arg("options"),
        py::arg("var_view_ids"),
        py::arg("const_view_ids"),
        py::arg("relative_pose_constraints"),
        py::arg("reconstruction"));
  m.def("BundleAdjustReconstruction",
        theia::BundleAdjustReconstructionWrapper,
        py::arg("options"),
        py::arg("reconstruction"));
  m.def("BundleAdjustRigReconstruction",
        theia::BundleAdjustRigReconstructionWrapper,
        py::arg("options"),
        py::arg("reconstruction"));
  m.def(
      "BundleAdjustBALFile",
      [](const std::string& bal_file,
         const theia::BundleAdjustmentOptions& options) {
        theia::BundleAdjustmentSummary summary;
        const bool ok = theia::BundleAdjustBALFile(bal_file, options, &summary);
        if (!ok) summary.success = false;
        return summary;
      },
      py::arg("bal_file"),
      py::arg("options"));
  m.def("BundleAdjustView",
        theia::BundleAdjustViewWrapper,
        py::arg("reconstruction"),
        py::arg("options"),
        py::arg("view_id"));
  m.def("BundleAdjustViews",
        theia::BundleAdjustViewsWrapper,
        py::arg("reconstruction"),
        py::arg("options"),
        py::arg("view_ids"));
  m.def("BundleAdjustViewWithCov",
        theia::BundleAdjustViewWithCovWrapper,
        py::arg("reconstruction"),
        py::arg("options"),
        py::arg("view_id"));
  m.def("BundleAdjustViewsWithCov",
        theia::BundleAdjustViewsWithCovWrapper,
        py::arg("reconstruction"),
        py::arg("options"),
        py::arg("view_ids"));

  m.def("BundleAdjustTrack",
        theia::BundleAdjustTrackWrapper,
        py::arg("reconstruction"),
        py::arg("options"),
        py::arg("track_id"));
  m.def("BundleAdjustTracks",
        theia::BundleAdjustTracksWrapper,
        py::arg("reconstruction"),
        py::arg("options"),
        py::arg("track_ids"));
  m.def("BundleAdjustTrackWithCov",
        theia::BundleAdjustTrackWithCovWrapper,
        py::arg("reconstruction"),
        py::arg("options"),
        py::arg("track_id"));
  m.def("BundleAdjustTracksWithCov",
        theia::BundleAdjustTracksWithCovWrapper,
        py::arg("reconstruction"),
        py::arg("options"),
        py::arg("track_ids"));
  m.def("BundleAdjustTwoViewsAngular",
        theia::BundleAdjustTwoViewsAngularWrapper,
        py::arg("options"),
        py::arg("correspondences"),
        py::arg("two_view_info_prior"));
  m.def("OptimizeRelativePositionWithKnownRotation",
        theia::OptimizeRelativePositionWithKnownRotationWrapper,
        py::arg("correspondences"),
        py::arg("rotation1"),
        py::arg("rotation2"));

  m.def("OptimizeAbsolutePoseOnNormFeatures",
        theia::OptimizeAbsolutePoseOnNormFeatures,
        py::arg("correspondences_2d_3d"),
        py::arg("rotation_init"),
        py::arg("position_init"),
        py::arg("ba_options"));

  // Bundle Adjuster
  py::class_<theia::BundleAdjuster>(m, "BundleAdjuster")
      // Not constructible from Python: the constructor takes a pointer to an
      // object which the adjuster does not own.
      .def("AddView", &theia::BundleAdjuster::AddView, py::arg("view_id"))
      .def("AddTrack", &theia::BundleAdjuster::AddTrack, py::arg("track_id"))
      .def(
          "AddInvTrack",
          [](theia::BundleAdjuster& self,
             const theia::TrackId track_id,
             const bool views_constant,
             const std::optional<std::unordered_set<theia::ViewId>>&
                 variable_views) {
            return self.AddInvTrack(
                track_id,
                views_constant,
                variable_views ? &*variable_views : nullptr);
          },
          py::arg("track_id"),
          py::arg("views_constant") = false,
          py::arg("variable_views") = py::none())
      .def("Optimize", &theia::BundleAdjuster::Optimize);
}

}  // namespace sfm
}  // namespace pytheia
