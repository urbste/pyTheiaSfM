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

void BindBundleAdjustment(nb::module_& m) {
  MakeEnum<theia::BundleAdjustmentBackend>(m, "BundleAdjustmentBackend")
      .value("GENERAL", theia::BundleAdjustmentBackend::GENERAL)
      .value("CERES", theia::BundleAdjustmentBackend::CERES)
      .value("FAST_NATIVE", theia::BundleAdjustmentBackend::FAST_NATIVE)
      .value("AUTO", theia::BundleAdjustmentBackend::AUTO)
      .export_values();
  // export_values() leaves out aliases.
  m.attr("CERES") = theia::BundleAdjustmentBackend::CERES;

  nb::class_<theia::BundleAdjustmentOptions>(m, "BundleAdjustmentOptions")
      .def(nb::init<>())
      .def_rw("loss_function_type",
                     &theia::BundleAdjustmentOptions::loss_function_type)
      .def_rw("robust_loss_width",
                     &theia::BundleAdjustmentOptions::robust_loss_width)
      .def_rw("linear_solver_type",
                     &theia::BundleAdjustmentOptions::linear_solver_type)
      .def_rw("preconditioner_type",
                     &theia::BundleAdjustmentOptions::preconditioner_type)
      .def_rw("visibility_clustering_type",
                     &theia::BundleAdjustmentOptions::visibility_clustering_type)
      .def_prop_rw("verbose",
                   BoolGetter(&theia::BundleAdjustmentOptions::verbose),
                   BoolSetter(&theia::BundleAdjustmentOptions::verbose))
      .def_prop_rw("constant_camera_orientation",
                   BoolGetter(&theia::BundleAdjustmentOptions::constant_camera_orientation),
                   BoolSetter(&theia::BundleAdjustmentOptions::constant_camera_orientation))
      .def_prop_rw("constant_camera_position",
                   BoolGetter(&theia::BundleAdjustmentOptions::constant_camera_position),
                   BoolSetter(&theia::BundleAdjustmentOptions::constant_camera_position))
      .def_rw("intrinsics_to_optimize",
                     &theia::BundleAdjustmentOptions::intrinsics_to_optimize)
      .def_rw("num_threads",
                     &theia::BundleAdjustmentOptions::num_threads)
      .def_rw("max_num_iterations",
                     &theia::BundleAdjustmentOptions::max_num_iterations)
      .def_rw(
          "max_solver_time_in_seconds",
          &theia::BundleAdjustmentOptions::max_solver_time_in_seconds)
      .def_prop_rw("use_inner_iterations",
                   BoolGetter(&theia::BundleAdjustmentOptions::use_inner_iterations),
                   BoolSetter(&theia::BundleAdjustmentOptions::use_inner_iterations))
      .def_rw("function_tolerance",
                     &theia::BundleAdjustmentOptions::function_tolerance)
      .def_rw("gradient_tolerance",
                     &theia::BundleAdjustmentOptions::gradient_tolerance)
      .def_rw("parameter_tolerance",
                     &theia::BundleAdjustmentOptions::parameter_tolerance)
      .def_rw("max_trust_region_radius",
                     &theia::BundleAdjustmentOptions::max_trust_region_radius)
      .def_prop_rw("use_position_priors",
                   BoolGetter(&theia::BundleAdjustmentOptions::use_position_priors),
                   BoolSetter(&theia::BundleAdjustmentOptions::use_position_priors))
      .def_prop_rw("use_orientation_priors",
                   BoolGetter(&theia::BundleAdjustmentOptions::use_orientation_priors),
                   BoolSetter(&theia::BundleAdjustmentOptions::use_orientation_priors))
      .def_prop_rw("use_gravity_priors",
                   BoolGetter(&theia::BundleAdjustmentOptions::use_gravity_priors),
                   BoolSetter(&theia::BundleAdjustmentOptions::use_gravity_priors))
      .def_rw("gravity_prior_error_type",
                     &theia::BundleAdjustmentOptions::gravity_prior_error_type)
      .def_rw("gravity_world_direction",
                     &theia::BundleAdjustmentOptions::gravity_world_direction)
      .def_prop_rw("use_depth_priors",
                   BoolGetter(&theia::BundleAdjustmentOptions::use_depth_priors),
                   BoolSetter(&theia::BundleAdjustmentOptions::use_depth_priors))
      .def_prop_rw("orthographic_camera",
                   BoolGetter(&theia::BundleAdjustmentOptions::orthographic_camera),
                   BoolSetter(&theia::BundleAdjustmentOptions::orthographic_camera))
      .def_prop_rw("analytic_jacobians",
                   BoolGetter(&theia::BundleAdjustmentOptions::analytic_jacobians),
                   BoolSetter(&theia::BundleAdjustmentOptions::analytic_jacobians))
      .def_prop_rw("use_homogeneous_point_parametrization",
                   BoolGetter(&theia::BundleAdjustmentOptions::
                                  use_homogeneous_point_parametrization),
                   BoolSetter(&theia::BundleAdjustmentOptions::
                                  use_homogeneous_point_parametrization))
      .def_rw("robust_loss_width_depth_prior",
                     &theia::BundleAdjustmentOptions::robust_loss_width_depth_prior)
      .def_prop_rw("use_point_priors",
                   BoolGetter(&theia::BundleAdjustmentOptions::use_point_priors),
                   BoolSetter(&theia::BundleAdjustmentOptions::use_point_priors))
      .def_rw("robust_loss_width_point_prior",
                     &theia::BundleAdjustmentOptions::
                         robust_loss_width_point_prior)
      .def_prop_rw("use_inverse_depth_parametrization",
                   BoolGetter(&theia::BundleAdjustmentOptions::use_inverse_depth_parametrization),
                   BoolSetter(&theia::BundleAdjustmentOptions::use_inverse_depth_parametrization))
      .def_prop_rw("use_mixed_precision_solves",
                   BoolGetter(&theia::BundleAdjustmentOptions::use_mixed_precision_solves),
                   BoolSetter(&theia::BundleAdjustmentOptions::use_mixed_precision_solves))
      .def_rw("max_num_refinement_iterations",
                     &theia::BundleAdjustmentOptions::max_num_refinement_iterations)
      .def_rw("dense_linear_algebra_library_type",
                     &theia::BundleAdjustmentOptions::dense_linear_algebra_library_type)
      .def_rw("sparse_linear_algebra_library_type",
                     &theia::BundleAdjustmentOptions::sparse_linear_algebra_library_type)
      .def_prop_rw("optimize_for_forward_facing_trajectory",
                   BoolGetter(&theia::BundleAdjustmentOptions::optimize_for_forward_facing_trajectory),
                   BoolSetter(&theia::BundleAdjustmentOptions::optimize_for_forward_facing_trajectory))
      .def_rw("backend", &theia::BundleAdjustmentOptions::backend)
      .def_rw("fast_ba_max_avg_bandwidth",
                     &theia::BundleAdjustmentOptions::fast_ba_max_avg_bandwidth);

  // Bundle Adjustment
  // Expose native optimization solver enums to configure solver from Python.
  MakeEnum<theia::opt::LinearSolverType>(m, "LinearSolverType")
      .value("DENSE_QR", theia::opt::LinearSolverType::DENSE_QR)
      .value("DENSE_NORMAL_CHOLESKY", theia::opt::LinearSolverType::DENSE_NORMAL_CHOLESKY)
      .value("DENSE_SCHUR", theia::opt::LinearSolverType::DENSE_SCHUR)
      .value("SPARSE_NORMAL_CHOLESKY", theia::opt::LinearSolverType::SPARSE_NORMAL_CHOLESKY)
      .value("SPARSE_SCHUR", theia::opt::LinearSolverType::SPARSE_SCHUR)
      .value("ITERATIVE_SCHUR", theia::opt::LinearSolverType::ITERATIVE_SCHUR)
      .value("CGNR", theia::opt::LinearSolverType::CGNR)
      .export_values();

  MakeEnum<theia::opt::PreconditionerType>(m, "PreconditionerType")
      .value("IDENTITY", theia::opt::PreconditionerType::IDENTITY)
      .value("JACOBI", theia::opt::PreconditionerType::JACOBI)
      .value("SCHUR_JACOBI", theia::opt::PreconditionerType::SCHUR_JACOBI)
      .value("CLUSTER_JACOBI", theia::opt::PreconditionerType::CLUSTER_JACOBI)
      .value("CLUSTER_TRIDIAGONAL", theia::opt::PreconditionerType::CLUSTER_TRIDIAGONAL)
      .export_values();

  MakeEnum<theia::opt::VisibilityClusteringType>(m, "VisibilityClusteringType")
      .value("SINGLE_LINKAGE", theia::opt::VisibilityClusteringType::SINGLE_LINKAGE)
      .value("CANONICAL_VIEWS", theia::opt::VisibilityClusteringType::CANONICAL_VIEWS)
      .export_values();

  MakeEnum<theia::opt::DenseLinearAlgebraLibraryType>(m, "DenseLinearAlgebraLibraryType")
      .value("EIGEN", theia::opt::DenseLinearAlgebraLibraryType::EIGEN)
      .value("LAPACK", theia::opt::DenseLinearAlgebraLibraryType::LAPACK)
      .export_values();

  MakeEnum<theia::opt::SparseLinearAlgebraLibraryType>(m, "SparseLinearAlgebraLibraryType")
      .value("SUITE_SPARSE", theia::opt::SparseLinearAlgebraLibraryType::SUITE_SPARSE)
      .value("EIGEN_SPARSE", theia::opt::SparseLinearAlgebraLibraryType::EIGEN_SPARSE)
      .value("ACCELERATE_SPARSE", theia::opt::SparseLinearAlgebraLibraryType::ACCELERATE_SPARSE)
      .export_values();

  MakeEnum<theia::OptimizeIntrinsicsType>(m, "OptimizeIntrinsicsType")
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

  MakeEnum<theia::GravityPriorErrorType>(m, "GravityPriorErrorType")
      .value("VECTOR_DIFF", theia::GravityPriorErrorType::VECTOR_DIFF)
      .value("DIRECTION_CROSS", theia::GravityPriorErrorType::DIRECTION_CROSS)
      .export_values();

  MakeEnum<theia::LossFunctionType>(m, "LossFunctionType")
      .value("TRIVIAL", theia::LossFunctionType::TRIVIAL)
      .value("HUBER", theia::LossFunctionType::HUBER)
      .value("SOFTLONE", theia::LossFunctionType::SOFTLONE)
      .value("CAUCHY", theia::LossFunctionType::CAUCHY)
      .value("ARCTAN", theia::LossFunctionType::ARCTAN)
      .value("TUKEY", theia::LossFunctionType::TUKEY)
      .export_values();

  MakeEnum<theia::TrackParametrizationType>(m, "TrackParametrizationType")
      .value("XYZW", theia::TrackParametrizationType::XYZW)
      .value("XYZW_MANIFOLD", theia::TrackParametrizationType::XYZW_MANIFOLD)
      .value("INVERSE_DEPTH", theia::TrackParametrizationType::INVERSE_DEPTH)
      .export_values();

  // TwoViewBundleAdjustmentOptions
  nb::class_<theia::TwoViewBundleAdjustmentOptions>(
      m, "TwoViewBundleAdjustmentOptions")
      .def(nb::init<>())
      .def_rw("ba_options",
                     &theia::TwoViewBundleAdjustmentOptions::ba_options)
      .def_prop_rw("constant_camera1_intrinsics",
                   BoolGetter(&theia::TwoViewBundleAdjustmentOptions::constant_camera1_intrinsics),
                   BoolSetter(&theia::TwoViewBundleAdjustmentOptions::constant_camera1_intrinsics))
      .def_prop_rw("constant_camera2_intrinsics",
                   BoolGetter(&theia::TwoViewBundleAdjustmentOptions::constant_camera2_intrinsics),
                   BoolSetter(&theia::TwoViewBundleAdjustmentOptions::constant_camera2_intrinsics));

  nb::class_<theia::BundleAdjustmentSummary>(m, "BundleAdjustmentSummary")
      .def(nb::init<>())
      .def_prop_rw("success",
                   BoolGetter(&theia::BundleAdjustmentSummary::success),
                   BoolSetter(&theia::BundleAdjustmentSummary::success))
      .def_rw("initial_cost",
                     &theia::BundleAdjustmentSummary::initial_cost)
      .def_rw("final_cost", &theia::BundleAdjustmentSummary::final_cost)
      .def_rw("setup_time_in_seconds",
                     &theia::BundleAdjustmentSummary::setup_time_in_seconds)
      .def_rw("solve_time_in_seconds",
                     &theia::BundleAdjustmentSummary::solve_time_in_seconds)
      .def_rw("num_iterations",
              &theia::BundleAdjustmentSummary::num_iterations);

  m.def("BundleAdjustPartialReconstruction",
        theia::BundleAdjustPartialReconstructionWrapper,
        nb::arg("options"),
        nb::arg("views_to_optimize"),
        nb::arg("tracks_to_optimize"),
        nb::arg("reconstruction"), ReleaseGil());
  m.def("BundleAdjustPartialViewsConstant",
        theia::BundleAdjustPartialViewsConstantWrapper,
        nb::arg("options"),
        nb::arg("var_view_ids"),
        nb::arg("const_view_ids"),
        nb::arg("reconstruction"), ReleaseGil());
  m.def("BundleAdjustReconstructionWithConstantTracks",
        theia::BundleAdjustReconstructionWithConstantTracksWrapper,
        nb::arg("options"),
        nb::arg("constant_track_ids"),
        nb::arg("reconstruction"), ReleaseGil());
  m.def("BundleAdjustReconstructionWithRelativePoseEdges",
        theia::BundleAdjustReconstructionWithRelativePoseEdgesWrapper,
        nb::arg("options"),
        nb::arg("relative_pose_constraints"),
        nb::arg("reconstruction"), ReleaseGil());
  m.def("BundleAdjustPartialViewsConstantWithRelativePoseEdges",
        theia::BundleAdjustPartialViewsConstantWithRelativePoseEdgesWrapper,
        nb::arg("options"),
        nb::arg("var_view_ids"),
        nb::arg("const_view_ids"),
        nb::arg("relative_pose_constraints"),
        nb::arg("reconstruction"), ReleaseGil());
  m.def("BundleAdjustReconstruction",
        theia::BundleAdjustReconstructionWrapper,
        nb::arg("options"),
        nb::arg("reconstruction"), ReleaseGil());
  m.def("BundleAdjustRigReconstruction",
        theia::BundleAdjustRigReconstructionWrapper,
        nb::arg("options"),
        nb::arg("reconstruction"), ReleaseGil());
  m.def(
      "BundleAdjustBALFile",
      [](const std::string& bal_file,
         const theia::BundleAdjustmentOptions& options) {
        theia::BundleAdjustmentSummary summary;
        const bool ok = theia::BundleAdjustBALFile(bal_file, options, &summary);
        if (!ok) summary.success = false;
        return summary;
      },
      nb::arg("bal_file"),
      nb::arg("options"), ReleaseGil());
  m.def("BundleAdjustView",
        theia::BundleAdjustViewWrapper,
        nb::arg("reconstruction"),
        nb::arg("options"),
        nb::arg("view_id"), ReleaseGil());
  m.def("BundleAdjustViews",
        theia::BundleAdjustViewsWrapper,
        nb::arg("reconstruction"),
        nb::arg("options"),
        nb::arg("view_ids"), ReleaseGil());
  m.def("BundleAdjustViewWithCov",
        theia::BundleAdjustViewWithCovWrapper,
        nb::arg("reconstruction"),
        nb::arg("options"),
        nb::arg("view_id"), ReleaseGil());
  m.def("BundleAdjustViewsWithCov",
        theia::BundleAdjustViewsWithCovWrapper,
        nb::arg("reconstruction"),
        nb::arg("options"),
        nb::arg("view_ids"), ReleaseGil());

  m.def("BundleAdjustTrack",
        theia::BundleAdjustTrackWrapper,
        nb::arg("reconstruction"),
        nb::arg("options"),
        nb::arg("track_id"), ReleaseGil());
  m.def("BundleAdjustTracks",
        theia::BundleAdjustTracksWrapper,
        nb::arg("reconstruction"),
        nb::arg("options"),
        nb::arg("track_ids"), ReleaseGil());
  m.def("BundleAdjustTrackWithCov",
        theia::BundleAdjustTrackWithCovWrapper,
        nb::arg("reconstruction"),
        nb::arg("options"),
        nb::arg("track_id"), ReleaseGil());
  m.def("BundleAdjustTracksWithCov",
        theia::BundleAdjustTracksWithCovWrapper,
        nb::arg("reconstruction"),
        nb::arg("options"),
        nb::arg("track_ids"), ReleaseGil());
  m.def("BundleAdjustTwoViewsAngular",
        theia::BundleAdjustTwoViewsAngularWrapper,
        nb::arg("options"),
        nb::arg("correspondences"),
        nb::arg("two_view_info_prior"), ReleaseGil());
  m.def("OptimizeRelativePositionWithKnownRotation",
        theia::OptimizeRelativePositionWithKnownRotationWrapper,
        nb::arg("correspondences"),
        nb::arg("rotation1"),
        nb::arg("rotation2"), ReleaseGil());

  m.def("OptimizeAbsolutePoseOnNormFeatures",
        theia::OptimizeAbsolutePoseOnNormFeatures,
        nb::arg("correspondences_2d_3d"),
        nb::arg("rotation_init"),
        nb::arg("position_init"),
        nb::arg("ba_options"), ReleaseGil());

  // Bundle Adjuster
  nb::class_<theia::BundleAdjuster>(m, "BundleAdjuster")
      // The adjuster does not own the reconstruction: keep it alive as long as
      // the adjuster (argument 1 is self, 3 is the reconstruction).
      .def(nb::init<const theia::BundleAdjustmentOptions&,
                    theia::Reconstruction*>(),
           nb::arg("options"),
           nb::arg("reconstruction"),
           nb::keep_alive<1, 3>(),
           "Adds nothing yet: call AddView() for all views, then AddTrack(), "
           "then Optimize() once. The ids must exist in the reconstruction (an "
           "unknown id raises RuntimeError). Do not remove views or tracks from "
           "the reconstruction while the adjuster is in use.")
      .def("AddView", &theia::BundleAdjuster::AddView, nb::arg("view_id"))
      .def("AddTrack", &theia::BundleAdjuster::AddTrack, nb::arg("track_id"))
      .def(
          "AddInvTrack",
          [](theia::BundleAdjuster& self,
             const theia::TrackId track_id,
             Bool views_constant,
             const std::optional<std::unordered_set<theia::ViewId>>&
                 variable_views) {
            return self.AddInvTrack(
                track_id,
                views_constant,
                variable_views ? &*variable_views : nullptr);
          },
          nb::arg("track_id"),
          nb::arg("views_constant") = false,
          nb::arg("variable_views") = nb::none())
      .def("Optimize", &theia::BundleAdjuster::Optimize, ReleaseGil());
}

}  // namespace sfm
}  // namespace pytheia
