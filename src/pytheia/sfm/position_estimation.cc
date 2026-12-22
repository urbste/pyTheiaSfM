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

#include "theia/sfm/global_pose_estimation/LiGT_position_estimator.h"
#include "theia/sfm/global_pose_estimation/art_position_estimator.h"
#include "theia/sfm/global_pose_estimation/global_pose_estimation_wrapper.h"
#include "theia/sfm/global_pose_estimation/glomap_position_estimator.h"
#include "theia/sfm/global_pose_estimation/least_unsquared_deviation_position_estimator.h"
#include "theia/sfm/global_pose_estimation/linear_position_estimator.h"
#include "theia/sfm/global_pose_estimation/nonlinear_position_estimator.h"
#include "theia/sfm/global_pose_estimation/position_estimator.h"
#include "theia/sfm/reconstruction.h"

namespace pytheia {
namespace sfm {

void BindPositionEstimation(py::module& m) {
  // Global SfM
  m.def("ComputeTripletBaselineRatios",
        theia::ComputeTripletBaselineRatiosWrapper,
        py::arg("triplet"),
        py::arg("feature1"),
        py::arg("feature2"),
        py::arg("feature3"));

  // Global position estimator options
  py::class_<theia::PositionEstimator>(m, "PositionEstimator");

  py::class_<theia::LinearPositionEstimator::Options>(
      m, "LinearPositionEstimatorOptions")
      .def(py::init<>())
      .def_readwrite("num_threads",
                     &theia::LinearPositionEstimator::Options::num_threads)
      .def_readwrite(
          "max_power_iterations",
          &theia::LinearPositionEstimator::Options::max_power_iterations)
      .def_readwrite(
          "eigensolver_threshold",
          &theia::LinearPositionEstimator::Options::eigensolver_threshold);

  // Global Position Estimators
  py::class_<theia::LinearPositionEstimator, theia::PositionEstimator>(
      m, "LinearPositionEstimator")
      .def(py::init<const theia::LinearPositionEstimator::Options&,
                    const theia::Reconstruction&>(),
           py::arg("options"),
           py::arg("reconstruction"))
      .def("EstimatePositions",
           &theia::LinearPositionEstimator::EstimatePositionsWrapper,
           py::arg("view_pairs"),
           py::arg("orientation"));

  py::class_<theia::NonlinearPositionEstimator::Options>(
      m, "NonlinearPositionEstimatorOptions")
      .def(py::init<>())
      .def_readwrite("num_threads",
                     &theia::NonlinearPositionEstimator::Options::num_threads)
      .def_readwrite(
          "max_num_iterations",
          &theia::NonlinearPositionEstimator::Options::max_num_iterations)
      .def_readwrite(
          "robust_loss_width",
          &theia::NonlinearPositionEstimator::Options::robust_loss_width)
      .def_readwrite(
          "min_num_points_per_view",
          &theia::NonlinearPositionEstimator::Options::min_num_points_per_view)
      .def_readwrite(
          "point_to_camera_weight",
          &theia::NonlinearPositionEstimator::Options::point_to_camera_weight)
      // Deprecated aliases kept for backward compatibility.
      .def_readwrite(
          "max_power_iterations",
          &theia::NonlinearPositionEstimator::Options::max_num_iterations)
      .def_readwrite(
          "eigensolver_threshold",
          &theia::NonlinearPositionEstimator::Options::robust_loss_width);

  py::class_<theia::NonlinearPositionEstimator, theia::PositionEstimator>(
      m, "NonlinearPositionEstimator")
      .def(py::init<const theia::NonlinearPositionEstimator::Options&,
                    const theia::Reconstruction&>(),
           py::arg("options"),
           py::arg("reconstruction"))
      .def("EstimatePositions",
           &theia::NonlinearPositionEstimator::EstimatePositionsWrapper,
           py::arg("view_pairs"),
           py::arg("orientation"))
      .def("EstimateRemainingPositionsInRecon",
           &theia::NonlinearPositionEstimator::
               EstimateRemainingPositionsInReconWrapper,
           py::arg("fixed_views"),
           py::arg("views_in_subrecon"),
           py::arg("view_pairs_sub_recon"));

  py::class_<theia::LeastUnsquaredDeviationPositionEstimator::Options>(
      m, "LeastUnsquaredDeviationPositionEstimatorOptions")
      .def(py::init<>())
      .def_readwrite("max_num_iterations",
                     &theia::LeastUnsquaredDeviationPositionEstimator::Options::
                         max_num_iterations)
      .def_readwrite("max_num_reweighted_iterations",
                     &theia::LeastUnsquaredDeviationPositionEstimator::Options::
                         max_num_reweighted_iterations)
      .def_readwrite("convergence_criterion",
                     &theia::LeastUnsquaredDeviationPositionEstimator::Options::
                         convergence_criterion)
      .def_readwrite("use_scale_estimates",
                     &theia::LeastUnsquaredDeviationPositionEstimator::Options::
                         use_scale_estimates)
      .def_readwrite("min_valid_scale_estimate",
                     &theia::LeastUnsquaredDeviationPositionEstimator::Options::
                         min_valid_scale_estimate);

  py::class_<theia::LeastUnsquaredDeviationPositionEstimator,
             theia::PositionEstimator>(
      m, "LeastUnsquaredDeviationPositionEstimator")
      .def(py::init<theia::LeastUnsquaredDeviationPositionEstimator::Options>(),
           py::arg("options"))
      .def("EstimatePositions",
           &theia::LeastUnsquaredDeviationPositionEstimator::
               EstimatePositionsWrapper,
           py::arg("view_pairs"),
           py::arg("orientation"));

  py::class_<theia::LiGTPositionEstimator::Options>(
      m, "LiGTPositionEstimatorOptions")
      .def(py::init<>())
      .def_readwrite("num_threads",
                     &theia::LiGTPositionEstimator::Options::num_threads)
      .def_readwrite(
          "max_power_iterations",
          &theia::LiGTPositionEstimator::Options::max_power_iterations)
      .def_readwrite(
          "eigensolver_threshold",
          &theia::LiGTPositionEstimator::Options::eigensolver_threshold)
      .def_readwrite("max_num_views_svd",
                     &theia::LiGTPositionEstimator::Options::max_num_views_svd)
      .def_readwrite(
          "normalize_constraints",
          &theia::LiGTPositionEstimator::Options::normalize_constraints)
      .def_readwrite(
          "num_irls_iterations",
          &theia::LiGTPositionEstimator::Options::num_irls_iterations)
      .def_readwrite(
          "irls_scale_multiplier",
          &theia::LiGTPositionEstimator::Options::irls_scale_multiplier)
      .def_readwrite(
          "irls_convergence_threshold",
          &theia::LiGTPositionEstimator::Options::irls_convergence_threshold)
      .def_readwrite(
          "use_scale_constraint",
          &theia::LiGTPositionEstimator::Options::use_scale_constraint)
      .def_readwrite(
          "min_tracks_per_view",
          &theia::LiGTPositionEstimator::Options::min_tracks_per_view);

  py::class_<theia::LiGTPositionEstimator, theia::PositionEstimator>(
      m, "LiGTPositionEstimator")
      .def(py::init<const theia::LiGTPositionEstimator::Options&,
                    const theia::Reconstruction&>(),
           py::arg("options"),
           py::arg("reconstruction"))
      .def("EstimatePositions",
           &theia::LiGTPositionEstimator::EstimatePositionsWrapper,
           py::arg("view_pairs"),
           py::arg("orientation"));

  py::class_<theia::ARTPositionEstimator::Options>(
      m, "ARTPositionEstimatorOptions")
      .def(py::init<>())
      .def_readwrite("num_threads",
                     &theia::ARTPositionEstimator::Options::num_threads)
      .def_readwrite(
          "min_tracks_per_triplet",
          &theia::ARTPositionEstimator::Options::min_tracks_per_triplet)
      .def_readwrite(
          "min_tracks_per_triplet_fallback",
          &theia::ARTPositionEstimator::Options::min_tracks_per_triplet_fallback)
      .def_readwrite(
          "num_coverage_rounds",
          &theia::ARTPositionEstimator::Options::num_coverage_rounds)
      .def_readwrite(
          "num_robust_samples",
          &theia::ARTPositionEstimator::Options::num_robust_samples)
      .def_readwrite(
          "min_bridge_tracks",
          &theia::ARTPositionEstimator::Options::min_bridge_tracks)
      .def_readwrite(
          "use_track_covisibility_triplets",
          &theia::ARTPositionEstimator::Options::use_track_covisibility_triplets)
      .def_readwrite(
          "max_tracks_per_triplet",
          &theia::ARTPositionEstimator::Options::max_tracks_per_triplet)
      .def_readwrite(
          "max_triplets_per_view",
          &theia::ARTPositionEstimator::Options::max_triplets_per_view)
      .def_readwrite("max_eigen_ratio",
                     &theia::ARTPositionEstimator::Options::max_eigen_ratio)
      .def_readwrite(
          "min_c_conditioning",
          &theia::ARTPositionEstimator::Options::min_c_conditioning)
      .def_readwrite(
          "num_obs_filter_iterations",
          &theia::ARTPositionEstimator::Options::num_obs_filter_iterations)
      .def_readwrite("obs_mad_factor",
                     &theia::ARTPositionEstimator::Options::obs_mad_factor)
      .def_readwrite("triplet_conf_factor",
                     &theia::ARTPositionEstimator::Options::triplet_conf_factor)
      .def_readwrite("num_irls_iterations",
                     &theia::ARTPositionEstimator::Options::num_irls_iterations)
      .def_readwrite(
          "irls_scale_multiplier",
          &theia::ARTPositionEstimator::Options::irls_scale_multiplier)
      .def_readwrite("irls_scale",
                     &theia::ARTPositionEstimator::Options::irls_scale)
      .def_readwrite(
          "irls_convergence_threshold",
          &theia::ARTPositionEstimator::Options::irls_convergence_threshold);

  py::class_<theia::ARTPositionEstimator, theia::PositionEstimator>(
      m, "ARTPositionEstimator")
      .def(py::init<const theia::ARTPositionEstimator::Options&,
                    const theia::Reconstruction&>(),
           py::arg("options"),
           py::arg("reconstruction"))
      .def("EstimatePositions",
           &theia::ARTPositionEstimator::EstimatePositionsWrapper,
           py::arg("view_pairs"),
           py::arg("orientation"));

  py::class_<theia::GlomapPositionEstimator::Options>(
      m, "GlomapPositionEstimatorOptions")
      .def(py::init<>())
      .def_readwrite("num_threads",
                     &theia::GlomapPositionEstimator::Options::num_threads)
      .def_readwrite(
          "max_num_iterations",
          &theia::GlomapPositionEstimator::Options::max_num_iterations)
      .def_readwrite("robust_loss_width",
                     &theia::GlomapPositionEstimator::Options::robust_loss_width)
      .def_readwrite("min_track_length",
                     &theia::GlomapPositionEstimator::Options::min_track_length)
      .def_readwrite("max_num_tracks",
                     &theia::GlomapPositionEstimator::Options::max_num_tracks)
      .def_readwrite("write_points_to_reconstruction",
                     &theia::GlomapPositionEstimator::Options::
                         write_points_to_reconstruction)
      .def_readwrite("use_pairwise_scale_priors",
                     &theia::GlomapPositionEstimator::Options::
                         use_pairwise_scale_priors)
      .def_readwrite("pairwise_scale_prior_weight",
                     &theia::GlomapPositionEstimator::Options::
                         pairwise_scale_prior_weight);

  py::class_<theia::GlomapPositionEstimator, theia::PositionEstimator>(
      m, "GlomapPositionEstimator")
      .def(py::init<const theia::GlomapPositionEstimator::Options&,
                    theia::Reconstruction*>(),
           py::arg("options"),
           py::arg("reconstruction"))
      .def("EstimatePositions",
           &theia::GlomapPositionEstimator::EstimatePositionsWrapper,
           py::arg("view_pairs"),
           py::arg("orientations"));
}

}  // namespace sfm
}  // namespace pytheia
