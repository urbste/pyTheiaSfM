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
#include "theia/sfm/feature.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/view_triplet.h"

namespace pytheia {
namespace sfm {

void BindPositionEstimation(nb::module_& m) {
  // Global SfM
  nb::class_<theia::ViewTriplet>(m, "ViewTriplet")
      .def("__init__",
           [](theia::ViewTriplet* self) { new (self) theia::ViewTriplet{}; })
      .def_prop_rw(
          "view_ids",
          [](const theia::ViewTriplet& triplet) {
            return std::make_tuple(triplet.view_ids[0],
                                   triplet.view_ids[1],
                                   triplet.view_ids[2]);
          },
          [](theia::ViewTriplet& triplet,
             const std::tuple<theia::ViewId, theia::ViewId, theia::ViewId>&
                 view_ids) {
            std::tie(triplet.view_ids[0],
                     triplet.view_ids[1],
                     triplet.view_ids[2]) = view_ids;
          })
      .def_rw("info_one_two", &theia::ViewTriplet::info_one_two)
      .def_rw("info_one_three", &theia::ViewTriplet::info_one_three)
      .def_rw("info_two_three", &theia::ViewTriplet::info_two_three);

  m.def("ComputeTripletBaselineRatios",
        [](const theia::ViewTriplet& triplet,
           const std::vector<theia::Feature>& feature1,
           const std::vector<theia::Feature>& feature2,
           const std::vector<theia::Feature>& feature3) {
          if (feature1.size() != feature2.size() ||
              feature1.size() != feature3.size()) {
            throw nb::value_error(
                "feature1, feature2 and feature3 must have the same length.");
          }
          return theia::ComputeTripletBaselineRatiosWrapper(
              triplet, feature1, feature2, feature3);
        },
        nb::arg("triplet"),
        nb::arg("feature1"),
        nb::arg("feature2"),
        nb::arg("feature3"));

  // Global position estimator options
  nb::class_<theia::PositionEstimator>(m, "PositionEstimator");

  nb::class_<theia::LinearPositionEstimator::Options>(
      m, "LinearPositionEstimatorOptions")
      .def(nb::init<>())
      .def_rw("num_threads",
                     &theia::LinearPositionEstimator::Options::num_threads)
      .def_rw(
          "max_power_iterations",
          &theia::LinearPositionEstimator::Options::max_power_iterations)
      .def_rw(
          "eigensolver_threshold",
          &theia::LinearPositionEstimator::Options::eigensolver_threshold);

  // Global Position Estimators
  nb::class_<theia::LinearPositionEstimator, theia::PositionEstimator>(
      m, "LinearPositionEstimator")
      .def(nb::init<const theia::LinearPositionEstimator::Options&,
                    const theia::Reconstruction&>(),
           nb::keep_alive<1, 3>(),
           nb::arg("options"),
           nb::arg("reconstruction"))
      .def("EstimatePositions",
           &theia::LinearPositionEstimator::EstimatePositionsWrapper,
           nb::arg("view_pairs"),
           nb::arg("orientation"), ReleaseGil());

  nb::class_<theia::NonlinearPositionEstimator::Options>(
      m, "NonlinearPositionEstimatorOptions")
      .def(nb::init<>())
      .def_rw("num_threads",
                     &theia::NonlinearPositionEstimator::Options::num_threads)
      .def_rw(
          "max_num_iterations",
          &theia::NonlinearPositionEstimator::Options::max_num_iterations)
      .def_rw(
          "robust_loss_width",
          &theia::NonlinearPositionEstimator::Options::robust_loss_width)
      .def_rw(
          "min_num_points_per_view",
          &theia::NonlinearPositionEstimator::Options::min_num_points_per_view)
      .def_rw(
          "point_to_camera_weight",
          &theia::NonlinearPositionEstimator::Options::point_to_camera_weight)
      // Deprecated aliases kept for backward compatibility.
      .def_rw(
          "max_power_iterations",
          &theia::NonlinearPositionEstimator::Options::max_num_iterations)
      .def_rw(
          "eigensolver_threshold",
          &theia::NonlinearPositionEstimator::Options::robust_loss_width);

  nb::class_<theia::NonlinearPositionEstimator, theia::PositionEstimator>(
      m, "NonlinearPositionEstimator")
      .def(nb::init<const theia::NonlinearPositionEstimator::Options&,
                    const theia::Reconstruction&>(),
           nb::keep_alive<1, 3>(),
           nb::arg("options"),
           nb::arg("reconstruction"))
      .def("EstimatePositions",
           &theia::NonlinearPositionEstimator::EstimatePositionsWrapper,
           nb::arg("view_pairs"),
           nb::arg("orientation"), ReleaseGil())
      .def("EstimateRemainingPositionsInRecon",
           &theia::NonlinearPositionEstimator::
               EstimateRemainingPositionsInReconWrapper,
           nb::arg("fixed_views"),
           nb::arg("views_in_subrecon"),
           nb::arg("view_pairs_sub_recon"), ReleaseGil());

  nb::class_<theia::LeastUnsquaredDeviationPositionEstimator::Options>(
      m, "LeastUnsquaredDeviationPositionEstimatorOptions")
      .def(nb::init<>())
      .def_rw("max_num_iterations",
                     &theia::LeastUnsquaredDeviationPositionEstimator::Options::
                         max_num_iterations)
      .def_rw("max_num_reweighted_iterations",
                     &theia::LeastUnsquaredDeviationPositionEstimator::Options::
                         max_num_reweighted_iterations)
      .def_rw("convergence_criterion",
                     &theia::LeastUnsquaredDeviationPositionEstimator::Options::
                         convergence_criterion)
      .def_prop_rw("use_scale_estimates",
                   BoolGetter(&theia::LeastUnsquaredDeviationPositionEstimator::Options::
                                  use_scale_estimates),
                   BoolSetter(&theia::LeastUnsquaredDeviationPositionEstimator::Options::
                                  use_scale_estimates))
      .def_rw("min_valid_scale_estimate",
                     &theia::LeastUnsquaredDeviationPositionEstimator::Options::
                         min_valid_scale_estimate);

  nb::class_<theia::LeastUnsquaredDeviationPositionEstimator,
             theia::PositionEstimator>(
      m, "LeastUnsquaredDeviationPositionEstimator")
      .def(nb::init<theia::LeastUnsquaredDeviationPositionEstimator::Options>(),
           nb::arg("options"))
      .def("EstimatePositions",
           &theia::LeastUnsquaredDeviationPositionEstimator::
               EstimatePositionsWrapper,
           nb::arg("view_pairs"),
           nb::arg("orientation"), ReleaseGil());

  nb::class_<theia::LiGTPositionEstimator::Options>(
      m, "LiGTPositionEstimatorOptions")
      .def(nb::init<>())
      .def_rw("num_threads",
                     &theia::LiGTPositionEstimator::Options::num_threads)
      .def_rw(
          "max_power_iterations",
          &theia::LiGTPositionEstimator::Options::max_power_iterations)
      .def_rw(
          "eigensolver_threshold",
          &theia::LiGTPositionEstimator::Options::eigensolver_threshold)
      .def_rw("max_num_views_svd",
                     &theia::LiGTPositionEstimator::Options::max_num_views_svd)
      .def_prop_rw("normalize_constraints",
                   BoolGetter(&theia::LiGTPositionEstimator::Options::normalize_constraints),
                   BoolSetter(&theia::LiGTPositionEstimator::Options::normalize_constraints))
      .def_rw(
          "num_irls_iterations",
          &theia::LiGTPositionEstimator::Options::num_irls_iterations)
      .def_rw(
          "irls_scale_multiplier",
          &theia::LiGTPositionEstimator::Options::irls_scale_multiplier)
      .def_rw(
          "irls_convergence_threshold",
          &theia::LiGTPositionEstimator::Options::irls_convergence_threshold)
      .def_prop_rw("use_scale_constraint",
                   BoolGetter(&theia::LiGTPositionEstimator::Options::use_scale_constraint),
                   BoolSetter(&theia::LiGTPositionEstimator::Options::use_scale_constraint))
      .def_rw(
          "min_tracks_per_view",
          &theia::LiGTPositionEstimator::Options::min_tracks_per_view);

  nb::class_<theia::LiGTPositionEstimator, theia::PositionEstimator>(
      m, "LiGTPositionEstimator")
      .def(nb::init<const theia::LiGTPositionEstimator::Options&,
                    const theia::Reconstruction&>(),
           nb::keep_alive<1, 3>(),
           nb::arg("options"),
           nb::arg("reconstruction"))
      .def("EstimatePositions",
           &theia::LiGTPositionEstimator::EstimatePositionsWrapper,
           nb::arg("view_pairs"),
           nb::arg("orientation"), ReleaseGil());

  nb::class_<theia::ARTPositionEstimator::Options>(
      m, "ARTPositionEstimatorOptions")
      .def(nb::init<>())
      .def_rw("num_threads",
                     &theia::ARTPositionEstimator::Options::num_threads)
      .def_rw(
          "min_tracks_per_triplet",
          &theia::ARTPositionEstimator::Options::min_tracks_per_triplet)
      .def_rw(
          "min_tracks_per_triplet_fallback",
          &theia::ARTPositionEstimator::Options::min_tracks_per_triplet_fallback)
      .def_rw(
          "num_coverage_rounds",
          &theia::ARTPositionEstimator::Options::num_coverage_rounds)
      .def_rw(
          "num_robust_samples",
          &theia::ARTPositionEstimator::Options::num_robust_samples)
      .def_rw(
          "min_bridge_tracks",
          &theia::ARTPositionEstimator::Options::min_bridge_tracks)
      .def_prop_rw("use_track_covisibility_triplets",
                   BoolGetter(&theia::ARTPositionEstimator::Options::use_track_covisibility_triplets),
                   BoolSetter(&theia::ARTPositionEstimator::Options::use_track_covisibility_triplets))
      .def_rw(
          "max_tracks_per_triplet",
          &theia::ARTPositionEstimator::Options::max_tracks_per_triplet)
      .def_rw(
          "max_triplets_per_view",
          &theia::ARTPositionEstimator::Options::max_triplets_per_view)
      .def_rw("max_eigen_ratio",
                     &theia::ARTPositionEstimator::Options::max_eigen_ratio)
      .def_rw(
          "min_c_conditioning",
          &theia::ARTPositionEstimator::Options::min_c_conditioning)
      .def_rw(
          "num_obs_filter_iterations",
          &theia::ARTPositionEstimator::Options::num_obs_filter_iterations)
      .def_rw("obs_mad_factor",
                     &theia::ARTPositionEstimator::Options::obs_mad_factor)
      .def_rw("triplet_conf_factor",
                     &theia::ARTPositionEstimator::Options::triplet_conf_factor)
      .def_rw("num_irls_iterations",
                     &theia::ARTPositionEstimator::Options::num_irls_iterations)
      .def_rw(
          "irls_scale_multiplier",
          &theia::ARTPositionEstimator::Options::irls_scale_multiplier)
      .def_rw("irls_scale",
                     &theia::ARTPositionEstimator::Options::irls_scale)
      .def_rw(
          "irls_convergence_threshold",
          &theia::ARTPositionEstimator::Options::irls_convergence_threshold);

  nb::class_<theia::ARTPositionEstimator, theia::PositionEstimator>(
      m, "ARTPositionEstimator")
      .def(nb::init<const theia::ARTPositionEstimator::Options&,
                    const theia::Reconstruction&>(),
           nb::keep_alive<1, 3>(),
           nb::arg("options"),
           nb::arg("reconstruction"))
      .def("EstimatePositions",
           &theia::ARTPositionEstimator::EstimatePositionsWrapper,
           nb::arg("view_pairs"),
           nb::arg("orientation"), ReleaseGil());

  nb::class_<theia::GlomapPositionEstimator::Options>(
      m, "GlomapPositionEstimatorOptions")
      .def(nb::init<>())
      .def_rw("num_threads",
                     &theia::GlomapPositionEstimator::Options::num_threads)
      .def_rw(
          "max_num_iterations",
          &theia::GlomapPositionEstimator::Options::max_num_iterations)
      .def_rw("robust_loss_width",
                     &theia::GlomapPositionEstimator::Options::robust_loss_width)
      .def_rw("min_track_length",
                     &theia::GlomapPositionEstimator::Options::min_track_length)
      .def_rw("max_num_tracks",
                     &theia::GlomapPositionEstimator::Options::max_num_tracks)
      .def_prop_rw("write_points_to_reconstruction",
                   BoolGetter(&theia::GlomapPositionEstimator::Options::
                                  write_points_to_reconstruction),
                   BoolSetter(&theia::GlomapPositionEstimator::Options::
                                  write_points_to_reconstruction))
      .def_prop_rw("use_pairwise_scale_priors",
                   BoolGetter(&theia::GlomapPositionEstimator::Options::
                                  use_pairwise_scale_priors),
                   BoolSetter(&theia::GlomapPositionEstimator::Options::
                                  use_pairwise_scale_priors))
      .def_rw("pairwise_scale_prior_weight",
                     &theia::GlomapPositionEstimator::Options::
                         pairwise_scale_prior_weight);

  nb::class_<theia::GlomapPositionEstimator, theia::PositionEstimator>(
      m, "GlomapPositionEstimator")
      .def(nb::init<const theia::GlomapPositionEstimator::Options&,
                    theia::Reconstruction*>(),
           nb::keep_alive<1, 3>(),
           nb::arg("options"),
           nb::arg("reconstruction"))
      .def("EstimatePositions",
           &theia::GlomapPositionEstimator::EstimatePositionsWrapper,
           nb::arg("view_pairs"),
           nb::arg("orientations"), ReleaseGil());
}

}  // namespace sfm
}  // namespace pytheia
