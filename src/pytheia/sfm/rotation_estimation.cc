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

#include <tuple>
#include <unordered_map>

#include "theia/sfm/global_pose_estimation/global_pose_estimation_wrapper.h"
#include "theia/sfm/global_pose_estimation/hybrid_rotation_estimator.h"
#include "theia/sfm/global_pose_estimation/lagrange_dual_rotation_estimator.h"
#include "theia/sfm/global_pose_estimation/linear_rotation_estimator.h"
#include "theia/sfm/global_pose_estimation/nonlinear_rotation_estimator.h"
#include "theia/sfm/global_pose_estimation/robust_rotation_estimator.h"
#include "theia/sfm/global_pose_estimation/rotation_estimator.h"
#include "theia/sfm/global_pose_estimation/rotation_only_refiner.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/twoview_info.h"

namespace pytheia {
namespace sfm {

void BindRotationEstimation(py::module& m) {
  py::class_<theia::RotationOnlyRefinerOptions>(m, "RotationOnlyRefinerOptions")
      .def(py::init<>())
      .def_readwrite("num_outer_iterations",
                     &theia::RotationOnlyRefinerOptions::num_outer_iterations)
      .def_readwrite("max_num_iterations",
                     &theia::RotationOnlyRefinerOptions::max_num_iterations)
      .def_readwrite("loss_scale_px",
                     &theia::RotationOnlyRefinerOptions::loss_scale_px)
      .def_readwrite("max_observations_per_view",
                     &theia::RotationOnlyRefinerOptions::
                         max_observations_per_view)
      .def_readwrite("max_tracks_per_triplet",
                     &theia::RotationOnlyRefinerOptions::max_tracks_per_triplet)
      .def_readwrite("use_two_view_tuples",
                     &theia::RotationOnlyRefinerOptions::use_two_view_tuples)
      .def_readwrite("require_view_graph_edges",
                     &theia::RotationOnlyRefinerOptions::
                         require_view_graph_edges)
      .def_readwrite("max_reference_candidates",
                     &theia::RotationOnlyRefinerOptions::
                         max_reference_candidates)
      .def_readwrite("tuple_gate_px",
                     &theia::RotationOnlyRefinerOptions::tuple_gate_px)
      .def_readwrite(
          "verify_observations_px",
          &theia::RotationOnlyRefinerOptions::verify_observations_px)
      .def_readwrite("num_threads",
                     &theia::RotationOnlyRefinerOptions::num_threads);

  // Returns (success, refined orientations). On failure the orientations are
  // returned unchanged.
  m.def(
      "RefineRotationsWithRotationOnlyError",
      [](const theia::RotationOnlyRefinerOptions& options,
         const theia::Reconstruction& reconstruction,
         const std::unordered_map<theia::ViewIdPair, theia::TwoViewInfo>&
             view_pairs,
         const std::unordered_map<theia::ViewId, Eigen::Vector3d>&
             orientations) {
        std::unordered_map<theia::ViewId, Eigen::Vector3d> refined = orientations;
        const bool success = theia::RefineRotationsWithRotationOnlyError(
            options, reconstruction, view_pairs, &refined);
        return std::make_tuple(success, success ? refined : orientations);
      },
      py::arg("options"), py::arg("reconstruction"), py::arg("view_pairs"),
      py::arg("orientations"));

  // base RotationEstimator class
  py::class_<theia::RotationEstimator>(m, "RotationEstimator");

  py::class_<theia::RobustRotationEstimator::Options>(
      m, "RobustRotationEstimatorOptions")
      .def(py::init<>())
      .def_readwrite(
          "max_num_l1_iterations",
          &theia::RobustRotationEstimator::Options::max_num_l1_iterations)
      .def_readwrite("l1_step_convergence_threshold",
                     &theia::RobustRotationEstimator::Options::
                         l1_step_convergence_threshold)
      .def_readwrite(
          "max_num_irls_iterations",
          &theia::RobustRotationEstimator::Options::max_num_irls_iterations)
      .def_readwrite("irls_step_convergence_threshold",
                     &theia::RobustRotationEstimator::Options::
                         irls_step_convergence_threshold)
      .def_readwrite(
          "irls_loss_parameter_sigma",
          &theia::RobustRotationEstimator::Options::irls_loss_parameter_sigma);

  // Global Rotation Estimators
  py::class_<theia::RobustRotationEstimator, theia::RotationEstimator>(
      m, "RobustRotationEstimator")
      .def(py::init<const theia::RobustRotationEstimator::Options&>(),
           py::arg("options"))
      .def("EstimateRotations",
           &theia::RobustRotationEstimator::EstimateRotationsWrapper,
           py::arg("view_pairs"),
           py::arg("global_orientations"))
      .def("AddRelativeRotationConstraint",
           &theia::RobustRotationEstimator::AddRelativeRotationConstraint,
           py::arg("view_id_pair"),
           py::arg("relative_rotation"))
      .def("SetFixedGlobalRotations",
           &theia::RobustRotationEstimator::SetFixedGlobalRotations,
           py::arg("fixed_views"));

  py::class_<theia::NonlinearRotationEstimator, theia::RotationEstimator>(
      m, "NonlinearRotationEstimator")
      .def(py::init<>())
      .def(py::init<double>(), py::arg("robust_loss_width"))
      .def("EstimateRotations",
           &theia::NonlinearRotationEstimator::EstimateRotationsWrapper,
           py::arg("view_pairs"),
           py::arg("global_orientations"));

  py::class_<theia::LinearRotationEstimator, theia::RotationEstimator>(
      m, "LinearRotationEstimator")
      .def(py::init<>())
      .def("AddRelativeRotationConstraint",
           &theia::LinearRotationEstimator::AddRelativeRotationConstraint,
           py::arg("view_id_pair"),
           py::arg("relative_rotation"))
      .def("EstimateRotations",
           &theia::LinearRotationEstimator::EstimateRotationsWrapper,
           py::arg("view_pairs"),
           py::arg("global_orientations"));

  py::class_<theia::LagrangeDualRotationEstimator, theia::RotationEstimator>(
      m, "LagrangeDualRotationEstimator")
      .def(py::init<>())
      .def("EstimateRotations",
           &theia::LagrangeDualRotationEstimator::EstimateRotationsWrapper,
           py::arg("view_pairs"),
           py::arg("global_orientations"));

  py::class_<theia::HybridRotationEstimator, theia::RotationEstimator>(
      m, "HybridRotationEstimator")
      .def(py::init<>())
      .def("EstimateRotations",
           &theia::HybridRotationEstimator::EstimateRotationsWrapper,
           py::arg("view_pairs"),
           py::arg("global_orientations"));
}

}  // namespace sfm
}  // namespace pytheia
