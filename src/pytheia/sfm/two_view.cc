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

#include <pybind11/numpy.h>

#include <algorithm>
#include <vector>

#include "theia/matching/feature_correspondence.h"
#include "theia/sfm/camera_intrinsics_prior.h"
#include "theia/sfm/estimate_twoview_info.h"
#include "theia/sfm/sfm_wrapper.h"
#include "theia/sfm/twoview_info.h"

namespace pytheia {
namespace sfm {

void BindTwoView(py::module& m) {
  py::class_<theia::EstimateTwoViewInfoOptions>(m, "EstimateTwoViewInfoOptions")
      .def(py::init<>())
      .def_readwrite("ransac_type",
                     &theia::EstimateTwoViewInfoOptions::ransac_type)
      .def_readwrite(
          "max_sampson_error_pixels",
          &theia::EstimateTwoViewInfoOptions::max_sampson_error_pixels)
      .def_readwrite(
          "expected_ransac_confidence",
          &theia::EstimateTwoViewInfoOptions::expected_ransac_confidence)
      .def_readwrite("scale_threshold_with_resolution",
                     &theia::EstimateTwoViewInfoOptions::
                         scale_threshold_with_resolution)
      .def_readwrite("min_inlier_ratio",
                     &theia::EstimateTwoViewInfoOptions::min_inlier_ratio)
      .def_readwrite("min_ransac_iterations",
                     &theia::EstimateTwoViewInfoOptions::min_ransac_iterations)
      .def_readwrite("max_ransac_iterations",
                     &theia::EstimateTwoViewInfoOptions::max_ransac_iterations)
      .def_readwrite("use_mle", &theia::EstimateTwoViewInfoOptions::use_mle)
      .def_readwrite("use_lo", &theia::EstimateTwoViewInfoOptions::use_lo)
      .def_readwrite("lo_start_iterations",
                     &theia::EstimateTwoViewInfoOptions::lo_start_iterations)
      .def_readwrite("use_sturm_5pt",
                     &theia::EstimateTwoViewInfoOptions::use_sturm_5pt)
      .def_readwrite("use_monodepth",
                     &theia::EstimateTwoViewInfoOptions::use_monodepth)
      .def_readwrite(
          "monodepth_shared_focal",
          &theia::EstimateTwoViewInfoOptions::monodepth_shared_focal)
      .def_readwrite(
          "monodepth_reprojection_weight",
          &theia::EstimateTwoViewInfoOptions::monodepth_reprojection_weight)
      .def_readwrite("min_focal_length",
                     &theia::EstimateTwoViewInfoOptions::min_focal_length)
      .def_readwrite("max_focal_length",
                     &theia::EstimateTwoViewInfoOptions::max_focal_length);

  m.def("EstimateTwoViewInfo", theia::EstimateTwoViewInfoWrapper,
        py::arg("options"), py::arg("intrinsics1"), py::arg("intrinsics2"),
        py::arg("correspondences"));
  m.def(
      "BulkEstimateTwoViewInfo",
      [](py::array_t<uint64_t, py::array::c_style | py::array::forcecast>
             pair_offsets,
         py::array_t<float, py::array::c_style | py::array::forcecast>
             points_i,
         py::array_t<float, py::array::c_style | py::array::forcecast>
             points_j,
         const theia::CameraIntrinsicsPrior& camera_prior_i,
         const theia::CameraIntrinsicsPrior& camera_prior_j,
         const theia::EstimateTwoViewInfoOptions& options,
         int num_threads,
         py::object depth_i,
         py::object depth_j) {
        const auto offsets_buf = pair_offsets.unchecked<1>();
        const auto pi = points_i.unchecked<2>();
        const auto pj = points_j.unchecked<2>();
        if (pi.shape(1) != 2 || pj.shape(1) != 2) {
          throw py::value_error("points_i/points_j must have shape [N, 2]");
        }
        if (pi.shape(0) != pj.shape(0)) {
          throw py::value_error("points_i and points_j must have equal length");
        }
        if (offsets_buf.shape(0) < 1) {
          throw py::value_error("pair_offsets must not be empty");
        }
        const size_t num_corrs = static_cast<size_t>(pi.shape(0));
        if (static_cast<size_t>(offsets_buf(offsets_buf.shape(0) - 1)) !=
            num_corrs) {
          throw py::value_error(
              "pair_offsets final entry must equal correspondence count");
        }

        const bool has_depth_i = !depth_i.is_none();
        const bool has_depth_j = !depth_j.is_none();
        if (has_depth_i != has_depth_j) {
          throw py::value_error(
              "depth_i and depth_j must both be provided or both None");
        }

        py::array_t<float, py::array::c_style | py::array::forcecast>
            depth_i_arr;
        py::array_t<float, py::array::c_style | py::array::forcecast>
            depth_j_arr;
        if (has_depth_i) {
          depth_i_arr =
              depth_i
                  .cast<py::array_t<float,
                                    py::array::c_style | py::array::forcecast>>();
          depth_j_arr =
              depth_j
                  .cast<py::array_t<float,
                                    py::array::c_style | py::array::forcecast>>();
          if (depth_i_arr.ndim() != 1 || depth_j_arr.ndim() != 1) {
            throw py::value_error("depth_i/depth_j must be 1-D arrays");
          }
          if (static_cast<size_t>(depth_i_arr.shape(0)) != num_corrs ||
              static_cast<size_t>(depth_j_arr.shape(0)) != num_corrs) {
            throw py::value_error(
                "depth_i/depth_j length must equal correspondence count");
          }
        }

        std::vector<uint64_t> offsets(offsets_buf.shape(0));
        for (py::ssize_t i = 0; i < offsets_buf.shape(0); ++i) {
          offsets[i] = offsets_buf(i);
        }
        std::vector<theia::FeatureCorrespondence> correspondences;
        correspondences.reserve(num_corrs);
        if (has_depth_i) {
          const auto di = depth_i_arr.unchecked<1>();
          const auto dj = depth_j_arr.unchecked<1>();
          for (size_t i = 0; i < num_corrs; ++i) {
            const double depth1 = static_cast<double>(di(i));
            const double depth2 = static_cast<double>(dj(i));
            correspondences.emplace_back(
                theia::Feature(static_cast<double>(pi(i, 0)),
                               static_cast<double>(pi(i, 1)),
                               depth1 > 0.0 ? depth1 : 0.0),
                theia::Feature(static_cast<double>(pj(i, 0)),
                               static_cast<double>(pj(i, 1)),
                               depth2 > 0.0 ? depth2 : 0.0));
          }
        } else {
          for (size_t i = 0; i < num_corrs; ++i) {
            correspondences.emplace_back(
                theia::Feature(static_cast<double>(pi(i, 0)),
                               static_cast<double>(pi(i, 1))),
                theia::Feature(static_cast<double>(pj(i, 0)),
                               static_cast<double>(pj(i, 1))));
          }
        }

        std::vector<uint8_t> success;
        std::vector<Eigen::Vector3d> rotations;
        std::vector<Eigen::Vector3d> positions;
        std::vector<uint64_t> inlier_offsets;
        std::vector<int> inlier_indices;
        std::vector<double> scales;
        {
          py::gil_scoped_release release;
          std::tie(success, rotations, positions, inlier_offsets,
                   inlier_indices, scales) =
              theia::BulkEstimateTwoViewInfoWrapper(options,
                                                    camera_prior_i,
                                                    camera_prior_j,
                                                    offsets,
                                                    correspondences,
                                                    num_threads);
        }

        const py::ssize_t num_pairs = static_cast<py::ssize_t>(success.size());
        py::array_t<bool> success_arr(num_pairs);
        py::array_t<double> orientations_arr({num_pairs, py::ssize_t(3)});
        py::array_t<double> positions_arr({num_pairs, py::ssize_t(3)});
        py::array_t<double> scales_arr(num_pairs);
        auto success_mut = success_arr.mutable_unchecked<1>();
        auto orient_mut = orientations_arr.mutable_unchecked<2>();
        auto pos_mut = positions_arr.mutable_unchecked<2>();
        auto scales_mut = scales_arr.mutable_unchecked<1>();
        for (py::ssize_t p = 0; p < num_pairs; ++p) {
          success_mut(p) = success[p] != 0;
          scales_mut(p) = scales[p];
          for (py::ssize_t k = 0; k < 3; ++k) {
            orient_mut(p, k) = rotations[p][k];
            pos_mut(p, k) = positions[p][k];
          }
        }
        py::array_t<uint64_t> inlier_offsets_arr(
            static_cast<py::ssize_t>(inlier_offsets.size()));
        std::copy(inlier_offsets.begin(),
                  inlier_offsets.end(),
                  inlier_offsets_arr.mutable_data());
        py::array_t<int64_t> inlier_indices_arr(
            static_cast<py::ssize_t>(inlier_indices.size()));
        std::copy(inlier_indices.begin(),
                  inlier_indices.end(),
                  inlier_indices_arr.mutable_data());

        py::dict out;
        out["success"] = std::move(success_arr);
        out["orientations"] = std::move(orientations_arr);
        out["positions"] = std::move(positions_arr);
        out["inlier_offsets"] = std::move(inlier_offsets_arr);
        out["inlier_indices"] = std::move(inlier_indices_arr);
        out["scales"] = std::move(scales_arr);
        return out;
      },
      py::arg("pair_offsets"),
      py::arg("points_i"),
      py::arg("points_j"),
      py::arg("camera_prior_i"),
      py::arg("camera_prior_j"),
      py::arg("options"),
      py::arg("num_threads") = 0,
      py::arg("depth_i") = py::none(),
      py::arg("depth_j") = py::none());
}

}  // namespace sfm
}  // namespace pytheia
