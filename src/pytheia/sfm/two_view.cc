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


#include <algorithm>
#include <vector>

#include "theia/matching/feature_correspondence.h"
#include "theia/sfm/camera_intrinsics_prior.h"
#include "theia/sfm/estimate_twoview_info.h"
#include "theia/sfm/sfm_wrapper.h"
#include "theia/sfm/two_view_match_geometric_verification.h"
#include "theia/sfm/twoview_info.h"

namespace pytheia {
namespace sfm {

namespace {

// Takes whatever numpy can cast to dtype, lists included, as a C contiguous
// array.
template <typename T>
nb::ndarray<const T, nb::c_contig, nb::device::cpu> AsArray(nb::handle value,
                                                            const char* dtype) {
  nb::object array;
  try {
    array = nb::module_::import_("numpy").attr("asarray")(value, dtype, "C");
  } catch (nb::python_error& error) {
    throw nb::type_error(error.what());
  }
  return nb::cast<nb::ndarray<const T, nb::c_contig, nb::device::cpu>>(array,
                                                                       false);
}

// Returns a new numpy array, which owns its data, and its data pointer.
template <typename T>
nb::object NewArray(nb::tuple shape, const char* dtype, T** data) {
  nb::object array =
      nb::module_::import_("numpy").attr("empty")(shape, dtype);
  *data = nb::cast<nb::ndarray<T, nb::c_contig, nb::device::cpu>>(array, false)
              .data();
  return array;
}

}  // namespace

void BindTwoView(nb::module_& m) {
  nb::class_<theia::TwoViewMatchGeometricVerification::Options>(
      m, "TwoViewMatchGeometricVerificationOptions")
      .def(nb::init<>())
      .def_rw("estimate_twoview_info_options",
              &theia::TwoViewMatchGeometricVerification::Options::estimate_twoview_info_options)
      .def_rw("min_num_inlier_matches",
              &theia::TwoViewMatchGeometricVerification::Options::min_num_inlier_matches)
      .def_prop_rw("guided_matching",
                   BoolGetter(&theia::TwoViewMatchGeometricVerification::Options::guided_matching),
                   BoolSetter(&theia::TwoViewMatchGeometricVerification::Options::guided_matching))
      .def_rw("guided_matching_max_distance_pixels",
              &theia::TwoViewMatchGeometricVerification::Options::guided_matching_max_distance_pixels)
      .def_rw("guided_matching_lowes_ratio",
              &theia::TwoViewMatchGeometricVerification::Options::guided_matching_lowes_ratio)
      .def_prop_rw("bundle_adjustment",
                   BoolGetter(&theia::TwoViewMatchGeometricVerification::Options::bundle_adjustment),
                   BoolSetter(&theia::TwoViewMatchGeometricVerification::Options::bundle_adjustment))
      .def_rw("triangulation_max_reprojection_error",
              &theia::TwoViewMatchGeometricVerification::Options::triangulation_max_reprojection_error)
      .def_rw("min_triangulation_angle_degrees",
              &theia::TwoViewMatchGeometricVerification::Options::min_triangulation_angle_degrees)
      .def_rw("final_max_reprojection_error",
              &theia::TwoViewMatchGeometricVerification::Options::final_max_reprojection_error);

  nb::class_<theia::EstimateTwoViewInfoOptions>(m, "EstimateTwoViewInfoOptions")
      .def(nb::init<>())
      .def_rw("ransac_type",
                     &theia::EstimateTwoViewInfoOptions::ransac_type)
      .def_rw(
          "max_sampson_error_pixels",
          &theia::EstimateTwoViewInfoOptions::max_sampson_error_pixels)
      .def_rw(
          "expected_ransac_confidence",
          &theia::EstimateTwoViewInfoOptions::expected_ransac_confidence)
      .def_prop_rw("scale_threshold_with_resolution",
                   BoolGetter(&theia::EstimateTwoViewInfoOptions::
                                  scale_threshold_with_resolution),
                   BoolSetter(&theia::EstimateTwoViewInfoOptions::
                                  scale_threshold_with_resolution))
      .def_rw("min_inlier_ratio",
                     &theia::EstimateTwoViewInfoOptions::min_inlier_ratio)
      .def_rw("min_ransac_iterations",
                     &theia::EstimateTwoViewInfoOptions::min_ransac_iterations)
      .def_rw("max_ransac_iterations",
                     &theia::EstimateTwoViewInfoOptions::max_ransac_iterations)
      .def_prop_rw("use_mle",
                   BoolGetter(&theia::EstimateTwoViewInfoOptions::use_mle),
                   BoolSetter(&theia::EstimateTwoViewInfoOptions::use_mle))
      .def_prop_rw("use_magsac",
                   BoolGetter(&theia::EstimateTwoViewInfoOptions::use_magsac),
                   BoolSetter(&theia::EstimateTwoViewInfoOptions::use_magsac))
      .def_prop_rw("use_lo",
                   BoolGetter(&theia::EstimateTwoViewInfoOptions::use_lo),
                   BoolSetter(&theia::EstimateTwoViewInfoOptions::use_lo))
      .def_rw("lo_start_iterations",
                     &theia::EstimateTwoViewInfoOptions::lo_start_iterations)
      .def_prop_rw("use_sturm_5pt",
                   BoolGetter(&theia::EstimateTwoViewInfoOptions::use_sturm_5pt),
                   BoolSetter(&theia::EstimateTwoViewInfoOptions::use_sturm_5pt))
      .def_prop_rw("use_monodepth",
                   BoolGetter(&theia::EstimateTwoViewInfoOptions::use_monodepth),
                   BoolSetter(&theia::EstimateTwoViewInfoOptions::use_monodepth))
      .def_prop_rw("monodepth_shared_focal",
                   BoolGetter(&theia::EstimateTwoViewInfoOptions::monodepth_shared_focal),
                   BoolSetter(&theia::EstimateTwoViewInfoOptions::monodepth_shared_focal))
      .def_rw(
          "monodepth_reprojection_weight",
          &theia::EstimateTwoViewInfoOptions::monodepth_reprojection_weight)
      .def_rw("min_focal_length",
                     &theia::EstimateTwoViewInfoOptions::min_focal_length)
      .def_rw("max_focal_length",
                     &theia::EstimateTwoViewInfoOptions::max_focal_length);

  m.def("EstimateTwoViewInfo", theia::EstimateTwoViewInfoWrapper,
        nb::arg("options"), nb::arg("intrinsics1"), nb::arg("intrinsics2"),
        nb::arg("correspondences"), ReleaseGil());
  m.def(
      "BulkEstimateTwoViewInfo",
      [](nb::object pair_offsets_in,
         nb::object points_i_in,
         nb::object points_j_in,
         const theia::CameraIntrinsicsPrior& camera_prior_i,
         const theia::CameraIntrinsicsPrior& camera_prior_j,
         const theia::EstimateTwoViewInfoOptions& options,
         int num_threads,
         nb::object depth_i,
         nb::object depth_j) {
        const auto pair_offsets =
            AsArray<uint64_t>(pair_offsets_in, "uint64");
        const auto points_i = AsArray<float>(points_i_in, "float32");
        const auto points_j = AsArray<float>(points_j_in, "float32");
        if (pair_offsets.ndim() != 1 || points_i.ndim() != 2 ||
            points_j.ndim() != 2) {
          throw nb::value_error(
              "pair_offsets must be 1-D, points_i/points_j must be 2-D");
        }
        const uint64_t* offsets_data = pair_offsets.data();
        const size_t num_offsets = pair_offsets.shape(0);
        const float* pi = points_i.data();
        const float* pj = points_j.data();
        if (points_i.shape(1) != 2 || points_j.shape(1) != 2) {
          throw nb::value_error("points_i/points_j must have shape [N, 2]");
        }
        if (points_i.shape(0) != points_j.shape(0)) {
          throw nb::value_error("points_i and points_j must have equal length");
        }
        if (num_offsets < 1) {
          throw nb::value_error("pair_offsets must not be empty");
        }
        const size_t num_corrs = points_i.shape(0);
        if (static_cast<size_t>(offsets_data[num_offsets - 1]) != num_corrs) {
          throw nb::value_error(
              "pair_offsets final entry must equal correspondence count");
        }

        const bool has_depth_i = !depth_i.is_none();
        const bool has_depth_j = !depth_j.is_none();
        if (has_depth_i != has_depth_j) {
          throw nb::value_error(
              "depth_i and depth_j must both be provided or both None");
        }

        nb::ndarray<const float, nb::c_contig, nb::device::cpu> depth_i_arr;
        nb::ndarray<const float, nb::c_contig, nb::device::cpu> depth_j_arr;
        if (has_depth_i) {
          depth_i_arr = AsArray<float>(depth_i, "float32");
          depth_j_arr = AsArray<float>(depth_j, "float32");
          if (depth_i_arr.ndim() != 1 || depth_j_arr.ndim() != 1) {
            throw nb::value_error("depth_i/depth_j must be 1-D arrays");
          }
          if (depth_i_arr.shape(0) != num_corrs ||
              depth_j_arr.shape(0) != num_corrs) {
            throw nb::value_error(
                "depth_i/depth_j length must equal correspondence count");
          }
        }

        const std::vector<uint64_t> offsets(offsets_data,
                                            offsets_data + num_offsets);
        std::vector<theia::FeatureCorrespondence> correspondences;
        correspondences.reserve(num_corrs);
        if (has_depth_i) {
          const float* di = depth_i_arr.data();
          const float* dj = depth_j_arr.data();
          for (size_t i = 0; i < num_corrs; ++i) {
            const double depth1 = static_cast<double>(di[i]);
            const double depth2 = static_cast<double>(dj[i]);
            correspondences.emplace_back(
                theia::Feature(static_cast<double>(pi[2 * i]),
                               static_cast<double>(pi[2 * i + 1]),
                               depth1 > 0.0 ? depth1 : 0.0),
                theia::Feature(static_cast<double>(pj[2 * i]),
                               static_cast<double>(pj[2 * i + 1]),
                               depth2 > 0.0 ? depth2 : 0.0));
          }
        } else {
          for (size_t i = 0; i < num_corrs; ++i) {
            correspondences.emplace_back(
                theia::Feature(static_cast<double>(pi[2 * i]),
                               static_cast<double>(pi[2 * i + 1])),
                theia::Feature(static_cast<double>(pj[2 * i]),
                               static_cast<double>(pj[2 * i + 1])));
          }
        }

        std::vector<uint8_t> success;
        std::vector<Eigen::Vector3d> rotations;
        std::vector<Eigen::Vector3d> positions;
        std::vector<uint64_t> inlier_offsets;
        std::vector<int> inlier_indices;
        std::vector<double> scales;
        {
          nb::gil_scoped_release release;
          std::tie(success, rotations, positions, inlier_offsets,
                   inlier_indices, scales) =
              theia::BulkEstimateTwoViewInfoWrapper(options,
                                                    camera_prior_i,
                                                    camera_prior_j,
                                                    offsets,
                                                    correspondences,
                                                    num_threads);
        }

        const size_t num_pairs = success.size();
        bool* success_data;
        double* orientations_data;
        double* positions_data;
        double* scales_data;
        uint64_t* inlier_offsets_data;
        int64_t* inlier_indices_data;
        nb::dict out;
        out["success"] =
            NewArray(nb::make_tuple(num_pairs), "bool", &success_data);
        out["orientations"] = NewArray(
            nb::make_tuple(num_pairs, 3), "float64", &orientations_data);
        out["positions"] =
            NewArray(nb::make_tuple(num_pairs, 3), "float64", &positions_data);
        out["inlier_offsets"] = NewArray(nb::make_tuple(inlier_offsets.size()),
                                         "uint64",
                                         &inlier_offsets_data);
        out["inlier_indices"] = NewArray(nb::make_tuple(inlier_indices.size()),
                                         "int64",
                                         &inlier_indices_data);
        out["scales"] =
            NewArray(nb::make_tuple(num_pairs), "float64", &scales_data);
        for (size_t p = 0; p < num_pairs; ++p) {
          success_data[p] = success[p] != 0;
          scales_data[p] = scales[p];
          for (size_t k = 0; k < 3; ++k) {
            orientations_data[3 * p + k] = rotations[p][k];
            positions_data[3 * p + k] = positions[p][k];
          }
        }
        std::copy(
            inlier_offsets.begin(), inlier_offsets.end(), inlier_offsets_data);
        std::copy(
            inlier_indices.begin(), inlier_indices.end(), inlier_indices_data);
        return out;
      },
      // For the stubs. BulkTwoViewInfo is declared in stubs.pat.
      nb::sig("def BulkEstimateTwoViewInfo("
              "pair_offsets: numpy.typing.ArrayLike, "
              "points_i: numpy.typing.ArrayLike, "
              "points_j: numpy.typing.ArrayLike, "
              "camera_prior_i: CameraIntrinsicsPrior, "
              "camera_prior_j: CameraIntrinsicsPrior, "
              "options: EstimateTwoViewInfoOptions, "
              "num_threads: int = 0, "
              "depth_i: numpy.typing.ArrayLike | None = None, "
              "depth_j: numpy.typing.ArrayLike | None = None) "
              "-> BulkTwoViewInfo"),
      nb::arg("pair_offsets"),
      nb::arg("points_i"),
      nb::arg("points_j"),
      nb::arg("camera_prior_i"),
      nb::arg("camera_prior_j"),
      nb::arg("options"),
      nb::arg("num_threads") = 0,
      nb::arg("depth_i") = nb::none(),
      nb::arg("depth_j") = nb::none());
}

}  // namespace sfm
}  // namespace pytheia
