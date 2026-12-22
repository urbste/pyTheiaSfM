// Copyright (C) 2014 The Regents of the University of California (Regents).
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

#include "theia/sfm/filter_view_graph_cycles_by_rotation.h"

#include <Eigen/Core>
#include <cmath>
#include <glog/logging.h>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "theia/math/graph/triplet_extractor.h"
#include "theia/math/rotation_utils.h"
#include "theia/math/util.h"
#include "theia/sfm/twoview_info.h"
#include "theia/sfm/types.h"
#include "theia/sfm/view_graph/view_graph.h"
#include "theia/sfm/view_triplet.h"
#include "theia/util/hash.h"
#include "theia/util/map_util.h"

namespace theia {
namespace {

// For a loop rotation R_loop = R23 * R12 * R13^T, its trace is
// tr(R_loop) = 1 + 2 * cos(theta) = <(R23 * R12), R13>_F.
double ComputeLoopRotationTrace(const Eigen::Matrix3d& rotation1_2,
                                const Eigen::Matrix3d& rotation1_3,
                                const Eigen::Matrix3d& rotation2_3) {
  return ((rotation2_3 * rotation1_2).array() * rotation1_3.array()).sum();
}

}  // namespace

void FilterViewGraphCyclesByRotation(const double max_loop_error_degrees,
                                     ViewGraph* view_graph) {
  const std::unordered_map<ViewIdPair, TwoViewInfo>& view_pairs =
      view_graph->GetAllEdges();

  // Initialize a list of invalid view pairs to all view pairs. View pairs
  // deemed valid will be removed from this list.
  std::unordered_set<ViewIdPair> invalid_view_pairs;
  invalid_view_pairs.reserve(view_pairs.size());
  for (const auto& view_pair : view_pairs) {
    invalid_view_pairs.insert(view_pair.first);
  }

  // If max_loop_error_degrees <= 0 (or NaN), no rotation angle (which is >= 0)
  // can be strictly less than max_loop_error_degrees, so all edges are invalid.
  if (!(max_loop_error_degrees > 0.0)) {
    VLOG(1) << "Removing " << invalid_view_pairs.size() << " of "
            << view_pairs.size() << " view pairs from loop rotation filtering.";
    for (const ViewIdPair& view_pair_id : invalid_view_pairs) {
      view_graph->RemoveEdge(view_pair_id.first, view_pair_id.second);
    }
    return;
  }

  // Find all triplets.
  TripletExtractor<ViewId> triplet_extractor;
  std::vector<std::vector<ViewIdTriplet> > connected_triplets;
  CHECK(triplet_extractor.ExtractTriplets(invalid_view_pairs,
                                          &connected_triplets))
      << "Could not extract triplets from view pairs.";

  if (max_loop_error_degrees > 180.0) {
    // Every rotation angle is <= 180 deg < max_loop_error_degrees, so all edges
    // participating in at least one triplet are valid.
    for (const auto& triplets : connected_triplets) {
      for (const ViewIdTriplet& triplet : triplets) {
        invalid_view_pairs.erase(
            ViewIdPair(std::get<0>(triplet), std::get<1>(triplet)));
        invalid_view_pairs.erase(
            ViewIdPair(std::get<0>(triplet), std::get<2>(triplet)));
        invalid_view_pairs.erase(
            ViewIdPair(std::get<1>(triplet), std::get<2>(triplet)));
      }
    }
  } else if (!connected_triplets.empty()) {
    // Precompute each edge's rotation matrix once instead of 3x per triplet.
    std::unordered_map<ViewIdPair, Eigen::Matrix3d> edge_rotations;
    edge_rotations.reserve(view_pairs.size());
    for (const auto& view_pair : view_pairs) {
      Eigen::Matrix3d rotation;
      theia::AngleAxisToRotationMatrix(
          view_pair.second.rotation_2.data(),
          theia::ColumnMajorAdapter3x3(rotation.data()));
      edge_rotations.emplace(view_pair.first, rotation);
    }

    // For 0 < max_loop_error_degrees <= 180, angle < max_loop_error_degrees is
    // equivalent to tr(R_loop) > 1 + 2 * cos(DegToRad(max_loop_error_degrees)).
    const double min_valid_trace =
        (max_loop_error_degrees == 180.0)
            ? -1.0
            : (1.0 + 2.0 * std::cos(DegToRad(max_loop_error_degrees)));

    // Examine the cycles of size 3 to determine invalid view pairs from the
    // rotations.
    for (const auto& triplets : connected_triplets) {
      for (const ViewIdTriplet& triplet : triplets) {
        const ViewIdPair pair_01(std::get<0>(triplet), std::get<1>(triplet));
        const ViewIdPair pair_02(std::get<0>(triplet), std::get<2>(triplet));
        const ViewIdPair pair_12(std::get<1>(triplet), std::get<2>(triplet));

        const auto end_it = invalid_view_pairs.end();
        const auto it_01 = invalid_view_pairs.find(pair_01);
        const auto it_02 = invalid_view_pairs.find(pair_02);
        const auto it_12 = invalid_view_pairs.find(pair_12);
        if (it_01 == end_it && it_02 == end_it && it_12 == end_it) {
          continue;
        }

        const Eigen::Matrix3d& rotation1_2 =
            FindOrDieNoPrint(edge_rotations, pair_01);
        const Eigen::Matrix3d& rotation1_3 =
            FindOrDieNoPrint(edge_rotations, pair_02);
        const Eigen::Matrix3d& rotation2_3 =
            FindOrDieNoPrint(edge_rotations, pair_12);

        if (ComputeLoopRotationTrace(rotation1_2, rotation1_3, rotation2_3) >
            min_valid_trace) {
          if (it_01 != end_it) {
            invalid_view_pairs.erase(it_01);
          }
          if (it_02 != end_it) {
            invalid_view_pairs.erase(it_02);
          }
          if (it_12 != end_it) {
            invalid_view_pairs.erase(it_12);
          }
          if (invalid_view_pairs.empty()) {
            break;
          }
        }
      }
      if (invalid_view_pairs.empty()) {
        break;
      }
    }
  }

  VLOG(1) << "Removing " << invalid_view_pairs.size() << " of "
          << view_pairs.size() << " view pairs from loop rotation filtering.";

  // Remove any view pairs not in the list of valid edges.
  for (const ViewIdPair& view_pair_id : invalid_view_pairs) {
    view_graph->RemoveEdge(view_pair_id.first, view_pair_id.second);
  }
}

}  // namespace theia
