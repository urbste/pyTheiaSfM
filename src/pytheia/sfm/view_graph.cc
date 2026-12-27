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

#include "theia/sfm/view_graph/is_view_graph_parallel_rigid.h"
#include "theia/sfm/extract_maximally_parallel_rigid_subgraph.h"
#include "theia/sfm/filter_view_graph_by_relative_inliers.h"
#include "theia/sfm/filter_view_graph_cycles_by_rotation.h"
#include "theia/sfm/filter_view_pairs_from_orientation.h"
#include "theia/sfm/filter_view_pairs_from_relative_translation.h"
#include "theia/sfm/reconstruction.h"
#include "theia/sfm/twoview_info.h"
#include "theia/sfm/view_graph/remove_disconnected_view_pairs.h"
#include "theia/sfm/view_graph/view_graph.h"

namespace pytheia {
namespace sfm {

void BindViewGraph(nb::module_& m) {
  nb::class_<theia::FilterViewPairsFromRelativeTranslationOptions>(
      m, "FilterViewPairsFromRelativeTranslationOptions")
      .def(nb::init<>())
      .def_rw(
          "num_threads",
          &theia::FilterViewPairsFromRelativeTranslationOptions::num_threads)
      .def_rw(
          "num_iterations",
          &theia::FilterViewPairsFromRelativeTranslationOptions::num_iterations)
      .def_rw("translation_projection_tolerance",
                     &theia::FilterViewPairsFromRelativeTranslationOptions::
                         translation_projection_tolerance);

  m.def("ExtractMaximallyParallelRigidSubgraph",
        theia::ExtractMaximallyParallelRigidSubgraph,
        nb::arg("orientations"),
        nb::arg("view_graph"), ReleaseGil());
  m.def("IsViewGraphParallelRigid",
        theia::IsViewGraphParallelRigid,
        nb::arg("view_pairs"), ReleaseGil());
  m.def("FilterViewGraphCyclesByRotation",
        theia::FilterViewGraphCyclesByRotation,
        nb::arg("max_loop_error_degrees"),
        nb::arg("view_pairs"), ReleaseGil());
  m.def("FilterViewGraphByRelativeInliers",
        theia::FilterViewGraphByRelativeInliers,
        nb::arg("min_relative_inliers"),
        nb::arg("view_graph"),
        "Remove edges with fewer verified matches than min_relative_inliers "
        "times the strongest edge of either endpoint view. Returns the number "
        "of removed edges. 0 disables.", ReleaseGil());
  m.def("PruneTracksToViewGraph",
        theia::PruneTracksToViewGraph,
        nb::arg("view_graph"),
        nb::arg("reconstruction"),
        "Remove track observations whose view has no remaining view graph "
        "edge to another view of the track; removes tracks with < 2 views. "
        "Returns the number of removed observations.", ReleaseGil());
  m.def("FilterViewPairsFromOrientation",
        theia::FilterViewPairsFromOrientation,
        nb::arg("orientations"),
        nb::arg("max_relative_rotation_difference_degrees"),
        nb::arg("view_pairs"), ReleaseGil());
  m.def("FilterViewPairsFromRelativeTranslation",
        theia::FilterViewPairsFromRelativeTranslation,
        nb::arg("options"),
        nb::arg("orientations"),
        nb::arg("view_graph"), ReleaseGil());
  m.def("RemoveDisconnectedViewPairs",
        theia::RemoveDisconnectedViewPairs,
        nb::arg("view_graph"), ReleaseGil());

  // TwoViewInfo
  nb::class_<theia::TwoViewInfo>(m, "TwoViewInfo")
      .def(nb::init<>())
      .def_rw("focal_length_1", &theia::TwoViewInfo::focal_length_1)
      .def_rw("focal_length_2", &theia::TwoViewInfo::focal_length_2)
      .def_rw("position_2", &theia::TwoViewInfo::position_2)
      .def_rw("rotation_2", &theia::TwoViewInfo::rotation_2)
      .def_rw("num_verified_matches",
                     &theia::TwoViewInfo::num_verified_matches)
      .def_rw("num_homography_inliers",
                     &theia::TwoViewInfo::num_homography_inliers)
      .def_rw("visibility_score", &theia::TwoViewInfo::visibility_score)
      .def_rw("scale_estimate", &theia::TwoViewInfo::scale_estimate);

  m.def("SwapCameras", &theia::SwapCameras, nb::arg("twoview_info"));

  // ViewGraph
  nb::class_<theia::ViewGraph>(m, "ViewGraph")
      .def(nb::init<>())
      .def("ReadFromDisk",
           &theia::ViewGraph::ReadFromDisk,
           nb::arg("input_filepath"), ReleaseGil())
      .def("WriteToDisk",
           &theia::ViewGraph::WriteToDisk,
           nb::arg("output_filepath"), ReleaseGil())
      .def("HasView", &theia::ViewGraph::HasView, nb::arg("view_id"))
      .def("RemoveView",
           &theia::ViewGraph::RemoveView,
           nb::arg("view_id"),
           "Removes the view and its edges. TwoViewInfo references returned earlier by\n"
           "GetEdge() for these edges are invalid afterwards: do not use them again.")
      .def("HasEdge",
           &theia::ViewGraph::HasEdge,
           nb::arg("view_id_1"),
           nb::arg("view_id_2"))
      .def("AddEdge",
           &theia::ViewGraph::AddEdge,
           nb::arg("view_id_1"),
           nb::arg("view_id_2"),
           nb::arg("two_view_info"))
      .def("RemoveEdge",
           &theia::ViewGraph::RemoveEdge,
           nb::arg("view_id_1"),
           nb::arg("view_id_2"),
           "Removes the edge. A TwoViewInfo reference returned earlier by GetEdge() for\n"
           "it is invalid afterwards: do not use it again.")
      .def("NumViews", &theia::ViewGraph::NumViews)
      .def("NumEdges", &theia::ViewGraph::NumEdges)
      .def("GetNeighborIdsForView",
           &theia::ViewGraph::GetNeighborIdsForView,
           nb::arg("view_id"),
           nb::rv_policy::reference_internal)
      .def("GetEdge",
           &theia::ViewGraph::GetEdge,
           nb::arg("view_id_1"),
           nb::arg("view_id_2"),
           nb::rv_policy::reference_internal,
           "Returns a reference into the view graph, not a copy. It is invalid after\n"
           "the edge is removed by RemoveEdge() or RemoveView(): using it then\n"
           "crashes the interpreter.")
      .def("GetAllEdges", &theia::ViewGraph::GetAllEdges);
}

}  // namespace sfm
}  // namespace pytheia
