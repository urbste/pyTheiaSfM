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

void BindViewGraph(py::module& m) {
  py::class_<theia::FilterViewPairsFromRelativeTranslationOptions>(
      m, "FilterViewPairsFromRelativeTranslationOptions")
      .def(py::init<>())
      .def_readwrite(
          "num_threads",
          &theia::FilterViewPairsFromRelativeTranslationOptions::num_threads)
      .def_readwrite(
          "num_iterations",
          &theia::FilterViewPairsFromRelativeTranslationOptions::num_iterations)
      .def_readwrite("translation_projection_tolerance",
                     &theia::FilterViewPairsFromRelativeTranslationOptions::
                         translation_projection_tolerance);

  m.def("ExtractMaximallyParallelRigidSubgraph",
        theia::ExtractMaximallyParallelRigidSubgraph,
        py::arg("orientations"),
        py::arg("view_graph"));
  m.def("FilterViewGraphCyclesByRotation",
        theia::FilterViewGraphCyclesByRotation,
        py::arg("max_loop_error_degrees"),
        py::arg("view_pairs"));
  m.def("FilterViewGraphByRelativeInliers",
        theia::FilterViewGraphByRelativeInliers,
        py::arg("min_relative_inliers"),
        py::arg("view_graph"),
        "Remove edges with fewer verified matches than min_relative_inliers "
        "times the strongest edge of either endpoint view. Returns the number "
        "of removed edges. 0 disables.");
  m.def("PruneTracksToViewGraph",
        theia::PruneTracksToViewGraph,
        py::arg("view_graph"),
        py::arg("reconstruction"),
        "Remove track observations whose view has no remaining view graph "
        "edge to another view of the track; removes tracks with < 2 views. "
        "Returns the number of removed observations.");
  m.def("FilterViewPairsFromOrientation",
        theia::FilterViewPairsFromOrientation,
        py::arg("orientations"),
        py::arg("max_relative_rotation_difference_degrees"),
        py::arg("view_pairs"));
  m.def("FilterViewPairsFromRelativeTranslation",
        theia::FilterViewPairsFromRelativeTranslation,
        py::arg("options"),
        py::arg("orientations"),
        py::arg("view_graph"));
  m.def("RemoveDisconnectedViewPairs",
        theia::RemoveDisconnectedViewPairs,
        py::arg("view_graph"));

  // TwoViewInfo
  py::class_<theia::TwoViewInfo>(m, "TwoViewInfo")
      .def(py::init<>())
      .def_readwrite("focal_length_1", &theia::TwoViewInfo::focal_length_1)
      .def_readwrite("focal_length_2", &theia::TwoViewInfo::focal_length_2)
      .def_readwrite("position_2", &theia::TwoViewInfo::position_2)
      .def_readwrite("rotation_2", &theia::TwoViewInfo::rotation_2)
      .def_readwrite("num_verified_matches",
                     &theia::TwoViewInfo::num_verified_matches)
      .def_readwrite("num_homography_inliers",
                     &theia::TwoViewInfo::num_homography_inliers)
      .def_readwrite("visibility_score", &theia::TwoViewInfo::visibility_score)
      .def_readwrite("scale_estimate", &theia::TwoViewInfo::scale_estimate);

  m.def("SwapCameras", &theia::SwapCameras, py::arg("twoview_info"));

  // ViewGraph
  py::class_<theia::ViewGraph>(m, "ViewGraph")
      .def(py::init<>())
      .def("ReadFromDisk",
           &theia::ViewGraph::ReadFromDisk,
           py::arg("input_filepath"))
      .def("WriteToDisk",
           &theia::ViewGraph::WriteToDisk,
           py::arg("output_filepath"))
      .def("HasView", &theia::ViewGraph::HasView, py::arg("view_id"))
      .def("RemoveView", &theia::ViewGraph::RemoveView, py::arg("view_id"))
      .def("HasEdge",
           &theia::ViewGraph::HasEdge,
           py::arg("view_id_1"),
           py::arg("view_id_2"))
      .def("AddEdge",
           &theia::ViewGraph::AddEdge,
           py::arg("view_id_1"),
           py::arg("view_id_2"),
           py::arg("two_view_info"))
      .def("RemoveEdge",
           &theia::ViewGraph::RemoveEdge,
           py::arg("view_id_1"),
           py::arg("view_id_2"))
      .def("NumViews", &theia::ViewGraph::NumViews)
      .def("NumEdges", &theia::ViewGraph::NumEdges)
      .def("GetNeighborIdsForView",
           &theia::ViewGraph::GetNeighborIdsForView,
           py::arg("view_id"),
           py::return_value_policy::reference_internal)
      .def("GetEdge",
           &theia::ViewGraph::GetEdge,
           py::arg("view_id_1"),
           py::arg("view_id_2"),
           py::return_value_policy::reference_internal)
      .def("GetAllEdges", &theia::ViewGraph::GetAllEdges);
}

}  // namespace sfm
}  // namespace pytheia
