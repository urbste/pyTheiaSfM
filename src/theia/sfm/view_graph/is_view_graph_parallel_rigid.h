// Copyright (C) 2026, pyTheia contributors. All rights reserved.
// New BSD license, see the license of pyTheia.

#ifndef THEIA_SFM_VIEW_GRAPH_IS_VIEW_GRAPH_PARALLEL_RIGID_H_
#define THEIA_SFM_VIEW_GRAPH_IS_VIEW_GRAPH_PARALLEL_RIGID_H_

#include <unordered_map>

#include "theia/sfm/twoview_info.h"
#include "theia/sfm/types.h"
#include "theia/util/hash.h"

namespace theia {

// Returns true if the directions of the relative translations on the edges of
// the view graph determine the positions of its views up to a translation and a
// scale ("parallel rigidity", see O. Ozyesil and A. Singer, "Robust camera
// location estimation by convex programming", CVPR 2015). If this is not the
// case, e.g., for a view with a single edge or two groups of views which share
// only one view, no position solver which uses only these directions can
// determine all positions.
//
// Only the edges matter, not the measurements on them: the test is for generic
// positions. It is exact (the rank is computed in a finite field) with a
// negligible probability of failure.
bool IsViewGraphParallelRigid(
    const std::unordered_map<ViewIdPair, TwoViewInfo>& view_pairs);

// The number of views of a large part of the view graph which is parallel rigid:
// the largest of a few sets grown from single view pairs by adding every view
// with view pairs to two views of the set. A lower bound of the size of the
// largest parallel rigid component, in time linear in the number of view pairs.
int NumViewsInLargeRigidSubgraph(
    const std::unordered_map<ViewIdPair, TwoViewInfo>& view_pairs);

}  // namespace theia

#endif  // THEIA_SFM_VIEW_GRAPH_IS_VIEW_GRAPH_PARALLEL_RIGID_H_
