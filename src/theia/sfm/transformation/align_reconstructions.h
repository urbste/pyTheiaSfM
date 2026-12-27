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
// Author: Chris Sweeney (cmsweeney@cs.ucsb.edu)

#ifndef THEIA_SFM_TRANSFORMATION_ALIGN_RECONSTRUCTIONS_H_
#define THEIA_SFM_TRANSFORMATION_ALIGN_RECONSTRUCTIONS_H_

#include "theia/sfm/similarity_transformation.h"
#include <Eigen/Core>

namespace theia {
class Reconstruction;

// Transforms |reconstruction2| so that the positions of the cameras which it
// shares (by view name) with |reconstruction1| agree as well as possible.
// If the similarity transformation is not determined by these positions (fewer
// than 3 common views, or positions on a line), |reconstruction2| stays as it
// is, the identity is returned and |success| is set to false. Otherwise the
// rotation, translation and scale which were applied are returned.
SimilarityTransformation AlignReconstructions(
    const Reconstruction& reconstruction1,
    Reconstruction* reconstruction2,
    bool* success = nullptr);

// Aligns the reconstructions so that their commons cameras have the closest
// positions. This method is robust by using RANSAC to compute similarity
// transformations with inliers having a position distance less than
// robust_error_threshold. A final alignment is run on the inliers of the best
// RANSAC estimation.
// Also returns the alignment result, i.e. rotation, translation and scale.
SimilarityTransformation AlignReconstructionsRobust(
    const double robust_error_threshold,
    const Reconstruction& reconstruction1,
    Reconstruction* reconstruction2,
    bool* success = nullptr);

// Aligns two reconstructions using Sim3. We optimize multiple objectives:
// 1. The a pose graph as common cameras between both reconstructions need to have identical poses.
// 2. The reprojection error within the second reconstruction, as with each iteration
//    the reconstruction is updated. So we need to also construct a pose graph for the second reconstruction
//    that keeps the poses consistent
void AlignOverlapReconstructionsWithPointsAndPosesRobust(
    const Reconstruction& reconstruction1,
    Reconstruction* reconstruction2);
}  // namespace theia


#endif  // THEIA_SFM_TRANSFORMATION_ALIGN_RECONSTRUCTIONS_H_
