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

#pragma once

#include "../bindings.h"

namespace pytheia {
namespace sfm {

// Registers the sfm submodule by calling the functions below.
void pytheia_sfm(nb::module_& m);

// One function per file in this folder, named after it. They take the sfm
// submodule.
void BindCameraModels(nb::module_& m);
void BindCamera(nb::module_& m);
void BindPose(nb::module_& m);
void BindTransformation(nb::module_& m);
void BindRansacEstimators(nb::module_& m);
void BindTriangulation(nb::module_& m);
void BindTwoView(nb::module_& m);
void BindViewGraph(nb::module_& m);
void BindViewTrack(nb::module_& m);
void BindReconstruction(nb::module_& m);
void BindBundleAdjustment(nb::module_& m);
void BindPositionEstimation(nb::module_& m);
void BindRotationEstimation(nb::module_& m);
void BindReconstructionEstimatorOptions(nb::module_& m);
void BindReconstructionEstimator(nb::module_& m);
void BindInitFreeOptions(nb::module_& m);
void BindInitFree(nb::module_& m);

}  // namespace sfm
}  // namespace pytheia
