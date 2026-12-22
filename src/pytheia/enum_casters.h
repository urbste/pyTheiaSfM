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
// Author: Steffen Urban (urbse@googlemail.com)
#pragma once

// Included by bindings.h only.
//
// nanobind converts a Python int to an enum which was declared with
// nb::is_arithmetic(). Enum arguments and fields accept only members of their
// own enum, so every bound enum gets a caster without implicit conversions.

#include <nanobind/nanobind.h>

#include "theia/matching/create_feature_matcher.h"
#include "theia/opt/solver_types.h"
#include "theia/sfm/bundle_adjustment/bundle_adjustment.h"
#include "theia/sfm/bundle_adjustment/create_loss_function.h"
#include "theia/sfm/camera/camera_intrinsics_model_type.h"
#include "theia/sfm/create_and_initialize_ransac_variant.h"
#include "theia/sfm/estimate_track.h"
#include "theia/sfm/estimators/estimate_calibrated_absolute_pose.h"
#include "theia/sfm/init_free/init_free_options.h"
#include "theia/sfm/reconstruction_estimator_options.h"
#include "theia/sfm/transformation/align_point_clouds.h"

// NB_TYPE_CASTER and the helpers it uses are only visible inside nanobind.
NAMESPACE_BEGIN(NB_NAMESPACE)
NAMESPACE_BEGIN(detail)

template <typename E>
struct strict_enum_caster {
  NB_TYPE_CASTER(E, const_name<E>())

  bool from_python(handle src,
                   uint32_t flags,
                   cleanup_list* cleanup) noexcept {
    int64_t result;
    const bool ok = NB_CALL(enum_from_python)(
        NB_CTX_C(cleanup), &typeid(E), src.ptr(), &result,
        flags & ~(uint32_t)cast_flags::convert);
    if (ok) {
      value = static_cast<E>(result);
    }
    return ok;
  }

  static handle from_cpp(E src, rv_policy, cleanup_list* cleanup) noexcept {
    return NB_CALL(enum_from_cpp)(NB_CTX_C(cleanup), &typeid(E), (int64_t)src);
  }
};

NAMESPACE_END(detail)
NAMESPACE_END(NB_NAMESPACE)

#define PYTHEIA_STRICT_ENUM(E)                                      \
  template <>                                                       \
  struct nanobind::detail::type_caster<E>                           \
      : strict_enum_caster<E> {};

PYTHEIA_STRICT_ENUM(theia::BundleAdjustmentBackend)
PYTHEIA_STRICT_ENUM(theia::CameraIntrinsicsModelType)
PYTHEIA_STRICT_ENUM(theia::GlobalPositionEstimatorType)
PYTHEIA_STRICT_ENUM(theia::GlobalRotationEstimatorType)
PYTHEIA_STRICT_ENUM(theia::GravityPriorErrorType)
PYTHEIA_STRICT_ENUM(theia::InitFreeCameraInitType)
PYTHEIA_STRICT_ENUM(theia::InitFreeRestartSelection)
PYTHEIA_STRICT_ENUM(theia::LossFunctionType)
PYTHEIA_STRICT_ENUM(theia::MatchingStrategy)
PYTHEIA_STRICT_ENUM(theia::MetricUpgradeType)
PYTHEIA_STRICT_ENUM(theia::opt::DenseLinearAlgebraLibraryType)
PYTHEIA_STRICT_ENUM(theia::OptimizeIntrinsicsType)
PYTHEIA_STRICT_ENUM(theia::opt::LinearSolverType)
PYTHEIA_STRICT_ENUM(theia::opt::PreconditionerType)
PYTHEIA_STRICT_ENUM(theia::opt::SparseLinearAlgebraLibraryType)
PYTHEIA_STRICT_ENUM(theia::opt::VisibilityClusteringType)
PYTHEIA_STRICT_ENUM(theia::OseFormulationType)
PYTHEIA_STRICT_ENUM(theia::OseObservationNormalization)
PYTHEIA_STRICT_ENUM(theia::PnPType)
PYTHEIA_STRICT_ENUM(theia::RansacType)
PYTHEIA_STRICT_ENUM(theia::ReconstructionEstimatorType)
PYTHEIA_STRICT_ENUM(theia::ReducedCameraSolverType)
PYTHEIA_STRICT_ENUM(theia::RotationWeightingType)
PYTHEIA_STRICT_ENUM(theia::Sim3AlignmentType)
PYTHEIA_STRICT_ENUM(theia::TrackParametrizationType)
PYTHEIA_STRICT_ENUM(theia::TriangulationMethodType)
PYTHEIA_STRICT_ENUM(theia::VarProRobustLossType)

#undef PYTHEIA_STRICT_ENUM
