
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

#include "pytheia/solvers/solvers.h"


#include <Eigen/Core>
#include <iostream>
#include <vector>

#include "theia/solvers/exhaustive_ransac.h"
#include "theia/solvers/exhaustive_sampler.h"
#include "theia/solvers/inlier_support.h"
#include "theia/solvers/lmed.h"
#include "theia/solvers/lmed_quality_measurement.h"
#include "theia/solvers/mle_quality_measurement.h"
#include "theia/solvers/prosac.h"
#include "theia/solvers/prosac_sampler.h"
#include "theia/solvers/quality_measurement.h"
#include "theia/solvers/random_sampler.h"
#include "theia/solvers/sample_consensus_estimator.h"
#include "theia/solvers/sampler.h"
#include "theia/util/random.h"

namespace pytheia {
namespace solvers {

void pytheia_solvers_classes(nb::module_& m) {
  m.def("SetDefaultRandomSeed", &theia::SetDefaultRandomSeed,
        nb::arg("seed"),
        "Seed default-constructed RNGs (RANSAC samplers, global estimators) "
        "with a fixed value instead of the clock.");
  m.def("ClearDefaultRandomSeed", &theia::ClearDefaultRandomSeed);
  m.def("HasDefaultRandomSeed", &theia::HasDefaultRandomSeed);

  // RandomNumberGenerator
  nb::class_<theia::RandomNumberGenerator>(
      m, "RandomNumberGenerator")
      .def(nb::init<>())
      .def(nb::init<int>(), nb::arg("seed"))
      .def("Seed", &theia::RandomNumberGenerator::Seed, nb::arg("seed"))
      .def("RandDouble", &theia::RandomNumberGenerator::RandDouble,
           nb::arg("lower"), nb::arg("upper"))
      .def("RandFloat", &theia::RandomNumberGenerator::RandFloat,
           nb::arg("lower"), nb::arg("upper"))
      .def("RandInt", &theia::RandomNumberGenerator::RandInt,
           nb::arg("lower"), nb::arg("upper"))
      .def("RandGaussian", &theia::RandomNumberGenerator::RandGaussian,
           nb::arg("mean"), nb::arg("std_dev"))

      ;

  // RansacSummary
  nb::class_<theia::RansacSummary>(m, "RansacSummary")
      .def(nb::init<>())
      .def_rw("inliers", &theia::RansacSummary::inliers)
      .def_rw("num_input_data_points",
                     &theia::RansacSummary::num_input_data_points)
      .def_rw("num_iterations", &theia::RansacSummary::num_iterations)
      .def_rw("confidence", &theia::RansacSummary::confidence)
      .def_rw("num_lo_iterations",
                     &theia::RansacSummary::num_lo_iterations);

  nb::class_<theia::RansacParameters>(m, "RansacParameters")
      .def(nb::init<>())
      // None selects a default seeded generator.
      .def_rw("rng", &theia::RansacParameters::rng,
              nb::for_setter(nb::arg("value").none()))
      .def_rw("error_thresh", &theia::RansacParameters::error_thresh,
                     "Inlier threshold on the estimator's SQUARED error in "
                     "NORMALIZED image coordinates (after inv(K)). For a pixel "
                     "threshold t_px and focal length f use (t_px / f) ** 2.")
      .def_rw("failure_probability",
                     &theia::RansacParameters::failure_probability)
      .def_rw("min_inlier_ratio",
                     &theia::RansacParameters::min_inlier_ratio)
      .def_rw("min_iterations", &theia::RansacParameters::min_iterations)
      .def_rw("max_iterations", &theia::RansacParameters::max_iterations)
      .def_prop_rw("use_mle",
                   BoolGetter(&theia::RansacParameters::use_mle),
                   BoolSetter(&theia::RansacParameters::use_mle))
      .def_prop_rw("use_magsac",
                   BoolGetter(&theia::RansacParameters::use_magsac),
                   BoolSetter(&theia::RansacParameters::use_magsac))
      .def_prop_rw("use_lo",
                   BoolGetter(&theia::RansacParameters::use_lo),
                   BoolSetter(&theia::RansacParameters::use_lo))
      .def_rw("lo_start_iterations",
                     &theia::RansacParameters::lo_start_iterations)
      .def_rw("lo_max_refinements",
                     &theia::RansacParameters::lo_max_refinements)
      .def_prop_rw("use_Tdd_test",
                   BoolGetter(&theia::RansacParameters::use_Tdd_test),
                   BoolSetter(&theia::RansacParameters::use_Tdd_test))
      .def_prop_rw("use_sturm_5pt",
                   BoolGetter(&theia::RansacParameters::use_sturm_5pt),
                   BoolSetter(&theia::RansacParameters::use_sturm_5pt));
}

void pytheia_solvers(nb::module_& m) {
  nb::module_ m_submodule = m.def_submodule("solvers");
  pytheia_solvers_classes(m_submodule);
}

}  // namespace solvers
}  // namespace pytheia