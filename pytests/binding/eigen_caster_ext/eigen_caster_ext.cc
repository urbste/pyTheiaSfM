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

// Test module for src/pytheia/eigen_caster.h, built by test_eigen_caster.py.

#include <nanobind/nanobind.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/vector.h>

#include <tuple>
#include <vector>

#include "eigen_caster.h"

namespace nb = nanobind;
using V2 = Eigen::Vector2d;
using V3 = Eigen::Vector3d;
using V4 = Eigen::Vector4d;
using M3 = Eigen::Matrix3d;
using M34 = Eigen::Matrix<double, 3, 4>;
using VX = Eigen::VectorXd;
using MX = Eigen::MatrixXd;

struct S {
  V3 value{1, 2, 3};
  M3 mat = M3::Identity();
  Eigen::Matrix<double, 1, 1> focal{5.0};
  int i = 7;
  std::vector<V3> pts;
  const V3& ref() const { return value; }
  V3 copy() const { return value; }
  int num() const { return i; }
};

NB_MODULE(eigen_caster_ext, m) {
  m.def("v2", [](const V2 &v) { return V2(v); });
  m.def("v3", [](const V3 &v) { return V3(v); });
  m.def("v3_in", [](const V3 &v) { return v.sum(); });
  m.def("v4", [](const V4 &v) { return V4(v); });
  m.def("v1", [](const Eigen::Matrix<double,1,1> &v) { return v[0]; });
  m.def("vi", [](const Eigen::Vector3i &v) { return Eigen::Vector3i(v); });
  m.def("m3", [](const M3 &v) { return M3(v); });
  m.def("m34", [](const M34 &v) { return M34(v); });
  m.def("vx", [](const VX &v) { return VX(v); });
  m.def("mx", [](const MX &v) { return MX(v); });
  m.def("m2x", [](const Eigen::Matrix2Xd &v) { return Eigen::Matrix2Xd(v); });
  m.def("ret_v3", []() { return V3(1, 2, 3); });
  m.def("ret_m3", []() { M3 m; m << 1,2,3,4,5,6,7,8,9; return m; });
  m.def("ret_tup", []() { return std::make_tuple(2.5, V2(1, 2)); });
  m.def("ret_vec", [](int n) { std::vector<V3> r((size_t) n, V3(1, 2, 3)); return r; });
  m.def("in_vec", [](const std::vector<V3> &v) { double s = 0; for (auto &x : v) s += x.sum(); return s; });
  m.def("in_vec2", [](const std::vector<V2> &v) { return v.size(); });
  m.def("tup_in", [](const std::tuple<double, V2> &t) { return std::get<0>(t) + std::get<1>(t).sum(); });
  m.def("ov34", [](const V3 &) { return "v3"; }); m.def("ov34", [](const V4 &) { return "v4"; });
  m.def("ovvm", [](const VX &) { return "vec"; }); m.def("ovvm", [](const MX &) { return "mat"; });
  m.def("ovmv", [](const M3 &) { return "m3"; }); m.def("ovmv", [](const V3 &) { return "v3"; });

  nb::class_<S>(m, "S")
      .def(nb::init<>())
      .def_rw("value", &S::value)
      .def_rw("mat", &S::mat)
      .def_rw("focal", &S::focal)
      .def_rw("i", &S::i)
      .def_rw("pts", &S::pts)
      .def("ref", &S::ref, nb::rv_policy::reference_internal)
      .def("copy", &S::copy)
      .def("num", &S::num);
}
