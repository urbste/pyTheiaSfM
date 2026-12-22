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

// Every translation unit has to see the same type casters, otherwise the same
// std or Eigen type gets converted in different ways (and violates the ODR).
// So this is the only header which includes nanobind, and the binding files
// include nothing else of it.
#include <cstdlib>

#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/operators.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/list.h>
#include <nanobind/stl/map.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/set.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/unique_ptr.h>
#include <nanobind/stl/unordered_map.h>
#include <nanobind/stl/unordered_set.h>

// Replaces <nanobind/eigen/dense.h>.
#include "pytheia/eigen_caster.h"
// Casters of the bound enums.
#include "pytheia/enum_casters.h"
// bool arguments, and std::vector instead of <nanobind/stl/vector.h>.
#include "pytheia/casters.h"

namespace nb = nanobind;

namespace pytheia {

// Call guard of the long running functions: other Python threads run during the
// C++ call. Arguments are converted before and results after it. Do not use it
// for functions which touch Python objects.
using ReleaseGil = nb::call_guard<nb::gil_scoped_release>;

// An enum which compares and hashes like its integer value, with the repr of
// Python's enum module ("<Type.NAME: value>").
template <typename E>
nb::enum_<E> MakeEnum(nb::handle scope, const char* name) {
  static_assert(
      std::is_base_of_v<nb::detail::strict_enum_caster<E>,
                        nb::detail::make_caster<E>>,
      "Add the enum to enum_casters.h.");
  nb::enum_<E> type(scope, name, nb::is_arithmetic());
  // nanobind's stubgen copies repr(value) into the stubs, where it needs
  // nanobind's own "Type.NAME".
  if (std::getenv("NB_STUBGEN") == nullptr) {
    type.attr("__repr__") =
        nb::module_::import_("enum").attr("Enum").attr("__repr__");
  }
  return type;
}

// Accessors for bool fields, see Bool in casters.h. Use them instead of def_rw.
template <typename Class>
auto BoolGetter(bool Class::*field) {
  return [field](const Class& self) { return self.*field; };
}
template <typename Class>
auto BoolSetter(bool Class::*field) {
  return [field](Class& self, Bool value) { self.*field = value; };
}

// Return type of the getters made by ReadOnlyField().
template <typename T>
struct ReadOnlyRef {
  const T* value;
};

// Getter for a field which cannot be assigned. Arrays are views into the object,
// like those of def_rw, but they are read-only.
template <typename Class, typename Member>
auto ReadOnlyField(Member Class::*field) {
  return [field](const Class& self) {
    return ReadOnlyRef<Member>{&(self.*field)};
  };
}

}  // namespace pytheia

NAMESPACE_BEGIN(NB_NAMESPACE)
NAMESPACE_BEGIN(detail)

template <typename T>
struct type_caster<pytheia::ReadOnlyRef<T>> {
  static constexpr auto Name = make_caster<T>::Name;

  static handle from_cpp(const pytheia::ReadOnlyRef<T>& ref,
                         rv_policy,
                         cleanup_list* cleanup) noexcept {
    object result = steal(make_caster<T>::from_cpp(
        *ref.value, rv_policy::reference_internal, cleanup));
    if (result.is_valid()) {
      SetReadOnly(result);
    }
    return result.release();
  }

  // Also the arrays of a list, as returned for std::vector<Eigen::...>.
  static void SetReadOnly(handle value) noexcept {
    if (PyList_Check(value.ptr())) {
      for (Py_ssize_t i = 0; i < PyList_Size(value.ptr()); ++i) {
        SetReadOnly(PyList_GetItem(value.ptr(), i));
      }
    } else if (ndarray_check(value)) {
      PyObject* flags = PyObject_GetAttrString(value.ptr(), "flags");
      if (!flags || PyObject_SetAttrString(flags, "writeable", Py_False)) {
        PyErr_Clear();
      }
      Py_XDECREF(flags);
    }
  }
};

NAMESPACE_END(detail)
NAMESPACE_END(NB_NAMESPACE)
