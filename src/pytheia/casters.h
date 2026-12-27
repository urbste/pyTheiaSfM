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

// Included by bindings.h only. Widens two of nanobind's argument conversions
// (bool and std::vector).

#include <nanobind/nanobind.h>
#include <nanobind/stl/detail/nb_list.h>

#include <vector>

namespace pytheia {

// Parameter type for bool arguments. nanobind's bool accepts only True and
// False; this also takes numpy.bool_, numbers and other objects with
// __bool__. None is rejected.
struct Bool {
  bool value = false;
  operator bool() const { return value; }
};

}  // namespace pytheia

NAMESPACE_BEGIN(NB_NAMESPACE)
NAMESPACE_BEGIN(detail)

template <>
struct type_caster<pytheia::Bool> {
  NB_TYPE_CASTER(pytheia::Bool, const_name("bool"))

  bool from_python(handle src, uint32_t flags, cleanup_list*) noexcept {
    PyObject* o = src.ptr();
    if (o == Py_True || o == Py_False) {
      value.value = o == Py_True;
      return true;
    }
    // PyType_GetSlot also works with the stable ABI, which hides the type struct.
    const auto nb_bool =
        reinterpret_cast<inquiry>(PyType_GetSlot(Py_TYPE(o), Py_nb_bool));
    if (!(flags & (uint32_t)cast_flags::convert) || o == Py_None || !nb_bool) {
      return false;
    }
    const int result = nb_bool(o);
    if (result < 0) {
      PyErr_Clear();
      return false;
    }
    value.value = result != 0;
    return true;
  }

  static handle from_cpp(bool src, rv_policy, cleanup_list*) noexcept {
    return handle(src ? Py_True : Py_False).inc_ref();
  }
};

// PyGen_Check is not part of the stable ABI.
inline bool is_generator(PyObject* o) noexcept {
#if defined(Py_LIMITED_API)
  static PyObject* type =
      object(module_::import_("types").attr("GeneratorType")).release().ptr();
  return PyObject_TypeCheck(o, reinterpret_cast<PyTypeObject*>(type));
#else
  return PyGen_Check(o);
#endif
}

// Like nanobind's caster, but also converts sets, generators, dict views, map
// and zip objects.
template <typename List, typename Entry>
struct iterable_list_caster : list_caster<List, Entry> {
  // For the stubs: nanobind's "Sequence[...]" would reject numpy arrays.
  static constexpr auto Name =
      io_name("collections.abc.Iterable", "list") + const_name("[") +
      make_caster<Entry>::Name + const_name("]");

  bool from_python(handle src, uint32_t flags, cleanup_list* cleanup) noexcept {
    PyObject* o = src.ptr();
    object list;
    if (!PySequence_Check(o) &&
        (PyAnySet_Check(o) || is_generator(o) || PyDictKeys_Check(o) ||
         PyDictValues_Check(o) || PyDictItems_Check(o) ||
         Py_IS_TYPE(o, &PyMap_Type) || Py_IS_TYPE(o, &PyZip_Type))) {
      // Not while looking for an exact overload: this may consume src.
      if (!(flags & (uint32_t)cast_flags::convert)) {
        return false;
      }
      list = steal(PySequence_List(o));
      if (!list.is_valid()) {
        PyErr_Clear();
        return false;
      }
      src = list;
    }
    return list_caster<List, Entry>::from_python(src, flags, cleanup);
  }
};

template <typename Type, typename Alloc>
struct type_caster<std::vector<Type, Alloc>>
    : iterable_list_caster<std::vector<Type, Alloc>, Type> {};

template <typename Alloc>
struct type_caster<std::vector<bool, Alloc>>
    : iterable_list_caster<std::vector<bool, Alloc>, pytheia::Bool> {};

NAMESPACE_END(detail)
NAMESPACE_END(NB_NAMESPACE)
