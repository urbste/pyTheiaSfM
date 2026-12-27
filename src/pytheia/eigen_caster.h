/*
    eigen_caster.h: include INSTEAD of <nanobind/eigen/dense.h>.

    Differences to stock nanobind for owning Eigen::Matrix types:
      * implicit-conversion pass: also accepts whatever numpy.asarray() can convert
        (lists, tuples, nested sequences, (n,1) arrays for column vectors, ...)
      * fixed-size vectors: direct read from float64 buffers / short lists
      * fixed-size types (<= 16 coefficients): returned arrays are built
        without the numpy.copy() round trip
    Map, Ref, expression and sparse types keep the stock behaviour.

    Parts of from_python()/from_cpp() are adapted from nanobind/eigen/dense.h,
    Copyright (c) 2023 Wenzel Jakob. All rights reserved. Use of that source
    code is governed by a BSD-style license (nanobind's LICENSE file).
*/
#pragma once

#include <nanobind/eigen/dense.h>
#include <cstring>

NAMESPACE_BEGIN(NB_NAMESPACE)
NAMESPACE_BEGIN(detail)

template <typename T> struct eigen_matrix_caster {
    using S = typename T::Scalar;
    static constexpr int R = T::RowsAtCompileTime, C = T::ColsAtCompileTime,
                         MR = T::MaxRowsAtCompileTime, MC = T::MaxColsAtCompileTime;
    using NDArray = array_for_eigen_t<T>;
    using NDArrayConst = array_for_eigen_t<T, const S>;
    static constexpr bool IsVec = bool(T::IsVectorAtCompileTime);
    static constexpr bool SmallFixed =
        T::SizeAtCompileTime != Eigen::Dynamic && T::SizeAtCompileTime <= 16;
    static constexpr bool FastVec =
        IsVec && SmallFixed && std::is_same_v<S, double>;

    // stubs: "ArrayLike" for arguments, NDArray[...] for return values
    NB_TYPE_CASTER(T, const_name('@') + const_name("numpy.typing.ArrayLike") +
                          const_name('@') + make_caster<NDArray>::Name + const_name('@'))

    bool from_python(handle src, uint32_t flags, cleanup_list *cleanup) noexcept {
        const bool convert = flags & (uint32_t) cast_flags::convert;
        if constexpr (FastVec) {
            PyObject *o = src.ptr();
            if (PyList_CheckExact(o) || PyTuple_CheckExact(o)) {
                if (!convert)
                    return false;
                if (from_short_sequence(o))
                    return true;
            } else if (from_buffer(o)) {
                return true;
            }
        }

        // Stock path: ndarray of matching shape (dtype/order converted if allowed)
        make_caster<NDArrayConst> caster;
        if (caster.from_python(src, flags & ~(uint32_t) cast_flags::accepts_none,
                               cleanup)) {
            const NDArrayConst &a = caster.value;
            if constexpr (IsVec)
                value.resize((Eigen::Index) a.shape(0));
            else
                value.resize((Eigen::Index) a.shape(0), (Eigen::Index) a.shape(1));
            if (a.size())
                memcpy(value.data(), a.data(), a.size() * sizeof(S));
            return true;
        }

        return convert && !src.is_none() && from_array_like(src);
    }

    /// list/tuple of exactly N Python floats/ints
    bool from_short_sequence(PyObject *o) noexcept {
        constexpr Py_ssize_t N = T::SizeAtCompileTime;
        if (PySequence_Size(o) != N)
            return false;
        for (Py_ssize_t i = 0; i < N; ++i) {
            object item = steal(PySequence_GetItem(o, i));
            double d = -1.0;
            if (item.is_valid() &&
                (PyFloat_Check(item.ptr()) || PyLong_Check(item.ptr())))
                d = PyFloat_AsDouble(item.ptr());
            else
                return false;
            if (d == -1.0 && PyErr_Occurred()) {
                PyErr_Clear();
                return false;
            }
            value[i] = d;
        }
        return true;
    }

    /// 1-D native float64 buffer of length N, any stride
    bool from_buffer(PyObject *o) noexcept {
        if (!PyObject_CheckBuffer(o))
            return false;
        Py_buffer view;
        if (PyObject_GetBuffer(o, &view, PyBUF_RECORDS_RO)) {
            PyErr_Clear();
            return false;
        }
        bool ok = view.ndim == 1 && view.shape[0] == T::SizeAtCompileTime &&
                  view.itemsize == sizeof(double) && view.format &&
                  view.format[0] == 'd' && view.format[1] == '\0';
        if (ok) {
            const char *p = (const char *) view.buf;
            for (int i = 0; i < T::SizeAtCompileTime; ++i)
                memcpy(value.data() + i, p + i * view.strides[0], sizeof(double));
        }
        PyBuffer_Release(&view);
        return ok;
    }

    /// Fallback for everything else: numpy.asarray() + the shape rules
    bool from_array_like(handle src) noexcept {
        using Any = ndarray<const S, numpy, f_contig>;
        Any a;
        try {
            object arr = module_::import_("numpy").attr("asarray")(src);
            if (!try_cast<Any>(arr, a, true))
                return false;
        } catch (...) {
            return false;
        }

        Eigen::Index rows, cols;
        if (a.ndim() == 2) { // must match exactly, e.g. (3,1) but not (1,3) for Vector3d
            rows = (Eigen::Index) a.shape(0);
            cols = (Eigen::Index) a.shape(1);
        } else if (a.ndim() == 1) {
            const Eigen::Index n = (Eigen::Index) a.shape(0);
            if constexpr (IsVec) {
                rows = T::RowsAtCompileTime == 1 ? 1 : n;
                cols = T::RowsAtCompileTime == 1 ? n : 1;
            } else if constexpr (R != Eigen::Dynamic && C != Eigen::Dynamic) {
                return false;
            } else if constexpr (C != Eigen::Dynamic) {
                rows = 1;
                cols = n;
            } else {
                rows = n;
                cols = 1;
            }
        } else {
            return false;
        }

        if ((R != Eigen::Dynamic && rows != R) || (C != Eigen::Dynamic && cols != C) ||
            (MR != Eigen::Dynamic && rows > MR) || (MC != Eigen::Dynamic && cols > MC))
            return false;

        value.resize(rows, cols);
        // 'a' is Fortran ordered (column major)
        using ColMajor = Eigen::Matrix<S, Eigen::Dynamic, Eigen::Dynamic>;
        if (value.size())
            value = Eigen::Map<const ColMajor>(a.data(), rows, cols);
        return true;
    }

    template <typename T2>
    static handle from_cpp(T2 &&v, rv_policy policy, cleanup_list *cleanup) noexcept {
        policy = infer_policy<T2>(policy);
        if constexpr (std::is_pointer_v<T2>)
            return from_cpp_internal((const T &) *v, policy, cleanup);
        else
            return from_cpp_internal((const T &) v, policy, cleanup);
    }

    static handle from_cpp_internal(const T &v, rv_policy policy,
                                    cleanup_list *cleanup) noexcept {
        constexpr int nd = ndim_v<T>;
        size_t shape[nd];
        int64_t strides[nd];
        if constexpr (nd == 1) {
            shape[0] = (size_t) v.size();
            strides[0] = v.innerStride();
        } else {
            shape[0] = (size_t) v.rows();
            shape[1] = (size_t) v.cols();
            strides[0] = v.rowStride();
            strides[1] = v.colStride();
        }

        void *ptr = (void *) v.data();
        object owner;
        const bool by_value = policy == rv_policy::move || policy == rv_policy::copy;

        // Hand a heap copy (small fixed types) or the moved buffer (large
        // dynamic types) to numpy, which then only needs to create a view.
        if (by_value &&
            (SmallFixed || (policy == rv_policy::move &&
                            T::SizeAtCompileTime == Eigen::Dynamic &&
                            (size_t) v.size() >= 1024 / sizeof(S)))) {
            T *temp = policy == rv_policy::move ? new T((T &&) v) : new T(v);
            owner = steal(PyCapsule_New(temp, nullptr, [](PyObject *c) {
                delete (T *) PyCapsule_GetPointer(c, nullptr);
            }));
            if (!owner.is_valid()) {
                delete temp;
                return handle();
            }
            ptr = temp->data();
            policy = rv_policy::reference;
        } else if (policy == rv_policy::move) {
            policy = rv_policy::copy;
        } else if (policy == rv_policy::reference_internal) {
            if (!cleanup || !cleanup->self())
                return handle();
            owner = borrow(cleanup->self());
            policy = rv_policy::reference;
        }

        object o = steal(make_caster<NDArray>::from_cpp(
            NDArray(ptr, nd, shape, owner, strides), policy, cleanup));
        return o.release();
    }
};

/* Takes precedence over dense.h's caster for Eigen::Matrix. The SFINAE condition
   must be spelled exactly like the one in dense.h (with T replaced by the
   Matrix), otherwise the two partial specializations are ambiguous. */
template <typename S, int R, int C, int O, int MR, int MC>
struct type_caster<
    Eigen::Matrix<S, R, C, O, MR, MC>,
    enable_if_t<is_eigen_plain_v<Eigen::Matrix<S, R, C, O, MR, MC>> &&
                is_ndarray_scalar_v<typename Eigen::Matrix<S, R, C, O, MR, MC>::Scalar>>>
    : eigen_matrix_caster<Eigen::Matrix<S, R, C, O, MR, MC>> {};

NAMESPACE_END(detail)
NAMESPACE_END(NB_NAMESPACE)
