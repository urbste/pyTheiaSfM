"""Tests of the project's Eigen caster (src/pytheia/eigen_caster.h).

Builds a small test module with CMake; skipped where that is not possible.
EXPECTED holds what the previous bindings did with the same inputs: the shape and
values of the converted argument, or None if it raised. Where it accepted
strings, Fraction, complex, big-endian or None entries, the caster is stricter.
"""

import importlib
import os
import shutil
import subprocess
import sys
import warnings
from pathlib import Path

import numpy as np
import pytest
import fractions

_HERE = Path(__file__).resolve().parent
_REPO = _HERE.parents[1]


@pytest.fixture(scope="module")
def ext(tmp_path_factory):
    pytest.importorskip("nanobind")
    if shutil.which("cmake") is None:
        pytest.skip("cmake is not installed")
    build = tmp_path_factory.mktemp("eigen_caster_ext")
    command = ["cmake", "-S", str(_HERE / "eigen_caster_ext"), "-B", str(build),
               "-DPython_EXECUTABLE=" + sys.executable]
    # The Eigen which a build of the source tree fetched, if any.
    fetched = next(iter(sorted(_REPO.glob("build/*/_deps/eigen-src"))), "")
    eigen = os.environ.get("EIGEN_DIR") or str(fetched)
    if eigen:
        command.append("-DEIGEN_DIR=" + eigen)
    for step in (command, ["cmake", "--build", str(build)]):
        result = subprocess.run(step, capture_output=True, text=True)
        assert result.returncode == 0, result.stdout + result.stderr
    sys.path.insert(0, str(build))
    try:
        yield importlib.import_module("eigen_caster_ext")
    finally:
        sys.path.remove(str(build))


f8 = np.float64
def nc(a):  # non-contiguous view holding the same values
    a = np.asarray(a, dtype=f8)
    big = np.zeros(tuple(2 * s for s in a.shape))
    sl = tuple(slice(None, None, 2) for _ in a.shape)
    big[sl] = a
    return big[sl]
def ro(a):
    a = np.array(a, dtype=f8); a.flags.writeable = False; return a
M = [[1, 2, 3], [4, 5, 6], [7, 8, 9]]
CASES = []
def add(fn, label, make): CASES.append((fn, label, make))
for label, make in [
    ("list float", lambda: [1., 2., 3.]), ("list int", lambda: [1, 2, 3]),
    ("tuple", lambda: (1, 2, 3)), ("list np.float64/int64", lambda: [f8(1), np.int64(2), 3]),
    ("range", lambda: range(3)), ("float64 array", lambda: np.array([1., 2, 3])),
    ("int64 array", lambda: np.arange(3)), ("float32 array", lambda: np.arange(3, dtype=np.float32)),
    ("bool array", lambda: np.array([1, 0, 1], bool)), ("non-contiguous", lambda: nc([1, 2, 3])),
    ("negative stride", lambda: np.array([3., 2, 1])[::-1]), ("read-only", lambda: ro([1, 2, 3])),
    ("(3,1) array", lambda: np.ones((3, 1))), ("(1,3) array", lambda: np.ones((1, 3))),
    ("[[1],[2],[3]]", lambda: [[1], [2], [3]]), ("(3,3) array", lambda: np.eye(3)),
    ("wrong length list", lambda: [1, 2]), ("wrong length array", lambda: np.zeros(4)),
    ("None", lambda: None), ("scalar", lambda: 1.0), ("0-d array", lambda: np.array(1.0)),
    ("str", lambda: "123"), ("list of str", lambda: ["1", "2", "3"]),
    ("list with None", lambda: [1, None, 3]), ("complex array", lambda: np.array([1j, 2, 3])),
    ("set", lambda: {1, 2, 3}), ("generator", lambda: (i for i in range(3))),
    ("list Fraction", lambda: [fractions.Fraction(1, 2), 1, 2]), ("huge int list", lambda: [10**400, 1, 2]),
    ("big-endian array", lambda: np.array([1., 2, 3], dtype=">f8")),
    ("memoryview f64", lambda: memoryview(np.array([1., 2, 3]))),
]:
    add("v3", "V3d <- " + label, make)
add("v1", "V1d <- [900.0]", lambda: [900.0])
add("vi", "V3i <- [1,2,3]", lambda: [1, 2, 3])
add("vi", "V3i <- [1.5,2,3]", lambda: [1.5, 2, 3])
add("vi", "V3i <- float64 array [1.5,2,3]", lambda: np.array([1.5, 2, 3]))
for label, make in [
    ("list of lists", lambda: M), ("tuple of arrays", lambda: tuple(np.array(r) for r in M)),
    ("C order", lambda: np.array(M, f8)), ("F order", lambda: np.array(M, f8, order="F")),
    ("int64", lambda: np.array(M)), ("non-contiguous", lambda: nc(M)),
    ("flat list 9", lambda: list(range(9))), ("(9,) array", lambda: np.zeros(9)),
    ("(2,3) array", lambda: np.zeros((2, 3))), ("ragged list", lambda: [[1, 2, 3], [4, 5], [6, 7, 8]]),
    ("(1,3,3) array", lambda: np.zeros((1, 3, 3))),
]:
    add("m3", "M3d <- " + label, make)
add("m34", "M34 <- list of lists", lambda: [[1, 2, 3, 4], [5, 6, 7, 8], [9, 10, 11, 12]])
add("vx", "VectorXd <- list", lambda: [1, 2, 3]); add("vx", "VectorXd <- []", lambda: [])
add("vx", "VectorXd <- (3,1)", lambda: np.ones((3, 1))); add("vx", "VectorXd <- (2,2)", lambda: np.ones((2, 2)))
add("mx", "MatrixXd <- list of lists", lambda: [[1, 2], [3, 4]]); add("mx", "MatrixXd <- 1-D list", lambda: [1, 2, 3])
add("mx", "MatrixXd <- 1-D f64 array", lambda: np.ones(3))
add("m2x", "Matrix2Xd <- [[1,2,3],[4,5,6]]", lambda: [[1, 2, 3], [4, 5, 6]])
add("m2x", "Matrix2Xd <- 1-D [1,2]", lambda: [1, 2])
add("in_vec", "vector<V3d> <- list of lists", lambda: [[1, 2, 3]] * 2)
add("in_vec", "vector<V3d> <- (N,3) array", lambda: np.ones((2, 3)))
add("in_vec", "vector<V3d> <- (N,3) int array", lambda: np.ones((2, 3), int))
add("in_vec", "vector<V3d> <- list of (3,1)", lambda: [np.ones((3, 1))])
add("tup_in", "tuple<d,V2d> <- (1,[2,3])", lambda: (1, [2, 3]))
add("tup_in", "tuple<d,V2d> <- [1,array]", lambda: [1, np.array([2., 3])])

EXPECTED = {
    'V3d <- list float': ((3,), [1.0, 2.0, 3.0]),
    'V3d <- list int': ((3,), [1.0, 2.0, 3.0]),
    'V3d <- tuple': ((3,), [1.0, 2.0, 3.0]),
    'V3d <- list np.float64/int64': ((3,), [1.0, 2.0, 3.0]),
    'V3d <- range': ((3,), [0.0, 1.0, 2.0]),
    'V3d <- float64 array': ((3,), [1.0, 2.0, 3.0]),
    'V3d <- int64 array': ((3,), [0.0, 1.0, 2.0]),
    'V3d <- float32 array': ((3,), [0.0, 1.0, 2.0]),
    'V3d <- bool array': ((3,), [1.0, 0.0, 1.0]),
    'V3d <- non-contiguous': ((3,), [1.0, 2.0, 3.0]),
    'V3d <- negative stride': ((3,), [1.0, 2.0, 3.0]),
    'V3d <- read-only': ((3,), [1.0, 2.0, 3.0]),
    'V3d <- (3,1) array': ((3,), [1.0, 1.0, 1.0]),
    'V3d <- (1,3) array': None,
    'V3d <- [[1],[2],[3]]': ((3,), [1.0, 2.0, 3.0]),
    'V3d <- (3,3) array': None,
    'V3d <- wrong length list': None,
    'V3d <- wrong length array': None,
    'V3d <- None': None,
    'V3d <- scalar': None,
    'V3d <- 0-d array': None,
    'V3d <- str': None,
    'V3d <- list of str': None,
    'V3d <- list with None': None,
    'V3d <- complex array': None,
    'V3d <- set': None,
    'V3d <- generator': None,
    'V3d <- list Fraction': None,
    'V3d <- huge int list': None,
    'V3d <- big-endian array': None,
    'V3d <- memoryview f64': ((3,), [1.0, 2.0, 3.0]),
    'V1d <- [900.0]': ((), 900.0),
    'V3i <- [1,2,3]': ((3,), [1, 2, 3]),
    'V3i <- [1.5,2,3]': ((3,), [1, 2, 3]),
    'V3i <- float64 array [1.5,2,3]': ((3,), [1, 2, 3]),
    'M3d <- list of lists': ((3, 3), [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0], [7.0, 8.0, 9.0]]),
    'M3d <- tuple of arrays': ((3, 3), [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0], [7.0, 8.0, 9.0]]),
    'M3d <- C order': ((3, 3), [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0], [7.0, 8.0, 9.0]]),
    'M3d <- F order': ((3, 3), [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0], [7.0, 8.0, 9.0]]),
    'M3d <- int64': ((3, 3), [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0], [7.0, 8.0, 9.0]]),
    'M3d <- non-contiguous': ((3, 3), [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0], [7.0, 8.0, 9.0]]),
    'M3d <- flat list 9': None,
    'M3d <- (9,) array': None,
    'M3d <- (2,3) array': None,
    'M3d <- ragged list': None,
    'M3d <- (1,3,3) array': None,
    'M34 <- list of lists': ((3, 4), [[1.0, 2.0, 3.0, 4.0], [5.0, 6.0, 7.0, 8.0], [9.0, 10.0, 11.0, 12.0]]),
    'VectorXd <- list': ((3,), [1.0, 2.0, 3.0]),
    'VectorXd <- []': ((0,), []),
    'VectorXd <- (3,1)': ((3,), [1.0, 1.0, 1.0]),
    'VectorXd <- (2,2)': None,
    'MatrixXd <- list of lists': ((2, 2), [[1.0, 2.0], [3.0, 4.0]]),
    'MatrixXd <- 1-D list': ((3, 1), [[1.0], [2.0], [3.0]]),
    'MatrixXd <- 1-D f64 array': ((3, 1), [[1.0], [1.0], [1.0]]),
    'Matrix2Xd <- [[1,2,3],[4,5,6]]': ((2, 3), [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]),
    'Matrix2Xd <- 1-D [1,2]': ((2, 1), [[1.0], [2.0]]),
    'vector<V3d> <- list of lists': ((), 12.0),
    'vector<V3d> <- (N,3) array': ((), 6.0),
    'vector<V3d> <- (N,3) int array': ((), 6.0),
    'vector<V3d> <- list of (3,1)': ((), 3.0),
    'tuple<d,V2d> <- (1,[2,3])': ((), 6.0),
    'tuple<d,V2d> <- [1,array]': ((), 6.0),
}


@pytest.mark.parametrize("fn,label,make", CASES, ids=[c[1] for c in CASES])
def test_conversion(ext, fn, label, make):
    expected = EXPECTED[label]
    with warnings.catch_warnings():
        warnings.simplefilter("ignore")
        if expected is None:
            with pytest.raises((TypeError, ValueError, OverflowError)):
                getattr(ext, fn)(make())
            return
        result = np.asarray(getattr(ext, fn)(make()))
    shape, values = expected
    assert result.shape == shape
    np.testing.assert_array_equal(result, np.asarray(values).reshape(shape))


def test_overloads(ext):
    assert ext.ov34([1, 2, 3]) == "v3" and ext.ov34([1, 2, 3, 4]) == "v4"
    assert ext.ov34(np.zeros(4)) == "v4" and ext.ov34(np.arange(3)) == "v3"
    assert ext.ovvm(np.zeros(3)) == "vec" and ext.ovvm([1, 2]) == "vec"
    assert ext.ovvm(np.zeros((2, 2))) == "mat" and ext.ovvm([[1, 2], [3, 4]]) == "mat"
    assert ext.ovmv(np.eye(3)) == "m3" and ext.ovmv([[1, 0, 0]] * 3) == "m3"
    assert ext.ovmv([1, 2, 3]) == "v3" and ext.ovmv(np.ones(3)) == "v3"
    with pytest.raises(TypeError):
        ext.ov34([1, 2])


def test_fields_write_through(ext):
    s = ext.S()
    for name in ("value", "mat", "focal"):
        a = getattr(s, name)
        assert a.flags.writeable and not a.flags.owndata
        a.flat[0] = 42
        assert getattr(s, name).flat[0] == 42
    s.value[1] = 9
    s.ref()[2] = 8
    np.testing.assert_array_equal(s.value, [42, 9, 8])
    s.value = [1, 2, 3]
    s.focal = [900.0]
    s.mat = [[1, 2, 3], [4, 5, 6], [7, 8, 9]]
    assert s.focal[0] == 900 and s.mat[0, 1] == 2
    c = s.copy()
    c[0] = -1
    assert s.value[0] == 1
    with pytest.raises(TypeError):
        s.value = [1, 2]
    np.testing.assert_array_equal(s.value, [1, 2, 3])


def test_reference_keeps_parent_alive(ext):
    v = ext.S().ref()
    m = ext.S().mat
    np.testing.assert_array_equal(v, [1, 2, 3])
    np.testing.assert_array_equal(m, np.eye(3))


def test_returns(ext):
    a, b = ext.ret_v3(), ext.ret_v3()
    a[0] = 5
    assert b[0] == 1 and a.flags.writeable and a.dtype == np.float64 and a.shape == (3,)
    m = ext.ret_m3()
    np.testing.assert_array_equal(m, np.arange(1, 10).reshape(3, 3))
    d, v = ext.ret_tup()
    assert d == 2.5 and list(v) == [1, 2]
    r = ext.ret_vec(1000)
    assert len(r) == 1000 and list(r[999]) == [1, 2, 3]
    assert ext.mx(np.ones((50, 40))).shape == (50, 40)
    assert ext.vx(np.arange(500.0))[499] == 499


def test_struct_vector_field(ext):
    s = ext.S()
    s.pts = [[1, 2, 3]]
    p = s.pts
    p.append(np.zeros(3))  # the list is a copy ...
    assert len(s.pts) == 1
    p[0][0] = 100  # ... but its arrays are views into the C++ vector (as in stock nanobind)
    assert s.pts[0][0] == 100
