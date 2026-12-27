# Migrating to 2.0 {#chapter-migrating}

Module, class, method and argument names are the same as in 1.x. Most code needs no change. The [release notes](releases.md#release-2-0-0) describe everything else that is new.

## Requirements {#section-requirements}

- Python 3.10 or newer (1.x was the last series for Python 3.9).
- NumPy 1.23 or newer, installed by pip as a dependency.
- When building from source: header-only Eigen 5.0+. Ceres Solver, SuiteSparse, glog and gflags are no longer used. See [Building](building.md#section-dependencies).

## Python behaviour {#section-python-behaviour}

The bindings moved from pybind11 to nanobind.

| Before (pybind11) | Now (nanobind) |
|---|---|
| `E.A == 1` was `False`; `E.A < E.B` raised | Enums are `IntEnum`s: `E.A == 1` is `True`, ordering and arithmetic work, and members of different enums with the same value compare equal |
| `E(1000)` created an unnamed value | raises `ValueError` |
| Eigen fields (`feature.point`) were read-only arrays | writable in place: `feature.point[0] = 1.0` changes the object |
| `None` passed for a `bool` meant `False` | `TypeError` |
| `None` for some pointer arguments crashed the interpreter | `TypeError` |
| `bytes` were accepted for `str` | `TypeError` |
| `np.bool_` was accepted for `int` arguments | `TypeError` |
| `np.float32` was accepted (and truncated) for `int` arguments | `TypeError` |
| big-endian arrays, and lists of strings, were converted to Eigen types | `TypeError` |

- `View.GetFeature(track_id)` returns a copy (or `None`), not a reference into the view. Use `View.UpdateFeature` to change a stored feature.
- Position estimators and `TrackEstimator` keep the `Reconstruction` they were created with alive.
- `pt.sfm.DenseLinearAlgebraLibraryType.CUDA` and `pt.sfm.SparseLinearAlgebraLibraryType.CUDA_SPARSE` (only present in builds against a Ceres with CUDA) are gone. Use `DenseLinearAlgebraLibraryType.EIGEN` and `SparseLinearAlgebraLibraryType.EIGEN_SPARSE`: bundle adjustment runs on the CPU.

## C++ {#section-cpp}

- A pointer from `View::GetFeature` is invalid after `AddFeature` or `RemoveFeature` on the same view.
- Bundle adjustment has no Ceres or CUDA backend any more.
- `<glog/logging.h>` and `<gflags/gflags.h>` are shims in `libraries/miniglog/` without glog's `FLAGS_*` variables. See [Logging](building.md#section-logging).

## Building {#section-building-changes}

| 1.x | 2.0 |
|-----|-----|
| `python setup.py bdist_wheel`, `sh build_and_install.sh` | `pip wheel .`, `pip install .` |
| scripts in `pypackage/`, `Dockerfile` | [cibuildwheel](building.md#section-wheels) |
| `GENERATE_STUBS` | `python dev/stubs.py` |
