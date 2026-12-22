# AGENTS.md — pyTheiaSfM

Guidance for automated coding agents and contributors working in this repository.

## Using the library (C++ / Python)

If you need to **call** pyTheia / Theia from application code (monocular SfM, calibrated rigs, I/O), read the agent-oriented usage guide first:

→ **[`docs/content/agent_usage.md`](docs/content/agent_usage.md)** (also published in the MkDocs site as *Agent usage guide*)

That page covers the mental model, Python ↔ C++ name map, canonical pipelines, and do/don't rules. This file (`AGENTS.md`) is about **working inside this repo** (layout, build, tests, style).

## What this project is

**pyTheia** exposes [TheiaSfM](http://www.theia-sfm.org) to Python via **pybind11**. The C++ library lives under [`src/theia/`](src/theia/) (SfM pipelines, cameras, bundle adjustment, geometric vision solvers, etc.).

- **Public import:** `import pytheia as pt`
- **Native module:** `pytheia.pytheia` — the compiled extension. [`src/pytheia/__init__.py`](src/pytheia/__init__.py) re-exports `io`, `math`, `matching`, `mvs`, `sfm`, `solvers`.
- **C++ namespace:** `theia::` (e.g. `theia::Reconstruction`), includes under `"theia/sfm/..."`.

**Interfaces are still evolving** (see the [README](README.md)). Prefer backward-compatible Python API changes; when you change bindings or signatures, **regenerate or hand-update stubs** and keep docs/examples consistent.

**Scope:** pyTheia is not a full end-to-end SfM product. Feature detection, matching, and image preprocessing are intentionally left to the application (see [Differences to TheiaSfM](docs/content/differences.md)).

## Repository map

| Area | Path | Notes |
|------|------|--------|
| Core Theia C++ | [`src/theia/`](src/theia/) | Algorithms, `Reconstruction`, cameras, BA, etc. |
| Python bindings | [`src/pytheia/`](src/pytheia/) | [`pytheia_pybind.cc`](src/pytheia/pytheia_pybind.cc), [`pytheia_pybind.h`](src/pytheia/pytheia_pybind.h), and domain sources: [`matching/`](src/pytheia/matching/), [`sfm/`](src/pytheia/sfm/), [`solvers/`](src/pytheia/solvers/), [`math/`](src/pytheia/math/), [`mvs/`](src/pytheia/mvs/), [`io/`](src/pytheia/io/) — listed in [`src/pytheia/CMakeLists.txt`](src/pytheia/CMakeLists.txt) |
| Type stubs (PEP 561) | [`src/pytheia/pytheia.pyi`](src/pytheia/pytheia.pyi), [`src/pytheia/pytheia/`](src/pytheia/pytheia/) | Produced by the build / [`dev/generate_stubs.sh`](dev/generate_stubs.sh) |
| Python tests & examples | [`pytests/`](pytests/), [`pyexamples/`](pyexamples/) | Topic folders under `pyexamples/` (`sfm/`, `stereo/`, `preprocess/`, …); pytest under `pytests/` |
| Vendored dependencies | [`libraries/`](libraries/) | Vendored in-tree (`pybind11`, `cereal`, `gtest`, etc.); no `.gitmodules` |
| Documentation | [`docs/mkdocs.yml`](docs/mkdocs.yml), [`docs/content/`](docs/content/) | MkDocs site; dual Python/C++ tabbed examples in [`docs/content/contributions.md`](docs/content/contributions.md) |

## Build flow

[`setup.py`](setup.py) drives the extension build:

1. Runs **CMake** in `cmake_build/` (from repo root) with `-DPYTHON_BUILD=ON` and Python include/lib paths.
2. Runs **`make`** in `cmake_build/`.
3. Copies the built `pytheia` shared library into [`src/pytheia/`](src/pytheia/).
4. Optionally runs **`pybind11-stubgen`** to refresh `.pyi` files (unless disabled).

```mermaid
flowchart LR
  setup_py[setup.py]
  cmake_build[cmake_build]
  ext[src/pytheia extension .so]
  stubs[pyi stubs]
  setup_py --> cmake_build
  cmake_build --> ext
  setup_py --> stubs
```

### Environment variables

| Variable | Effect |
|----------|--------|
| `BUILD_MARCH_NATIVE` | `1` enables native CPU tuning in CMake; [`build_and_install.sh`](build_and_install.sh) sets `0` for portable wheels. |
| `GENERATE_STUBS` | Set to `0` to skip stub generation during `setup.py` (see [Type information](docs/content/python_wrapper.md)). |

### System dependencies

A local compile needs CMake 3.15+, a C++17 compiler, header-only **Eigen 5.0+**, the system thread library and Python (for the bindings). There are no other external dependencies: the nonlinear solver (`src/theia/opt/`), logging (`src/theia/util/logging.{h,cc}`) and flag parsing are native, and `libraries/miniglog/` provides `<glog/logging.h>` and `<gflags/gflags.h>` shims. The optional `-DTHEIA_WITH_CUDA_SOLVERS=ON` (initialization-free SfM only) needs the CUDA toolkit. See [`docs/content/building.md`](docs/content/building.md). **Do not duplicate** full install steps here.

Convenience script (cleans artifacts, builds wheel, reinstalls): `sh build_and_install.sh`.

### CMake

Root [`CMakeLists.txt`](CMakeLists.txt) defines `PYTHON_BUILD` and other build options.

`-DBUILD_APPS=ON` (default `OFF`) adds the native command line tools in [`src/apps/`](src/apps/) (`theia_global_sfm`, `theia_incremental_sfm`, `theia_hybrid_sfm`, `theia_info`, `theia_convert`; see [docs/content/cli.md](docs/content/cli.md#native-applications)). It is independent of `PYTHON_BUILD`, which the wheel build uses, and does not change the wheel. Build it in a separate directory, e.g. `mkdir build_apps && cd build_apps && cmake .. -DBUILD_APPS=ON -DPYTHON_BUILD=OFF`.

## Testing and verification

After C++ or binding changes:

- Run **`python -m pytest pytests/`** from the repository root (with `PYTHONPATH` including the built package, typically `src`, or after `pip install -e .` / wheel install).
- Run targeted scripts when appropriate, e.g. **`python pytests/sfm_pipeline.py --image_path ...`** (see [Examples showcase](docs/content/examples_showcase.md)). `pytests/test_readme_examples.py` runs the Python blocks of the README.

**C++ tests:** ~118 `*_test.cc` files exist under `src/theia/`, but most are commented out in `src/theia/CMakeLists.txt` and wheel builds pass `-DBUILD_TESTING=OFF`. Re-enabling a core subset is a separate effort.

If `import pytheia` fails on Linux with **GLIBCXX** errors (often in Conda), see [Building: GLIBCXX](docs/content/building.md#section-glibcxx).

## CI and release

[`.github/workflows/build_wheels.yml`](.github/workflows/build_wheels.yml) builds Linux wheels inside Docker (`quay.io/pypa/manylinux_2_28_x86_64`, `build-wheel-linux.sh`, installing header-only Eigen 5.0.1). Vendored `libraries/` is already in the repository.

## Style and contributions

- **C++:** Upstream Theia follows [Google’s C++ style guide](https://google.github.io/styleguide/cppguide.html); match existing code in this fork.
- **Python-facing API:** Prefer examples using `import pytheia as pt`; update stubs and narrative docs when the public surface changes.

## What not to assume

- Feature pipelines and dataset-specific tuning are out of scope for the core library; examples under `pytests/` and `pyexamples/` illustrate usage patterns only.
