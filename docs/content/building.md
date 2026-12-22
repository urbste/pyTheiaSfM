# Building pyTheia Library {#chapter-building}

Source and issues: [pyTheiaSfM on GitHub](https://github.com/urbste/pyTheiaSfM).

## Dependencies {#section-dependencies}

| Dependency | Role |
|------------|------|
| C++17 compiler, **CMake 3.15+** | Toolchain |
| **[Eigen](https://eigen.tuxfamily.org/) 5.0+** | Linear algebra (header-only; auto-fetched if not installed) |
| System thread library | Multithreading |
| Python 3.10+ with development headers | Python bindings |
| [nanobind](https://nanobind.readthedocs.io) 3.1.0 | Python bindings (installed by pip as a build requirement) |

Eigen is the only external C++ library to install (and CMake automatically fetches Eigen 5.0.1 headers when Eigen 5.0+ is not installed locally; pass `-DTHEIA_FETCH_EIGEN=OFF` for offline builds). The nonlinear solver, logging and command line flags are part of pyTheia, and the other third-party code is in `libraries/`. NEON kernels for ARM64 are included.

The optional CUDA solvers of the [initialization-free estimator](init_free.md) (`-DTHEIA_WITH_CUDA_SOLVERS=ON`, default `OFF`) also need the CUDA toolkit (host libraries only, no CUDA compiler). Bundle adjustment has no GPU backend.

## Building on Linux or WSL2 (on Windows) {#section-building}

On Ubuntu:

```bash
sudo apt install cmake build-essential python3-dev
```

To install Eigen 5.0.1 locally (instead of letting CMake fetch it automatically):

```bash
git clone --branch 5.0.1 --depth 1 https://gitlab.com/libeigen/eigen.git
cmake -S eigen -B eigen/build -DBUILD_TESTING=OFF -DEIGEN_BUILD_BLAS=OFF -DEIGEN_BUILD_LAPACK=OFF -DEIGEN_BUILD_DEMOS=OFF -DEIGEN_BUILD_DOC=OFF
sudo cmake --install eigen/build
```

Without sudo, add `-DCMAKE_INSTALL_PREFIX=$HOME/eigen` to the first `cmake` command, drop `sudo`, and pass the location to the pyTheia build:

```bash
export CMAKE_ARGS="-DEigen3_DIR=$HOME/eigen/share/eigen3/cmake"
```

Then build the **Python** package from the pyTheia repo root (see repository `README.md` for `build_and_install.sh` and wheel flows):

```bash
python3 -m pip install -e .   # or: python3 setup.py bdist_wheel && pip install dist/*.whl
# Without pip's build isolation (the second form), first:
# python3 -m pip install nanobind==3.1.0 numpy wheel
```

Manylinux wheels can be built with Docker or scripts under `pypackage/` (see README).

## Logging {#section-logging}

Log messages go to stderr. Two environment variables control them:

| Variable | Effect |
|----------|--------|
| `THEIA_VLOG` | Verbosity of `VLOG(n)` messages (default `0`). |
| `THEIA_MINLOGLEVEL` | Lowest severity printed: `0` INFO (default), `1` WARNING, `2` ERROR, `3` FATAL. |

`GLOG_v` and `GLOG_minloglevel` are still read if the `THEIA_` variable is not set. From C++, use `theia::SetVlogLevel`, `theia::SetMinLogLevel` and `theia::SetLogSink` ([`theia/util/logging.h`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/util/logging.h)).

Existing `#include <glog/logging.h>` and `#include <gflags/gflags.h>` lines keep working through the shims in `libraries/miniglog/`. The shims do not provide glog's `FLAGS_*` variables.

## Building the documentation (MkDocs) {#section-documentation-mkdocs}

The manual uses [MkDocs](https://www.mkdocs.org/) and the [Material theme](https://squidfunk.github.io/mkdocs-material/). From the repository root:

```bash
pip install -r docs/requirements.txt
# or: pip install ".[docs]"
mkdocs serve -f docs/mkdocs.yml
```

Open the URL printed in the terminal (usually [http://127.0.0.1:8000/](http://127.0.0.1:8000/)). Static site:

```bash
mkdocs build --strict -f docs/mkdocs.yml
```

With `-DBUILD_DOCUMENTATION=ON`, CMake can generate the `theia_docs` target (MkDocs; install under `share/doc/theia` when the `Doc` component is enabled).
