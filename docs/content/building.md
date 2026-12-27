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

A plain CMake build of the C++ library (without `PYTHON_BUILD`) uses link time optimization, which by default starts one job per core at link time and ignores `-j`; with GCC, limit it with `-DTHEIA_LTO_JOBS=2`. `-DTHEIA_WITH_LTO=OFF` turns it off, for faster builds which need less memory.

## Installing the Python package {#section-python-package}

The released wheels are for Linux x86_64 (manylinux_2_28):

```bash
pip install pytheia
```

| Interpreter | Wheel |
|-------------|-------|
| CPython 3.10, 3.11 | one per version |
| CPython 3.12 and newer | one stable ABI wheel (`cp312-abi3`) |
| Free-threaded CPython 3.14t, 3.15t | one per version |

On other platforms pip builds from the source distribution, which needs the dependencies above.

From a checkout of the repository:

```bash
pip install .
```

pip builds with [scikit-build-core](https://scikit-build-core.readthedocs.io) in a temporary folder and installs CMake (3.26 or newer) and ninja from PyPI if the system has none. The build does not write into the source tree.

| Environment variable | Effect |
|----------------------|--------|
| `BUILD_MARCH_NATIVE=1` | Tune for the CPU of this machine (`-march=native`). The result may not run on other CPUs. |
| `CMAKE_ARGS` | Extra CMake arguments, for example `CMAKE_ARGS="-DTHEIA_FETCH_EIGEN=OFF"`. |
| `CMAKE_BUILD_PARALLEL_LEVEL` | Number of parallel compile jobs. Lower it if the compiler runs out of memory. |

## Developing {#section-developing}

### Editable install

```bash
pip install -e ".[dev]"
python -m pytest pytests
```

Changes to Python files take effect at once; after a change to C++ run the `pip install` again. To compile only what changed, keep the build folder and do without build isolation:

```bash
pip install nanobind==3.1.0 "scikit-build-core>=1.2.1" "cmake>=3.26" ninja
pip install --no-build-isolation -C build-dir="build/{wheel_tag}" -e .
```

### Running from the source tree

`PYTHEIA_BUILD_INPLACE` puts the extension into `src/pytheia/`, so that nothing has to be installed:

```bash
pip install nanobind==3.1.0 numpy pytest
cmake -S . -B build/inplace -DPYTHON_BUILD=ON -DPYTHEIA_BUILD_INPLACE=ON \
      -DCMAKE_BUILD_TYPE=Release -DPython_EXECUTABLE="$(which python)"
cmake --build build/inplace -j4
PYTHONPATH=src python -m pytest pytests
```

Delete `src/pytheia/pytheia.*.so` before going back to an installed package.

### Type stubs

The `.pyi` files in `src/pytheia/pytheia/` are committed and shipped as they are. After changing bindings, regenerate them with Python 3.12 from an installed or in-place build, and commit them:

```bash
PYTHONPATH=src python dev/stubs.py --write   # in-place build; drop PYTHONPATH for an installed one
python dev/stubs.py --check                  # what CI runs against the wheel
```

## Building the wheels {#section-wheels}

The release wheels are built and tested with [cibuildwheel](https://cibuildwheel.pypa.io) 4.4 in Docker; the settings are in `[tool.cibuildwheel]` of `pyproject.toml`.

```bash
pip install cibuildwheel==4.4.0                 # needs Python 3.11 or newer
cibuildwheel --platform linux                   # all wheels, into ./wheelhouse
CIBW_BUILD="cp312-*" cibuildwheel --platform linux
pipx run build --sdist                          # source distribution, into ./dist
```

CI (`.github/workflows/build_wheels.yml`) does this for pull requests and uploads to PyPI only when a GitHub **release** is published, with a tag matching the `VERSION` file (`v2.0.0`). Pushing a tag alone uploads nothing.

## Troubleshooting: GLIBCXX {#section-glibcxx}

If `import pytheia` fails with **/lib/libstdc++.so.6: version `GLIBCXX_3.4.30' not found** on Ubuntu 22.04 in an Anaconda environment, try:

```bash
conda install -c conda-forge libstdcxx-ng
```

Another solution is to check the GLIBCXX versions. If the version that the library needs is installed on the system, you can link it into the conda environment:

```bash
strings /usr/lib/x86_64-linux-gnu/libstdc++.so.6 | grep GLIBCXX
# if the GLIBCXX version is available then do:
ln -sf /usr/lib/x86_64-linux-gnu/libstdc++.so.6 ${CONDA_PREFIX}/lib/libstdc++.so.6
```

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
