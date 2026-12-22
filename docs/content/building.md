# Building pyTheia Library {#chapter-building}

Source and issues: [pyTheiaSfM on GitHub](https://github.com/urbste/pyTheiaSfM).

## Dependencies {#section-dependencies}

| Dependency | Role |
|------------|------|
| C++17 compiler, **CMake 3.15+** | Toolchain |
| **[Eigen](https://eigen.tuxfamily.org/) 5.0+** | Linear algebra (header-only; auto-fetched if not installed) |
| System thread library | Multithreading |
| Python with development headers | Python bindings |

Eigen is the only external library (and CMake automatically fetches Eigen 5.0.1 headers when Eigen 5.0+ is not installed locally; pass `-DTHEIA_FETCH_EIGEN=OFF` for offline builds). The nonlinear solver, logging and command line flags are part of pyTheia, and the other third-party code is in `libraries/`. NEON kernels for ARM64 are included.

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

Then build the **Python** package from the pyTheia repo root:

```bash
python3 -m pip install -e .   # or: python3 setup.py bdist_wheel && pip install dist/*.whl
```

## Building Python wheels {#section-wheels}

### Local build

Tested on Ubuntu. In the Python environment of your choice run:

```bash
sh build_and_install.sh
```

### With Docker

The Docker build produces manylinux_2_28 wheels for Linux directly from `quay.io/pypa/manylinux_2_28_x86_64` (no custom base image is needed, since the Eigen 5.0 headers are the only external dependency). There are two ways. One writes the wheel directly to `./wheelhouse/`:

```bash
# e.g. for Python 3.12
docker run --rm -e PYTHON_VERSION="cp312-cp312" -v `pwd`:/home quay.io/pypa/manylinux_2_28_x86_64 /home/pypackage/build-wheel-linux.sh
```

The other one is cleaner, but you have to copy the wheels out of the container afterwards:

```bash
docker build -t pytheia:1.0 .
docker run -it pytheia:1.0
```

All wheels are then in the folder `/home/wheelhouse` inside the container. In a second terminal run:

```bash
docker ps # lists the running containers, to find the CONTAINER_ID
docker cp CONTAINER_ID:/home/wheelhouse /path/to/result/folder/pytheia_wheels
```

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
