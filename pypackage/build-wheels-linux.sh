#!/bin/bash

uname -a
echo "Current OS Version:"
cat /etc/os-release 2>/dev/null || cat /etc/centos-release 2>/dev/null || true

set -e -u -x

function ensure_build_deps {
    if ! command -v cmake >/dev/null 2>&1; then
        dnf install -y cmake
    fi
    if [ ! -f /usr/local/include/eigen3/Eigen/Version ]; then
        curl -fsSL https://gitlab.com/libeigen/eigen/-/archive/5.0.1/eigen-5.0.1.tar.gz \
            | tar -xz -C /tmp
        cmake -S /tmp/eigen-5.0.1 -B /tmp/eigen-5.0.1/build \
            -DBUILD_TESTING=OFF -DEIGEN_BUILD_BLAS=OFF -DEIGEN_BUILD_LAPACK=OFF \
            -DEIGEN_BUILD_DEMOS=OFF -DEIGEN_BUILD_DOC=OFF
        cmake --install /tmp/eigen-5.0.1/build
        rm -rf /tmp/eigen-5.0.1
    fi
}

function repair_wheel {
    wheel="$1"
    if ! "$AWPY" -m auditwheel show "$wheel"; then
        echo "Skipping non-platform wheel $wheel"
    else
         "$AWPY" -m auditwheel repair "$wheel" -w /home/wheelhouse/
    fi
}

ensure_build_deps

cd /home
rm -rf /home/cmake_build /home/build /home/dist /home/src/pytheia/pytheia*.so
mkdir -p wheelhouse dist

export PIP_ROOT_USER_ACTION=ignore

# Choose a Python to run auditwheel (first available CPython)
AWPY="$(ls -d /opt/python/cp3*-cp3*[0-9]/bin | head -n1)/python"
# Ensure auditwheel is available for the chosen interpreter
( cd / && "$AWPY" -m pip install --upgrade --no-cache-dir pip wheel setuptools auditwheel )

# Compile wheels for standard CPython 3.10-3.13 installations
for PYBIN in /opt/python/cp3{10,11,12,13}-cp3{10,11,12,13}/bin; do
    [ -d "$PYBIN" ] || continue
    ( cd / && "${PYBIN}/python" -m pip install --upgrade --no-cache-dir pip wheel setuptools nanobind==3.1.0 numpy )
    cd /home

    mkdir -p /home/dist
    "${PYBIN}/python" -m pip wheel . --no-build-isolation --no-deps -w /home/dist/
    rm -rf /home/cmake_build/lib/*.so
    rm -rf /home/build/lib/pytheia/*.so
    rm -rf /home/src/pytheia/*.so
    rm -rf /home/pytheia.egg-info
    # Repair newly built wheels immediately and remove the original
    for whl in /home/dist/*.whl; do
        repair_wheel "$whl"
        rm -f "$whl"
    done
done

# Ensure only manylinux wheels remain in wheelhouse
find /home/wheelhouse -maxdepth 1 -type f -name "*.whl" ! -name "*manylinux*" -print -delete