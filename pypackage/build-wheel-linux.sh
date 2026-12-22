#!/bin/bash

function repair_wheel {
    wheel="$1"
    if ! "$PYBIN/python" -m auditwheel show "$wheel"; then
        echo "Skipping non-platform wheel $wheel"
    else
         "$PYBIN/python" -m auditwheel repair "$wheel" -w /home/wheelhouse/
    fi
}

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

uname -a
echo "Current OS Version:"
cat /etc/os-release 2>/dev/null || cat /etc/centos-release 2>/dev/null || true

set -e -u -x

ensure_build_deps

cd /home
rm -rf /home/cmake_build /home/build /home/dist /home/src/pytheia/pytheia*.so
mkdir -p wheelhouse dist

# we cannot simply use `pip` or `python`, since points to old system python
PYBIN="/opt/python/$PYTHON_VERSION/bin"
PYVER_NUM=$($PYBIN/python -c "import sys;print(sys.version.split(\" \")[0])")
PYTHONVER="$(basename $(dirname $PYBIN))"

echo "Python bin path: $PYBIN"
echo "Python version number: $PYVER_NUM"
echo "Python version: $PYTHONVER"

export PATH=$PYBIN:$PATH
export PIP_ROOT_USER_ACTION=ignore

( cd / && "${PYBIN}/python" -m pip install --upgrade --no-cache-dir pip wheel setuptools auditwheel nanobind==3.1.0 numpy )
cd /home

mkdir -p /home/dist
"${PYBIN}/python" -m pip wheel . --no-build-isolation --no-deps -w /home/dist/

# Repair built wheels and move only manylinux wheels to wheelhouse
for whl in /home/dist/*.whl; do
    repair_wheel "$whl"
    rm -f "$whl"
done

# Ensure only manylinux wheels remain in wheelhouse
find /home/wheelhouse -maxdepth 1 -type f -name "*.whl" ! -name "*manylinux*" -print -delete
