#!/bin/sh
# Build dependencies of the wheels inside quay.io/pypa/manylinux_2_28.
# CMake and the compiler are part of the image.
set -eu

# ccache is in EPEL and needs nothing else, so skip the large indexes of the other
# repositories.
dnf install -y --disablerepo='*' --enablerepo=epel ccache

EIGEN_VERSION=5.0.1
curl -fsSL "https://gitlab.com/libeigen/eigen/-/archive/${EIGEN_VERSION}/eigen-${EIGEN_VERSION}.tar.gz" \
    | tar -xz -C /tmp
cmake -S "/tmp/eigen-${EIGEN_VERSION}" -B "/tmp/eigen-${EIGEN_VERSION}/build" \
    -DBUILD_TESTING=OFF -DEIGEN_BUILD_BLAS=OFF -DEIGEN_BUILD_LAPACK=OFF \
    -DEIGEN_BUILD_DEMOS=OFF -DEIGEN_BUILD_DOC=OFF
cmake --install "/tmp/eigen-${EIGEN_VERSION}/build"
rm -rf "/tmp/eigen-${EIGEN_VERSION}"
