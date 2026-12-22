FROM quay.io/pypa/manylinux_2_28_x86_64

# pyTheiaSfM has zero external compiled dependencies; only CMake and
# header-only Eigen 5.0+ are required.
RUN (command -v cmake >/dev/null 2>&1 || dnf install -y cmake) \
 && curl -fsSL https://gitlab.com/libeigen/eigen/-/archive/5.0.1/eigen-5.0.1.tar.gz \
    | tar -xz -C /tmp \
 && cmake -S /tmp/eigen-5.0.1 -B /tmp/eigen-5.0.1/build \
    -DBUILD_TESTING=OFF -DEIGEN_BUILD_BLAS=OFF -DEIGEN_BUILD_LAPACK=OFF \
    -DEIGEN_BUILD_DEMOS=OFF -DEIGEN_BUILD_DOC=OFF \
 && cmake --install /tmp/eigen-5.0.1/build \
 && rm -rf /tmp/eigen-5.0.1

COPY . /home

RUN chmod +x /home/pypackage/build-wheels-linux.sh && bash /home/pypackage/build-wheels-linux.sh

