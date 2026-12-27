# Kernels of the native bundle adjuster

Correctness test and microbenchmark for the small math kernels of
`src/theia/sfm/bundle_adjustment/fast_bundle_adjuster.cc`: how much faster do
they get with AVX2 intrinsics and with hand written assembler?

| id | kernel | variants besides production |
|----|--------|------------------------------|
| K1 | `LeftExpMulRot`, exp(d) R | intrinsics, 4 cameras at once, own sin/cos polynomials |
| K2 | 3x3 * 3x3 | same C++ with AVX2+FMA, intrinsics, assembler |
| K3 | cost only: world to camera, PINHOLE projection, residual | inlined C++ (SSE2 and AVX2+FMA), intrinsics x4, assembler x4 |
| K4 | residual, Jq, Jp, Jc | as K3 |
| K5 | `SubMat6x3`, C -= W Et | production intrinsics, assembler; double and float |

The benchmark translation unit includes the production `.cc` file, so the
production functions are measured, not copies. The one exception is the Jp/Jc
math of K4: it lives in the `process_obs` lambda and is transcribed in
`ba_kernels_simd.h`.

## Build and run

Needs x86-64 Linux, a CPU with AVX2 and FMA, and a finished Theia build for
`libTHEIA.a`, `libstlplus3.a` and Eigen.

```sh
cd dev/benchmarks/ba_kernels
make TREE=<theia source> PREBUILT=<build dir with lib/ and _deps/eigen-src> OUT=<dir>
taskset -c 2 <dir>/ba_kernels          # optional argument: rounds (default 200)
# or: make run CPU=2 ROUNDS=200
```

The defaults are `TREE` = three levels up, `PREBUILT` = `TREE/../release/build/inplace`,
`OUT` = `./build`. The compiler flags are those of the wheel
(`-O3 -DNDEBUG -std=c++17 -fPIC`, no `-march`).

The correctness checks run first. Exit code 1: a variant disagrees with
production (no benchmarks are run). Exit code 2: only a finite difference check
of a production Jacobian failed.

## Reading the table

* `ns/op`: per camera (K1), product (K2), observation (K3, K4), block (K5).
  Minimum over all rounds; the variants are sampled round robin.
* `x vs prod`, `x vs intr`: speedup against the production row and against the
  intrinsics row of the same kernel and set (larger is faster).
* Set (a): 64 observations and 16 cameras, vector kernels read prepared
  structure of arrays lanes. It is the arithmetic alone.
* Set (b): 200000 observations, 248 cameras, 50000 points. The vector kernels
  first gather the lanes from the `CamData` array and the observation lists.
* The "pinhole inlined" rows call `ProjectPinholeScalar` directly instead of
  going through the non-inlined `ProjectGenericCamera`. They separate the call
  overhead from the effect of the AVX2 flags.

## Checks

* Every variant against production on random input, including tiny angles,
  angles near pi, image edges, strong distortion and negative depth. Errors are
  relative to the magnitude of the group of a value (rotation matrix, pixel,
  Jacobian block), because single entries cancel to zero.
* `ProjectDivision4_Avx2` against `ProjectDivisionScalar`.
* Central differences against the production Jacobians of all camera models of
  `ProjectGenericCamera`, and of Jp and Jc for PINHOLE and
  DIVISION_UNDISTORTION. Points close to the square root singularity of the
  division model are excluded.

## Caveats

* The vector rows assume that any four observations can share a batch and that
  the camera model is PINHOLE for all of them. The solver walks tracks, so short
  tracks leave scalar tails unless observations are batched across tracks. Mixed
  camera models need grouping.
* Set (b) does not include scattering the lanes back into per observation data,
  robust loss, covariance weighting or the Hessian accumulation. The speedup of
  a whole solver iteration is smaller than that of these kernels.
* Points of set (b) are stored in observation order, cameras are random.
* The intrinsics kernels are inlined into their loops; the assembler kernels
  are called once per batch or block and end with `vzeroupper`. That is how
  external assembler has to be used.
* K1 falls back to the production function for |d| > sqrt(10).
* The sin/cos polynomials are Taylor series, not minimax fits.
* AVX-512 and ARM are not covered.

## Camera projection kernels (`camera_projection_bench`)

A second binary for `src/theia/sfm/bundle_adjustment/camera_projection_avx2.h`,
the AVX2 kernels for all camera models. `projection_caller_*.cc` each include
one solver `.cc` file and so call its real projection function.

```sh
make TREE=... PREBUILT=... OUT=<dir> <dir>/camera_projection_bench
taskset -c 2 <dir>/camera_projection_bench   # optional argument: rounds (200)
```

It first compares every kernel with `ProjectGenericCamera` (fast and rig bundle
adjuster) and `ProjectCameraWithJK` (intrinsics bundle adjuster), then times 4096
observations of 64 cameras, one model at a time:

* `scalar`: the production function, one call per observation. Residual and Jq:
  `ProjectGenericCamera` of the fast bundle adjuster; Jq+JK:
  `ProjectCameraWithJK`.
* `kernel`: gather of q and of the intrinsics of four cameras, kernel, outputs
  left in lanes. Writing the lanes back into per observation data is not timed.
* `shared K`: one camera for all lanes, intrinsics broadcast once.

ns per observation, minimum of 3 x 100 rounds, AMD Ryzen 7 6800HS, g++ 11.4,
wheel flags:

| model | residual: scalar | kernel | x | +Jq: scalar | kernel | x | +Jq+JK: scalar | kernel | x | shared K: res / Jq / Jq+JK |
|---|---|---|---|---|---|---|---|---|---|---|
| PINHOLE | 7.1 | 1.57 | 4.5 | 11.1 | 2.56 | 4.3 | 62.6 | 3.53 | 17.7 | 0.88 / 1.92 / 3.08 |
| PINHOLE_RADIAL_TANGENTIAL | 43.2 | 2.51 | 17.2 | 67.6 | 3.86 | 17.5 | 71.1 | 4.75 | 15.0 | 1.48 / 2.62 / 4.14 |
| FISHEYE | 67.8 | 6.66 | 10.2 | 92.2 | 10.80 | 8.5 | 99.3 | 13.53 | 7.3 | 4.99 / 10.20 / 12.35 |
| FOV | 72.3 | 15.88 | 4.6 | 89.5 | 17.92 | 5.0 | 95.9 | 18.79 | 5.1 | 4.36 / 6.95 / 9.63 |
| DIVISION_UNDISTORTION | 12.9 | 2.15 | 6.0 | 16.9 | 3.71 | 4.6 | 61.3 | 5.94 | 10.3 | 1.54 / 3.27 / 5.02 |
| DOUBLE_SPHERE | 51.4 | 3.50 | 14.7 | 69.2 | 5.43 | 12.7 | 71.6 | 7.70 | 9.3 | 3.00 / 5.21 / 7.08 |
| EXTENDED_UNIFIED | 45.5 | 2.64 | 17.2 | 59.3 | 4.30 | 13.8 | 65.0 | 6.28 | 10.3 | 1.87 / 3.24 / 6.17 |
| FULL_OPENCV | 53.3 | 2.82 | 18.9 | 81.0 | 4.81 | 16.8 | 81.0 | 6.65 | 12.2 | 1.70 / 3.40 / 5.76 |
| RADIAL_FISHEYE | 66.2 | 4.92 | 13.5 | 86.7 | 10.78 | 8.0 | 89.6 | 11.84 | 7.6 | 4.34 / 9.87 / 11.22 |
| THIN_PRISM_FISHEYE | 79.5 | 7.17 | 11.1 | 106.4 | 12.79 | 8.3 | 110.5 | 14.81 | 7.5 | 5.29 / 11.66 / 13.48 |
| RAD_TAN_THIN_PRISM_FISHEYE | 94.8 | 8.18 | 11.6 | 133.2 | 14.71 | 9.1 | 142.6 | 18.44 | 7.7 | 6.00 / 12.80 / 16.45 |
| FOV, cached tan | 72.0 | 5.39 | 13.4 | 88.9 | 7.69 | 11.6 | 94.9 | 10.63 | 8.9 | 4.33 / 6.85 / 9.52 |

`FOV, cached tan`: tan(omega / 2) is computed once per camera and passed to
`LoadIntrinsics`. Without it the gather calls `std::tan`.

The unit tests are `camera_projection_avx2_test.cc`.
