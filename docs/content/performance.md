# Performance {#chapter-performance}

This page describes practical performance considerations for **pyTheia** (the Python fork). Historical Strecha / 1DSfM benchmark tables from upstream TheiaSfM (2016) are **not** representative of this fork's Python-first API and are omitted here.

## Threading

- **`ReconstructionEstimatorOptions.num_threads`** defaults to **1**. Raise it for incremental, hybrid, or global reconstruction when running large scenes on multi-core hosts.
- Some internal paths (e.g. nested bundle adjustment inside incremental estimation) may still cap parallelism for numerical stability.
- Internal parallel loops use **`theia::ParallelFor`** (`src/theia/util/parallel_for.h`), backed by a persistent header-only worker pool with dynamic chunking and nested-call deadlock protection (replacing earlier per-call `std::thread` spawning and dead `#pragma omp parallel for` pragmas across `LiGT`, `ART`, `TrackEstimator`, `IRLSRotationLocalRefiner`, `RankRestrictedSDPSolver`, and `RiemannianStaircase`). The block-sparse Cholesky and the variable-intrinsics bundle adjuster use the same pool.

## Linear algebra and native optimization backend

Bundle adjustment and nonlinear pose/position estimators use pyTheia's **[native optimizer](optimizer.md)** (`theia::opt` + SIMD bundle adjusters) built on **Eigen 5.0+** — with **no Ceres Solver or SuiteSparse dependency**.

- The **bundle adjusters** and **`BlockSparseCholesky`** provide runtime-dispatched AVX2+FMA / AVX-512F (x86-64) and ARM64 NEON register-blocked outer-product Schur-complement / pre-transposed Cholesky and vectorized TRSM kernels for fast CPU bundle adjustment without GPL SuiteSparse or external BLAS/LAPACK requirements (up to **4.2×** faster Cholesky factorization on 500-camera BA Schur complements than the initial block-Cholesky kernels).
- **GLOMAP and nonlinear position estimators** use analytic Jacobians, including for rig constraints.
- **Global rotation averaging (`RobustRotationEstimator`)** exploits $A^T W A = L_w \otimes I_3$ to factorize a single $N \times N$ scalar weighted Laplacian (`Eigen::SimplicialLDLT`) with 3-column RHS solves in both L1 ADMM and IRLS (~39.8 ms for 500 views / 5,000 edges).
- **1DSfM translation filtering (`FilterViewPairsFromRelativeTranslation`)** uses a dense static CSR graph, $O(1)$ source stack, and lock-free per-worker accumulation (~4.6 ms for 500 views / 5,000 edges, 48 iterations, 8 threads).
- **Triangulation (`TrackEstimator`)** uses 3×3 `LLT` midpoint triangulation and a stack-allocated 3×3 analytic Levenberg–Marquardt per-track refiner supporting all 11 non-orthographic camera models and all 7 robust loss functions (~20.1 ms for 20,000 tracks / 120k observations on 8 threads).

### SIMD in bundle adjustment {#section-ba-simd}

The native bundle adjusters (standard, variable intrinsics, camera rigs and BAL files) select their kernels at run time, so the portable wheels need no `-march` flag:

- **x86-64 with AVX2 and FMA:** the projection and its Jacobians are evaluated for four observations at once, for all 11 non-orthographic camera models. The observations are batched across tracks, since most tracks are short.
- **ARM64 with NEON:** the same loops with the same source, also for all 11 camera models and all four solvers, next to the NEON kernels for the Schur complement, the Cholesky factorization and RANSAC scoring. Tested on an Android phone (Clang, NDK 28); builds with GCC, for ARM Linux and for macOS are untested.
- **Other processors:** scalar code with the same results up to rounding.

Time per Levenberg-Marquardt iteration before and after the AVX2 kernels cover the whole residual loop (Ryzen 7 6800HS, portable build, Huber loss, double precision, minimum of several runs):

| Solver | Camera model | 1 thread | 8 threads |
|--------|--------------|----------|-----------|
| Standard | `PINHOLE` | 44.7 → 35.0 ms (1.3×) | 16.8 → 14.7 ms (1.1×) |
| Standard | `FISHEYE` | 80.5 → 43.3 ms (1.9×) | 24.9 → 16.2 ms (1.5×) |
| Standard | `FULL_OPENCV` | 75.7 → 36.7 ms (2.1×) | 25.0 → 17.6 ms (1.4×) |
| Variable intrinsics, per camera | `PINHOLE` | 158 → 90 ms (1.8×) | 63 → 44 ms (1.4×) |
| Variable intrinsics, shared | `PINHOLE` | 157 → 83 ms (1.9×) | 73 → 36 ms (2.0×) |
| BAL file, 9 parameters per camera | BAL | 163 → 91 ms (1.8×) | 52 → 30 ms (1.7×) |
| Camera rig, 3 sensors | `PINHOLE` | 69 → 31 ms (2.2×) | 12.8 → 5.7 ms (2.3×) |
| Camera rig, 3 sensors | `FULL_OPENCV` | 57 → 21 ms (2.8×) | 13.9 → 5.6 ms (2.5×) |

The rig scene is synthetic (200 captures, 199k observations). All others are the BAL problem trafalgar-257, converted to the camera model where it is not `PINHOLE`. The standard solver gains least with `PINHOLE` cameras, whose projection was already inlined before.

On ARM64, solve time with the NEON kernels of the projection off and on (Samsung phone with Exynos s5e9945, 6 threads on the large cores, synthetic scenes, median of 3 runs):

| Camera model | Constant intrinsics | Variable, per camera | Variable, shared |
|--------------|---------------------|----------------------|------------------|
| `PINHOLE` | 1.2× | 1.2× | 1.0× |
| `PINHOLE_RADIAL_TANGENTIAL` | 1.3× | 1.1× | 1.1× |
| `FISHEYE` | 1.7× | 1.2× | 1.2× |
| `FOV` | 1.9× | 1.2× | 1.2× |
| `DIVISION_UNDISTORTION` | 1.1× | 1.1× | 1.1× |
| `DOUBLE_SPHERE` | 1.6× | 1.0× | 1.2× |
| `EXTENDED_UNIFIED` | 1.6× | 1.3× | 1.1× |
| `FULL_OPENCV` | 1.5× | 1.4× | 1.1× |
| `RADIAL_FISHEYE` | 1.6× | 1.4× | 1.2× |
| `THIN_PRISM_FISHEYE` | 1.6× | 1.3× | 1.1× |
| `RAD_TAN_THIN_PRISM_FISHEYE` | 1.8× | 1.4× | 1.2× |

A BAL file gains 1.2× and a camera rig 2.0×. In the global reconstruction of a video with 6,208 views on the same phone, bundle adjustment takes 9 to 13 % less time and the whole reconstruction 2 to 7 % less.

Version 2.1.1 compared with 2.1.0 on the same phone (6 threads, median of 5 runs, alternating):

| | 2.1.0 | 2.1.1 | |
|---|-------|-------|---|
| Video with 6,208 views, whole reconstruction | 14.9 s | 13.0 s | 1.14× |
| – two-view stage | 2.93 s | 1.52 s | 1.9× |
| – bundle adjustment during the reconstruction | 5.83 s | 5.43 s | 1.07× |
| – final bundle adjustment | 1.36 s | 1.29 s | 1.05× |
| Shared intrinsics, `PINHOLE` | 0.67 s | 0.31 s | 2.2× |
| Shared intrinsics, `FULL_OPENCV` | 0.80 s | 0.34 s | 2.4× |
| Shared intrinsics, `RAD_TAN_THIN_PRISM_FISHEYE` | 0.83 s | 0.36 s | 2.3× |
| Constant intrinsics, unordered scene, `PINHOLE` | 1.74 s | 0.84 s | 2.1× |

Smaller scenes with constant intrinsics, with intrinsics per camera, and camera rigs show no clear change.

Set the environment variable `THEIA_DISABLE_AVX2_BA=1` (x86-64) or `THEIA_DISABLE_NEON_BA=1` (ARM64) before the first reconstruction step to use the scalar code of the bundle adjusters and of the relative pose refinement, for example to compare results. It is read once per process. The block-sparse Cholesky factorization is not affected by it.

## Memory footprint

Core SfM data structures are compacted for large reconstructions and memory-constrained devices:

- **`Track`** (`sizeof(Track) == 96 B`) uses `SmallViewIdSet` (sorted inline storage for up to 4 `ViewId`s with zero heap allocations) and stores optional fields (`reference_bearing_`, `reference_descriptor_`, 3D `position_prior_`) out-of-line on demand.
- **`View`** stores features in packed arrays with an open-addressing index (`FlatTrackFeatureMap`) and populates `features_to_tracks_` lazily only when `GetTrack()` is called, cutting observation memory nearly in half and speeding up `.recon` loading.
- **`Reconstruction`** stores views and tracks in id-indexed pages (`PagedIdMap`); pointers to a `View` or `Track` stay valid when others are added.
- **`TrackBuilder`** uses a flat-array Union-Find, per-view open-addressing lookup tables, and 2-pass counting-sort extraction (300k correspondences → 100k tracks in ~120 ms add + ~62 ms build).
- **`IncrementalReconstructionEstimator`** maintains flat contiguous `VisibilityPyramid`s incrementally ($O(1)$ `ComputeScore()`, $O(1)$ `RemovePoint()`) rather than rescanning all unlocalized views on every localized frame.
- Measured RSS increase for a `Reconstruction` with 100 views, 100k tracks and 400k observations (gcc 11, x86-64): **39.2 MB** (411 B/track including its observations), compared with 153.9 MB (1,614 B/track) in v1.4.2.

## Python / C++ boundary {#python-cpp-boundary}

Long running functions (reconstruction, bundle adjustment, RANSAC, triangulation, file I/O, ...) **release the Python GIL**, so calls on different objects run in parallel from Python threads. See [Threads and the GIL](threading.md) for what may be shared between threads.

For many view pairs, `BulkEstimateTwoViewInfo` is still the faster way: it runs the pairs in C++. From **1.1.0**, pass optional `depth_i` / `depth_j` and read `scales` so monodepth two-view stays on the bulk path ([RANSAC](ransac.md#monocular-depth-assisted-two-view-estimation)).

Passing large correspondences or descriptors through Python lists incurs conversion overhead. For hot loops, keep data in NumPy arrays and batch work on the C++ side when bindings support it.

## Local build tuning

| Setting | Effect |
|---------|--------|
| `BUILD_MARCH_NATIVE=1` (env) / `-DBUILD_WITH_MARCH_NATIVE=ON` | Enables `-march=native -mtune=native` for local max performance; **off** for portable wheels |
| Higher `num_threads` on estimators | Better CPU utilization across BA, triangulation, 1DSfM, ART/LiGT/MORE, and SDP rotation averaging |

## Two-view, PnP, and homography RANSAC

`EstimateTwoViewInfo`, `EstimateRelativePose`, `EstimateEssentialMatrix`, `EstimateFundamentalMatrix`, `EstimateHomography`, and `EstimateCalibratedAbsolutePose` combine several composable optimizations (see [RANSAC and robust estimation](ransac.md) and [Pose](pose.md)):

1. **Runtime-dispatched SIMD SoA scoring with early bailout** (always on for `InlierSupport` and `MLEQualityMeasurement`): correspondences are packed once into Structure-of-Arrays buffers and scored in 32-point blocks via `Estimator::FastScore()` using runtime-dispatched AVX2+FMA / AVX-512F and ARM64 NEON FP64 kernels (`ransac_simd_kernels.h`), aborting immediately as soon as the partial outlier count or MSAC cost reaches the current best cost (**2.6×–5.25×** faster `FastScore` on portable x86-64 wheels with exact FP64 parity). `SquaredSampsonDistances` runs in a single fused pass with zero Eigen temporaries, and `EstimateRelativePose` decomposes the essential matrix only once for the winning model.
2. **Fast zero-allocation minimal solvers**: `use_sturm_5pt` (default `true`) uses the stack-only 5-column Householder QR + Sturm-sequence 5-point solver ([`FivePointRelativePoseSturm`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/sfm/pose/five_point_relative_pose_sturm.h), ~2.63 µs/call, adapted from [PoseLib](bibliography.md#LarssonPoseLib)); `PoseFromThreePoints` (P3P, ~0.33 µs/call) and `SevenPointFundamentalMatrix` (~0.78 µs/call) use stack-only closed-form Ferrari/Cardano real root solvers with Newton-Raphson polishing instead of companion-matrix eigendecomposition; `FourPointHomography` (~1.03 µs/call) uses a zero-allocation `HouseholderQR<Matrix<double, 9, 8>>` fast path for minimal 4-point samples.
3. **Optional $T_{1,1}$ pre-test (`use_Tdd_test`)**: rejects candidate models that fail a single extra correspondence before full scoring, cutting high-outlier 5-point RANSAC runtime by another ~30%.
4. **`use_monodepth`** (default `false`, requires per-feature `depth_prior`): drops the minimal sample size from 5 (or 8, uncalibrated) to 3, sharply reducing the number of RANSAC iterations.
5. **Dense LM local optimization** when **`use_lo=true`**: `RefineModel` for calibrated relative pose, monodepth relative pose, and calibrated absolute pose uses a small analytic LM (`theia/math/lmlsq`) instead of constructing a generic optimization problem on every LO call. See [RANSAC — local optimization](ransac.md#ransac-local-optimization).

Representative C++ Release timings (2,000 correspondences, synthetic scene, `use_mle=True`, `use_lo=False`, `failure_probability=0.001`; fastest of 30 runs, each the mean of 20 seeds, on a 16-thread x86-64 desktop, gcc 11):

| outlier ratio | 5-pt RelPose (Sturm + SoA early exit) | 5-pt RelPose (`use_Tdd_test=True`) | P3P (Kneip + SoA early exit) | 4-pt Homography (SoA early exit) |
|---|---|---|---|---|
| 30% | 0.98 ms | 0.54 ms | 0.25 ms | 0.20 ms |
| 50% | 3.56 ms | 2.49 ms | 0.34 ms | 0.48 ms |

Absolute numbers depend heavily on machine, correspondence count, and outlier ratio — re-run `dev/benchmark_two_view_estimation.py` on your own hardware/dataset before relying on these for capacity planning. With **`use_lo=true`**, wall time rises with the number of LO calls (`RansacSummary.num_lo_iterations`); the dense LM path keeps that overhead small.

## Measuring performance

For two-view relative pose estimation, run `dev/benchmark_two_view_estimation.py` (see above). For other paths, see wall-clock patterns in `pyexamples/` and `examples/vismatch_sfm/`. When comparing changes, keep the build flags, thread count, and dataset fixed.
