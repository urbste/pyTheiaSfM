# Performance {#chapter-performance}

This page describes practical performance considerations for **pyTheia** (the Python fork). Historical Strecha / 1DSfM benchmark tables from upstream TheiaSfM (2016) are **not** representative of this fork's Python-first API and are omitted here.

## Threading

- **`ReconstructionEstimatorOptions.num_threads`** defaults to **1**. Raise it for incremental, hybrid, or global reconstruction when running large scenes on multi-core hosts.
- Some internal paths (e.g. nested bundle adjustment inside incremental estimation) may still cap parallelism for numerical stability.
- Internal parallel loops use **`theia::ParallelFor`** (`src/theia/util/parallel_for.h`), backed by a persistent header-only worker pool with dynamic chunking and nested-call deadlock protection (replacing earlier per-call `std::thread` spawning and dead `#pragma omp parallel for` pragmas across `LiGT`, `ART`, `TrackEstimator`, `IRLSRotationLocalRefiner`, `RankRestrictedSDPSolver`, and `RiemannianStaircase`). The block-sparse Cholesky and the variable-intrinsics bundle adjuster use the same pool.

## Linear algebra and native optimization backend

Bundle adjustment and nonlinear pose/position estimators use pyTheia's **native optimization backend** (`theia::opt` + SIMD `FastBundleAdjuster`) built on **Eigen 5.0+** — with **no Ceres Solver or SuiteSparse dependency**.

- **`FastBundleAdjuster`** and **`BlockSparseCholesky`** provide runtime-dispatched AVX2+FMA / AVX-512F (x86-64) and ARM64 NEON register-blocked outer-product Schur-complement / pre-transposed Cholesky and vectorized TRSM kernels for fast CPU bundle adjustment without GPL SuiteSparse or external BLAS/LAPACK requirements (up to **4.2×** faster Cholesky factorization on 500-camera BA Schur complements than the initial block-Cholesky kernels).
- **GLOMAP and nonlinear position estimators** use analytic Jacobians, including for rig constraints.
- **Global rotation averaging (`RobustRotationEstimator`)** exploits $A^T W A = L_w \otimes I_3$ to factorize a single $N \times N$ scalar weighted Laplacian (`Eigen::SimplicialLDLT`) with 3-column RHS solves in both L1 ADMM and IRLS (~39.8 ms for 500 views / 5,000 edges).
- **1DSfM translation filtering (`FilterViewPairsFromRelativeTranslation`)** uses a dense static CSR graph, $O(1)$ source stack, and lock-free per-worker accumulation (~4.6 ms for 500 views / 5,000 edges, 48 iterations, 8 threads).
- **Triangulation (`TrackEstimator`)** uses 3×3 `LLT` midpoint triangulation and a stack-allocated 3×3 analytic Levenberg–Marquardt per-track refiner supporting all 11 non-orthographic camera models and all 7 robust loss functions (~20.1 ms for 20,000 tracks / 120k observations on 8 threads).

## Memory footprint

Core SfM data structures are compacted for large reconstructions and memory-constrained devices:

- **`Track`** (`sizeof(Track) == 96 B`) uses `SmallViewIdSet` (sorted inline storage for up to 4 `ViewId`s with zero heap allocations) and stores optional fields (`reference_bearing_`, `reference_descriptor_`, 3D `position_prior_`) out-of-line on demand.
- **`View`** stores features in packed arrays with an open-addressing index (`FlatTrackFeatureMap`) and populates `features_to_tracks_` lazily only when `GetTrack()` is called, cutting observation memory nearly in half and speeding up `.recon` loading.
- **`Reconstruction`** stores views and tracks in id-indexed pages (`PagedIdMap`); pointers to a `View` or `Track` stay valid when others are added.
- **`TrackBuilder`** uses a flat-array Union-Find, per-view open-addressing lookup tables, and 2-pass counting-sort extraction (300k correspondences → 100k tracks in ~120 ms add + ~62 ms build).
- **`IncrementalReconstructionEstimator`** maintains flat contiguous `VisibilityPyramid`s incrementally ($O(1)$ `ComputeScore()`, $O(1)$ `RemovePoint()`) rather than rescanning all unlocalized views on every localized frame.
- Measured RSS increase for a `Reconstruction` with 100 views, 100k tracks and 400k observations (gcc 11, x86-64): **39.2 MB** (411 B/track including its observations), compared with 153.9 MB (1,614 B/track) in v1.4.2.

## Python / C++ boundary {#python-cpp-boundary}

Most bound functions **hold the Python GIL** for the full C++ call. Long-running work (full reconstruction, bundle adjustment, single-pair two-view estimation) blocks other Python threads.

**Exception:** `BulkEstimateTwoViewInfo` releases the GIL while processing many view pairs in C++. Prefer batch APIs where available when driving pyTheia from multi-threaded Python or async code. From **1.1.0**, pass optional `depth_i` / `depth_j` and read `scales` so monodepth two-view stays on the bulk path ([RANSAC](ransac.md#monocular-depth-assisted-two-view-estimation)).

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
