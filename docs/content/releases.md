# Releases {#chapter-releases}

This page records **pyTheia** releases. It no longer mirrors the historical [TheiaSfM](http://www.theia-sfm.org) upstream changelog; older version notes referred to upstream tarballs and features that this fork no longer ships.

---

## 2.1.1 (2026-12-27) {#release-2-1-1}

Faster relative pose refinement on x86-64 and ARM64, and faster bundle adjustment on ARM64. No API changes.

- **AVX2 and NEON kernels for the relative pose refinement** in RANSAC (Sampson error, with the truncated and the MAGSAC++ loss). It was scalar code on both platforms. On a phone, the two-view stage of a video with 6,208 views takes 1.5 s instead of 2.9 s. The kernels are selected at run time, so the portable x86-64 wheels use them as well.
- **Shared intrinsics on ARM64:** bundle adjustment of cameras which share their intrinsics is 2.2-2.4× faster on a phone. The block-sparse Cholesky factorization no longer waits for the slowest core at every level of the elimination tree, and the blocks of the camera pairs keep their place over the iterations (on x86-64 as well).
- **Large unordered scenes on ARM64** use the same factorization: 2.1× faster on a phone in a synthetic scene with constant intrinsics.
- **Constant intrinsics and camera rigs:** the Schur complement is filled column by column, as it is stored, and the NEON skyline factorization keeps its blocks in registers. Bundle adjustment in the video reconstruction takes 5 to 7 % less time.
- The whole reconstruction of the video on the phone takes 13.0 s instead of 14.9 s. See the [measurements](performance.md#section-ba-simd).
- **Results:** bundle adjustment gives the same results on x86-64. Refined relative poses agree with those of the scalar code up to rounding on both platforms, and so does bundle adjustment with the new factorization on ARM64.
- `THEIA_DISABLE_AVX2_BA=1` and `THEIA_DISABLE_NEON_BA=1` also turn off the kernels of the relative pose refinement.

---

## 2.1.0 (2026-12-27) {#release-2-1-0}

Faster bundle adjustment on ARM64.

- **NEON kernels for the projection and its Jacobians on ARM64**, for all 11 non-orthographic camera models and all native bundle adjusters (constant and variable intrinsics, camera rigs, BAL files). They share their source with the AVX2 kernels of x86-64. On a phone, bundle adjustment with constant intrinsics is 1.1-1.9× faster depending on the camera model, with variable intrinsics up to 1.4×, and 2.0× for camera rigs. See the [measurements](performance.md#section-ba-simd).
- **`THEIA_DISABLE_NEON_BA=1`** (environment variable) turns these kernels off on ARM64, as `THEIA_DISABLE_AVX2_BA=1` does on x86-64.
- **C++ tests on a device:** all 79 C++ test programs were built with the Android NDK and run on a phone; 76 pass. The tests which fail in the other three (SQPnP, a rigid transformation and the least unsquared deviation positions) depend on the random numbers of the platform, and fail about as often on x86-64 with other random numbers.
- Results on x86-64 are unchanged.

---

## 2.0.0 (2026-12-27) {#release-2-0-0}

Native optimization backend (Ceres Solver removed), SIMD fast bundle adjustment, and broad performance and memory optimizations across the global, incremental, triangulation, track-building, and RANSAC/pose pipelines.

See [Migrating to 2.0](migrating.md) for what to change in existing code.

### Track building from arrays

- **`TrackBuilder.AddFeatureCorrespondences(view_id1, view_id2, points1, points2)`** takes two (N, 2) arrays of pixel coordinates and adds all matches of a view pair in one call, without the GIL.

### Faster bundle adjustment for all camera models

- **AVX2 kernels for the projection and its Jacobians**, for all 11 non-orthographic camera models. The native bundle adjusters evaluate four observations at once, in the cost, the Jacobians, the Schur complement and the back-substitution. The kernels are selected at run time, so the portable wheels use them as well. Before, a large part of these loops ran as SSE2 code even on processors with AVX2.
- Time per iteration on one thread, compared with before: 1.3× faster for the standard solver with `PINHOLE` cameras and about 2× with `FISHEYE` and `FULL_OPENCV`, 1.8-1.9× with variable intrinsics, 1.8× for BAL files with 9 parameters per camera, and 2.2-2.8× for camera rigs. See the [measurements](performance.md#section-ba-simd).
- Problems with several camera models gain less, since only observations of the same model are evaluated together.
- Results agree with those of the scalar code up to rounding. ARM64 and x86-64 processors without AVX2 run the same code as before.
- **`THEIA_DISABLE_AVX2_BA=1`** (environment variable) turns the kernels off, e.g. to compare results. See [Performance](performance.md#section-ba-simd).
- The native bundle adjuster projects `PINHOLE` cameras inline, without computing the intrinsics Jacobian it does not use.
- The native bundle adjusters and the initialization-free solvers run their parallel loops on the shared thread pool instead of starting threads in every iteration.

### Incremental and hybrid speed

- **Partial bundle adjustment selects views by covisibility:** the newest view and the views sharing the most estimated tracks with it, instead of the most recently added ones.
- **Smaller and rarer intermediate adjustments by default:** `partial_bundle_adjustment_num_views` is 6 (was 20) and `full_bundle_adjustment_growth_percent` is 10 (was 5).
- **Localization uses P3P (`PnPType.KNEIP`) by default** instead of DLS, which is 100 times or more slower inside RANSAC. Set `localization_pnp_type` to select another solver.
- Problem setup, outlier removal and the inverse-depth update of bundle adjustment run in parallel, and parallel chunks are balanced by their work.

### Bundle adjustment termination

- **The native solvers stop at the minimum.** Before, only an accepted step could end a solve (`function_tolerance`), so a converged problem, where most steps are rejected, often ran until `max_num_iterations`. A rejected step now ends the solve if both the change of the cost and the predicted reduction are within `function_tolerance`.
- **Looser termination for intermediate adjustments** in incremental and hybrid SfM: `ReconstructionEstimatorOptions.intermediate_bundle_adjustment_function_tolerance` (1e-3) and `intermediate_bundle_adjustment_max_num_iterations` (50). The adjustments which finish the reconstruction, and `BundleAdjustReconstruction` called directly, converge as before.
- **`BundleAdjustmentSummary.num_iterations`** reports the number of Levenberg-Marquardt iterations.

### Packaging

- **scikit-build-core replaces `setup.py`.** `pip install .` and `pip install -e .` work as before; builds no longer write into the source tree. `build_and_install.sh`, the scripts in `pypackage/`, the `Dockerfile` and the `GENERATE_STUBS` variable are gone. See [Building](building.md#section-python-package).
- **Wheels** (Linux x86_64, manylinux_2_28): CPython 3.10, 3.11, one stable ABI wheel for 3.12 and newer, and free-threaded 3.14t and 3.15t. They are built and tested with cibuildwheel.
- **Source distribution** on PyPI for other platforms.

### Dependencies and logging

- **No external libraries besides Eigen 5.0+.** Ceres Solver, SuiteSparse, glog and gflags are no longer needed. The only external build dependency is header-only Eigen 5.0+ (automatically fetched by CMake if not installed locally, plus CMake, a C++17 compiler, the system thread library, Python 3.10+ and nanobind for the bindings). All Eigen 5.0 SVD deprecation warnings are resolved and the CI/Docker wheel builds now run directly on `quay.io/pypa/manylinux_2_28_x86_64` with Eigen 5.0.1. Bundle adjustment has no CUDA backend any more. See [Building](building.md#section-dependencies).
- **Native logging.** `theia::SetVlogLevel`, `theia::SetMinLogLevel` and `theia::SetLogSink`, and the environment variables `THEIA_VLOG` and `THEIA_MINLOGLEVEL` (`GLOG_v` and `GLOG_minloglevel` are still honoured). Messages go to stderr. `<glog/logging.h>` and `<gflags/gflags.h>` shims keep existing includes working, and the native apps accept `--v` and `--minloglevel`. See [Logging](building.md#section-logging).
- **C++ tests build without Ceres**, and 48 more gtest suites are enabled in CMake.

- **Licence texts:** the wheels and the source distribution carry the licences of the code they contain (see [License](license.md)).

### Bindings which could not be used before

- `FeatureMatcherOptions.geometric_verification_options` (`sfm.TwoViewMatchGeometricVerificationOptions`), `sfm.ComputeTripletBaselineRatios` (with the new `sfm.ViewTriplet`) and `sfm.EstimateRadialHomographyMatrix` (returns `sfm.RadialHomographyResult`) can be called.
- `sfm.BundleAdjuster(options, reconstruction)` can be constructed from Python.
- `math.Sim3d.quaternion()` returns, and `SE3d.set_quaternion` and `Sim3d.set_quaternion` take, a quaternion `[w, x, y, z]`. The constructor overloads which took unbound C++ types are gone.
- `CrossReconstructionSim3PoseGraphOptimizer.variable_poses()` returns copies. Before, the arrays pointed into the optimizer and dangled after `set_variable_reconstruction`.

### Python bindings: nanobind

The bindings moved from pybind11 to [nanobind](https://nanobind.readthedocs.io) 3.1.0. Module, class, method and argument names are unchanged.

- **Python 3.10 or newer is required**; 1.x was the last series for Python 3.9. NumPy 1.23 or newer is now a declared runtime dependency.
- **Typed stubs.** The `.pyi` files are generated by the build and carry argument and return types (before, every function was `(*args, **kwargs)`).
- **Smaller extension and cheaper calls.** The extension is about 2 MB smaller (14.4 MB, x86-64 Linux, gcc 11). Simple getters are about 2 times and setters which take a vector 5 to 11 times faster; calls dominated by C++ work are unchanged.

What behaves differently:

| Before (pybind11) | Now (nanobind) |
|---|---|
| `E.A == 1` was `False`; `E.A < E.B` raised | Enums are `IntEnum`s: `E.A == 1` is `True`, ordering and arithmetic work, and members of different enums with the same value compare equal |
| `E(1000)` created an unnamed value | raises `ValueError` |
| Eigen fields (`feature.point`) were read-only arrays | writable in place: `feature.point[0] = 1.0` changes the object |
| `None` passed for a `bool` meant `False` | `TypeError` |
| `None` for some pointer arguments crashed the interpreter | `TypeError` |
| `bytes` were accepted for `str` | `TypeError` |
| `np.bool_` was accepted for `int` arguments | `TypeError` |
| `np.float32` was accepted (and truncated) for `int` arguments | `TypeError` |
| big-endian arrays, and lists of strings, were converted to Eigen types | `TypeError` |

Position estimators and `TrackEstimator` now keep the `Reconstruction` they were created with alive.

### Threads and free-threaded Python

- **Long running calls release the GIL**: bundle adjustment, the reconstruction, rotation, position and RANSAC estimators, triangulation, the alignment optimizers, matching and file I/O. Before, they blocked all other Python threads.
- **Free-threaded CPython** (3.14t) is supported; importing pytheia leaves the GIL off.
- **You have to lock shared objects.** Different objects may be used from different threads, but no thread may touch a reconstruction while a call modifies it. Reconstructions made by `CreateEstimatedSubreconstruction` share camera intrinsics with their source. See [Threads and the GIL](threading.md).
- Fixed races between threads in `View.GetTrack` and in reading and writing reconstructions and view graphs (cereal is now built thread safe).

### Behaviour changes

- **Two-view geometry is scored with MAGSAC++** (`EstimateTwoViewInfoOptions.use_magsac`, default `True`). `max_sampson_error_pixels` still decides which matches are inliers, but no longer how the models are ranked and refined: matches close to the threshold count less than accurate ones. Poses are more accurate, so results differ from before; set it to `False` for the previous scoring. `RansacParameters.use_magsac` (default `False`) does the same for other estimators.
- **Incremental SfM adds weakly connected views at the end** (`localize_views_with_few_correspondences`, default `True`): once no view can be added as usual, views with known intrinsics which see fewer than `min_num_absolute_pose_inliers` points are localized if at least 6 correspondences and more than half of them agree with the pose.
- **The global estimator uses the tracks for view graphs which are not parallel rigid** (`use_tracks_for_non_rigid_view_graph`, default `True`): where the directions of the relative translations cannot determine all camera positions, ART replaces the least unsquared deviation or nonlinear position estimator. See [Global pose estimation](global_pose_estimation.md#parallel-rigidity).
- **Not for a few loose views** (`min_loose_view_fraction_for_tracks`, default 0.1): the tracks are only used if more than this fraction of the views lies outside a large rigid part of the view graph. On tourist photo collections ART cost much more time and memory than the chosen estimator, and its result was often discarded. Set it to 0 for the old behaviour.
- **Incremental SfM starts from a pair with a large triangulation angle** (`min_initial_pair_triangulation_angle_degrees`, default 16): pairs with many matches are often near duplicate images, from which the estimator registered only a handful of views on such collections. The limit is halved if no pair works. Set it to 0 for the old behaviour.
- **Cameras on a line:** if all translation directions are nearly parallel, the global estimator takes the positions from the tracks (ART). Before, the least unsquared deviation and nonlinear position estimators returned a model without views, reported as a success.
- **The global and incremental estimators report `success = False`** if fewer than two views are estimated.
- **C++: `RevisedLeastUnsquaredDeviationPositionEstimator` (BATA) is removed.** It was not available in Python and no pipeline used it.
- **`View.GetFeature(track_id)` returns a copy** (or `None`) in Python, not a reference into the view. Features are now stored in a packed array, so a reference could dangle after a feature is added or removed. Use `View.UpdateFeature` to change a stored feature.
- **C++: feature pointers are no longer stable.** A pointer from `View::GetFeature` is invalid after `AddFeature` or `RemoveFeature` on the same view.
- **`min_num_two_view_inliers` (default 30) applies to the incremental estimator** as well, and both the incremental and the global estimator now remove the track observations that only the dropped view pairs supported. The incremental estimator therefore needs `TwoViewInfo.num_verified_matches` to be set: pairs below the minimum (including those where it was left at 0) are dropped. Before, the incremental estimator used every view pair, and the matches of weak (often wrong) pairs stayed in the tracks.
- **`min_num_absolute_pose_inliers` defaults to 15** (was 30), used by the incremental and hybrid estimators. With 30, views that observe few triangulated points were never added: on one 14-view ETH3D scene the incremental estimator registered 9 views with 30 and all 14 with 15. Set it to 30 for the old behaviour.
- **The incremental estimator ends with a retriangulation of all tracks and a full bundle adjustment**, and then tries the remaining views again. Before, tracks that had failed or been removed were not retried while the model grew by less than `full_bundle_adjustment_growth_percent`, so views could be left out and the last views never got a full bundle adjustment.
- **`FISHEYE` cameras project points close to the optical axis correctly.** Before, a point closer than 1e-4 to the axis (in scene units) was projected to `(X, Y)` instead of `(X/Z, Y/Z)`: at most about 0.1 px off at f = 1000 for depths above 1, but by large errors in scenes of very small scale. The projection, in the camera model and in the analytic Jacobians of bundle adjustment, no longer depends on the length of the ray.
- **RANSAC estimators return `success = False`** if there are fewer data than the minimal sample, no model was accepted, or the final model has fewer inliers than the sample size. Before, they returned `True` with an uninitialized or unsupported model, or aborted the process on too few data. `max_iterations` below `min_iterations` now limits the iterations instead of aborting.
- **Failed checks raise `RuntimeError` in Python** instead of aborting the interpreter (`CHECK` and `LOG(FATAL)`). C++ builds abort as before. Exceptions from the library's worker threads are passed on to the caller.

### Performance & Memory

- **Runtime-dispatched SIMD RANSAC scoring, zero-allocation SoA early bailout, and $T_{1,1}$ test.** `SampleConsensusEstimator` supports a direct zero-allocation `Estimator::FastScore()` hook for `InlierSupport` and `MLEQualityMeasurement` (keeping `LMedQualityMeasurement` and custom metrics unchanged). `RelativePoseEstimator`, `EssentialMatrixEstimator`, `FundamentalMatrixEstimator`, `HomographyEstimator`, and `CalibratedAbsolutePoseEstimator` pack correspondences into cached Structure-of-Arrays buffers and score candidate models in 32-point blocks with exact monotonic branch-and-bound early exit via runtime-dispatched **AVX2+FMA** / **AVX-512F** and compile-time **ARM64 NEON** FP64 kernels (`ransac_simd_kernels.h` — active even in portable `-DBUILD_WITH_MARCH_NATIVE=OFF` wheels, **2.6×–5.25×** faster `FastScore` on portable x86-64 with exact FP64 and `NaN` parity). `SquaredSampsonDistances` (`pose/util.cc`) is a single fused pass with zero Eigen matrix temporaries.
- **Fast zero-allocation minimal pose solvers.** `FivePointRelativePoseSturm` replaces full 9×9 `FullPivHouseholderQR` with a stack-only 5-column column-pivoted Householder QR applying reflectors directly to the 4 nullspace basis vectors, uses in-place row-pointer partial-pivoting elimination on the bottom 6 rows + factored 2×2 polynomial minors + explicit 2×2 Cramer back-substitution, and adds a zero-allocation fixed-array overload used by `EstimateRelativePose` and `EstimateEssentialMatrix` (**2.63 µs/call**, **1.66× faster**, max epipolar error `7.8e-16`, catching degenerate rank-deficient samples cleanly). `PoseFromThreePoints` (P3P, ~0.33 µs/call) and `SevenPointFundamentalMatrix` (~0.78 µs/call) use stack-only closed-form Ferrari/Cardano real root solvers with Newton-Raphson polishing, and `FourPointHomography` (~1.03 µs/call) uses a stack `HouseholderQR<Matrix<double, 9, 8>>` fast path.
- **Panel-blocked pre-transposed `BlockSparseCholesky` micro-kernels & vectorized TRSM.** `BlockSparseCholesky` hoists `L_jk` transposition once per contributor column (`PretransposeBlock`), replaces horizontal-reduction `6×6` kernels with pure outer-product broadcast-FMA register-blocked panels across AVX2+FMA, AVX-512F, and ARM64 NEON, and replaces per-element divisions in `FactorizeDiagAndOff` with precomputed reciprocal diagonals and vectorized TRSM. On a 500-camera BA Schur complement (32,617 blocks in `L`), factorization speeds up **4.22×** (F32 `B=6`, 1t: 60.9 → 14.4 ms), **2.94×** (F32 `B=6`, 4t: 29.9 → 10.2 ms), **2.41×** (F64 `B=6`, 1t: 47.8 → 19.9 ms), and **2.06×** (F32 `B=9`, 1t: 86.4 → 42.0 ms).
- **Compact `Track` and lazy `View` memory layout (~3.9× lower `Reconstruction` RSS).**
  - `Track::view_ids_` replaces `std::unordered_set<ViewId>` with a sorted small-vector set (`SmallViewIdSet`, inline capacity 4, 32 bytes, zero heap allocations for tracks of length ≤ 4), while rarely used optional fields (`reference_bearing_`, `reference_descriptor_`, and 3D `position_prior_`) move out-of-line behind a lazy `std::unique_ptr<TrackExtras>`. `sizeof(Track)` drops from 272 bytes (plus hash-set nodes) to **96 bytes** with 100% `.recon` v0/v1/v2 binary archive compatibility; Python `Track.ViewIds()` continues returning `set[int]`.
  - `View::features_to_tracks_` is now populated lazily on first `View::GetTrack()` call (and no longer rebuilt eagerly on `.recon` load), cutting observation memory nearly in half. Added non-copying `View::Features()` and eliminated redundant `View::TrackIds()` vector copies in `Reconstruction`, `SelectGoodTracksForBundleAdjustment`, and `IncrementalReconstructionEstimator`.
  - Each `View` stores its features in `FlatTrackFeatureMap`, an open-addressing table with track ids and features in two packed arrays, instead of `std::unordered_map`.
  - `Reconstruction` stores views and tracks in `PagedIdMap`: fixed-size pages indexed by id, with no per-element allocation or hashing for ordinary ids. Pointers to a `View` or `Track` stay valid when others are added. The `.recon` format of both maps is unchanged.
  - Together, a `Reconstruction` with 100 views, 100k tracks and 400k observations takes **39.2 MB RSS** (411 B/track including its observations), down from 153.9 MB (1,614 B/track) in v1.4.2 (gcc 11, x86-64).
- **Flat `TrackBuilder`.** Replaced `std::unordered_map`-backed `ConnectedComponents<uint64_t>` and multi-pass hash-map extraction with a flat-array Union-Find (path halving + union-by-size), per-view open-addressing feature lookup tables, 2-pass counting-sort component extraction, pre-reserved `Reconstruction::ReserveTracks()`, and allocation-free view deduplication (300k correspondences → 100k tracks in ~120 ms add + ~62 ms build, compared with ~409 ms + ~776 ms in v1.4.2).
- **Global rotation averaging (`RobustRotationEstimator`).** Exploits the Kronecker structure $A^T W A = L_w \otimes I_3$ to analyze and factorize a single $N \times N$ scalar weighted graph Laplacian with precomputed value offsets and 3-column RHS solves in both L1 ADMM and IRLS (instead of $3N \times 3N$ Cholesky and per-iteration sparse-sparse matrix products), plus cached view pointers and per-edge rotation matrices (~39.8 ms for 500 views / 5,000 edges).
- **1DSfM translation filtering (`FilterViewPairsFromRelativeTranslation`).** Eliminates 48× by-value `unordered_map` copies, replaces nested hash-map MFAS with a dense static CSR graph + $O(1)$ source stack + lock-free per-worker accumulation, and pre-generates projection axes for deterministic multithreading (~4.6 ms for 500 views / 5,000 edges, 48 iterations, 8 threads).
- **Triangulation & per-track bundle adjustment (`EstimateTrack`, `Triangulation`).** Replaces per-track `BundleAdjustTrack()` (`opt::Problem` setup) with a stack-allocated 3×3 analytic Levenberg-Marquardt solver supporting all 11 non-orthographic camera models, all 7 loss functions, and `Feature::SqrtInformation()` (keeping fallback for inverse depth, point priors, and orthographic cameras); defers projection matrices until after angle checks and skips them for `MIDPOINT`; switches `TriangulateMidpoint` from 4×4 to 3×3 `LLT`; uses lock-free `ParallelFor` (20,000 tracks / 120k observations triangulated + Huber LM-refined in ~20.1 ms on 8 threads).
- **Incremental `VisibilityPyramid` and track selection.** `VisibilityPyramid` now uses a single contiguous cell buffer and maintains `ComputeScore()` and `NumPoints()` in $O(1)$ with incremental `AddPoint()` and `RemovePoint()`. `IncrementalReconstructionEstimator` maintains per-view pyramids incrementally instead of rescanning all unlocalized views and tracks on every frame ($O(V_{\text{unlocalized}} \log V_{\text{unlocalized}})$ per step). `SelectGoodTracksForBundleAdjustment` replaces per-view `unordered_map<Vector2i, vector>` binning with a reusable flat 2D single-best grid.
- **Persistent `ParallelFor` worker pool & global assembly.** `theia::ParallelFor` (`theia/util/parallel_for.h`) now uses a persistent header-only worker pool with dynamic chunking and nested-call deadlock safety instead of spawning OS threads on every call. Replaced dead `#pragma omp parallel for` loops in `irls_rotation_local_refiner.cc`, `rank_restricted_sdp_solver.cc`, and `riemannian_staircase.{h,cc}` with `ParallelFor`. `ARTPositionEstimator::CountPositiveDepths` replaces per-track 3×2 `JacobiSVD` with exact 2×2 normal equations (SVD fallback for near-parallel rays) and hoists per-triplet `ComputeARTBlocks` out of robust-start/filter inner loops. `LiGTPositionEstimator` replaces 81-scalar-lookup-per-triplet `unordered_map<pair, double>` assembly with upper-triangular 3×3 block accumulation. The block-sparse Cholesky and the variable-intrinsics bundle adjuster also run on this pool.
- **ARM64 NEON kernels** now cover variable-intrinsics bundle adjustment, and the block-sparse Cholesky for all its block sizes, including its triangular solves.
- **Position estimation.** The GLOMAP and nonlinear position estimators use analytic Jacobians, including for rig constraints, and compute each view's rotation matrix once instead of per observation or edge.
- **View graph and track filtering.** The rotation cycle filter (`FilterViewGraphCyclesByRotation`) compares the trace of the loop rotation instead of converting it to an angle, and computes each edge's rotation matrix once. `SetOutlierTracksToUnestimated` no longer allocates memory per track (for tracks with up to 32 observations) and is about 2.4× faster than before that change (50k tracks / 200k observations in ~30 ms).

### Known limitations

- **Incremental SfM on large unordered photo collections** can end in a wrong model that is reported as a success. On the 1DSfM scene Ellis Island this happened in 2 of 5 runs, from the same initial pair as good ones. If the result matters, compare it with the global estimator.
- **Hybrid SfM** is less reliable than global and incremental SfM: its results on some ETH3D scenes (electro, facade, office) are poor or change from run to run.
- **ART position estimation** needs a lot of memory on large view graphs. The global estimator falls back to it only if many views are loose or all cameras lie on a line.

### Fixes

- **`Read1DSFM` overwrote the last view pair** of `EGs.txt` with a zero position and a meaningless rotation if the file ended with a newline, and added image 0 to the connected component if `cc.txt` did. A truncated record is now an error.
- **`SevenPointFundamentalMatrix`**: fixed ascending vs. descending polynomial coefficient ordering in the cubic determinant constraint `det(x * F1 + F2) = 0`.
- **`LocalizeViewToReconstruction` can be called from Python**: `RansacSummary`, which it fills, had no constructor.
- **`LocalizeViewToReconstruction`** (and therefore the incremental and hybrid estimators) refines the pose from the RANSAC inliers only. Before, the refinement used every 2D-3D correspondence of the view. A few wrong ones, e.g. with a point next to the camera plane, could move a correct pose by tens of degrees even with the robust loss, after which the incremental reconstruction drifted and could not add further views.
- **`LocalizeViewToReconstruction`**: fixed variable shadowing in `DoesViewHaveKnownIntrinsics` that checked `view_id` instead of `shared_intrinsics_view_id`, allowing shared-intrinsics views without EXIF priors to be recognized as calibrated once another view in the group is estimated.
- **`SelectGoodTracksForBundleAdjustment`**: removed `static const` caching on `inv_grid_cell_size`, which previously locked the cell size to the first call's value.
- **`RansacParameters.use_Tdd_test`**: the option raised the number of iterations without applying the test, so it made RANSAC slower. The $T_{1,1}$ pre-test (Chum & Matas, 2002) is now implemented.
- **Nonlinear position estimator**: feature rays now use the orientations passed to the estimator, not the orientation stored in the camera.
- **Incremental estimator**: `SetUnderconstrainedAsUnestimated` now returns all underconstrained views to the set of views to localize. Before, views removed in an earlier pass could be left out.
- **Small view graphs & Lagrange dual error bound**: `LagrangeDualRotationEstimator` threw for fewer than 5 views, and `NormalizedGraphCut` for fewer than 10 nodes; both now work on small graphs. Also fixed `LagrangeDualRotationEstimator::ComputeErrorBound`, which previously summed duplicate diagonal degree triplets (producing $d_i^2$ instead of $d_i$ on the Laplacian diagonal) and used too few Lanczos vectors (`ncv = 5`) on large graphs.
- **`View.UpdateFeature`** ignored changes that left the point unchanged (covariance, depth prior and its variance). The feature is now always written.
- **`ParallelFor` after `fork()`**: a forked process (`os.fork`, or `multiprocessing` with the `fork` start method) hung in the first multi-threaded call, or crashed on exit, if the parent had already started the worker pool. The child now starts its own pool.
- **Global estimator, relative translations**: refining the pairwise translations with the known rotations (`OptimizeRelativePositionWithKnownRotation`) could turn a good two-view estimate into one more than 90 degrees off, when a few of the correspondences collected from the tracks were wrong. It now works on unit bearing vectors, ignores gross outliers and also starts from the two-view estimate. On a scene with repeated structure this took pose AUC@5 from 66-98, depending on the random seed, to 98.
- **Estimating a reconstruction again**: the global and hybrid estimators aborted the process (failed CHECK) on a reconstruction that already had estimated views; they now reconstruct it from scratch. The incremental estimator registered only two views when it was given estimated views without enough estimated points, and did not take already estimated views into account in bundle adjustment.
- **`TwoViewInfo.visibility_score`** was computed from an empty inlier set by `EstimateTwoViewInfo` (so it was 0 whenever the image size was known), and was not initialized by the constructor.
- **Incremental estimator**: `min_num_absolute_pose_inliers` below 30 had little effect, because a view was only tried once it observed 30 points. The option now sets that limit too.
- **Reading reconstructions**: `ReadReconstruction` crashed on files written before August 2025, because orientation priors had been added to the format without a new version number. These files load again. Truncated or corrupt reconstruction, view graph and match files are now reported as an error (`False`) instead of crashing or raising.
- **`Reconstruction.AddView(name, timestamp)`** could put the view into an existing camera intrinsics group, so that it silently shared the intrinsics of another camera: after views had been added with explicit group ids, and after reading a reconstruction from a file. It now always gets a new group.
- **Native bundle adjustment with variable intrinsics**: an observation which the camera model cannot project (e.g. a point behind a `DOUBLE_SPHERE` camera) is now skipped, together with its depth prior, and the solver takes no step which adds such observations. Before, one of them in a variable track dropped the cost of 512 or more tracks, so that the solver could report a cost of 0, reject every step and still report success; one in a constant track made the cost infinite.
- **`AlignPointCloudsUmeyama`** returned the identity (with only a warning) for coplanar points, such as the camera positions of a nadir survey, and for point sets of small extent. It now rejects collinear and coincident points only, independently of the unit of the coordinates.
- **`AlignReconstructions` and `AlignReconstructionsRobust`** silently left the reconstruction unaligned (or aborted) if the common cameras did not determine the transformation. They now raise `RuntimeError` in Python; in C++ they take an optional `success` argument.
- **`InitFreeReconstructionEstimator`** did not apply the camera intrinsics priors, so it failed unless `SetCameraIntrinsicsFromPriors` had been called before. It now initializes cameras which have not been set from their priors.
- **`Sim3AlignmentOptions.outlier_threshold`** is documented as ignored; no part of the alignment uses it.
- **RANSAC with bad input**: `LMed` found no inliers when the median residual was zero, `PROSAC` read past the data when it had as many data as the sample size, and the radial distortion absolute pose crashed on coinciding or NaN points.
- **BAL files** with an observation of a camera or point which is not in the file are now rejected. `ReadBALFile` left such observations out silently, and `BundleAdjustBALFile` could report success without any.
- **Hybrid estimator**: a view graph without edges aborted the process; it now returns `success = False`, as it does when fewer than 2 views were estimated.
- **Bad input to file readers and position estimation**: these aborted the process. `LINEAR_TRIPLET` position estimation now fails on a view graph without view triplets, `ReadBundlerFiles` names a view by its listed path if the file name is taken (and returns `False` if the same path is listed twice), and `WriteReconstructionJson` returns `False` for a path it cannot write.
- **Depth priors of constant tracks**: the native bundle adjusters counted them in the cost but left them out of the gradient and Hessian, so they had no effect on the result.
- **Native bundle adjustment with constant intrinsics** takes no step which adds observations the camera model cannot project. Before, the cost could fall by moving points out of view.
- **A point without information**, e.g. with `TUKEY` all of its observations beyond the loss width, made the Schur step of the `GENERAL` solver fail for the whole problem once the damping was small. The point is now left unchanged for that step. All bundle adjusters now test point blocks for invertibility independently of their scale.
- **Optimizer termination**: a failed Jacobian evaluation was reported as `NO_CONVERGENCE`, i.e. as success, and `max_num_iterations = 0` as a failure.
- **Native bundle adjustment and constant tracks at infinity**: they were silently left out. The general solver is now used, as for optimized tracks at infinity.
- **Point priors without the homogeneous point parametrization** are now ignored (with a warning) by all bundle adjusters, as documented. Some native ones applied them.
- **View covariance with constant position or orientation** (`BundleAdjustViewWithCov`, `BundleAdjustViewsWithCov`) returned scrambled 6x6 matrices; the entries of the constant part are now zero.
- **Depth priors with a variance of 0** made the `GENERAL` bundle adjuster fail; they are now ignored, as by the native ones.
- **Track covariances are those of the Euclidean point** (`BundleAdjustTrackWithCov`, `BundleAdjustTracksWithCov`, `GetCovarianceForTrack(s)`). Before, the values were those of the tangent space of the homogeneous 4-vector, which depend on its norm, so **they differ from earlier releases**. In C++, `GetCovarianceForTrack(s)` with `use_homogeneous_point_parametrization = false` wrote a 4x4 into a 3x3 matrix (memory corruption); they now return the same covariance. Tracks at infinity and inverse depth tracks have none.
- **Variance factor of the covariance functions**: the redundancy is now that of the solved problem. `BundleAdjustView(s)WithCov` assumed 6 free parameters per view also with constant position or orientation or optimized intrinsics, and all variants counted observations of tracks which are not estimated and ignored priors.
- **Depth priors in the `GENERAL` bundle adjuster** compared the prior with `w * z` instead of the depth `z` of a homogeneous point `(X, w)`, which was wrong as soon as `w` differed from 1.
- **Depth priors of constant views** were ignored by the `GENERAL` bundle adjuster in partial bundle adjustment and in `BundleAdjustTrack(s)`; the native ones used them.

---

## 1.4.2 (2026-11-27) {#release-1-4-2}

Initialization-free SfM (experimental), including the depth-augmented OSE with monocular depth priors, and C++ readers for COLMAP and OpenMVG reconstructions.

### Features

- **Initialization-free SfM (experimental).** `ReconstructionEstimatorType.INIT_FREE` (`InitFreeReconstructionEstimator`, options in `ReconstructionEstimatorOptions.init_free_options`) estimates cameras and points jointly from random starts, without rotation averaging, position estimation or incremental registration. Formulations: pOSE, pOSE with rotation terms (`POSE_ROT`), rOSE, RpOSE and expOSE, solved by variable projection with dense or sparse Cholesky, power series or optional CUDA solvers (`-DTHEIA_WITH_CUDA_SOLVERS=ON`). Options include a Cauchy robust loss (IRLS), two-view rotation weighting, projective refinement with an optional Huber loss, and a metric upgrade by self-calibration for calibrated rays, per-camera or shared focal lengths, and radial cameras. Each restart is checked (fraction in front, orthogonality error, conditioning) before one is accepted. New examples: `pyexamples/sfm/init_free_synthetic.py` (synthetic data, no download) and `pyexamples/eth3d/init_free_sfm.py`. See [Initialization-free SfM](init_free.md).

  For real tracks, which contain wrongly merged observations, the projective refinement offers a choice of loss (`loss_function_type`, e.g. Cauchy) and an outlier rejection (`outlier_rejection_rounds`, `outlier_threshold`); tracks with rejected observations are left out of the metric bundle adjustment. The metric upgrade also estimates the dual quadric in a point-normalized frame and keeps the better candidate, drops single cameras that collapsed during refinement (`max_camera_orthogonality_error`, `max_fraction_dropped_cameras`) and estimates the upgrade again without them, and checks the relative rotations of the upgraded cameras against the view graph (`max_relative_rotation_error_deg`, `POSE_ROT`). The projective refinement solves with one thread by default (`deterministic`), so that results do not change between runs. On real SIFT matches of the 13 ETH3D training scenes the estimator now succeeds on 12 (before: 6), with errors close to the global pipeline.

- **Depth-augmented OSE (DOSE, experimental).** `OseFormulationType.DOSE` in the initialization-free estimator adds a monocular depth prior per observation to the OSE objective (InitFree-SfM, arXiv:2611.31516). It optimizes Euclidean cameras `[R | t]` with a three-stage weight continuation and a Huber loss, and needs calibrated rays, a view graph and `Feature` depth priors. It runs no projective refinement and no metric upgrade. Exposed in Python (`OseFormulationType.DOSE`, `InitFreeCameraInitType.EUCLIDEAN_RANDOM`, `InitFreeOptions.dose_*`, `OseProblem.observation_depths`). A joint metric refinement with per-image depth scales (`RefineDoseReconstruction`, `DoseRefinementOptions`) runs on every restart that passes a check before it (`dose_check_before_refinement`), using the reprojection error as image residual and a log-ratio depth residual instead of the paper's (the paper's metric pairwise translation and log-scale terms and depth-consistent pair filtering are not implemented). On 13 ETH3D training scenes DOSE with refinement gives a result on 10, including playground, on which the pOSE+rot estimator fails. See [Initialization-free SfM](init_free.md#depth-augmented-ose-dose).

- **C++ readers for COLMAP and OpenMVG reconstructions** (`theia::ReadColmapFiles`, `theia::ReadOpenMVGSfMData`, Python `pt.io.ReadColmapFiles`, `pt.io.ReadOpenMVGSfMData`). The COLMAP model reader (text and binary, all twelve COLMAP camera models, the same folder search and `pixel_offset`) is the counterpart of `WriteColmapFiles`; the OpenMVG reader parses `sfm_data.json` with the bundled nlohmann/json. Both return `(success, reconstruction, messages)`, where `ImportMessages` holds the error, a `file_not_found` flag and the warnings. `pytheia.importers.read_colmap_model` and `read_openmvg_sfm_data` keep their signatures and behavior and now wrap the C++ readers. `read_colmap_database` stays in Python, so the C++ library does not depend on SQLite. See [Importers](importers.md).

---

## 1.4.1 (2026-11-11) {#release-1-4-1}

Global pose estimation (ART positions, MORE rotation refinement, rig-aware global SfM), faster and more accurate bundle adjustment and RANSAC, and many fixes. Also contains the changes listed under 1.4.0, which was not tagged separately.

### Compatibility

- **`.recon` files written by 1.4.x cannot be read by 1.3.x or older.** Two serialized classes gained fields: `CameraIntrinsicsPrior` is version 5 (`radial_distortion_6` and `thin_prism_distortion`, for the COLMAP camera models) and `Track` is version 2 (the 3D point prior). An older reader treats the new versions like the old ones, reads too few fields and fails further on, usually with `Cannot load a polymorphic type that is not default constructable and does not have a load_and_construct function` or `Failed to read ... bytes from input stream`. `Track` version 2 came after the untagged 1.4.0 release commit, so that commit cannot read files from 1.4.1 either; use 1.4.1 or later for every reader. Files written by 1.3.x still load in 1.4.x. Upgrade every reader (for example worker images) before you write reconstructions with 1.4.x.

### Features

- **`GlobalPositionEstimatorType.ART`** (`ARTPositionEstimator`, `ReconstructionEstimatorOptions.art_position_estimator_options`): Analytical Rotation-guided Translation, a track-based global position estimator from Li, Cai and Wu (arXiv:2611.11770). Closed-form triplet translations (LiGT-based, Theorem 1) are registered by one sparse weighted least-squares solve with per-triplet scales and Huber IRLS. Views that the triplets cannot attach are kept with rigid-component merging, bridging triplets and LiGT track constraints (`num_coverage_rounds`, `min_bridge_tracks`), and each triplet's observation filter has a robust start (`num_robust_samples`); see [ART view coverage](global_pose_estimation.md#art-coverage). The LiGT constraint construction moved into a shared `ligt_constraints` helper.

- **Rotation refinement with MORE** (`ReconstructionEstimatorOptions.refine_rotations_with_rotation_only_error`, `rotation_only_refiner_options`, `pt.sfm.RefineRotationsWithRotationOnlyError`): rotation-only reprojection refinement after rotation filtering, from Li, Cai and Wu (arXiv:2611.11770). Translations are eliminated analytically with the ART Theorem 1 solution. The optimizer schedule, tuple gating and IRLS weights are pyTheia choices. Observations are verified epipolarly against the initial rotations first (`RotationOnlyRefinerOptions.verify_observations_px`, default 4 px), so unverified mismatches do not enter the analytic translations.

- **Monocular-depth relative pose: optional depth term in the local optimization** (`EstimateMonoDepthRelativePose(..., depth_reprojection_weight=0.0)`, `EstimateTwoViewInfoOptions.monodepth_reprojection_weight`, C++ `RefineMonoDepthRelativePose(..., reprojection_weight)`). Before, the local optimization of the calibrated three-point estimator always weighted the reprojection error of the depth-lifted points equally with the Sampson error, so the errors of the predicted depths biased the pose. The default is now a Sampson-only refinement, after which scale and depth shifts are fitted to the depths of the inliers triangulated with the refined pose (robust linear fit). Without this fit, the shifts kept their noisy minimal-sample values and the scale was off by up to 40% in tests. With MoGe-3 depth on ETH3D image pairs, the AUC\@5° of the three-point estimator rose from 67.6 to 78.6 (SIFT) and from 61.2 to 72.9 (DISK+LightGlue), above the five-point estimator, together with the LO-RANSAC changes under *Changed defaults*. A positive weight restores the joint refinement of pose, scale and shifts and only pays off for depths that are accurate relative to the image noise. The uncalibrated variants are unchanged.

- **Analytic Jacobians for bundle adjustment** (`BundleAdjustmentOptions.analytic_jacobians`, default `True`). Hand-derived Jacobians replace Ceres autodiff for the reprojection residual of `PINHOLE`, `PINHOLE_RADIAL_TANGENTIAL`, `FISHEYE`, `DOUBLE_SPHERE`, `EXTENDED_UNIFIED`, `FOV`, `DIVISION_UNDISTORTION`, `FULL_OPENCV`, `RADIAL_FISHEYE`, `THIN_PRISM_FISHEYE` and `RAD_TAN_THIN_PRISM_FISHEYE`, for both the XYZ and the inverse-depth parametrization and in `BundleAdjustTwoViews`. They agree with autodiff to about 1e-8 relative and make the Jacobian phase about 3x faster (solve time 1.2-4x lower on small and medium problems, more with inverse depth, tending to 1.1x on large problems where the linear solve dominates). `ORTHOGRAPHIC` and `Sim3` residuals stay on autodiff; set `analytic_jacobians = False` to use autodiff everywhere. SuiteSparse (GPL) is intentionally not used. See [Bundle adjustment](bundle_adjustment.md#ba-analytic-jacobians).

- **3D point priors** (ground control points, LiDAR or other known points). A `Track` can carry a prior position and a sqrt information (`Track.SetPositionPrior`) or a covariance (`Track.SetPositionPriorCovariance`, returns `False` if it is not positive definite), with accessors `HasPositionPrior`, `PositionPrior`, `PositionPriorSqrtInformation` and `RemovePositionPrior`. With `BundleAdjustmentOptions.use_point_priors = True` each optimized track with a prior adds the residual `sqrt_information * (X - prior)`; `robust_loss_width_point_prior` (default 0, no robust loss) optionally makes it robust. Tracks held constant get no prior, and the inverse-depth parametrization does not support point priors (they are ignored with a warning). Tracks are serialized as version 2 of the `Track` archive; existing `.recon` files still load (without priors). See [Bundle adjustment](bundle_adjustment.md#ba-point-priors).

- **View graph consistency filters** (opt-in, both default `0` = off): `ReconstructionEstimatorOptions.view_graph_min_relative_inliers` (drop edges with fewer verified matches than this fraction of the strongest edge of either endpoint view; also `pytheia.sfm.FilterViewGraphByRelativeInliers`) and `view_graph_max_cycle_rotation_error_degrees` (triplet rotation-loop filter, as `FilterViewGraphCyclesByRotation`). Applied by the global, hybrid and incremental estimators before estimation. In our DISK+LightGlue (8192 keypoints) benchmark, both together removed the single-scene failures (mean-of-means over 13 scenes for nonlinear global SfM dropped from 159 to 0.04 and for incremental SfM from 0.41 to 0.05, with similar medians); on SIFT the relative-inlier filter lost registered views, so enable it for dense or learned-feature matches only. After filtering, the estimators also prune the tracks to the remaining edges (an observation is kept only if its view still has an edge to another view of the track; also available as `pytheia.sfm.PruneTracksToViewGraph`). This is only a partial safeguard: a wrong edge may already have merged two true tracks, which cannot be undone afterwards. For the full effect, filter the view graph (`FilterViewGraphByRelativeInliers`, `FilterViewGraphCyclesByRotation`) BEFORE building the tracks and only add the correspondences of the surviving edges to the `TrackBuilder`.

- **Rig-aware global SfM (fixed sensor extrinsics).** (1) The global position estimators `LEAST_UNSQUARED_DEVIATION`, `LIGT`, `GLOMAP` and `NONLINEAR` accept per-view rig offset constraints (`PositionEstimator::SetRigConstraints`, `RigOffsetConstraint`), which make the position problem metric; `GlobalRigReconstructor` uses them by default (`use_rig_constraints_in_position_estimation = True`, `GlomapPositionEstimatorOptions` / `NonlinearPositionEstimatorOptions::rig_constraint_weight`). `LINEAR_TRIPLET` ignores them. (2) New **rig-constrained bundle adjustment** `BundleAdjustRigReconstruction`: one pose per capture, constant sensor extrinsics, analytic or autodiff Jacobians, position / orientation / gravity / depth priors on rig views; used by `GlobalRigReconstructor` and `IncrementalRigReconstructor` (`use_rig_constrained_ba = True`). `PropagateCameraPosesForCapture(..., update_view_estimated=True)` can now leave the estimated flags untouched. (3) `EstimateMetricEdgeScales` (`GlobalRigReconstructorOptions.use_rig_edge_scales`, default `True`) fills `TwoViewInfo.scale_estimate` of same-sensor view-graph edges from stereo triangulation with the known baseline; it is needed on near-collinear forward motion, where translation directions do not fix the spacing of the captures (LUD, GLOMAP and NONLINEAR failed with 8-112 m on KITTI 04 without it). GLOMAP initializes its positions from these scales when `use_pairwise_scale_priors` is on, and LUD uses the view graph path when rig constraints are on. `IncrementalRigReconstructor` gets `bundle_adjust_every_n_captures` (default 5) and `num_seed_candidates` (default 20). (4) The capture view graph prefers same-sensor view edges, because a unit-norm two-view translation cannot be combined consistently with a metric sensor offset for cross-sensor pairs; the slow and on forward motion unreliable metric 5+1 RANSAC edges are skipped when rig constraints are on. On KITTI odometry sequence 04 (stereo, shared SIFT matches), the global pipelines with LUD, LiGT, GLOMAP and NONLINEAR positions go from 8-112 m (rig, no constraints or no scales) to a Sim(3) ATE of 0.13 m and a metric scale (0.98), on par with COLMAP with a rig (0.16 m); see [Rigs](rigs.md#kitti-odometry-sequence-04).

### Changed defaults

- **LO-RANSAC reworked** (`RansacParameters.use_lo`, all RANSAC variants). Before, the refined model replaced the best model without being rescored, the termination criterion used the inlier ratio of the unrefined model, the final refinement ran once on the inliers of the unrefined model, and local optimization started only at iteration 50 (`lo_start_iterations`), which on clean data often meant never before termination. Now each local optimization refines the model on its inliers, rescores it on all data, re-selects the inliers and repeats while the truncated (MSAC) cost decreases (new `RansacParameters.lo_max_refinements`, default 5). A refined model is accepted only if it lowers the MSAC cost, as in PoseLib; accepting by inlier count rejected more accurate models that lost a single inlier at the threshold. The refined inlier ratio drives the termination criterion, the final model gets the same local optimization, and `RansacSummary.inliers` are the inliers of the returned model. `lo_start_iterations` now defaults to 10 (was 50), as does `ReconstructionEstimatorOptions.ransac_lo_start_iterations`. On ETH3D image pairs (2 px threshold), the AUC\@5° of the five-point estimator rose from 77.0 to 77.7 (SIFT) and from 65.2 to 70.7 (DISK+LightGlue). In the PnP localization the median position error of P3P with LO went from 0.39 to 0.24 cm with DISK+LightGlue and stayed at 0.19 cm with SIFT. See [RANSAC — local optimization](ransac.md#ransac-local-optimization).

- **`EstimateTwoViewInfoOptions` now follows COLMAP's two-view geometry defaults:** `max_sampson_error_pixels = 4`, `expected_ransac_confidence = 0.999`, `min_ransac_iterations = 100`, `max_ransac_iterations = 10000`, new `min_inlier_ratio = 0.25`, and `use_lo = True` (was off). The Sampson threshold is no longer rescaled with the image size (it used to be defined for a 1024 pixel wide image and scaled by `max(w, h) / 1024`); set `scale_threshold_with_resolution = True` for the old behavior. `ReconstructionEstimatorOptions.ransac_min_iterations / ransac_max_iterations` are now 100 / 10000.

### Fixes

- **`LIGT` failed on ETH3D `kicker`** (8 of 31 views, or none, depending on the RANSAC seed). A view seen in only 2 tracks has a nearly singular block in the LiGT system, and the scale-constrained solution put almost all of its norm on that view: it ended up at distance 1, the other 30 views within 1e-4 of each other, and triangulation and bundle adjustment could not recover. Views seen in fewer than `LiGTPositionEstimatorOptions.min_tracks_per_view` (new, default 5) tracks of length three or more are now removed before the system is built; 0 restores the old behavior. Kicker now registers 30 of 31 views for every seed.
- **`num_threads` had no effect in `LIGT`** (and in the new `ART`): the parallel loops used OpenMP pragmas, but pyTheia is not built with OpenMP. They now use a small `std::thread` helper (`theia/util/parallel_for.h`); the result does not depend on the thread count.

- **Docs and checks for RANSAC thresholds:** `RansacParameters.error_thresh` is the squared error in normalized (`inv(K)`) coordinates, so a pixel threshold is `(px / f) ** 2`; this is now stated in the header, binding docstring and docs. `FourPointsPoseFocalLengthRadialDistortion` and the radial absolute pose estimators now raise `ValueError` for invalid distortion bounds (both must be <= 0, `max_radial_distortion` is the lower bound) instead of aborting the process.
- `pt.sfm.SQPnP` is callable again (the `PnPType` enum value no longer shadows the solver; use `PnPType.SQPnP`).
- `EstimateTriangulation` no longer reports success with zero inliers (and returns a zero point instead of uninitialized memory).
- `ColorizeReconstruction` raised no error but left all tracks black (the implementation was a stub); it now raises `ValueError`. Set colors with `Track.SetColor`.
- `View.Set{Position,Orientation,Gravity}Prior`: the matrix argument is the SQUARE ROOT of the information matrix (documented; argument names unchanged for compatibility).
- `EstimateTwoViewInfo` aborted the process (glog `CHECK` in the RANSAC sampler) for image pairs with fewer correspondences than a minimal sample; it now returns `False` for fewer than 5 (calibrated) or 8 (uncalibrated) correspondences.
- **Angular epipolar error** (`AngularEpipolarError`, used by `BundleAdjustTwoViewsAngular` and the refinement in `EstimateUncalibratedRelativePose`): the quadratic term mixed `R * f2` with `R^T * f2`, so for most correct matches the square-root argument was negative and the residual fell back to its constant 1000; the refinement therefore did not move (or moved in an arbitrary direction). Both rays are now rotated into camera 1 consistently and normalized, and the residual is the angular epipolar error itself (the square root of the former squared-sine expression, so least squares no longer minimizes fourth powers of the angles); invalid configurations get a residual of 1 instead of 1000. Robust loss widths for this residual are therefore in radians. `TwoViewInfo.position_2` is, as documented, the position of camera 2 in the frame of camera 1.
- **`TriangulateNViewSVD`** did not initialize its design matrix (only the blocks of the projection matrices and image points were written), so the result depended on leftover memory: it was nondeterministic and often NaN or infinite. This affected direct calls and `TriangulationMethodType.SVD` in track estimation (the default is `MIDPOINT`).
- **MLPnP** (`MLPnP`, `PnPType.MLPnP`, and the shared refiner of `UPMLPnP`): the Gauss-Newton refinement used Jacobians for a left-multiplied rotation update and an additive world-frame translation update, while the update step applies the rotation and translation increments in the camera frame. For any rotation other than the identity, the steps pointed in the wrong direction and the refinement stopped far from the optimum (on six noisy points the final cost was a median of 350 times the optimal cost; it is now optimal). Inside RANSAC, the better minimal hypotheses also reduce the number of iterations considerably (on ETH3D localization with DISK+LightGlue matches, median 178 -> 22 iterations and 5.0 -> 0.7 ms per query). The planar branch resolved the sign ambiguity after rotating back from the plane frame and did not center the points, so it failed for about 20-30% of planar inputs (and in general for planes not through the origin); it now centers the points and resolves the sign in the plane frame. The translation of the linear solution is scaled by the mean singular value of the estimated rotation block instead of the smallest one, which was unstable for noisy minimal samples. The linear step accumulates the 12x12 normal matrix directly and uses a symmetric eigensolver instead of an explicit design matrix, a sparse weight matrix and a Jacobi SVD (about 2x faster per call).
- **Hybrid SfM (`HybridReconstructionEstimator`)** was considerably less accurate than the global and incremental pipelines and failed on weakly textured scenes. Five fixes: (1) the camera orientations from global rotation averaging were held constant in every bundle adjustment and never refined; the estimator now ends with a re-triangulation and a full bundle adjustment with free orientations. (2) When an initial-pair candidate was rejected, the first camera of the next candidate kept the position from the previous attempt, so most of its triangulations failed; it is now reset to the origin, and the known-orientation initialization requires the orientations of both views (it accepted pairs with only one). (3) The initial pair needs 100 triangulated tracks instead of 200, as in the incremental estimator. (4) Candidate initial pairs were ranked by the angle between the two principal rays, which favors pure rotations without baseline; they are now ranked by the median parallax of the matched features (angle between the world-frame rays, using the known orientations), as in the original TheiaSfM code. (5) Like the global estimator, it now reconstructs only the largest connected component of the view graph; a disconnected view graph made rotation averaging abort (`Map key not found` in `FindOrDie`). On 13 ETH3D scenes with SIFT matches and calibrated intrinsics the median camera-center error dropped to the level of global SfM (e.g. courtyard 45 -> 5.3 mm), and `meadow` and `office` no longer fail. With the parallax criterion the initial pair is also independent of the random seed.

- **Inverse-depth bundle adjustment** (`use_inverse_depth_parametrization = True`): it produced NaN residuals when the inverse depths had not been initialized, and several entry points optimized stale anchors or the wrong state. The reference view, the unit bearing and the inverse depth are now derived from the current 3D point of each track right before the track is added (`Reconstruction.InitializeTrackInverseDepth`, also bound for single tracks), so `Reconstruction.InitializeInverseDepth()` is optional and poses that moved cannot leave stale anchors. The inverse depth is `w / range` along a unit bearing (it was `1 / z` with a bearing that was not unit for the fisheye and sphere models), so wide-angle models work. The residual is evaluated without dividing by the inverse depth and matches the XYZ residual at the same point for all central camera models; the inverse depth is bounded below by 0. The reference-view residual no longer carries the pose, tracks that cannot be represented are skipped instead of corrupting the solve (and their points are no longer overwritten from stale inverse depths), `BundleAdjustPartialReconstruction` and `BundleAdjustPartialViewsConstant` now keep views outside the requested set constant, `BundleAdjustTrack` and `BundleAdjustTracks` no longer optimize the intrinsics, the covariance overloads no longer overwrite the optimized point with a stale inverse depth, `BundleAdjustReconstructionWithConstantTracks` no longer crashes when the option is set, and `Track::RemoveView` keeps the reference view when the removed view is not the reference. New: `Track.SetReferenceViewId`, `BundleAdjuster.AddInvTrack`. See [Bundle adjustment](bundle_adjustment.md#ba-inverse-depth).

---

## 1.4.0 {#release-1-4-0}

Not tagged separately; first released as part of 1.4.1.

Tooling around the library: command line, browser viewer and exporters for Gaussian splatting.

### Features

- **Gaussian splatting export.** `WriteColmapFiles(..., binary=True)` writes the COLMAP binary model (`cameras.bin`, `images.bin`, `points3D.bin`). `WriteTransformsJson` writes `transforms.json` with OpenGL camera-to-world matrices. The new `pytheia.export.export_for_gaussian_splatting` writes undistorted images, `sparse/0` and a seed `points3d.ply` in one call. See [Gaussian splatting export](export.md).
- **Browser viewer.** New `pytheia.viewer` package: `export_html(recon, path)` writes one self-contained HTML file (three.js r160 and OrbitControls inlined, scene data as base64 buffers, works offline); `show(recon)` embeds it in a notebook and `serve(recon, port)` serves it locally. Orbit controls, camera frusta, point size, RGB / track-length / reprojection-error colors, error and track-length filters, click-to-inspect cameras (thumbnails) and points (track residuals), per-view table, unregistered-view highlight, dark/light theme, PNG screenshot. Also: compare mode (`viewer.compare(a, b, path)`) aligns a second reconstruction onto the first with a Sim(3) fit on shared view names and shows per-camera errors; depth coloring, camera trajectory, a two-click measure tool and a WASD fly mode. Only numpy is required. See [Browser viewer](viewer.md).
- **Command line interface.** New `pytheia` command (also `python -m pytheia`) with `info`, `convert`, `view`, `export-splat`, `align` and `sfm` subcommands. `sfm` takes every `ReconstructionEstimatorOptions` field from a JSON config and `--set key=value` overrides, and `--seed` for reproducible runs. See [Command line interface](cli.md).
- **Native applications.** Built with `-DBUILD_APPS=ON` (off by default, not in the wheel): `theia_global_sfm`, `theia_incremental_sfm` and `theia_hybrid_sfm` read the same `reconstruction.recon` + `view_graph.bin` input directory as `pytheia sfm` and take the same `--config` / `--set` options; `theia_info` reports a reconstruction and `theia_convert` writes COLMAP text or binary, NVM, Bundler, PLY, nerfstudio, `transforms.json` and JSON. See [Native applications](cli.md#native-applications).
- **COLMAP camera models.** New intrinsics models `FULL_OPENCV`, `RADIAL_FISHEYE`, `THIN_PRISM_FISHEYE` and `RAD_TAN_THIN_PRISM_FISHEYE` (`FullOpenCVCameraModel`, `RadialFisheyeCameraModel`, `ThinPrismFisheyeCameraModel`, `RadTanThinPrismFisheyeCameraModel`), with autodiff for bundle adjustment and a Newton inverse. `read_colmap_model` imports every COLMAP model (including `OPENCV_FISHEYE`, `FOV`, `RADIAL_FISHEYE`, `SIMPLE_RADIAL_FISHEYE`) without dropping terms, and `WriteColmapFiles` writes the four new models back as their COLMAP models, in text and binary. `CameraIntrinsicsPrior` gained `radial_distortion_6` and `thin_prism_distortion` (serialization version 5).
- **Importers.** New pure-Python `pytheia.importers` module: `read_colmap_model(path)` reads a COLMAP or GLOMAP sparse model in text or binary form (`SIMPLE_PINHOLE`, `PINHOLE`, `SIMPLE_RADIAL`, `RADIAL`, `OPENCV`, `FULL_OPENCV` and the fisheye and FOV models, all without dropped terms) into a `pt.sfm.Reconstruction`. `read_openmvg_sfm_data(path)` reads an OpenMVG `sfm_data.json` (views, pinhole and radial intrinsics, poses, structure). `read_colmap_database(path)` returns keypoints, matches and two-view geometries of a COLMAP `database.db` as numpy arrays. See [Importers](importers.md).

### Fixes

- **`WriteColmapFiles` text cameras**: the second radial term was written as `k1` (`... k1 k1`). It now writes `k2`.
- **`FISHEYE` unprojection**: `FisheyeCameraModel::UndistortPoint` used a fixed-point iteration that did not converge at large ray angles (about 0.8 px round-trip error at 80 degrees) while still returning success. It now uses the same Newton inverse as the other COLMAP fisheye models, with round-trip tests up to 85 degrees.
- **Bundle adjustment with unobserved views**: estimated views without any observation made `BundleAdjustReconstruction` and the other `BundleAdjust*` entry points fail with "The program has N parameter blocks, but the parameter block ordering has N+4". Such views are now left out of the linear solver ordering, and the covariance queries no longer abort on blocks that are not in the problem.
- **`BundleAdjustPartialReconstruction`**: the track ids used to refresh the inverse depths were padded with zeros. Only the requested tracks are now updated.
- **`NonlinearPositionEstimatorOptions`**: `min_num_points_per_view`, `point_to_camera_weight` and `max_power_iterations` were bound to the wrong C++ members (for example `min_num_points_per_view` wrote `num_threads`). They now map correctly; `max_num_iterations` and `robust_loss_width` were added, and the old names `max_power_iterations` and `eigensolver_threshold` stay as aliases.
- **Incremental SfM**: the initial pair now resets camera 1 to the identity pose, so inputs that already contain poses (such as a `.recon` file) no longer fail triangulation of the initial pair. Views without an image size are skipped with an error message instead of aborting on a `CHECK`.
- **`ViewGraph::AddEdge`**: documented that `TwoViewInfo` is stored unchanged and read as larger id relative to smaller id (use `SwapCameras` for reversed ids).

---

## 1.3.2 {#release-1-3-2}

Robustness: a robust default bundle-adjustment loss, and fixes for the `LINEAR_TRIPLET` and `LIGT` global position estimators.

### Defaults

- **BA loss is now `HUBER` with a 1 px width** (was `TRIVIAL` / pure L2 with a 10 px width) in both `ReconstructionEstimatorOptions` and `BundleAdjustmentOptions`. A plain L2 loss is dominated by the few wrong correspondences that survive geometric verification. On ETH3D (12 scenes, SIFT, calibrated, global SfM) the median camera-center error drops from 4.5 to 3.5 mm and the mean error from 37 to 18 mm. A Huber width of 10 px is practically identical to `TRIVIAL`, so the width matters as much as the loss. Set `LossFunctionType.TRIVIAL` to get the old behavior.

### Features

- **Keyword arguments everywhere.** All pybind11 bindings (`sfm`, `solvers`, `math`, `io`, `matching`, `mvs`) now name their arguments after the C++ parameters, so `pt.sfm.Feature(point=..., covariance=...)` works. Positional calls are unchanged. Stubs show the names.
- **Feature uncertainty in bundle adjustment.** The reprojection residual is whitened with the full 2x2 `Feature.covariance` (it used only the diagonal before). New `Feature.set_isotropic_sigma(sigma)` and `Feature.sqrt_information()`. The comment on `covariance_` said "standard deviation"; it is a covariance in px^2.

### Fixes

- **`LINEAR_TRIPLET`**: triplets whose baseline ratios could not be computed (too few well-conditioned common tracks) were kept with baseline `(0, 0, 0)`, which turns the ratios into `NaN`, poisons the constraint matrix and made the eigensolver throw (`TridiagEigen: eigen decomposition failed`). Such triplets are now discarded. Registered views on ETH3D rise from 16 % to 64 % (scenes that work: 2/13 to 9/13).
- **`LIGT`**: the smallest eigenvector of the constraint matrix only fixes `||x|| = 1`, so a weakly constrained view can take almost all of the norm and the rest collapse (registered 0 of 45 views on ETH3D `electro`, 0 of 76 on `facade`). The scale is now fixed with a ShapeFit-style constraint that sums the two-view translation directions (`LiGTPositionEstimatorOptions.use_scale_constraint`, default `True`; one sparse solve, falls back to the eigenvector). The system is restricted to the largest connected set of views, with the best constrained view fixed at the origin. Constraints are also row-normalized and re-weighted with Huber IRLS (`normalize_constraints`, `num_irls_iterations`, `irls_scale_multiplier`). On 13 ETH3D scenes with SIFT matches, every scene now registers at least 44 of 45 views (previously 4 scenes failed); median errors are 1-12 mm except `meadow` (56 mm). Also removed a stray debug `std::cout` print.

### Known limitations

- With deep matchers (SuperPoint/ALIKED + LightGlue) on repetitive scenes up to half of the view-graph edges can be wrong in a mutually consistent way, so triplet-loop, rotation and translation-direction filters cannot remove them; pyTheia registers fewer views there than COLMAP/GLOMAP.

---

## 1.3.1 {#release-1-3-1}

Opt-in reproducible RNG seeding and a bundle-adjuster fix.

### Reproducible runs

- **Fixed seed for default-constructed RNGs.** RANSAC samplers and global estimators that are not handed a `RandomNumberGenerator` seed from the clock by default. They can now use a fixed seed, so repeated runs draw identical sample sequences.
    - Python: `pt.solvers.SetDefaultRandomSeed(seed)`, `pt.solvers.ClearDefaultRandomSeed()`, `pt.solvers.HasDefaultRandomSeed()`.
    - C++: the same names in the `theia::` namespace (`theia/util/random.h`).
    - Environment: `THEIA_RANDOM_SEED=<unsigned decimal>` sets the seed at process start. An invalid value is ignored and the clock is used.
    - The seed is process-wide and re-applied on every default construction, so each RANSAC / estimator run restarts from the same state. Without a seed, behavior is unchanged.

### Fixes

- `BundleAdjuster::SetCameraExtrinsicsConstant` no longer aborts in Ceres for a view that has no residual block (all observations removed, no gravity prior). The extrinsics block is added before it is marked constant.

### Maintenance

- Type stubs regenerated with pybind11-stubgen 3.0.0; they now include the seed functions and previously missing entries such as `io.WriteRigPlyFile`.
- Bumped vulnerable pins in the vendored pybind11 `requirements.txt` files (no effect on the built package).

Docs: [RANSAC](ransac.md).

---

## 1.3.0 {#release-1-3-0}

Compact binary format for reconstructions.

### I/O

- **Reconstruction format version 2.** `ReadReconstruction` / `WriteReconstruction` write a compact, lossless layout: about 27 B/observation instead of 191 on a synthetic 50-view / 2000-track set.
- Older files (Reconstruction version 0 or 1) still load exactly. Files written by 1.3.x cannot be read by 1.2.x.
- Tests and fixtures: `pytests/io/test_compact_reconstruction_format.py` (legacy load, lossless round-trip, size).

Docs: [IO — binary `.recon` format](io.md#binary-recon-format-compact).

---

## 1.2.1 {#release-1-2-1}

Rig pipeline hardening on top of 1.2.0: metric capture–capture relative pose, clearer global-rig logging, rig PLY export, and example cleanup.

### Metric relative rig pose

- In-tree **5+1 generalized relative pose** (`FivePointOnePointGeneralizedRelativePose`) and upright 4-pt wrapper; RANSAC via **`EstimateRelativeRigInfo`** / **`EstimateRelativeRigInfoUpright`**.
- **`BuildCaptureViewGraph`** defaults to metric edges from tracks (lift rays → 5+1); View–View strip is fallback only for missing pairs.
- **`GlobalRigReconstructor`**: `capture_graph_options`, optional **`rescale_positions_to_metric_edges`**, and **INFO** logging for capture-graph / rotation / position / triangulation stages (same style as monocular global SfM).

### I/O and examples

- **`WriteRigPlyFile`** — tracks + capture trajectory + intra-capture sensor baselines (densely sampled polylines for MeshLab / Open3D).
- Reorganized **`pyexamples/`** (`preprocess/`, `stereo/`, `sfm/`, …); ZED SVO extract (`zed_svo_extract_stereo.py`); stereo example `--frames_dir`, default **xfeat**, rig PLY + mean reprojection stats.
- **`IncrementalRigReconstructorOptions`**: default BA `num_threads=1` (avoids SIGSEGV when Ceres OpenMP runs after Torch CUDA matching); stereo example clears the GPU matcher before Estimate.
- Bindings: `ReconstructionEstimatorOptions.triangulation_max_reprojection_error_in_pixels`.
- Fixes: Sim3 alignment setters API, deep-matching None deref, LoFTR confidence filtering, Open3D PLY viewer stub.

Docs: [Rigs](rigs.md), [Pose — generalized relative](pose.md#section-generalized-relative-pose), [IO](io.md), [Examples showcase](examples_showcase.md).

---

## 1.2.0 {#release-1-2-0}

Calibrated multi-camera / stereo **rig** support: abstract body frame, synchronized captures, incremental and global reconstructors, docs, and a vismatch stereo example.

### Camera rigs

- **`CameraRig` / `RigSensor` / `RigCapture`** on `Reconstruction` — one capture = one timestamp = one body pose; Views keep features/matches; sensor extrinsics live in the abstract rig CS (default body at identity).
- **`PropagateCameraPosesForCapture`** / **`BuildCaptureViewGraph`** — compose View cameras from body ⊕ calibrated sensors; derive capture–capture edges from View–View `TwoViewInfo`.
- **`IncrementalRigReconstructor`** — seed at identity, triangulate (intra-rig metric), localize later captures (generalized 2D–3D / single-view fallback).
- **`GlobalRigReconstructor`** (MGSfM-inspired) — capture graph + selectable Theia averaging backends (`GlobalRotationEstimatorType` / `GlobalPositionEstimatorType` via `sfm_options`). Extrinsics assumed **calibrated** (not optimized in averaging).
- Docs: [Rigs](rigs.md). Example: `pyexamples/stereo/stereo_rig_reconstruction.py` (baseline / intrinsics, vismatch `edm`, global or incremental).

### Tests

- `pytests/test_camera_rig.py`, `pytests/test_global_rig_reconstructor.py`.

---

## 1.1.0 {#release-1-1-0}

Bulk calibrated two-view estimation now carries monodepth depth priors and returns relative depth-map scale.

### Bulk two-view API

- **`BulkEstimateTwoViewInfo`** accepts optional per-correspondence `depth_i` / `depth_j` (1-D float arrays, length \(N\)) and sets `Feature.depth_prior` when building flat correspondences. With `EstimateTwoViewInfoOptions.use_monodepth=True` and ≥95% valid depths, each pair uses the calibrated monodepth 3-pt path (same as scalar `EstimateTwoViewInfo`).
- Return dict gains **`scales`**: per-pair `TwoViewInfo.scale_estimate` (\(-1\) when unset / unused). Existing keys (`success`, `orientations`, `positions`, `inlier_offsets`, `inlier_indices`) are unchanged.
- Smoke test: `pytests/sfm/test_bulk_monodepth_two_view.py`.

Narrative: [RANSAC — monocular-depth-assisted two-view](ransac.md#monocular-depth-assisted-two-view-estimation), [Performance — GIL / bulk](performance.md#python-cpp-boundary), [Estimators — relative pose](estimators.md#estimators-relative).

---

## 1.0.9 {#release-1-0-9}

Faster two-view / PnP RANSAC paths: PoseLib-adapted minimal solvers plus dense LM local optimization that replaces Ceres in the LO hot path.

### Two-view estimation

- **Sturm-sequence 5-point** essential-matrix solver ([`FivePointRelativePoseSturm`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/sfm/pose/five_point_relative_pose_sturm.h), [`theia/math/sturm.h`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/math/sturm.h)), adapted from [PoseLib](bibliography.md#LarssonPoseLib) / [Nistér](bibliography.md#Nister). Default for `EstimateRelativePose` / essential-matrix RANSAC via `RansacParameters.use_sturm_5pt` (default `true`).
- **RANSAC-loop speedups** for relative pose: Sampson-only scoring with a single final essential-matrix decomposition, vectorized Sampson residuals, less allocation churn in `SampleConsensusEstimator`.
- **Monodepth 3-point** relative-pose solvers and estimators ([`relative_pose_monodepth_3pt`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/sfm/pose/relative_pose_monodepth_3pt.h), [`EstimateMonoDepthRelativePose`](estimators.md#estimate-monodepth-relative-pose) + shared-/varying-focal variants), adapted from PoseLib RePoseD [DingRePoseD2025](bibliography.md#DingRePoseD2025). Wired into `EstimateTwoViewInfo` via `use_monodepth` / `monodepth_shared_focal` when correspondences carry `Feature.depth_prior`.

Narrative: [RANSAC](ransac.md), [Performance](performance.md), [Pose — Sturm 5-pt](pose.md#section-five_point_essential_matrix_sturm), [Pose — monodepth 3-pt](pose.md#section-monodepth_relative_pose), [Pose — dense LM refiners](pose.md#section-dense-lm-pose-refinement), [Math — Sturm](math.md#section-sturm), [Math — lmlsq](math.md#section-dense-lm-lmlsq).

### Dense LM RANSAC local optimization (`use_lo`)

New tiny Levenberg–Marquardt stack under [`theia/math/lmlsq/`](https://github.com/urbste/pyTheiaSfM/tree/master/src/theia/math/lmlsq) (truncated loss + dense normal equations). Model-specific refiners (PoseLib-style Jacobians, Theia types) replace Ceres problem setup on every LO call:

| Estimator | Refiner | Residual / DoF |
|-----------|---------|----------------|
| `EstimateRelativePose` | [`refine_relative_pose`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/sfm/pose/refine_relative_pose.h) | Sampson; **5** |
| `EstimateMonoDepthRelativePose` (+ shared/varying focal) | [`refine_monodepth_relative_pose`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/sfm/pose/refine_monodepth_relative_pose.h) | Sampson (+ \(F\)) and depth reprojection; **7–9** |
| `EstimateCalibratedAbsolutePose` | [`refine_absolute_pose`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/sfm/pose/refine_absolute_pose.h) | Reprojection; **6** |

Full-scene / multi-view bundle adjustment is unchanged and still uses Ceres. Details: [RANSAC — local optimization](ransac.md#ransac-local-optimization), [Pose — dense LM refiners](pose.md#section-dense-lm-pose-refinement).

### Docs and licensing

- MkDocs pages updated for the new solvers and LO path ([RANSAC](ransac.md), [Estimators](estimators.md), [Performance](performance.md), [Math](math.md), [Bundle adjustment](bundle_adjustment.md), [Pose](pose.md)).
- PoseLib BSD-3-Clause attribution extended to the ported refiners ([License](license.md#third-party-code-poselib), [README Acknowledgements](https://github.com/urbste/pyTheiaSfM#acknowledgements)).

---

## 1.0.x

Stable Python packaging line with MkDocs documentation, cross-run alignment APIs, and continued binding coverage for cameras, BA, pose solvers, view graphs, and I/O (COLMAP, Bundler, NVM, PLY, Nerfstudio, SDFStudio, etc.).

### Highlights since 0.6.0

- **Versioning** aligned across root `VERSION`, CMake `project()`, and `pyproject.toml`.
- **Documentation** maintained as MkDocs under `docs/content/` (Sphinx-era pages removed).
- **Cross-run alignment** APIs documented in [Cross-run alignment](cross_run_alignment.md) and [Transformations](transformations.md) (BA relative pose edges, Sim(3) pose graph, scale-invariant odometry).
- **Examples:** lightweight scripts in `pyexamples/`; showcase `examples/vismatch_sfm/`; Nerfstudio export via `pyexamples/io/nerfstudio_export_reconstruction.py`.
- **Wheels:** manylinux builds for Python 3.8–3.13 via Docker (`urbste/pytheia_base`).
- **1.0.9:** Sturm 5-pt + monodepth 3-pt solvers; dense LM RANSAC LO for relative / monodepth / calibrated absolute pose — see [1.0.9 notes](#release-1-0-9).
- **1.1.0:** `BulkEstimateTwoViewInfo` depth priors + `scales` — see [1.1.0 notes](#release-1-1-0).
- **1.2.0:** Calibrated stereo / multi-camera rigs (`CameraRig`, incremental + global reconstructors) — see [1.2.0 notes](#release-1-2-0).
- **1.2.1:** Metric 5+1 capture edges, `WriteRigPlyFile`, example / logging fixes — see [1.2.1 notes](#release-1-2-1).

### Known limitations

- C++ unit tests exist but are mostly unwired in CMake; CI builds wheels without running pytest or CTest. A growing subset of pose / estimator / `lmlsq` tests can be enabled with `BUILD_TESTING=ON`.
- Feature detection / descriptor matching in C++ is deprecated in favor of Python-side pipelines; see 0.6.0 notes below.

---

## 0.6.0

Major cleanup: smaller surface area, Python-first imaging and features, fewer vendored or optional dependencies in the default build path.

### Removed or deprecated in this line

- **Raster / EXIF in C++:** The `theia/image` stack and **OpenImageIO** integration are gone. Images and EXIF are expected in Python (OpenCV, Pillow, etc.). C++ keeps geometry, reconstructions, cameras, BA, and solvers.
- **Feature and descriptor I/O:** Reading/writing bundled keypoint–descriptor files and **SIFT** key formats has been removed from the library and from Python bindings. Feature detection and matching stay outside the core package; you pass correspondences and use `Feature`, `FeatureCorrespondence`, and estimators as needed.
- **Python API trim:** Descriptor-centric matching helpers (e.g. `KeypointsAndDescriptors`, brute-force / cascade hash matchers, Fisher-vector globals, two-view verification types that depended on that stack) are no longer exposed on `pytheia.matching` / `pytheia.sfm`. **`FeaturesAndMatchesDatabase`**, **`InMemoryFeaturesAndMatchesDatabase`**, **`ReconstructionBuilder`**, and **`ReconstructionBuilderOptions`** are also removed from Python (C++ Theia still uses the match database inside its own reconstruction-builder path).
- **Exports and extras:** Legacy **PMVS** export and other dead or redundant tooling paths have been removed or stripped from docs and CMake where applicable.
- **Documentation:** Sphinx-era pages were replaced with **MkDocs**; narrative docs focus on what pyTheia actually exposes and how to wire Python-side features into SfM.

### Cross-run alignment additions (0.6.x)

New capabilities for aligning two independent reconstructions (segment + run). Narrative docs: [Cross-run alignment](cross_run_alignment.md).

- **`BundleAdjustReconstructionWithRelativePoseEdges`** — full BA plus SE(3) pose-to-pose edges that snapshot run odometry at setup time.
- **`RelativePoseConstraint.scale_invariant_translation`** — optional **scale-invariant** odometry (translation direction + optional log-magnitude) via `ScaledRelativePoseError`.
- **`BundleAdjustReconstructionWithConstantTracks`** — control-point BA: fixed map tracks, optimized run cameras.
- **Sim(3) view helpers** — `GetSim3LieFromView`, `RelativeSim3BetweenViews`, `SetViewCameraFromSim3Lie`.
- **Cross-reconstruction Sim(3) pose graph** — `AlignReconstructionsWithPoseGraph`, `CrossReconstructionSim3PoseGraphOptimizer`, sequential / anchor / scale-smoothness edges (`CrossViewAnchorEdge`, `SequentialSim3Edge`, …). Documented under [Transformations → pose graph](transformations.md#transformations-pose-graph).

### Still here

- Core **SfM** pipelines, **bundle adjustment**, **cameras**, **pose / triangulation** solvers, **view graph**, **I/O** for reconstructions (binary/JSON, Bundler, NVM, COLMAP text, PLY, Nerfstudio, SDFStudio, etc.), and **pybind11** Python API for the remaining types and functions.

If you need the old upstream release notes for academic comparison, see the [TheiaSfM repository](https://github.com/sweeneychris/TheiaSfM) tags and history.
