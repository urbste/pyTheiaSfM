# RANSAC and robust estimation {#documentation-ransac}

[Random sample consensus](https://en.wikipedia.org/wiki/RANSAC) is the usual outer loop around minimal **pose** and **two-view** solvers in Theia. pyTheia does **not** expose the full C++ `Estimator` / `SampleConsensusEstimator` template API; you typically call **`pytheia.sfm`** helpers that take **`pytheia.solvers.RansacParameters`** and **`pytheia.sfm.RansacType`**, and return **`(success, model, pytheia.solvers.RansacSummary)`**. See [Geometric estimators](estimators.md).

## Variants used by SfM estimators (`RansacType`)

The factory in [`create_and_initialize_ransac_variant.h`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/sfm/create_and_initialize_ransac_variant.h) selects the sample-consensus implementation:

| `pytheia.sfm.RansacType` | C++ class | Role |
|--------------------------|-----------|------|
| **`RANSAC`** | [`Ransac`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/solvers/ransac.h) | Uniform random minimal samples ([Fischler](bibliography.md#Fischler)). Default for most call sites. |
| **`PROSAC`** | [`Prosac`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/solvers/prosac.h) | Progressive sampling ([Chum](bibliography.md#Chum)). **Input correspondences must be sorted best-first** (e.g. by match score). |
| **`LMED`** | [`LMed`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/solvers/lmed.h) | Least median of squares ([Rousseeuw](bibliography.md#Rousseeuw)); automatic inlier thresholding, at most ~50% outliers. |
| **`EXHAUSTIVE`** | [`ExhaustiveRansac`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/solvers/exhaustive_ransac.h) | Enumerates minimal samples (only feasible for very small pools; uses [`ExhaustiveSampler`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/solvers/exhaustive_sampler.h) with **sample size 2**). |

Older forks of Theia documented **ARRSAC** (preemptive / real-time RANSAC) and **EVSAC** (match-score modeling). **Those are not hooked into this factory** and are **not** selectable via `RansacType`. **EVSAC** and its vendored stats/optimization dependencies have been removed from this tree; **geometric estimators bundled in pyTheia use only the four types above**.

## `RansacParameters` (`pytheia.solvers`)

Aligned with [`RansacParameters`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/solvers/sample_consensus_estimator.h) in C++:

| Field | Notes |
|-------|--------|
| **`rng`** | Optional `pytheia.solvers.RandomNumberGenerator`. **Set this to a seeded generator for reproducible/deterministic RANSAC runs** (e.g. in tests); if left unset, a time-seeded generator is created internally and results will vary run to run unless a process-wide default seed is set (see [Reproducible runs](#reproducible-runs)). |
| **`error_thresh`** | Inlier threshold for the estimator’s residuals. For the pose estimators this is the **squared** error in **normalized image coordinates** (points after `inv(K)`), so a pixel threshold `t_px` at focal length `f` is `error_thresh = (t_px / f) ** 2` (e.g. 2 px at f = 3400 → `3.5e-7`). Passing `t_px / f` without squaring is ~1000× too permissive. **You should set this** for meaningful results. |
| **`failure_probability`** | Target failure probability (default `0.01`). |
| **`min_inlier_ratio`** | Lower bound on inlier fraction used to cap iteration count (default `0`). |
| **`min_iterations`** / **`max_iterations`** | Iteration bounds. |
| **`use_mle`** | Prefer MLE-style scoring ([Torr](bibliography.md#Torr)) instead of raw inlier count. |
| **`use_magsac`** | Score with the MAGSAC++ loss (Barath et al., CVPR 2020), which marginalizes over the unknown noise scale; `error_thresh` is then only the largest residual of an inlier. Overrides `use_mle`; the 5-point relative pose also refines its models with this loss. Default `False`; `EstimateTwoViewInfoOptions.use_magsac` is `True`. |
| **`use_lo`** / **`lo_start_iterations`** / **`lo_max_refinements`** | LO-RANSAC-style local refinement when the estimator implements `RefineModel`; it starts at iteration `lo_start_iterations` (default `10`) and runs at most `lo_max_refinements` (default `5`) refine-and-reselect rounds per call (see [Local optimization](#ransac-local-optimization) below). |
| **`use_Tdd_test`** | Default `false`. Enables the randomized $T_{1,1}$ pre-test ([ChumRandomizedRansac](bibliography.md#ChumRandomizedRansac)): each candidate model is checked on one extra random correspondence outside the minimal sample before full scoring, rejecting bad hypotheses early (~30–35% faster on high-outlier 5-point RANSAC; `ComputeMaxIterations` adjusts the sample size accordingly). |
| **`use_sturm_5pt`** | Default `true`. Use the Sturm-sequence-based 5-point minimal solver ([`FivePointRelativePoseSturm`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/sfm/pose/five_point_relative_pose_sturm.h), ported from [PoseLib](bibliography.md#LarssonPoseLib), [Nistér](bibliography.md#Nister)) instead of theia's own Stewénius-style eigendecomposition solver ([Stewenius5pt](bibliography.md#Stewenius5pt)) inside the two relative-pose/essential-matrix RANSAC estimators. Faster since it never forms a 10x10 eigendecomposition; only applies to exactly-5-point minimal samples (non-minimal calls, e.g. `n > 5`, always use the original solver). See [Pose — relative pose](pose.md) and [Performance](performance.md). |

`RansacSummary` exposes **`inliers`**, **`num_iterations`**, **`confidence`**, **`num_lo_iterations`**, etc., after a run.

`success` is `False` if there are fewer data than the minimal sample, no model was accepted, or the final model has fewer inliers than the sample size; do not use the returned model then. If `max_iterations` is smaller than `min_iterations`, `max_iterations` applies.

### Reproducible runs

Estimators and RANSAC samplers that are not handed an `rng` construct a default `RandomNumberGenerator`, which seeds from the clock. To make all of them deterministic without passing an `rng` everywhere, set a process-wide default seed (pyTheia 1.3.1+):

``` python
import pytheia as pt
pt.solvers.SetDefaultRandomSeed(42)   # fixed seed for every default-constructed RNG
assert pt.solvers.HasDefaultRandomSeed()
# ... run estimation ...
pt.solvers.ClearDefaultRandomSeed()   # back to clock seeding
```

The same can be set at process start with the environment variable `THEIA_RANDOM_SEED=42` (unsigned decimal; an invalid value is ignored). The seed is re-applied on every default construction, so each estimation restarts from the same state and draws the same sample sequence. An explicitly passed `rng` is unaffected.

## Local optimization (`use_lo`) {#ransac-local-optimization}

When **`use_lo=true`**, every new best model found from iteration `lo_start_iterations` on (default `10`), and the final model, are locally optimized:

1. `RefineModel` refines the model on its inliers.
2. The refined model is scored on all data and its inliers are re-selected. It replaces the model only if it lowers the truncated (MSAC) cost \(\sum_i \min(r_i, \texttt{error\_thresh})\), or the MAGSAC++ cost with `use_magsac`. The inlier count alone is too coarse: it would reject refined models that are more accurate but lose a single inlier at the threshold.
3. While the MSAC cost decreases, steps 1 and 2 are repeated, up to `lo_max_refinements` rounds (default `5`).

The inlier ratio of the refined model determines the number of remaining RANSAC iterations, and `RansacSummary.inliers` are the inliers of the returned model. The re-selection follows COLMAP's LORANSAC and the acceptance PoseLib's RANSAC. Both refine every new best model from the first iteration on; the short start delay skips the many short-lived best models of the first iterations. Do not set `lo_start_iterations` much higher: on clean data RANSAC often terminates after a few dozen iterations, and a later start then leaves only the final refinement. `RansacSummary.num_lo_iterations` counts the `RefineModel` calls.

Several hot-path estimators implement this with a **dense Levenberg–Marquardt** stack under [`theia/math/lmlsq/`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/math/lmlsq/) (truncated robust loss + normal equations on a tiny parameter block) rather than building a general solver problem per LO call:

| Estimator | Refiner (C++) | Residual / DoF |
|-----------|---------------|----------------|
| `EstimateRelativePose` | [`refine_relative_pose.h`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/sfm/pose/refine_relative_pose.h) | Sampson on \(E\); **5** (rotation + translation tangent) |
| `EstimateMonoDepthRelativePose` (+ shared/varying focal) | [`refine_monodepth_relative_pose.h`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/sfm/pose/refine_monodepth_relative_pose.h) | Sampson; calibrated: optionally plus the depth reprojection error (`depth_reprojection_weight`, default `0`), uncalibrated: Sampson on \(F\) and depth reprojection; **5–9** |
| `EstimateCalibratedAbsolutePose` | [`refine_absolute_pose.h`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/sfm/pose/refine_absolute_pose.h) | Reprojection; **6** |

Jacobians / steps follow [PoseLib](bibliography.md#LarssonPoseLib)’s robust optimizers (adapted into Theia types; Theia’s RANSAC loop is unchanged). Truncation width is `error_thresh` in the same units as the estimator’s residuals (typically **squared** Sampson or reprojection error). The fundamental matrix, homography and uncalibrated relative pose estimators refine with `theia::opt` through the two-view optimization functions. Full-scene bundle adjustment uses the bundle adjustment solvers — see [Bundle adjustment](bundle_adjustment.md).

## Monocular-depth-assisted two-view estimation

`pytheia.sfm.EstimateTwoViewInfoOptions.use_monodepth` (default `false`) switches `EstimateTwoViewInfo` to a **3-point** minimal solver family ([`MonoDepthRelativePose3pt`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/sfm/pose/relative_pose_monodepth_3pt.h) and its shared-/varying-focal variants, ported from [PoseLib](bibliography.md#LarssonPoseLib)'s RePoseD, [DingRePoseD2025](bibliography.md#DingRePoseD2025)) whenever each correspondence's `Feature.depth_prior` (e.g. from a monocular depth network) is set on both sides. Dropping the minimal sample size from 5 (or 8, uncalibrated) to 3 sharply reduces the number of RANSAC iterations needed for a given inlier ratio and confidence — see the benchmark in `dev/benchmark_two_view_estimation.py`. `EstimateTwoViewInfoOptions.monodepth_shared_focal` (default `true`) selects between the shared- and varying-focal uncalibrated variants. If fewer than 95% of correspondences carry a valid depth prior, `EstimateTwoViewInfo` logs a warning once and falls back to the standard (depth-free) estimator. The recovered relative scale between the two (possibly differently-scaled) depth maps is written to `TwoViewInfo.scale_estimate`. `EstimateTwoViewInfoOptions.monodepth_reprojection_weight` (default `0`) is passed to the calibrated estimator as `depth_reprojection_weight` (see [Pose — monocular-depth-assisted relative pose](pose.md#section-monodepth_relative_pose)).

### Bulk path (`BulkEstimateTwoViewInfo`)

`pytheia.sfm.BulkEstimateTwoViewInfo` runs the same `EstimateTwoViewInfo` logic over many pairs (GIL released, multithreaded). From **1.1.0** it accepts optional flat `depth_i` / `depth_j` arrays (length \(N\), same order as `points_i` / `points_j`) so monodepth works without a scalar fallback. The return dict includes `scales` (per-pair `scale_estimate`; \(-1\) when unused). Omit depths (or pass `None`) for the classic 5-pt path.

## SPRT and other internals

The **sequential probability ratio test** (SPRT, [Matas](bibliography.md#Matas)) is available as functions in the math layer, see [Math — SPRT](math.md#section-sprt). The RANSAC estimators do not use it; their pre-test is `use_Tdd_test`. All variants and scoring methods are listed in [Methods in 2.0](methods.md#methods-ransac).

## C++: custom estimators

If you extend Theia in C++, the pattern is still: subclass [`Estimator`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/solvers/estimator.h), then instantiate **`Ransac<YourEstimator>`**, **`Prosac<>`**, **`LMed<>`**, or **`ExhaustiveRansac<>`** and call **`Estimate`**. New variants plug in by subclassing [`SampleConsensusEstimator`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/solvers/sample_consensus_estimator.h) with a custom [`Sampler`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/solvers/sampler.h) / quality metric—then wire them into your own code paths (the core SfM factory only knows the four `RansacType` values listed here).
