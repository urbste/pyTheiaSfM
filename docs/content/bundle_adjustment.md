# Bundle adjustment {#documentation-bundle-adjustment}

**Bundle adjustment (BA)** jointly refines **camera poses (and optionally intrinsics)** and **3D points** by minimizing **reprojection error** (and optional priors), with solvers that are part of pyTheia (see [Solver backends](#ba-backend) and [The native optimizer](optimizer.md)). In Theia this is centered on **`BundleAdjustmentOptions`**, **`BundleAdjustmentSummary`**, and high-level functions that take a **`Reconstruction`**.

C++: [`src/theia/sfm/bundle_adjustment/bundle_adjustment.h`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/sfm/bundle_adjustment/bundle_adjustment.h), incremental builder [`bundle_adjuster.h`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/sfm/bundle_adjustment/bundle_adjuster.h).

Python: **`pytheia.sfm`** — options, summaries, solver enums, and `BundleAdjust*` wrappers; see [Python API overview](python_wrapper.md).

## What is optimized {#bundle-adjustment-what}

- **Extrinsics**: camera orientation and position (per **`View`**) unless marked constant in options.
- **Structure**: **`Track`** 3D positions (homogeneous or inverse-depth depending on options).
- **Intrinsics**: only parameters selected by **`OptimizeIntrinsicsType`** bitmask (`FOCAL_LENGTH`, `PRINCIPAL_POINTS`, distortion flags, `NONE`, `ALL`, etc.). Defaults are conservative (often **no** intrinsics optimization).

Optional **priors** in **`BundleAdjustmentOptions`**: position, orientation, gravity, depth—enable only when you have reliable metadata.

## High-level entry points {#bundle-adjustment-entry-points}

| Python (`pt.sfm`) | Effect |
|-------------------|--------|
| `BundleAdjustReconstruction` | Full BA: all **estimated** views and tracks in the reconstruction. |
| `BundleAdjustPartialReconstruction` | Only the given **view** and **track** ID sets (plus their incident residuals). |
| `BundleAdjustPartialViewsConstant` | Some views **variable**, others **held fixed** (see C++ signature). |
| `BundleAdjustReconstructionWithConstantTracks` | Full BA on all estimated views and tracks, but **holds the given track IDs fixed** (control points). Useful when importing 3D points from another reconstruction to pin cameras into that frame through reprojection while the points themselves do not move. |
| `BundleAdjustReconstructionWithRelativePoseEdges` | Full BA (cameras + points + reprojection + view priors) **plus** optional **SE3 relative pose-to-pose edges** between view pairs. See [Relative pose edges](#ba-relative-pose-edges). |
| `BundleAdjustView` / `BundleAdjustViews` | Local BA around one or more views. |
| `BundleAdjustTrack` / `BundleAdjustTracks` | Refine selected tracks; the cameras are held constant. |
| `BundleAdjustTwoViewsAngular` | Specialized **two-view** angular / relative adjustment. |

Variants suffixed with **`WithCov`** return **empirical covariance** blocks for tracks or views (C++ overloads wrapped in Python). A track covariance is the 3x3 covariance of the Euclidean point `X / w`, a view covariance the 6x6 covariance of position and angle axis (zero for constant parts). Both are scaled by the variance factor `2 * final_cost / redundancy`, where the redundancy is the number of residuals minus the number of free parameters.

## `BundleAdjustmentOptions` {#bundle-adjustment-options}

Defaults below are from [`bundle_adjustment.h`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/sfm/bundle_adjustment/bundle_adjustment.h) (C++). In **pyTheia**, all listed fields are exposed on `pt.sfm.BundleAdjustmentOptions` except where noted. Solver enumerators are exported under `pt.sfm` (e.g. `pt.sfm.LinearSolverType.SPARSE_SCHUR`).

### Solver backends (`backend`) {#ba-backend}

| `BundleAdjustmentBackend` | Meaning |
|---------------------------|---------|
| `AUTO` | **Default.** Uses a specialised native solver when the problem is eligible, else `GENERAL`. |
| `FAST_NATIVE` | Same behaviour as `AUTO`. The specialised CPU solvers cover fixed intrinsics, variable intrinsics and camera rigs. |
| `GENERAL` | The general `theia::opt` solver with full feature support. `CERES` is an alias of this value, kept for backward compatibility. |

Which solver runs for which problem, and what makes a specialised solver decline it (inverse depth, orthographic cameras, points at infinity, rig intrinsics), is listed in [The native optimizer](optimizer.md#optimizer-dispatch). The width of the camera graph (`fast_ba_max_avg_bandwidth`, default `64`) selects the linear solver inside the specialised solver; it does not cause a fallback. The `BundleAdjuster` class and the per-view, per-track and covariance functions always use `GENERAL`. All solvers run on the CPU.

### Linear solver (`linear_solver_type`) {#ba-linear-solver-type}

Exposed as **`LinearSolverType`** in Python. The table describes the `GENERAL` solver, which uses Eigen.

| Value | Role (short) |
|-------|----------------|
| `DENSE_QR` | Dense normal equations (solved like `DENSE_NORMAL_CHOLESKY`, with a QR-type fallback). Small problems only. |
| `DENSE_NORMAL_CHOLESKY` | Dense normal equations + Cholesky. Small / dense structure. |
| `DENSE_SCHUR` | **Schur complement** elimination with a dense camera system. Medium problems. |
| `SPARSE_NORMAL_CHOLESKY` | Sparse Cholesky on the normal equations (dense for very small problems). |
| `SPARSE_SCHUR` | Sparse Schur complement (**default**). Uses the dense camera system when it has at most 1000 unknowns. |
| `ITERATIVE_SCHUR` | Iterative Schur with preconditioned conjugate gradients, for **very large** camera counts. |
| `CGNR` | Conjugate gradients on the normal equations. |

The specialised solvers only look at whether this is `ITERATIVE_SCHUR`, which selects conjugate gradients; otherwise they choose the factorization themselves.

### Preconditioner and visibility clustering {#ba-preconditioner-type}

<a id="ba-visibility-clustering-type"></a>

**`preconditioner_type`** (**`PreconditionerType`**, default `SCHUR_JACOBI`) and **`visibility_clustering_type`** (**`VisibilityClusteringType`**, default `CANONICAL_VIEWS`) are accepted for compatibility. `GENERAL` ignores both and uses a Jacobi-type preconditioner for `ITERATIVE_SCHUR`. The only effect is in the extrinsics-only iterative solve of `FAST_NATIVE`, where `CLUSTER_JACOBI` selects an incomplete-Cholesky preconditioner.

### Dense and sparse linear algebra libraries {#ba-linear-algebra-backends}

**`dense_linear_algebra_library_type`** (default `EIGEN`) and **`sparse_linear_algebra_library_type`** (default `EIGEN_SPARSE`) are accepted for compatibility and **have no effect**: the solvers do not read them. Python exposes `EIGEN`, `LAPACK`, `SUITE_SPARSE`, `EIGEN_SPARSE` and `ACCELERATE_SPARSE`.

#### CUDA / GPU usage {#ba-cuda}

Bundle adjustment has **no GPU backend**. The C++ enum values `CUDA` and `CUDA_SPARSE` still exist (the native apps also accept them), but like the other library settings they are ignored and the solve runs on the CPU. They are not exposed in Python.

The CMake option `THEIA_WITH_CUDA_SOLVERS` is unrelated to bundle adjustment: it only builds GPU solvers for the [initialization-free estimator](init_free.md#cuda-backend).

### Robust loss (`loss_function_type`, widths) {#ba-robust-loss}

**`loss_function_type`** — exposed as **`LossFunctionType`** (`TRIVIAL`, `HUBER`, `SOFTLONE`, `CAUCHY`, `ARCTAN`, `TUKEY`). Implemented in [`create_loss_function.cc`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/sfm/bundle_adjustment/create_loss_function.cc).

| Value | Effect |
|-------|--------|
| `TRIVIAL` | Pure \(L_2\) on reprojection residuals (sensitive to outlier observations; was the default before 1.3.2). |
| `HUBER` | Huber; transitions at **`robust_loss_width`** (**default** since 1.3.2, width `1.0` px). |
| `SOFTLONE` | `SoftLOneLoss` with scale **`robust_loss_width`**. |
| `CAUCHY` | Cauchy robust loss. |
| `ARCTAN` | Arctan robust loss. |
| `TUKEY` | Tukey; errors beyond the width are effectively capped. |

**Widths**

- **`robust_loss_width`** — default `1.0`, the same as **`bundle_adjustment_robust_loss_width`** in `ReconstructionEstimatorOptions`.
- **`robust_loss_width_depth_prior`** — default `0.01`; scale for robust treatment of **depth priors** when enabled.

C++ also defines **`LossFunctionType::TRUNCATED`** (`TruncatedLoss`); it is **not** currently exposed in Python.

### Intrinsics bitmask (`intrinsics_to_optimize`) {#ba-intrinsics}

**`OptimizeIntrinsicsType`** is a **bitmask** (combine with `|` in C++; in Python use `|` on enum values).

| Flag | Bit |
|------|-----|
| `NONE` | Optimize no intrinsics (**default** on raw `BundleAdjustmentOptions`). |
| `FOCAL_LENGTH` | |
| `ASPECT_RATIO` | |
| `SKEW` | |
| `PRINCIPAL_POINTS` | |
| `RADIAL_DISTORTION` | |
| `TANGENTIAL_DISTORTION` | |
| `DISTORTION` | Alias: radial \| tangential. |
| `FOCAL_LENGTH_DISTORTION` | Focal + both distortions. |
| `FOCAL_LENGTH_RADIAL_DISTORTION` | Focal + radial. |
| `ALL` | All of the above. |

**Pipeline default** (`ReconstructionEstimatorOptions`): `FOCAL_LENGTH | RADIAL_DISTORTION` — stricter than the bare `BundleAdjustmentOptions` default.

### 3D point parametrization {#ba-point-parametrization}

| Field | Default | Meaning |
|-------|---------|---------|
| `use_homogeneous_point_parametrization` | `true` | Homogeneous point with **local tangent** (manifold) updates; 4D state with 3 DOF increments. |
| `use_inverse_depth_parametrization` | `false` | If **`true`**, inverse-depth parametrization is used and **`use_homogeneous_point_parametrization` is ignored** (per header). |

#### Inverse-depth parametrization {#ba-inverse-depth}

With `use_inverse_depth_parametrization = True` every track is anchored in a **reference view** (`Track.ReferenceViewId()`, by default the first view that observed it). The point is stored as a unit **reference bearing vector** (`Track.ReferenceBearingVector()`, the viewing ray of the reference observation) and one scalar **inverse depth** \(\rho = 1 / \lVert R_{ref}(X - c_{ref}) \rVert\), the inverse distance between the reference camera center and the point (`Track.InverseDepth()`; `0` is a point at infinity). The residual of another view is the usual reprojection error of \(X = c_{ref} + R_{ref}^T\, b / \rho\); it is evaluated without any division as the projection of \(R_{o} R_{ref}^T\, b + \rho\, R_{o}(c_{ref} - c_{o})\), so it matches the XYZ residual at the same point for every central camera model. \(\rho\) has a lower bound of 0.

- **Initialization is automatic.** Before a track is added to the problem the reference view, the bearing and \(\rho\) are re-derived from the current 3D point (`Reconstruction.InitializeTrackInverseDepth(track_id)`), so you no longer have to call `Reconstruction.InitializeInverseDepth()` first and poses that changed since then cannot leave stale anchors. A track that cannot be represented (no estimated reference view, point behind the reference ray, orthographic camera, no observation besides the reference view) is skipped and its 3D point is left untouched.
- **After the solve** the 3D point of every optimized track is rewritten from \(\rho\). When you optimize with the XYZ parametrization, the bearing and \(\rho\) are refreshed from the points, so both representations stay in sync.
- **Partial entry points.** `BundleAdjustPartialReconstruction` and `BundleAdjustPartialViewsConstant` keep all views that are not listed constant, as with XYZ points. `BundleAdjustReconstructionWithConstantTracks` always uses XYZ points (a point anchored to a moving reference camera cannot act as a fixed control point).
- **Limitations.** The ray through the reference observation is computed once with the current intrinsics. If you optimize intrinsics together with inverse depths, the bearing vectors do not follow the intrinsics during that solve; use `intrinsics_to_optimize = NONE` or an XYZ solve for intrinsics. The reference observation itself has no information on the inverse depth, and the point is forced onto the reference ray, so with noisy observations the cost is higher than with XYZ points (3 degrees of freedom per point). Orthographic cameras and depth priors are not supported; covariance queries always use XYZ points.

When you run **incremental / global** reconstruction, the pipeline sets these from **`TrackParametrizationType`** (`XYZW`, `XYZW_MANIFOLD`, `INVERSE_DEPTH`) via `SetBundleAdjustmentOptions` — see [SfM](sfm.md).

### Analytic Jacobians (`analytic_jacobians`) {#ba-analytic-jacobians}

| Field | Default | Meaning |
|-------|---------|---------|
| `analytic_jacobians` | `true` | Use hand-derived Jacobians for the reprojection residuals instead of automatic differentiation. |

Covered camera models: `PINHOLE`, `PINHOLE_RADIAL_TANGENTIAL`, `FISHEYE`, `DOUBLE_SPHERE`, `EXTENDED_UNIFIED`, `FOV`, `DIVISION_UNDISTORTION`, `FULL_OPENCV`, `RADIAL_FISHEYE`, `THIN_PRISM_FISHEYE` and `RAD_TAN_THIN_PRISM_FISHEYE`. This applies to the homogeneous XYZ residual (extrinsics, intrinsics and the 4-vector point; the solver applies the `SphereManifold`) and to the inverse-depth residuals (reference-view and other-view residual, including the pose-only variant), and to the reprojection residuals of `BundleAdjustTwoViews`. The residuals, the whitening by the feature covariance and the handling of invalid points (point at the camera center, behind a double-sphere / unified camera, `FOV` / fisheye branches) are the same as in the autodiff versions; Jacobians agree with autodiff to about 1e-8 relative (checked over many random evaluations for every model). `ORTHOGRAPHIC` cameras, `Sim3` residuals and all prior / relative-pose / depth-prior residuals still use autodiff.

Set `analytic_jacobians = False` to fall back to autodiff everywhere, e.g. to compare results or when you add a camera model without an analytic implementation (models without one use autodiff automatically).

```python
opts = pt.sfm.BundleAdjustmentOptions()
opts.analytic_jacobians = False   # default True
```

### Camera constants, trajectory mode, orthographic {#ba-camera-flags}

| Field | Default | Meaning |
|-------|---------|---------|
| `constant_camera_orientation` | `false` | Fix all camera rotations. |
| `constant_camera_position` | `false` | Fix all camera positions. |
| `optimize_for_forward_facing_trajectory` | `false` | Merge intrinsics + extrinsics into one parameter block for forward-facing trajectories. |
| `orthographic_camera` | `false` | Use orthographic camera residuals where applicable. |

### Priors {#ba-priors}

| Field | Default | Meaning |
|-------|---------|---------|
| `use_position_priors` | `false` | Add position prior residuals (metadata must be present on views). |
| `use_orientation_priors` | `false` | Orientation priors. |
| `use_depth_priors` | `false` | Depth priors (uses **`robust_loss_width_depth_prior`** when robust). |
| `use_gravity_priors` | `false` | Gravity-aligned orientation priors. |
| `gravity_prior_error_type` | `DIRECTION_CROSS` | `VECTOR_DIFF` (legacy 3-vector) or `DIRECTION_CROSS` (cross product, 2-DOF). |
| `use_point_priors` | `false` | Add 3D point (track position) prior residuals. See [3D point priors](#ba-point-priors). |
| `robust_loss_width_point_prior` | `0.0` | Width of the robust loss on point prior residuals; `0` means no robust loss. |

#### Feature uncertainty (covariance and accuracy)

Every `Feature` carries a 2x2 covariance in px^2. The reprojection residual is whitened with it, so the optimizer minimizes the Mahalanobis distance of the observation (correlated noise is handled by the off-diagonal term). The default is the identity, which gives plain pixel residuals. A feature that is located less accurately gets a larger covariance and pulls less on the solution.

```python
import numpy as np
import pytheia as pt

# keyword arguments work on all constructors and methods
f = pt.sfm.Feature(point=np.array([410.5, 233.2]), covariance=np.diag([1.0, 4.0]))

g = pt.sfm.Feature(np.array([100.0, 50.0]))
g.set_isotropic_sigma(2.5)        # covariance = 2.5^2 * I (sigma in px)
W = g.sqrt_information()          # W^T W = covariance^-1
```

A natural choice for SIFT is a sigma proportional to the keypoint scale. The covariance is used in the bundle adjustment residuals only; two-view RANSAC, triangulation and PnP ignore it.

#### Setting priors on `View` (Python)

Priors are stored per view and only take effect when the matching `use_*_priors` flag is enabled on `BundleAdjustmentOptions`:

```python
import numpy as np
import pytheia as pt

view = reconstruction.View(view_id)
# sqrt-information matrices (not covariance): larger diagonal = stronger pull.
info_pos = np.eye(3) * 60.0   # units 1/m
info_rot = np.eye(3) * 40.0   # units 1/rad
view.SetPositionPrior(target_camera_center, info_pos)
view.SetOrientationPrior(target_world_to_cam_angle_axis, info_rot)

opts = pt.sfm.BundleAdjustmentOptions()
opts.use_position_priors = True
opts.use_orientation_priors = True
summary = pt.sfm.BundleAdjustReconstruction(opts, reconstruction)
```

`GetPositionPrior`, `GetPositionPriorSqrtInformation`, `GetOrientationPrior`, `GetOrientationPriorSqrtInformation`, and `HasPositionPrior` / `HasOrientationPrior` are also exposed. Position priors compare against `Camera::GetPosition()`; orientation priors compare against the world→camera angle-axis in `Camera::GetOrientation()`.

#### 3D point priors (ground control points, known points) {#ba-point-priors}

A `Track` can carry a prior on its 3D position, for example a surveyed ground control point or a LiDAR point. With `use_point_priors = True`, every optimized track that has a prior adds the residual `S (X - prior)`, where `X` is the Euclidean point (`xyz / w` of the homogeneous parameter) and `S` is the sqrt information. Tracks held constant (for example in `BundleAdjustReconstructionWithConstantTracks`) get no prior residual.

```python
import numpy as np
import pytheia as pt

track = reconstruction.MutableTrack(track_id)

# Units: the prior position is in the reconstruction's units (usually meters).
# Covariance in m^2; the sqrt information is computed as S with S^T S = Sigma^-1.
ok = track.SetPositionPriorCovariance(
    np.array([12.40, -3.10, 55.02]),          # prior position X_gcp
    np.diag([0.01**2, 0.01**2, 0.03**2]),     # 1 cm in x/y, 3 cm in z (1-sigma)
)
assert ok  # False if the covariance is not symmetric positive definite

# Or set the sqrt information directly (larger = stronger pull, units 1/m):
# track.SetPositionPrior(X_gcp, np.diag([100.0, 100.0, 33.3]))

print(track.HasPositionPrior(), track.PositionPrior(), track.PositionPriorSqrtInformation())

opts = pt.sfm.BundleAdjustmentOptions()
opts.use_point_priors = True
opts.robust_loss_width_point_prior = 0.0   # 0 (default): plain quadratic residual
summary = pt.sfm.BundleAdjustReconstruction(opts, reconstruction)

track.RemovePositionPrior()                 # back to no prior
```

Notes:

- The residual is whitened by the sqrt information `S` (a 3x3 upper-triangular factor from the Cholesky decomposition of the information matrix when built from a covariance). Use `SetPositionPriorCovariance` if you have covariances; `SetPositionPrior` takes the sqrt information directly, like the view priors do.
- Tracks with a prior are only constrained when they are optimized (`BundleAdjustReconstruction`, `BundleAdjustTracks`, and the other entry points that add the track). A track that is held constant gets no prior residual.
- Point priors are only supported with the homogeneous point parametrization (`use_homogeneous_point_parametrization = True`, the default). With `use_inverse_depth_parametrization = True` they are **not supported**: the priors are ignored and a warning is logged once.
- The point prior is part of the optimization problem, so the covariance returned by `GetCovarianceForTrack` / `GetCovarianceForTracks` includes it.
- The priors are stored in the track and written with `WriteReconstruction` (archive version 2); reconstructions written by older versions load without priors.

### Iterations, stopping, trust region, refinement {#ba-iterations-stopping}

| Field | Default | Meaning |
|-------|---------|---------|
| `verbose` | `false` | Log solver reports. |
| `num_threads` | `hardware_concurrency()` | Solver thread count (overridden when BA is invoked from **`ReconstructionEstimatorOptions.num_threads`**). |
| `max_num_iterations` | `100` | Max optimizer iterations (pipeline default is often **50** via reconstruction options). |
| `max_solver_time_in_seconds` | `3600` | Wall-clock cap for the solver. |
| `use_inner_iterations` | `true` | Accepted for compatibility; has no effect. |
| `function_tolerance` | `1e-6` | Stop when relative cost change is small. |
| `gradient_tolerance` | `1e-10` | Gradient norm tolerance. |
| `parameter_tolerance` | `1e-8` | Step tolerance. |
| `max_trust_region_radius` | `1e12` | Trust-region radius cap. |
| `use_mixed_precision_solves` | `false` | Single precision linear solves in the specialised solvers; no effect in `GENERAL`. |
| `max_num_refinement_iterations` | `2` | Accepted for compatibility; has no effect. |

`gradient_tolerance`, `parameter_tolerance` and `max_trust_region_radius` apply to `GENERAL`. The specialised solvers do not use the last two, and only the BAL solver uses `gradient_tolerance`. The exact termination tests are in [The native optimizer](optimizer.md#optimizer-lm).

### Full field list (quick reference) {#ba-options-quick-ref}

| Field | Default (C++ `BundleAdjustmentOptions`) |
|-------|----------------------------------------|
| `loss_function_type` | `HUBER` |
| `robust_loss_width` | `1.0` |
| `robust_loss_width_depth_prior` | `0.01` |
| `backend` | `AUTO` |
| `fast_ba_max_avg_bandwidth` | `64` |
| `linear_solver_type` | `SPARSE_SCHUR` |
| `preconditioner_type` | `SCHUR_JACOBI` |
| `visibility_clustering_type` | `CANONICAL_VIEWS` |
| `dense_linear_algebra_library_type` | `EIGEN` |
| `sparse_linear_algebra_library_type` | `EIGEN_SPARSE` |
| `optimize_for_forward_facing_trajectory` | `false` |
| `use_mixed_precision_solves` | `false` |
| `max_num_refinement_iterations` | `2` |
| `verbose` | `false` |
| `constant_camera_orientation` | `false` |
| `constant_camera_position` | `false` |
| `use_homogeneous_point_parametrization` | `true` |
| `use_inverse_depth_parametrization` | `false` |
| `analytic_jacobians` | `true` |
| `intrinsics_to_optimize` | `NONE` |
| `num_threads` | hardware concurrency |
| `max_num_iterations` | `100` |
| `max_solver_time_in_seconds` | `3600` |
| `use_inner_iterations` | `true` |
| `function_tolerance` | `1e-6` |
| `gradient_tolerance` | `1e-10` |
| `parameter_tolerance` | `1e-8` |
| `max_trust_region_radius` | `1e12` |
| `use_position_priors` | `false` |
| `use_orientation_priors` | `false` |
| `use_depth_priors` | `false` |
| `orthographic_camera` | `false` |
| `use_gravity_priors` | `false` |
| `gravity_prior_error_type` | `DIRECTION_CROSS` |
| `gravity_world_direction` | `(0, 0, -1)` |
| `use_point_priors` | `false` |
| `robust_loss_width_point_prior` | `0.0` |

## `TwoViewBundleAdjustmentOptions` {#two-view-ba-options}

Used by **`BundleAdjustTwoViews`** (C++); Python exposes **`pt.sfm.TwoViewBundleAdjustmentOptions`** with:

- **`ba_options`** — a nested **`BundleAdjustmentOptions`**.
- **`constant_camera1_intrinsics`** / **`constant_camera2_intrinsics`** — default **`true`** (hold intrinsics fixed per camera).

**`BundleAdjustTwoViewsAngular`** takes a plain **`BundleAdjustmentOptions`** (angular / epipolar formulation; see C++ header). RANSAC local optimization for calibrated / monodepth relative pose no longer calls this path; it uses dense LM instead ([RANSAC — local optimization](ransac.md#ransac-local-optimization)).

## Pipeline-level BA settings (`ReconstructionEstimatorOptions`) {#reconstruction-estimator-ba}

When you use **incremental / global / hybrid** reconstruction, bundle adjustment is configured from **`ReconstructionEstimatorOptions`**. These fields are copied into **`BundleAdjustmentOptions`** by **`SetBundleAdjustmentOptions`** (see [`reconstruction_estimator_utils.cc`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/sfm/reconstruction_estimator_utils.cc)):

| Field | Role |
|-------|------|
| `bundle_adjustment_loss_function_type` | Maps to `loss_function_type`. |
| `bundle_adjustment_robust_loss_width` | Maps to `robust_loss_width` (default **1.0** in both). |
| `intrinsics_to_optimize` | Same bitmask as BA. |
| `track_parametrization_type` | Sets `use_homogeneous_point_parametrization` / `use_inverse_depth_parametrization`. |
| `dense_linear_algebra_library_type` | Same as BA. |
| `sparse_linear_algebra_library_type` | Same as BA. |
| `linear_solver_type` | Same as BA. |
| `bundle_adjustment_backend` | Maps to `backend`. |
| `fast_ba_max_avg_bandwidth` | Same as BA. |
| `preconditioner_type` | Same as BA. |
| `visibility_clustering_type` | Same as BA. |
| `max_num_iterations` | BA iteration cap (default **50** in reconstruction options). |
| `use_inner_iterations` | Passed through (stored as `int` in the struct). |
| `optimize_for_forward_facing_trajectory` | Passed through. |
| `use_mixed_precision_solves` | Passed through. |
| `num_threads` | Sets BA **`num_threads`**. |

**Scheduling / quality trade-offs** (do not map 1:1 to a single `BundleAdjustmentOptions` field):

- **`full_bundle_adjustment_growth_percent`** — how much the model grows before a **full** BA (incremental/hybrid).
- **`partial_bundle_adjustment_num_views`** — number of views in a **partial** BA: the newest view and the views which share the most estimated tracks with it.
- **`intermediate_bundle_adjustment_function_tolerance`** (default **1e-3**) and **`intermediate_bundle_adjustment_max_num_iterations`** (default **50**) — termination of the adjustments which run while views are added (initial pair, partial, growth-triggered full BA; incremental/hybrid). The adjustments which finish the reconstruction use the `BundleAdjustmentOptions` default `function_tolerance = 1e-6`. Set the tolerance to `1e-6` to converge every adjustment fully.
- **`subsample_tracks_for_bundle_adjustment`** and related **track selection** thresholds — reduce the number of 3D points in BA.
- **`bundle_adjust_tracks`** — BA immediately after triangulating a track (triangulation path).
- **`num_retriangulation_iterations`** — global pipeline: retriangulation + **full** BA rounds.

**`min_cameras_for_iterative_solver`** is documented on `ReconstructionEstimatorOptions` (default **1000**) as a threshold for switching to iterative Schur, but **`SetBundleAdjustmentOptions` does not apply it automatically** — you still choose **`linear_solver_type`** explicitly if you want **`ITERATIVE_SCHUR`**.

## `BundleAdjuster` (incremental / custom subsets) {#bundle-adjuster-class}

**`BundleAdjuster(options, reconstruction)`** builds a `theia::opt` problem explicitly:

- **`AddView(view_id)`** — include this view’s parameters and reprojection residuals for observed tracks.
- **`AddTrack(track_id)`** — include this point (must be consistent with added views).
- **`Optimize()`** — run the solver.

Use this when the convenience `BundleAdjust*` functions do not match your scheduling (e.g. sliding-window BA).

- **`AddRelativePoseConstraint(view_id_i, view_id_j, sqrt_information)`** — add an SE3 **relative pose edge** between two views that were already added via `AddView()`. The measured relative pose (camera *i* → camera *j*) is **snapshotted from the current extrinsics** at setup time, so the edge preserves the present local odometry while absolute priors or reprojection terms move the trajectory. The 6×6 `sqrt_information` uses Sophus tangent order **[translation(3), rotation(3)]**.

## Relative pose edges {#ba-relative-pose-edges}

**`BundleAdjustReconstructionWithRelativePoseEdges`** runs the same full reconstruction BA as `BundleAdjustReconstruction` (all estimated views and tracks, plus any view position/orientation priors), and additionally adds **SE3 pose-to-pose constraints** between specified view pairs.

### `RelativePoseConstraint` (Python: `pt.sfm.RelativePoseConstraint`)

| Field | Meaning |
|-------|---------|
| `view_id_i` | First view in the edge (camera *i*). |
| `view_id_j` | Second view (camera *j*). |
| `translation_sqrt_weight` | Diagonal sqrt-information for the **translation** part of the SE3 log residual (1/m). Used when `scale_invariant_translation` is `False`. |
| `rotation_sqrt_weight` | Diagonal sqrt-information for the **rotation** part (1/rad). |
| `scale_invariant_translation` | If `True`, use [`ScaledRelativePoseError`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/sfm/bundle_adjustment/scaled_relative_pose_error.h) instead of the full SE3 translation log. |
| `translation_direction_sqrt_weight` | Weight on \(\mathbf{t}_{\mathrm{pred}} \times \mathbf{t}_{\mathrm{meas}}\) (unit translation vectors). |
| `translation_magnitude_sqrt_weight` | Weight on \(\log(\|\mathbf{t}_{\mathrm{pred}}\|/\|\mathbf{t}_{\mathrm{meas}}\|)\); set to `0` for scale-free odometry along the chain. |

At solve time the implementation builds world→camera poses from each view’s extrinsics (`[position(3), orientation angle-axis(3)]`), forms the predicted relative pose \(\mathbf{g}_{j\leftarrow i} = \mathbf{g}_j\,\mathbf{g}_i^{-1}\), and compares it to the **fixed** measurement \(\hat{\mathbf{g}}_{j\leftarrow i}\) snapshotted at edge creation.

Full motivation and math: [Cross-run alignment](cross_run_alignment.md#cross-run-ba-relative-edges).

### Example: stiffen a trajectory during prior-BA

```python
import pytheia as pt

# ... set position/orientation priors on anchor views, enable use_position_priors /
# use_orientation_priors on opts as above ...

edges = []
for vid_i, vid_j in consecutive_frame_pairs:  # your ordering
    e = pt.sfm.RelativePoseConstraint()
    e.view_id_i = vid_i
    e.view_id_j = vid_j
    e.translation_sqrt_weight = 30.0
    e.rotation_sqrt_weight = 100.0
    edges.append(e)

opts = pt.sfm.BundleAdjustmentOptions()
opts.use_position_priors = True
opts.use_orientation_priors = True
opts.use_homogeneous_point_parametrization = True
opts.loss_function_type = pt.sfm.LossFunctionType.HUBER
# Relative edges couple two camera blocks. SPARSE_SCHUR (default) suits them.
opts.linear_solver_type = pt.sfm.LinearSolverType.SPARSE_SCHUR

summary = pt.sfm.BundleAdjustReconstructionWithRelativePoseEdges(opts, edges, reconstruction)
```

**When to use:** absolute anchor priors alone only pull the anchor frames; relative edges keep the **local shape** of the run (its own odometry) so corrections propagate along the chain instead of being absorbed by shared 3D points. Typical pairing: strong priors on anchor views + soft or no dense interpolated priors + relative edges between consecutive frames.

### Scale-invariant odometry (run-to-segment alignment)

When the run reconstruction may still have **wrong metric scale** after a coarse warp into the segment frame, set `scale_invariant_translation = True` and use direction weights only (`translation_magnitude_sqrt_weight = 0`). Rotation is still penalized via the SE3 log rotation part; translation is matched by **direction** (cross product of unit vectors), not by full \(\mathfrak{se}(3)\) translation components.

```python
edge = pt.sfm.RelativePoseConstraint()
edge.view_id_i = vid_i
edge.view_id_j = vid_j
edge.rotation_sqrt_weight = 100.0
edge.scale_invariant_translation = True
edge.translation_direction_sqrt_weight = 30.0
edge.translation_magnitude_sqrt_weight = 0.0
```

See [Cross-run alignment → scale-invariant edges](cross_run_alignment.md#cross-run-ba-relative-edges) and `pytests/sfm/relative_pose_constraint_test.py`.

**C++:** [`relative_pose_error.h`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/sfm/bundle_adjustment/relative_pose_error.h), [`scaled_relative_pose_error.h`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/sfm/bundle_adjustment/scaled_relative_pose_error.h), `BundleAdjustReconstructionWithRelativePoseEdges` in [`bundle_adjustment.h`](https://github.com/urbste/pyTheiaSfM/blob/master/src/theia/sfm/bundle_adjustment/bundle_adjustment.h).

## Control-point BA {#ba-control-points}

**`BundleAdjustReconstructionWithConstantTracks`** optimizes all estimated cameras and **variable** tracks, but **skips** `AddTrack()` for the given track IDs so those 3D points stay fixed. Reprojection residuals for observations of constant tracks still pin the cameras. This is the usual pattern for aligning one reconstruction to another’s map without moving the reference points.

```python
constant_track_ids = [seg_track_id, ...]  # segment / map points
summary = pt.sfm.BundleAdjustReconstructionWithConstantTracks(
    opts, constant_track_ids, run_reconstruction
)
```

Only **estimated** views and tracks are added; unestimated tracks (e.g. after a failed retriangulation) are skipped automatically.

## `BundleAdjustmentSummary` {#bundle-adjustment-summary}

- `success` — optimization ran without a solver **failure** (does **not** guarantee geometric quality).
- `initial_cost` / `final_cost`
- `setup_time_in_seconds` / `solve_time_in_seconds`
- `num_iterations` — Levenberg-Marquardt iterations

Always inspect **reprojection errors** and **inlier counts** in the reconstruction after BA.

## Related helpers {#bundle-adjustment-related}

- **`SelectGoodTracksForBundleAdjustment`** — subsample long tracks / balance coverage before a large BA.
- **`SetOutlierTracksToUnestimated`** — drop poorly supported points after BA or filtering.

## See also {#bundle-adjustment-see-also}

- [SfM](sfm.md) — `Reconstruction`, `View`, `Track`, pipelines  
- [Triangulation](triangulation.md) — initial structure before refinement  
- [Transformations](transformations.md) — align or apply a global Sim3 before/after BA  
- [Cameras](cameras.md) — intrinsics models and projection  
