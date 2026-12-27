# The native optimizer {#chapter-optimizer}

pyTheia 2.0 solves all nonlinear least-squares problems with its own code. The only external library is Eigen (and the CUDA toolkit, if you build the optional GPU solvers of the [initialization-free estimator](init_free.md#cuda-backend)). Ceres Solver and SuiteSparse are no longer used: the native code removes the two largest build dependencies, ships in the wheels without system libraries, and selects its SIMD kernels at run time.

This page describes what the solvers compute and when each one is used. The options of bundle adjustment are listed in [Bundle adjustment](bundle_adjustment.md).

## Solvers {#optimizer-solvers}

| Solver | Source (`src/theia/`) | Used for | Precision |
|--------|------------------------|----------|-----------|
| `theia::opt` (general) | `opt/` | Everything that no special solver covers; rotation and position averaging, pose refinement, custom problems | double |
| Fixed-intrinsics bundle adjuster | `sfm/bundle_adjustment/fast_bundle_adjuster.cc` | Cameras and points | double; float with `use_mixed_precision_solves` |
| Variable-intrinsics bundle adjuster | `.../fast_bundle_adjuster_intrinsics.cc` | Cameras, intrinsics and points | double; float with `use_mixed_precision_solves` |
| Rig bundle adjuster | `.../fast_rig_bundle_adjuster.cc` | Camera rigs with fixed calibration | double; float with `use_mixed_precision_solves` |
| BAL solver | `.../fast_bal_solver.cc` | Bundle Adjustment in the Large files (`BundleAdjustBALFile`) | double; float with `use_mixed_precision_solves` |
| Track refiner | `sfm/estimate_track.cc` | One 3D point at a time, after triangulation | double |
| Small dense LM | `math/lmlsq/` | Local optimization of two-view and absolute pose inside RANSAC, MLPnP | double |

Some other estimators have their own linear or iterative schemes (for example L1/IRLS rotation averaging, LiGT, ART and the initialization-free solvers). They are listed in [Methods in 2.0](methods.md).

The specialised solvers keep the observation Jacobians which they need for the back-substitution in single precision, also in a double precision solve.

## Which bundle adjustment solver runs {#optimizer-dispatch}

`BundleAdjustmentOptions::backend` has the values `AUTO` (default), `FAST_NATIVE` and `GENERAL` (`CERES` is an alias of `GENERAL`). `AUTO` and `FAST_NATIVE` behave the same: both try a specialised solver and use `theia::opt` if it declines the problem. `GENERAL` always uses `theia::opt`.

A specialised solver is tried by `BundleAdjustReconstruction`, `BundleAdjustPartialReconstruction`, `BundleAdjustPartialViewsConstant`, `BundleAdjustReconstructionWithConstantTracks`, the two functions with relative pose edges and `BundleAdjustRigReconstruction`.

These always use `theia::opt`: `BundleAdjustView(s)`, `BundleAdjustTrack(s)`, all functions which return a covariance, the `BundleAdjuster` class and `BundleAdjustTwoViews`.

| Condition | What happens |
|-----------|--------------|
| `intrinsics_to_optimize == NONE` | Fixed-intrinsics solver |
| `intrinsics_to_optimize != NONE` | Variable-intrinsics solver; `theia::opt` if the selection frees no parameter of any camera |
| Camera rig and `intrinsics_to_optimize == NONE` | Rig solver |
| Camera rig and intrinsics to optimize | `theia::opt` |
| `use_inverse_depth_parametrization` | `theia::opt` |
| `orthographic_camera`, or a view with an orthographic camera | `theia::opt` |
| An optimized or constant track at or near infinity (\(\lvert w\rvert < 10^{-12}\)) | `theia::opt` |

The size or shape of the camera graph does not cause a fallback to `theia::opt`. It only changes the linear solver inside the specialised solver:

| Camera system | Linear solver |
|---------------|---------------|
| `linear_solver_type == ITERATIVE_SCHUR` | Preconditioned conjugate gradients (PCG) |
| Up to 128 free cameras, or an average skyline height of at most `fast_ba_max_avg_bandwidth` (64) | Skyline Cholesky |
| Wider, up to 1000 cameras | Block-sparse Cholesky (AMD ordering) |
| Wider and larger, or too many non-zero blocks | PCG |

The variable-intrinsics solver uses other thresholds. With separate intrinsics per camera it forms a dense system when there are at most 1024 camera unknowns, then block-sparse Cholesky up to 1000 cameras, then matrix-free PCG. With intrinsics shared between cameras it solves a bordered ("arrowhead") system, and it uses PCG when more than 128 intrinsic parameters are free.

`preconditioner_type == CLUSTER_JACOBI` selects an incomplete block Cholesky preconditioner in the PCG of the fixed-intrinsics solver; otherwise the preconditioner is block Jacobi.

## What is minimized {#optimizer-math}

Every solver minimizes

$$F(x) = \frac12 \sum_i \rho\left(\lVert r_i(x) \rVert^2\right),$$

where \(\rho\) is the loss function of residual block \(i\).

### Residuals and weights

The reprojection residual is \(r = S\,(\pi(q) - z)\), with the observation \(z\), the point in the camera frame \(q = R\,(X - c)\), the camera projection \(\pi\) and the square-root information \(S\) of the feature covariance (identity by default). A depth prior adds \(\sigma_d^{-1}(q_z - d)\), with its own loss width `robust_loss_width_depth_prior` (default `0.01`).

Position, orientation and gravity priors have no robust loss. Point priors use the loss type of the problem with width `robust_loss_width_point_prior`; a width of `0` (default) means no loss. All bundle adjusters apply them only with `use_homogeneous_point_parametrization`. A depth prior needs a depth other than 0 and a variance above 0.

### Robust losses

The losses enter the normal equations by **iteratively reweighted least squares**: residual and Jacobian are multiplied with \(\sqrt{\rho'(s)}\), \(s = \lVert r\rVert^2\). The second derivative \(\rho''\) is not used (there is no Triggs correction). Available are trivial, Huber, soft L1, Cauchy, arctan, Tukey and truncated. A block with \(\rho' \le 0\) (beyond the Tukey or truncation width) contributes to the cost but not to the step.

### Parametrisation and manifolds

| | `theia::opt` bundle adjustment | Specialised solvers |
|--|--------------------------------|---------------------|
| Camera pose | position and angle-axis, updated additively | position updated additively, rotation by \(R \leftarrow \exp(\delta\theta^\wedge)R\) |
| Point | homogeneous 4-vector on a sphere (`SphereManifold<4>`); plain 4-vector without `use_homogeneous_point_parametrization`; or inverse depth | Euclidean XYZ (the homogeneous option does not change the parameters) |
| Constant parts | `SubsetManifold` or constant blocks | identity rows / blocks left out |

### Gauge

No solver fixes the gauge (global rotation, translation and scale) on its own. The Levenberg-Marquardt damping keeps the system positive definite. To fix the gauge, hold some views constant or add position priors.

### Schur complement

With the camera unknowns \(c\) and the points \(p\) the damped normal equations are

$$\begin{bmatrix} B & E \\ E^\top & C \end{bmatrix}
\begin{bmatrix} \delta_c \\ \delta_p \end{bmatrix} = -
\begin{bmatrix} g_c \\ g_p \end{bmatrix}.$$

\(C\) is block diagonal with one \(3\times3\) block per point. The solver forms or applies the reduced camera system

$$S = B - E C^{-1} E^\top, \qquad S\,\delta_c = -g_c + E C^{-1} g_p,$$

and computes each point from \(\delta_p = C^{-1}(-g_p - E^\top \delta_c)\). Observations of constant points, and observations of free points by constant cameras, only contribute to \(B\) or to \(C\). A point whose block cannot be inverted, for example because all its observations are beyond the width of a Tukey loss, is left unchanged for that step; the test does not depend on the scale of the block.

### Relative pose edges

An edge compares the predicted relative pose of two views with the measured one, either as the SE(3) logarithm or, with `scale_invariant_translation`, as rotation, translation direction and log translation length. In the specialised solver the Jacobians of the edges are computed by forward differences (step \(10^{-7}\)); in `theia::opt` by automatic differentiation. Edges have no robust loss.

### Unprojectable observations

A point can be impossible to project (depth of zero, behind a double sphere or unified camera, and so on).

* `theia::opt`: the cost function returns `false`. At the start this is a failure; in a trial step it rejects the step.
* Fixed-intrinsics, variable-intrinsics and rig solvers: the observation is left out of cost and step, together with its depth prior, and a step is accepted only if it does not increase the number of such observations.
* BAL solver: the trial cost is infinite, so the step is rejected.

## Levenberg-Marquardt {#optimizer-lm}

### `theia::opt`

With damping \(\lambda = 1/\mu\), where \(\mu\) is the trust region radius, the step solves

$$(H + \lambda D)\,\delta = -g, \qquad H = J^\top J,\quad g = J^\top r,\quad D_{kk} = \min(\max(H_{kk}, 10^{-6}), 10^{32})$$

(\(D = I\) without `jacobi_scaling`). The gain ratio is \(\eta = \Delta F / \Delta m\), with the decrease of the linear model \(\Delta m = -\tfrac12 \delta^\top (g - \lambda D \delta)\). The step is accepted if \(\Delta F > 0\) and \(\eta >\) `min_relative_decrease` (`1e-4`).

* Accepted: \(\mu \leftarrow \min\left(\mu_{max},\ \mu / \max(1/3,\ 1 - (2\eta - 1)^3)\right)\), \(\nu \leftarrow 2\).
* Rejected: \(\mu \leftarrow \mu/\nu\), \(\nu \leftarrow 2\nu\), and the parameters are restored. A linear solve which fails or is not finite counts as a rejected step.

Bounds on parameters are applied by clamping after the manifold update (projection, not an active set method).

The solver stops when one of these holds:

| Test | Termination type |
|------|------------------|
| \(\lVert g\rVert_\infty \le\) `gradient_tolerance` | `CONVERGENCE` |
| Accepted step and (\(F = 0\) or \(\lvert\Delta F\rvert \le\) `function_tolerance` \(\cdot F\)) | `CONVERGENCE` |
| \(\lVert\delta\rVert \le\) `parameter_tolerance` \(\cdot(\lVert x\rVert +\) `parameter_tolerance`\()\) | `CONVERGENCE` |
| Rejected step and \(\mu <\) `min_trust_region_radius` | `CONVERGENCE` |
| `max_solver_time_in_seconds` or `max_num_iterations` (also `0`) reached | `NO_CONVERGENCE` |
| A cost or Jacobian evaluation which is needed fails | `FAILURE` |

A problem which starts at the minimum therefore runs until the step is shorter than `parameter_tolerance` or the radius is at its minimum.

### Specialised bundle adjusters

They start with \(\lambda = 10^{-4}\), \(\nu = 2\) and add \(\lambda D + 10^{-9}\) to the diagonal, with \(D = \max(\mathrm{diag}, 10^{-6})\). For cameras, the fixed-intrinsics solver takes the diagonal of the reduced system when it forms it. A step is accepted if the trial cost is finite and lower (the fixed-intrinsics, variable-intrinsics and rig solvers also require that no more observations become unprojectable). \(\lambda\) then follows the same gain ratio rule, with a lower limit of \(10^{-9}\); after a rejected step \(\lambda \leftarrow \min(10^{10}, \lambda\nu)\), \(\nu \leftarrow 2\nu\).

They stop when

* an accepted step lowered the cost by a smaller fraction than `function_tolerance`;
* a rejected step changed the cost by at most `function_tolerance` \(\cdot F\) and the model predicted no more than that (the solver is at the minimum);
* `max_num_iterations` or `max_solver_time_in_seconds` is reached.

The BAL solver also tests `gradient_tolerance`, and the BAL and rig solvers give up when \(\lambda\) stays at its maximum. `parameter_tolerance` and `max_trust_region_radius` are not used by these solvers, and only the BAL solver uses `gradient_tolerance`.

In the PCG of the fixed-intrinsics solver the relative tolerance of the linear solve is adapted to the progress of the gradient norm (Eisenstat-Walker forcing term, between \(10^{-3}\) and \(10^{-1}\)); the rig solver uses \(10^{-1}\). Both run at most 100 PCG iterations.

### Track refiner and small dense LM

The track refiner solves a \(3\times 3\) system per point. It stops on the gradient, step and cost tolerances, on \(\lambda > 10^{12}\) or on the iteration limit. It is used when the track has no point prior to apply and all cameras have analytic models; other tracks go through `theia::opt`.

`theia/math/lmlsq` is a header for dense problems with a few parameters and a fixed size. It averages cost and \(J^\top J\) over the residuals and damps with \(\lambda I\). See [Math](math.md).

## Linear algebra {#optimizer-linear-algebra}

`theia::opt` solver types (`Solver::Options::linear_solver_type`):

| Type | What runs |
|------|-----------|
| `DENSE_NORMAL_CHOLESKY`, `DENSE_QR` | Eigen `LDLT` of the normal equations, with a complete orthogonal decomposition as fallback. Both types are the same. |
| `SPARSE_NORMAL_CHOLESKY` | Eigen `SimplicialLDLT` with AMD ordering; dense for at most 200 unknowns |
| `DENSE_SCHUR` | Schur complement, dense `LDLT` |
| `SPARSE_SCHUR` | Schur complement, sparse `LDLT`; dense when the reduced system has at most 1000 unknowns |
| `ITERATIVE_SCHUR` | Matrix-free conjugate gradients on the Schur complement with a diagonal preconditioner |
| `CGNR` | Conjugate gradients on \(H\) with a diagonal preconditioner |

The Schur types need a `linear_solver_ordering` with at least two groups, where no residual block touches two parameter blocks of the first group. Otherwise the solver uses a normal Cholesky solve. `preconditioner_type` is not read.

### Block-sparse Cholesky

`opt/block_sparse_cholesky.h` factorizes symmetric positive definite matrices with fixed block size \(B\), and is used for the camera system of the specialised solvers:

* AMD ordering of the block graph, symbolic analysis, then a left-looking \(LL^\top\) factorization;
* columns are processed level by level of the elimination tree, in parallel within a level; long single columns split their update work over threads (there is no supernodal amalgamation);
* SIMD kernels (AVX-512, AVX2, NEON) for \(B = 6\) and \(B = 9\), generic code for other sizes;
* an incomplete factorization with no fill (IC(0)) for preconditioning.

## Performance design {#optimizer-performance}

* **Batching.** With AVX2 and FMA the projection and its Jacobians are evaluated for four observations at once, taken across tracks since most tracks are short. All 11 non-orthographic camera models are covered.
* **Run-time dispatch.** One binary serves all x86-64 processors: AVX-512 kernels for the Cholesky factorizations where available, AVX2+FMA for the residual loops, scalar code otherwise. On ARM64 NEON is used for the Schur complement and the Cholesky factorization only; projection, residuals, Jacobians and the whole BAL solver are scalar. The ARM64 build compiles, but no test has run on an ARM device yet.
* **Same result.** The SIMD and scalar code agree up to rounding, not bit for bit. `THEIA_DISABLE_AVX2_BA=1` (read once per process) selects the scalar code of the bundle adjusters; it does not affect the block-sparse Cholesky.
* **Threads.** The specialised solvers use the persistent pool of `theia::ParallelFor`. The work is split into chunks whose number depends on `num_threads`, so results with different thread counts can differ in the last digits. `theia::opt` starts its own threads and only for problems with at least 256 residual blocks.
* **Memory.** The BAL solver stores the Jacobians for up to 8 million observations and recomputes them above that (override with `THEIA_BAL_MAX_CACHED_OBS`).

Timings are in [Performance](performance.md#section-ba-simd).

## Using `theia::opt` in C++ {#optimizer-cpp}

The API follows Ceres: add residual blocks to a `Problem`, set manifolds and bounds, call `Solve`. The program below fits \(y = e^{mx+c}\) with a Cauchy loss (automatic differentiation) and a unit direction on a sphere (analytic Jacobian), then computes covariances.

```cpp
#include <cmath>
#include <cstdio>
#include <utility>
#include <vector>

#include "theia/opt/cost_function.h"
#include "theia/opt/covariance.h"
#include "theia/opt/loss_function.h"
#include "theia/opt/manifold.h"
#include "theia/opt/problem.h"
#include "theia/opt/solver.h"

// y = exp(m * x + c), Jacobians by automatic differentiation (Jet).
struct ExponentialResidual {
  ExponentialResidual(double x, double y) : x(x), y(y) {}
  template <typename T>
  bool operator()(const T* const m, const T* const c, T* residual) const {
    using std::exp;  // theia::exp for Jets is found by argument type
    residual[0] = T(y) - exp(m[0] * T(x) + c[0]);
    return true;
  }
  const double x, y;
};

// d - observation for a unit 3-vector d, with a hand-written Jacobian.
class DirectionResidual : public theia::opt::SizedCostFunction<3, 3> {
 public:
  explicit DirectionResidual(const double* obs) : obs_(obs) {}
  bool Evaluate(double const* const* parameters,
                double* residuals,
                double** jacobians) const override {
    for (int i = 0; i < 3; ++i) residuals[i] = parameters[0][i] - obs_[i];
    if (jacobians != nullptr && jacobians[0] != nullptr) {
      // Row major, residuals x ambient parameters; the solver applies the
      // manifold.
      for (int i = 0; i < 9; ++i) jacobians[0][i] = (i % 4 == 0) ? 1.0 : 0.0;
    }
    return true;
  }

 private:
  const double* obs_;
};

int main() {
  double m = 0.0, c = 0.0;
  double direction[3] = {0.0, 0.0, 1.0};
  const double observed[2][3] = {{0.6, 0.0, 0.8}, {0.64, 0.02, 0.77}};

  theia::opt::Problem problem;  // owns cost, loss and manifold objects
  for (int i = 0; i < 20; ++i) {
    const double x = 0.1 * i;
    const double y = std::exp(0.3 * x + 0.1) + 0.01 * std::sin(7.0 * i);
    problem.AddResidualBlock(
        new theia::opt::AutoDiffCostFunction<ExponentialResidual, 1, 1, 1>(
            new ExponentialResidual(x, y)),
        new theia::opt::CauchyLoss(0.5), &m, &c);
  }
  for (const auto& obs : observed) {
    problem.AddResidualBlock(new DirectionResidual(obs), nullptr, direction);
  }
  problem.SetManifold(direction, new theia::opt::SphereManifold<3>());

  theia::opt::Solver::Options options;
  options.linear_solver_type = theia::opt::DENSE_NORMAL_CHOLESKY;
  theia::opt::Solver::Summary summary;
  theia::opt::Solve(options, &problem, &summary);
  std::printf("%s\n", summary.BriefReport().c_str());
  std::printf("m=%.4f c=%.4f direction=%.4f %.4f %.4f\n",
              m, c, direction[0], direction[1], direction[2]);

  // (J^T J)^-1 in the tangent space; multiply by the noise variance yourself.
  theia::opt::Covariance::Options cov_options;
  theia::opt::Covariance covariance(cov_options);
  const std::vector<std::pair<const double*, const double*>> blocks = {
      {&m, &m}, {direction, direction}};
  if (!covariance.Compute(blocks, &problem)) return 1;
  double cov_m[1], cov_direction[4];  // tangent size of the sphere is 2
  covariance.GetCovarianceBlockInTangentSpace(&m, &m, cov_m);
  covariance.GetCovarianceBlockInTangentSpace(direction, direction,
                                              cov_direction);
  std::printf("var(m)=%.4g var(direction)=%.4g %.4g\n",
              cov_m[0], cov_direction[0], cov_direction[3]);
  return summary.IsSolutionUsable() ? 0 : 1;
}
```

It needs only the headers, `opt/solver.cc` and `opt/covariance.cc`:

```bash
g++ -std=c++17 -O2 -I src -I libraries/miniglog -I /path/to/eigen3 \
    example.cc src/theia/opt/solver.cc src/theia/opt/covariance.cc -pthread
```

### Building blocks

| Kind | Classes |
|------|---------|
| Cost functions | `CostFunction`, `SizedCostFunction`, `AutoDiffCostFunction`, `DynamicAutoDiffCostFunction` |
| Losses | `TrivialLoss`, `HuberLoss`, `SoftLOneLoss`, `CauchyLoss`, `ArctanLoss`, `TukeyLoss`, `ScaledLoss`; `TruncatedLoss` in `sfm/bundle_adjustment/loss_functions.h` |
| Manifolds | `SubsetManifold`, `SphereManifold<D>`, `AutoDiffManifold`, or derive from `Manifold` |
| Covariance | `Covariance`, tangent space blocks only |

### Differences to Ceres

The names are alike, but it is not a full replacement.

* Not present: line search minimizers, dogleg, non-monotonic steps, inner iterations, numeric differentiation, gradient checking, quaternion and product manifolds, composed losses, callbacks on the parameters during the solve, SuiteSparse and CUDA.
* Some `Solver::Options` fields exist only for source compatibility and are not read, for example `preconditioner_type`, `use_inner_iterations`, `use_mixed_precision_solves`, `max_num_refinement_iterations`, `visibility_clustering_type` and the linear algebra library types.
* Robust losses use IRLS weights without the second-order correction.
* `Problem::Evaluate` is single threaded.
* The covariance is computed from \(J^\top J\) (sparse or dense factorization with a pseudo-inverse or regularization for rank deficient problems), not by QR.

## Limits {#optimizer-limits}

* CPU only; there is no GPU bundle adjustment.
* No bounds other than clamping, no equality constraints, no gauge handling.
* The specialised solvers support the problem types of the dispatch table and nothing else; custom residuals need `theia::opt`, which is not tuned for large bundle adjustment.
* Observations which cannot be projected at the start are left out of the cost of the specialised solvers, so compare the reprojection errors and inlier counts after adjusting data with many points near or behind cameras.
* PCG solves the linear system only approximately, so iteration counts differ from a direct solve.
* ARM64 is untested on a device.
