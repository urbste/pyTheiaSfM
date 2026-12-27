# Differences to TheiaSfM {#differences}

pyTheia is based on [TheiaSfM](http://www.theia-sfm.org). It contains Python bindings for most of its functionality, and more.

## Scope

pyTheia does not aim at being an end-to-end SfM library. Building robust feature detection and matching pipelines is usually specific to the application and the data (image resolution, runtime, pose priors, invariances, ...). This includes image pre- and postprocessing.

pyTheia is a "swiss knife" for quickly prototyping SfM applications without sacrificing performance. State of the art feature detection, matching and place recognition are based on deep learning and easy to use from Python. Using them from a C++ library is not always straightforward, and quick testing and prototyping is cumbersome.

## Dependency changes

Compared to the original TheiaSfM:

* Ceres Solver, SuiteSparse, glog and gflags: removed. The nonlinear solver (`src/theia/opt/`, `FastBundleAdjuster` with AVX2/AVX-512/NEON kernels), logging and command line flags are native, so header-only **Eigen 5.0+** is the only external dependency (fetched by CMake if not installed).
* Performance and memory (**2.0.0**): runtime-dispatched SIMD RANSAC scoring (AVX2+FMA / AVX-512F / NEON), stack-only 5-pt/P3P/7-pt/4-pt minimal solvers, panel-blocked pre-transposed block-sparse Cholesky, and compact `Track`/`View`/`Reconstruction` storage (about 3.9x lower RAM).
* RapidJSON: no separate dependency; it is vendored with the cereal headers.
* OpenImageIO / `theia/image`: not used. Raster images and EXIF are handled in Python (OpenCV, Pillow, etc.). The C++ code works on geometry, matching structures and SfM pipelines once correspondences exist.

## Additions

* Global SfM
    * LiGT position solver
    * ART position solver and MORE rotation refinement (Li, Cai, Wu, arXiv:2611.11770)
    * Lagrange dual rotation estimator
    * Hybrid rotation estimator
    * Multiple views can be fixed in the Robust L1-L2 solver
    * The nonlinear translation solver can fix several views or estimate all remaining views of a reconstruction
* Camera models
    * Double Sphere
    * Extended Unified
    * Orthographic
* Bundle adjustment
    * Homogeneous representation of scene points
    * Covariance information
    * Depth priors on 3D points
    * Position priors for camera poses (for example GPS or known positions)
* General
    * `View` has a timestamp, `position_prior_` and `position_prior_sqrt_information_`
    * `Track` has `inverse_depth_`, `reference_descriptor_` and `reference_bearing_`
    * `Feature` has `covariance_`, `depth_prior_` and `depth_prior_variance_`
* Absolute pose solvers
    * SQPnP
    * Uncalibrated planar orthographic pose
* Transformations and cross-run alignment
    * Relative pose edges in bundle adjustment (`BundleAdjustReconstructionWithRelativePoseEdges`, scale-invariant odometry through `RelativePoseConstraint`), see [Cross-run alignment](cross_run_alignment.md)
    * Sim(3) pose graph across reconstructions (`AlignReconstructionsWithPoseGraph`, `CrossReconstructionSim3PoseGraphOptimizer`), see [Transformations](transformations.md#transformations-pose-graph)
* Calibrated multi-camera rigs since 1.2.0, see [Rigs](rigs.md)
