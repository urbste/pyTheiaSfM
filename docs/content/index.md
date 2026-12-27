# pyTheia

Theia is a computer vision library initially developed by [Chris Sweeney](http://homes.cs.washington.edu/~csweeney) aimed at providing efficient and reliable algorithms for Structure from Motion (SfM).

pyTheia provides extensive Python wrappers for Theia and actually extends the original library in several parts:

-   Dependencies adjusted: RapidJSON is vendored via cereal headers; raster image I/O and OpenImageIO were removed from the C++ tree (use Python/OpenCV for images)
-   Image processing and feature detection is supposed to be done in Python
-   Ceres Solver, SuiteSparse, glog and gflags were removed: the nonlinear solver (`FastBundleAdjuster` with AVX2/AVX-512/NEON Schur-complement & block-sparse Cholesky), logging, and CLI flags are native; header-only **Eigen 5.0+** is the only external dependency (auto-fetched by CMake if absent); see [The native optimizer](optimizer.md)
-   Runtime-dispatched SIMD RANSAC scoring (AVX2+FMA / AVX-512F / ARM64 NEON), fast zero-allocation minimal pose solvers, and compact SfM data structures (~3.9× lower `Reconstruction` memory footprint in **2.0.0**)
-   Added GlobalSfM methods
-   Added some pose algorithms
-   Added camera models (DoubleSphere, EUCM, Orthographic)
-   Added some features to BA (e.g. pose or depth priors, covariance for points and cameras, homogeneous tangent, **relative pose edges** including scale-invariant odometry for cross-run alignment)
-   Added **cross-reconstruction Sim(3) alignment** (pose graph + shared types); see [Cross-run alignment](cross_run_alignment.md)
-   Added covariance estimation to BA
-   Added calibrated **multi-camera / stereo rigs** (`CameraRig`, `RigCapture`, incremental + global reconstructors); see [Rigs](rigs.md) (pyTheia **1.2.0+**; metric capture edges / `WriteRigPlyFile` in **1.2.1**)

The goal of this library is still the same: provide researchers and engineers with an out of the box tool for multi-view reconstruction that can be easily extended. Adding the Python wrappers just makes prototyping new applications that require geometric vision or SfM capabilities quicker.

# Documentation {#section-Documentation}

After building and installing the pyTheia wheel, simply import it in your Python script:

`import pytheia as pt`

You can find examples under **`pyexamples/`** (lightweight) and **`examples/`** (vismatch, Rerun, splat-oriented guides), plus tests under **`pytests/`**. See [Examples showcase](examples_showcase.md).

All methods, with the options which select them and their references, are listed in [Methods in 2.0](methods.md).

For import layout, type stubs, and tabbed Python/C++ snippets see [Python API overview](python_wrapper.md).

For a compact, agent-oriented map of **how to use** the library from Python and C++ (mental model, recipes, do/don't), see [Agent usage guide](agent_usage.md).

## Citation

If you use Theia for an academic publication, please cite this manual, for example:

```bibtex
@misc{theia-manual,
  author = {Chris Sweeney},
  title = {Theia Multiview Geometry Library: Tutorial \& Reference},
  howpublished = "\url{http://theia-sfm.org}",
}
```

When using specific algorithms that are implemented within Theia, we ask that you please cite the original sources. More information on which files use which references in the literature can be found in the header files of the relevant functions.

# Acknowledgements

Theia was originally developed to provide a centralized code base to the [Four Eyes Lab](http://ilab.cs.ucsb.edu) at UC Santa Barbara, but has since been expanded to an open-source project for the vision community.

The core of the original library is written by [Chris Sweeney](http://homes.cs.washington.edu/~csweeney). Funding for Theia was provided by his advisors [Tobias Hollerer](http://cs.ucsb.edu/~holl) and [Matthew Turk](http://cs.ucsb.edu/~mturk) in part by NSF Grant IIS-1219261, ONR Grant N00014-14-1-0133, and NSF Graduate Research Fellowship Grant DGE-1144085.
