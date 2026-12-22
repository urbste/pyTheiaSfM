
pyTheia - A Python Structure-from-Motion and Geometric Vision Swiss Knife
---------------------

pyTheia is based on [TheiaSfM](http://www.theia-sfm.org).
It contains Python bindings for most of the functionalities of TheiaSfM and more.

**Documentation:** [https://urbste.github.io/pyTheiaSfM/](https://urbste.github.io/pyTheiaSfM/) (MkDocs; build locally with `pip install -r docs/requirements.txt` and `mkdocs serve -f docs/mkdocs.yml`).

**The library is still in active development and the interfaces are not yet all fixed**

With pyTheia you have access to a variety of different camera models, structure-from-motion pipelines and geometric vision algorithms.

**Calibrated multi-camera rigs (stereo / N-camera):** since **1.2.0**, use `CameraRig`, `RigCapture`, and `IncrementalRigReconstructor` / `GlobalRigReconstructor` — see [Camera rigs](https://urbste.github.io/pyTheiaSfM/rigs/) and `pyexamples/stereo/stereo_rig_reconstruction.py`.

# Differences to the original library TheiaSfM
pyTheia does not aim at being an end-to-end SfM library. For example, building robust feature detection and matching pipelines is usually application and data specific (e.g. image resolution, runtime, pose priors, invariances, ...). This includes image pre- and postprocessing. 

pyTheia is rather a "swiss knife" for quickly prototyping SfM related reconstruction applications without sacrificing perfomance.
For example SOTA feature detection & matching, place recognition algorithms are based on deep learning, and easily usable from Python. However, using these algorithms from a C++ library is not always straighforward and especially quick testing and prototyping is cumbersome.

## Dependency changes
Compared to the original TheiaSfM:
* Ceres Solver, SuiteSparse, glog and gflags: removed. The nonlinear solver (`src/theia/opt/`, `FastBundleAdjuster` with AVX2/AVX-512/NEON kernels), logging and command line flags are native, so header-only **Eigen 5.0+** is the only external dependency (auto-fetched by CMake if not installed locally).
* Performance & memory (**2.0.0**): runtime-dispatched SIMD RANSAC scoring (AVX2+FMA / AVX-512F / NEON), stack-only 5-pt/P3P/7-pt/4-pt minimal solvers, panel-blocked pre-transposed block-sparse Cholesky, and compact `Track`/`View`/`Reconstruction` storage (~3.9× lower RAM).
* RapidJSON: No separate dependency; RapidJSON is vendored via cereal headers.
* OpenImageIO / `theia/image`: Not used. Raster images and EXIF are handled in Python (OpenCV, Pillow, etc.); C++ focuses on geometry, matching structures, and SfM pipelines once correspondences exist.

## Changes to the original TheiaSfM library


* Global SfM algorithms:
  * LiGT position solver
  * ART position solver and MORE rotation refinement (Li, Cai, Wu, arXiv:2611.11770)
  * Lagrange Dual rotation estimator
  * Hybrid rotation estimator
  * Possibility to fix multiple views in Robust_L1L2 solver
  * Nonlinear translation solver can fix multiple view or estimate all remaining views in reconstruction
* Camera models
  * Double Sphere
  * Extended Unified
  * Orthographic
* Bundle adjustment
  * Using a homogeneous representation for scene points
  * Extracting covariance information
  * Possibility to add a depth prior to 3D points
  * Position prior for camera poses (e.g. for GPS or known positions)
* General
  * Added timestamp, position_prior_, position_prior_sqrt_information_ variables to **View** class
  Eigen::Matrix3d position_prior_sqrt_information_;
  * Added inverse_depth_, reference_descriptor, reference_bearing_ variables to **Track** class
  * Added covariance_, depth_prior_, depth_prior_variance_ to **Feature** class
* Absolute Pose solvers
  * SQPnP
  * UncalibratedPlanarOrthographic Pose
* Transformations / cross-run alignment
  * **BA relative pose edges** (`BundleAdjustReconstructionWithRelativePoseEdges`, scale-invariant odometry via `RelativePoseConstraint`) — see [Cross-run alignment](https://urbste.github.io/pyTheiaSfM/cross_run_alignment/)
  * **Cross-reconstruction Sim(3) pose graph** (`AlignReconstructionsWithPoseGraph`, `CrossReconstructionSim3PoseGraphOptimizer`, …) — see [Transformations → pose graph](https://urbste.github.io/pyTheiaSfM/transformations/#transformations-pose-graph) and [Cross-run alignment](https://urbste.github.io/pyTheiaSfM/cross_run_alignment/)

## Usage Examples

### Full reconstruction example: Global, Hybrid or Incremental SfM using OpenCV feature detection and matching
Have a look at the short example: [sfm_pipeline.py](pytests/sfm_pipeline.py).
Download the south_building dataset from [here](https://demuc.de/colmap/datasets/).
Extract it somewhere and run: 
```bash
python pytests/sfm_pipeline.py --image_path /path/to/south-building/images/
```

### Creating a camera
The following example show you how to create a camera in pyTheia.
You can construct it from a pt.sfm.CameraIntrinsicsPrior() or set all parameters using respective functions from pt.sfm.Camera() class.
``` Python
import pytheia as pt
prior = pt.sfm.CameraIntrinsicsPrior()
prior.focal_length.value = [1000.]
prior.aspect_ratio.value = [1.]
prior.principal_point.value = [500., 500.]
prior.radial_distortion.value = [0., 0., 0., 0]
prior.tangential_distortion.value = [0., 0.]
prior.skew.value = [0]
prior.camera_intrinsics_model_type = 'PINHOLE' 
#'PINHOLE', 'DOUBLE_SPHERE', 'EXTENDED_UNIFIED', 'FISHEYE', 'FOV', 'DIVISION_UNDISTORTION', 'FULL_OPENCV', 'RADIAL_FISHEYE', 'THIN_PRISM_FISHEYE', 'RAD_TAN_THIN_PRISM_FISHEYE'
camera = pt.sfm.Camera()
camera.SetFromCameraIntrinsicsPriors(prior)

# the camera object also carries extrinsics information
camera.SetPosition([0,0,-2])
camera.SetOrientationFromAngleAxis([0,0,0.1])

# project with intrinsics image to camera coordinates
camera_intrinsics = camera.CameraIntrinsics()
pt2 = [100.,100.]
pt3 = camera_intrinsics.ImageToCameraCoordinates(pt2)
pt2 = camera_intrinsics.CameraToImageCoordinates(pt3)

# project with camera extrinsics
pt3_h = [1,1,2,1] # homogeneous 3d point
depth, pt2 = camera.ProjectPoint(pt3_h)
# get a ray from camera to 3d point in the world frame
ray = camera.PixelToUnitDepthRay(pt2)
pt3_h_ = ray*depth + camera.GetPosition() # == pt3_h[:3]
```

### Solve for absolute or relative camera pose
pyTheia integrates a lot of performant geometric vision algorithms. 
Have a look at the [tests](pytests/sfm)
``` Python
import pytheia as pt

# absolute pose
pose = pt.sfm.PoseFromThreePoints(pts2D, pts3D) # Kneip
pose = pt.sfm.FourPointsPoseFocalLengthRadialDistortion(pts2D, pts3D)
pose = pt.sfm.FourPointPoseAndFocalLength(pts2D, pts3D)
pose = pt.sfm.DlsPnp(pts2D, pts3D)
... and more

# relative pose
pose = pt.sfm.NormalizedEightPointFundamentalMatrix(pts2D, pts2D)
pose = pt.sfm.FourPointHomography(pts2D, pts2D)
pose = pt.sfm.FivePointRelativePose(pts2D, pts2D)
pose = pt.sfm.SevenPointFundamentalMatrix(pts2D, pts2D)
... and more

# ransac estimation
params = pt.solvers.RansacParameters()
params.error_thresh = 0.1
params.max_iterations = 100
params.failure_probability = 0.01

# absolute pose ransac
correspondences2D3D = pt.matching.FeatureCorrespondence2D3D(
  pt.sfm.Feature(point1), pt.sfm.Feature(point2))

pnp_type =  pt.sfm.PnPType.DLS #  pt.sfm.PnPType.SQPnP,  pt.sfm.PnPType.KNEIP
success, abs_ori, summary = pt.sfm.EstimateCalibratedAbsolutePose(
  params, pt.sfm.RansacType(0), pnp_type, correspondences2D3D)

success, abs_ori, summary = pt.sfm.EstimateAbsolutePoseWithKnownOrientation(
  params, pt.sfm.RansacType(0), correspondences2D3D)
... and more
# relative pose ransac
correspondences2D2D = pt.matching.FeatureCorrespondence(
            pt.sfm.Feature(point1), pt.sfm.Feature(point2))

success, rel_ori, summary = pt.sfm.EstimateRelativePose(
        params, pt.sfm.RansacType(0), correspondences2D2D)

success, rad_homog, summary = pt.sfm.EstimateRadialHomographyMatrix(
        params, pt.sfm.RansacType(0), correspondences2D2D)  

success, rad_homog, summary = pt.sfm.EstimateFundamentalMatrix(
        params, pt.sfm.RansacType(0), correspondences2D2D)  
... and more
```

### Bundle Adjustment of views or points
``` Python
import pytheia as pt
recon = pt.sfm.Reconstruction()
# add some views and points
view_id = recon.AddView() 
...
track_id = recon.AddTrack()
...
covariance = np.eye(2) * 0.5**2
point = [200,200]
recon.AddObservation(track_id, view_id, pt.sfm.Feature(point, covariance))

# robust BA
opts = pt.sfm.BundleAdjustmentOptions()
opts.robust_loss_width = 1.345
opts.loss_function_type = pt.sfm.LossFunctionType.HUBER

res = pt.sfm.BundleAdjustReconstruction(opts, recon)
res = pt.sfm.BundleAdjustPartialReconstruction(opts, {view_ids}, {track_ids}, recon)
res = pt.sfm.BundleAdjustPartialViewsConstant(opts, {var_view_ids}, {const_view_ids}, recon)

# optimize absolute pose on normalized 2D 3D correspondences
res = pt.sfm.OptimizeAbsolutePoseOnNormFeatures(
  [pt.sfm.FeatureCorrespondence2D3D], R_init, p_init, opts)

# bundle camera adjust pose only
res = pt.sfm.BundleAdjustView(recon, opts, view_id)
res = pt.sfm.BundleAdjustViewWithCov(recon, view_id)
res = pt.sfm.BundleAdjustViewsWithCov(recon, opts, [view_id1,view_id2])

# optimize structure only
res = pt.sfm.BundleAdjustTrack(recon, opts, trackid)
res = pt.sfm.BundleAdjustTrackWithCov(recon, opts, [view_id1,view_id2])
res = pt.sfm.BundleAdjustTracksWithCov(recon, opts, [view_id1,trackid])

# two view optimization
res = pt.sfm.BundleAdjustTwoViewsAngular(recon, [pt.sfm.FeatureCorrespondence], pt.sfm.TwoViewInfo())
```

### Export to Nerfstudio and SDFStudio
You can export a `pt.sfm.Reconstruction` to Nerfstudio or SDFStudio formats directly from Python:
```python
import pytheia as pt
# Nerfstudio (writes transforms.json)
pt.io.WriteNerfStudio("/path/to/images", recon, 16, "/path/to/out/transforms.json")
# SDFStudio (all images must be undistorted)
pt.io.WriteSdfStudio("/path/to/images", recon, (2.0, 6.0), 1.0)
```
More complete examples are in `pyexamples/io/nerfstudio_export_reconstruction.py` and `pyexamples/io/sdfstudio_export_reconstruction.py`.

## Building
This section describes how to build on Ubuntu locally or on WSL2 (with sudo where noted).

**Dependencies:**

* CMake 3.15+ and a C++17 compiler
* [Eigen](https://eigen.tuxfamily.org/) 5.0 or newer (header-only; automatically fetched by CMake if not installed locally)
* The system thread library
* Python with development headers, for the bindings

Everything else is in `libraries/`. NEON kernels for ARM64 are included.

```bash
sudo apt install cmake build-essential python3-dev
```

To pre-install Eigen 5.0.1 locally (optional, for offline builds with `-DTHEIA_FETCH_EIGEN=OFF`):

```bash
git clone --branch 5.0.1 --depth 1 https://gitlab.com/libeigen/eigen.git
cmake -S eigen -B eigen/build -DBUILD_TESTING=OFF -DEIGEN_BUILD_BLAS=OFF -DEIGEN_BUILD_LAPACK=OFF -DEIGEN_BUILD_DEMOS=OFF -DEIGEN_BUILD_DOC=OFF
sudo cmake --install eigen/build
```

Without sudo, add `-DCMAKE_INSTALL_PREFIX=$HOME/eigen` to the first `cmake` command, drop `sudo`, and point the pyTheia build at it with `CMAKE_ARGS="-DEigen3_DIR=$HOME/eigen/share/eigen3/cmake"`.

The optional CUDA solvers of the initialization-free estimator (`-DTHEIA_WITH_CUDA_SOLVERS=ON`, off by default) additionally need the CUDA toolkit; see [Initialization-free SfM](docs/content/init_free.md). Bundle adjustment runs on the CPU only.

More details, including logging and the documentation build: **`docs/content/building.md`** (also rendered as **Building** on the project docs site).

## How to build Python wheels
### Local build
Tested on Ubuntu. In your Python >= 3.8 environment of choice run:
```bash
sh build_and_install.sh
```

If you have problems like **/lib/libstdc++.so.6: version `GLIBCXX_3.4.30' not found** on Ubuntu 22.04 in an Anaconda environment try:
```bash
conda install -c conda-forge libstdcxx-ng
```

Another solution is to check the GLIBCXX versions. If the version that the library requires is installed, then we can create a symbolic link into the conda environment.
```
strings /usr/lib/x86_64-linux-gnu/libstdc++.so.6 | grep GLIBCXX
# if the GLIBCXX version is available then do:
ln -sf /usr/lib/x86_64-linux-gnu/libstdc++.so.6 ${CONDA_PREFIX}/lib/libstdc++.so.6
```

### With Docker
The docker build produces manylinux_2_28 wheels for Linux (Python 3.9–3.13) directly from `quay.io/pypa/manylinux_2_28_x86_64` (no custom base image needed since Eigen 5.0 headers are the only external dependency).
There are two ways to do that. One writes the wheel directly to `./wheelhouse/`:
```bash
# e.g. for python 3.12
docker run --rm -e PYTHON_VERSION="cp312-cp312" -v `pwd`:/home quay.io/pypa/manylinux_2_28_x86_64 /home/pypackage/build-wheel-linux.sh
```

The other one is cleaner but you will have to copy the wheels out of the docker container afterwards:
```bash
docker build -t pytheia:1.0 .
docker run -it pytheia:1.0
```
Then all the wheels will be inside the container in the folder /home/wheelhouse.
Open a second terminal and run
```bash
docker ps # this will give you a list of running containers to find the correct CONTAINER_ID
docker cp CONTAINER_ID:/home/wheelhouse /path/to/result/folder/pytheia_wheels
```

## Typing and editor stubs
To get full function/argument lists and IntelliSense in editors for the native extension:

- Stubs ship with the package under `src/pytheia/` (`pytheia.pyi`, `pytheia/*.pyi`, and `py.typed`). After `pip install`, editors such as VS Code/Pylance pick them up from the installed package.

- Regenerate stubs locally (requires a built extension and `pybind11-stubgen`):

   ```bash
   pip install pybind11-stubgen
   dev/generate_stubs.sh
   ```

   This refreshes `.pyi` files under `src/pytheia/` (same layout as the wheel build).

- When building wheels via `setup.py`, stubs are generated automatically by default. To skip:

   ```bash
   GENERATE_STUBS=0 python setup.py bdist_wheel --plat-name=...
   ```

- The package ships a PEP 561 marker (`py.typed`) so downstream type checkers can consume the bundled stubs.

## Acknowledgements
pyTheiaSfM includes minimal relative-pose solvers and dense local-optimization
refiners adapted (not vendored as a dependency) from
[PoseLib](https://github.com/PoseLib/PoseLib) by Viktor Larsson and
contributors, distributed under the BSD-3-Clause license (see
[docs/licenses/POSELIB_LICENSE.txt](docs/licenses/POSELIB_LICENSE.txt)). The
adapted algorithms are described in:

* D. Nistér, "An Efficient Solution to the Five-Point Relative Pose Problem",
  IEEE TPAMI, 2004. (Sturm-sequence-based 5-point solver)
* Y. Ding, V. Larsson, et al., "RePoseD: Efficient Relative Pose Estimation
  With Known Depth Information", ICCV 2025. (Monocular-depth 3-point solvers)

RANSAC `RefineModel` for calibrated relative pose, monodepth relative pose,
and calibrated absolute pose uses PoseLib-style analytic LM
(`src/theia/math/lmlsq/`, `src/theia/sfm/pose/refine_*.h`) inside Theia’s own
sample-consensus loop.