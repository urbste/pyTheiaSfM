# pyTheia

**Structure-from-Motion and geometric vision for Python, with a C++ core and no heavy dependencies.**

[![PyPI](https://img.shields.io/pypi/v/pytheia)](https://pypi.org/project/pytheia/)
![Python 3.10+](https://img.shields.io/badge/python-3.10%2B-blue)
[![Licence: BSD-3-Clause](https://img.shields.io/badge/licence-BSD--3--Clause-green)](https://github.com/urbste/pyTheiaSfM/blob/master/license.txt)
[![Wheels](https://github.com/urbste/pyTheiaSfM/actions/workflows/build_wheels.yml/badge.svg)](https://github.com/urbste/pyTheiaSfM/actions/workflows/build_wheels.yml)
[![Docs](https://github.com/urbste/pyTheiaSfM/actions/workflows/docs.yml/badge.svg)](https://urbste.github.io/pyTheiaSfM/)

[Documentation](https://urbste.github.io/pyTheiaSfM/) · [Quick start](#quick-start) · [Examples](#examples) · [Release notes](https://urbste.github.io/pyTheiaSfM/releases/)

<table>
<tr>
<td width="33%"><img src="https://raw.githubusercontent.com/urbste/pyTheiaSfM/master/docs/assets/readme/hero_trafalgar.png" alt="Point cloud and 257 cameras of Trafalgar Square, London" width="100%"></td>
<td width="33%"><img src="https://raw.githubusercontent.com/urbste/pyTheiaSfM/master/docs/assets/readme/hero_ladybug.png" alt="Point cloud and 1723 cameras of a street loop (Ladybug)" width="100%"></td>
<td width="33%"><img src="https://raw.githubusercontent.com/urbste/pyTheiaSfM/master/docs/assets/readme/hero_dubrovnik.png" alt="Point cloud and 356 cameras of the old town of Dubrovnik" width="100%"></td>
</tr>
<tr>
<td align="center"><sub><b>Trafalgar Square</b><br>257 cameras, 65,132 points<br>8.30 px → 0.60 px</sub></td>
<td align="center"><sub><b>Ladybug</b><br>1,723 cameras, 156,502 points<br>3.89 px → 0.71 px</sub></td>
<td align="center"><sub><b>Dubrovnik</b><br>356 cameras, 226,730 points<br>8.38 px → 0.59 px</sub></td>
</tr>
</table>

<sub>Mean reprojection error before and after pyTheia bundle adjustment. [Bundle Adjustment in the Large](https://grail.cs.washington.edu/projects/bal/) data, optimized and drawn by [make_hero.py](https://github.com/urbste/pyTheiaSfM/blob/master/docs/assets/readme/make_hero.py).</sub>

pyTheia builds on [TheiaSfM](http://www.theia-sfm.org). You detect and match features with the tools you like. pyTheia does the geometry: two-view verification, tracks, camera poses, 3D points and optimization.

## Why pyTheia

- **Several ways to reconstruct:** global, incremental, hybrid and initialization-free (experimental) SfM. You can swap the rotation and position estimators.
- **Cameras you have on a robot:** 12 camera models, from pinhole to fisheye and double sphere, and calibrated stereo or multi-camera rigs with metric scale.
- **Parts you can use alone:** minimal solvers, RANSAC, triangulation, bundle adjustment and Sim(3) alignment are all callable from Python.
- **Few dependencies:** 2.0 removes Ceres, SuiteSparse, glog and gflags. Header-only Eigen 5 is the only external C++ dependency.
- **Native SIMD bundle adjustment** on the CPU (AVX2, AVX-512, NEON), with robust losses, priors and covariances.
- **Runs in parallel from Python:** long calls release the GIL, and free-threaded Python 3.14 is supported ([threads](https://urbste.github.io/pyTheiaSfM/threading/)).
- **Compact in memory:** a reconstruction with 100 views, 100k tracks and 400k observations adds 39 MB of RSS, against 154 MB in 1.4.2 (gcc 11, x86-64, [details](https://urbste.github.io/pyTheiaSfM/performance/)).

## Benchmarks

Six SfM pipelines on the 13 [ETH3D](https://www.eth3d.net) high-resolution training scenes (454 images). **Every pipeline gets the same features, the same verified matches and the same camera intrinsics**, so this compares the reconstruction and not the feature extractor.

![Mean pose accuracy and mapping time of the six pipelines](https://raw.githubusercontent.com/urbste/pyTheiaSfM/master/benchmarks/results/chart.svg)

| Pipeline | Pose AUC@5° | Images registered | Mapping time | Whole process |
|---|--:|--:|--:|--:|
| **pyTheia global** | 95.3 | 453 | **4.8 s** | **12.6 s** |
| **pyTheia incremental** | **96.2** | 452 | 9.1 s | 16.8 s |
| COLMAP 4.2.1 global (GLOMAP) | 93.3 | **454** | 150.1 s | 159.2 s |
| COLMAP 4.2.1 incremental | 94.5 | 448 | 185.0 s | 194.0 s |
| OpenMVG-rs 0.2.0 global | 93.7 | 450 | 26.8 s | 31.2 s |
| OpenMVG-rs 0.2.0 incremental | 95.0 | 450 | 53.4 s | 57.9 s |

<sub>AUC: mean over scenes, 100 is best. Times: sum over all scenes. Medians of 3 runs on 8 cores of a Ryzen 7 6800HS, no GPU, measured on 2026-12-24 with a build from just before the release; the last fixes are not in these numbers. Whole process adds start-up, reading and writing, and for pyTheia and COLMAP the conversion of the matches (3.3 s for OpenMVG-rs, not included).</sub>

- **pyTheia has the shortest mapping time on each of the 13 scenes.** In total, its incremental pipeline maps 6 times as fast as OpenMVG-rs's and 20 times as fast as COLMAP's. Its global pipeline maps 5 times as fast as OpenMVG-rs's and 31 times as fast as GLOMAP.
- **Over the whole process** it is 2.5 to 3.5 times as fast as OpenMVG-rs. On the smallest scene, `meadow`, starting Python takes longer than mapping and OpenMVG-rs is as fast or faster.
- **Accuracy is close on most scenes.** The means differ because of a few: OpenMVG-rs incremental loses accuracy on `relief` and `relief_2`, GLOMAP on `facade` and `relief`, COLMAP incremental on `electro`.
- **pyTheia's weak spot is `meadow`**, 15 images and few points: 91 with the incremental pipeline (OpenMVG-rs 93), 77 with the global one (GLOMAP 83), where the result also varies between runs.
- **pyTheia 2.0 was developed on these scenes**, with the same defaults for all of them. The other tools were not, so expect smaller differences in accuracy on other data.
- COLMAP reuses the two-view geometry computed with the matches, which is not timed. pyTheia and OpenMVG-rs estimate it again within their mapping time.

These are small scenes and say nothing about collections of thousands of images. [Method and limits](https://github.com/urbste/pyTheiaSfM/blob/master/benchmarks/README.md) · [results per scene](https://github.com/urbste/pyTheiaSfM/blob/master/benchmarks/results/report.md)

## Install

```bash
pip install pytheia
```

Wheels are built for Linux x86-64 (manylinux_2_28) and Python 3.10 or newer. They include type stubs. On other platforms, build from source with CMake and a C++17 compiler:

```bash
git clone https://github.com/urbste/pyTheiaSfM.git && cd pyTheiaSfM
pip install .
```

See [Building](https://urbste.github.io/pyTheiaSfM/building/) for offline builds, wheels and troubleshooting.

## Quick start

Verify image pairs, build tracks, run global SfM and export the result:

<details>
<summary>Run this first: a synthetic scene with its matches (no download)</summary>

```python
import numpy as np
import pytheia as pt

pt.solvers.SetDefaultRandomSeed(0)  # reproducible RANSAC

# Ground truth: 8 cameras on an arc, all looking at a cloud of 500 points.
rng = np.random.default_rng(0)
points = rng.uniform(-1, 1, (500, 3))
prior = pt.sfm.CameraIntrinsicsPrior()
prior.focal_length.value = [1000.0]
prior.principal_point.value = [640.0, 480.0]
prior.aspect_ratio.value = [1.0]
prior.image_width, prior.image_height = 1280, 960
prior.camera_intrinsics_model_type = "PINHOLE"

def match_all(pixels):
    """Stands in for your matcher: here point k is keypoint k in every image."""
    return {(i, j): [pt.matching.FeatureCorrespondence(pt.sfm.Feature(a), pt.sfm.Feature(b))
                     for a, b in zip(pixels[i], pixels[j])]
            for i in range(len(pixels)) for j in range(i + 1, len(pixels))}

recon = pt.sfm.Reconstruction()
centers, pixels = [], []
for i, angle in enumerate(np.linspace(-0.6, 0.6, 8)):
    center = 5 * np.array([np.sin(angle), 0.1 * (-1) ** i, -np.cos(angle)])
    z = -center / np.linalg.norm(center)  # optical axis, towards the origin
    x = np.cross([0, 1, 0], z) / np.linalg.norm(np.cross([0, 1, 0], z))
    R = np.array([x, np.cross(z, x), z])  # world-to-camera rotation
    p = (points - center) @ R.T
    pixels.append(1000 * p[:, :2] / p[:, 2:] + [640, 480]
                  + rng.normal(0, 0.5, (500, 2)))  # 0.5 px noise
    centers.append(center)
    view_id = recon.AddView(f"image{i}", 0, i)  # name, intrinsics group, time
    recon.MutableView(view_id).SetCameraIntrinsicsPrior(prior)
pt.sfm.SetCameraIntrinsicsFromPriors(recon)
matches = match_all(pixels)  # {(view_i, view_j): [FeatureCorrespondence, ...]}

def position_error_mm(recon):
    """Aligns the camera centres to the ground truth: scale and frame are arbitrary."""
    estimated = np.array([recon.View(i).Camera().GetPosition() for i in range(8)])
    R, t, s = pt.sfm.AlignPointCloudsUmeyama(estimated, np.array(centers))
    return 1000 * np.linalg.norm(s * estimated @ R.T + t - centers, axis=1).mean()
```

</details>

```python
import pytheia as pt

view_graph, tracks = pt.sfm.ViewGraph(), pt.sfm.TrackBuilder(3, 30)
for (i, j), pairs in matches.items():  # from your matcher: correspondences per view pair
    ok, two_view, inliers = pt.sfm.EstimateTwoViewInfo(
        pt.sfm.EstimateTwoViewInfoOptions(), prior, prior, pairs)
    if ok:
        view_graph.AddEdge(i, j, two_view)
        for k in inliers:
            tracks.AddFeatureCorrespondence(i, pairs[k].feature1, j, pairs[k].feature2)
tracks.BuildTracks(recon)

options = pt.sfm.ReconstructionEstimatorOptions()
summary = pt.sfm.GlobalReconstructionEstimator(options).Estimate(view_graph, recon)
pt.io.WritePlyFile("points.ply", recon, (255, 255, 255), 2)

print(f"{len(summary.estimated_views)} views, {len(summary.estimated_tracks)} points")
print(f"reprojection error: {pt.sfm.ComputeMeanReprojectionError(recon):.2f} px")
print(f"camera position error: {position_error_mm(recon):.2f} mm (cameras 5 m from the scene)")
```

```text
8 views, 500 points
reprojection error: 0.56 px
camera position error: 1.20 mm (cameras 5 m from the scene)
```

Log messages go to stderr; `THEIA_MINLOGLEVEL=1` hides the info lines.

## Examples

The snippets continue from the quick start and run in this order. Click to open.

<details>
<summary><b>Camera models and projection</b></summary>

```python
camera = pt.sfm.Camera()
camera.SetCameraIntrinsicsModelType(pt.sfm.CameraIntrinsicsModelType.DOUBLE_SPHERE)
camera.SetImageSize(1280, 960)
camera.CameraIntrinsics().SetFocalLength(350.0)
camera.CameraIntrinsics().SetPrincipalPoint(640.0, 480.0)

depth, pixel = camera.ProjectPoint([1.0, 0.5, 2.0, 1.0])  # homogeneous world point
ray = camera.PixelToUnitDepthRay(pixel)                   # viewing ray in the world frame
print(depth, pixel.round(1), (ray / np.linalg.norm(ray)).round(3))
```

</details>

<details>
<summary><b>Absolute and relative pose with RANSAC</b></summary>

RANSAC works on normalized image coordinates. The threshold is the squared error: `(pixels / focal_length) ** 2`.

```python
view, other = recon.View(3), recon.View(5)

def normalized(v, track_id):
    ray = v.Camera().CameraIntrinsics().ImageToCameraCoordinates(v.GetFeature(track_id).point)
    return ray[:2] / ray[2]

params = pt.solvers.RansacParameters()
params.error_thresh = (2.0 / 1000.0) ** 2

# Absolute pose from 2D-3D matches.
matches = []
for track_id in view.TrackIds():
    X = recon.Track(track_id).Point()
    matches.append(pt.sfm.FeatureCorrespondence2D3D(normalized(view, track_id), X[:3] / X[3]))
ok, pose, ransac = pt.sfm.EstimateCalibratedAbsolutePose(
    params, pt.sfm.RansacType.RANSAC, pt.sfm.PnPType.SQPnP, matches)
print(ok, len(ransac.inliers), pose.position)

# Relative pose from 2D-2D matches.
matches = [pt.matching.FeatureCorrespondence(pt.sfm.Feature(normalized(view, t)),
                                             pt.sfm.Feature(normalized(other, t)))
           for t in sorted(set(view.TrackIds()) & set(other.TrackIds()))]
ok, relative, ransac = pt.sfm.EstimateRelativePose(params, pt.sfm.RansacType.RANSAC, matches)
print(ok, len(ransac.inliers), relative.position)  # unit baseline direction
```

</details>

<details>
<summary><b>Bundle adjustment</b></summary>

```python
for track_id in recon.TrackIds():  # disturb the 3D points
    track = recon.MutableTrack(track_id)
    X = track.Point()
    track.SetPoint(X + X[3] * np.r_[rng.normal(0, 0.02, 3), 0])

ba = pt.sfm.BundleAdjustmentOptions()
ba.loss_function_type = pt.sfm.LossFunctionType.HUBER
ba.num_threads = 4
result = pt.sfm.BundleAdjustReconstruction(ba, recon)
print(result.success, f"{pt.sfm.ComputeMeanReprojectionError(recon):.2f} px")
```

For large problems in BAL format, see [make_hero.py](https://github.com/urbste/pyTheiaSfM/blob/master/docs/assets/readme/make_hero.py), which made the pictures at the top.

</details>

<details>
<summary><b>Choose the pipeline and the estimators</b></summary>

```python
for view_id in recon.ViewIds():  # forget the solution, keep the observations
    recon.MutableView(view_id).SetIsEstimated(False)
for track_id in recon.TrackIds():
    recon.MutableTrack(track_id).SetIsEstimated(False)

options.num_threads = 4
options.global_rotation_estimator_type = pt.sfm.GlobalRotationEstimatorType.NONLINEAR
options.global_position_estimator_type = pt.sfm.GlobalPositionEstimatorType.LIGT
print(pt.sfm.GlobalReconstructionEstimator(options).Estimate(view_graph, recon).success)
print(pt.sfm.IncrementalReconstructionEstimator(options).Estimate(view_graph, recon).success)
```

</details>

<details>
<summary><b>Stereo rig with metric scale</b></summary>

The known baseline fixes the scale of the reconstruction. See [Camera rigs](https://urbste.github.io/pyTheiaSfM/rigs/).

```python
rig = pt.sfm.CameraRig("stereo")
offsets = {"left": -0.1, "right": 0.1}  # sensor positions in the rig frame, in metres
sensors = {name: rig.AddSensor(name, np.array([x, 0.0, 0.0]), np.zeros(3))
           for name, x in offsets.items()}
rig_recon = pt.sfm.Reconstruction()
rig_id = rig_recon.AddCameraRig(rig)

observations = []
for k in range(6):  # six synchronized captures
    body = np.array([0.4 * k - 1.0, 0.1 * (-1) ** k, -5.0 + 0.2 * k])
    rig_recon.AddRigCapture(rig_id, float(k), {s: f"{n}{k}" for n, s in sensors.items()})
    for name, x in offsets.items():  # view ids are assigned in this order
        view_id = rig_recon.ViewIdFromName(f"{name}{k}")
        rig_recon.MutableView(view_id).SetCameraIntrinsicsPrior(prior)
        p = points - (body + [x, 0, 0])
        observations.append(1000 * p[:, :2] / p[:, 2:] + [640, 480]
                            + rng.normal(0, 0.5, (500, 2)))
pt.sfm.SetCameraIntrinsicsFromPriors(rig_recon)

graph, builder = pt.sfm.ViewGraph(), pt.sfm.TrackBuilder(3, 30)
for (i, j), pairs in match_all(observations).items():
    ok, two_view, inliers = pt.sfm.EstimateTwoViewInfo(
        pt.sfm.EstimateTwoViewInfoOptions(), prior, prior, pairs)
    if ok:
        graph.AddEdge(i, j, two_view)
        for k in inliers:
            builder.AddFeatureCorrespondence(i, pairs[k].feature1, j, pairs[k].feature2)
builder.BuildTracks(rig_recon)

rig_options = pt.sfm.GlobalRigReconstructorOptions()
print(pt.sfm.GlobalRigReconstructor(rig_options).Estimate(graph, rig_recon).success)
left, right = (rig_recon.View(rig_recon.ViewIdFromName(n)).Camera().GetPosition()
               for n in ("left0", "right0"))
print(f"baseline: {np.linalg.norm(left - right):.3f} m")
```

</details>

<details>
<summary><b>Export to COLMAP, Nerfstudio and PLY</b></summary>

```python
import os

os.makedirs("colmap", exist_ok=True)
pt.io.WriteColmapFiles(recon, "colmap", binary=True)
pt.io.WriteNerfStudio("images", recon, 16, "transforms.json")  # image folder, AABB scale
pt.io.WritePlyFile("points.ply", recon, (255, 255, 255), 2)    # camera colour, min. views
pt.io.WriteReconstruction(recon, "scene.recon")
```

pyTheia also reads COLMAP and OpenMVG reconstructions ([importers](https://urbste.github.io/pyTheiaSfM/importers/)), prepares input for Gaussian splatting ([export](https://urbste.github.io/pyTheiaSfM/export/)), has a [browser viewer](https://urbste.github.io/pyTheiaSfM/viewer/) and a `pytheia` [command line tool](https://urbste.github.io/pyTheiaSfM/cli/):

```bash
pytheia info scene.recon
pytheia view scene.recon --html scene.html
```

</details>

More scripts, including real images and learned matchers: [pyexamples](https://github.com/urbste/pyTheiaSfM/tree/master/pyexamples), [examples](https://github.com/urbste/pyTheiaSfM/tree/master/examples).

## What is included

| Camera model | Typical use |
|---|---|
| `PINHOLE`, `PINHOLE_RADIAL_TANGENTIAL`, `FULL_OPENCV` | Perspective lenses, OpenCV calibrations |
| `FISHEYE`, `RADIAL_FISHEYE`, `THIN_PRISM_FISHEYE`, `RAD_TAN_THIN_PRISM_FISHEYE` | Fisheye lenses |
| `DOUBLE_SPHERE`, `EXTENDED_UNIFIED`, `FOV` | Wide-angle lenses |
| `DIVISION_UNDISTORTION` | One-parameter radial distortion |
| `ORTHOGRAPHIC` | Orthographic projection |

Parameters and conventions: [Camera models](https://urbste.github.io/pyTheiaSfM/cameras/).

| Task | What you can use |
|---|---|
| SfM | [Global](https://urbste.github.io/pyTheiaSfM/global_pose_estimation/), incremental, hybrid, [initialization-free](https://urbste.github.io/pyTheiaSfM/init_free/), [rig](https://urbste.github.io/pyTheiaSfM/rigs/) (global and incremental) |
| Absolute pose | P3P, SQPnP, DLS, MLPnP, P4P with focal length (and radial distortion), known orientation |
| Relative pose | 5/7/8-point, homography, known rotation axis, monocular depth, generalized (rig) |
| Robust estimation | RANSAC, PROSAC, LMedS, local optimization ([RANSAC](https://urbste.github.io/pyTheiaSfM/ransac/)) |
| Alignment | Umeyama, Sim(3) between reconstructions, [pose graph](https://urbste.github.io/pyTheiaSfM/cross_run_alignment/) |

## Pipeline

1. **Matches** (yours).
2. **Two-view geometry:** 5/7/8-point, homography, monodepth.
3. **View graph and tracks.**
4. **Rotation averaging:** L1-L2, nonlinear, linear, Lagrange dual, hybrid.
5. **Positions:** LUD, linear triplet, nonlinear, LiGT, ART, GLOMAP.
6. **Triangulation.**
7. **Bundle adjustment.**

Incremental SfM goes from the view graph to triangulation and skips steps 4 and 5. The initialization-free route (experimental) goes from the view graph to bundle adjustment.

## Documentation and contributing

- [Manual](https://urbste.github.io/pyTheiaSfM/), [API reference](https://urbste.github.io/pyTheiaSfM/api/) and [usage guide](https://urbste.github.io/pyTheiaSfM/agent_usage/)
- [Differences to TheiaSfM](https://urbste.github.io/pyTheiaSfM/differences/)
- [Release notes](https://urbste.github.io/pyTheiaSfM/releases/): the interfaces still change between releases.

Issues and pull requests are welcome on [GitHub](https://github.com/urbste/pyTheiaSfM/issues). See [Contributing](https://urbste.github.io/pyTheiaSfM/contributions/) and [AGENTS.md](https://github.com/urbste/pyTheiaSfM/blob/master/AGENTS.md).

## Citation

If you use pyTheia in academic work, please cite TheiaSfM:

```bibtex
@misc{theia-manual,
  author = {Chris Sweeney},
  title = {Theia Multiview Geometry Library: Tutorial \& Reference},
  howpublished = "\url{http://theia-sfm.org}",
}
```

Please also cite the original papers of the algorithms you use ([bibliography](https://urbste.github.io/pyTheiaSfM/bibliography/)).

## Licence

New BSD (BSD-3-Clause), see [license.txt](https://github.com/urbste/pyTheiaSfM/blob/master/license.txt) and [third-party code](https://urbste.github.io/pyTheiaSfM/license/).

## Acknowledgements

pyTheiaSfM includes solvers and refiners adapted from [PoseLib](https://github.com/PoseLib/PoseLib) by Viktor Larsson and contributors, under the BSD-3-Clause license ([POSELIB_LICENSE.txt](https://github.com/urbste/pyTheiaSfM/blob/master/docs/licenses/POSELIB_LICENSE.txt)). The adapted algorithms are described in:

* D. Nistér, "An Efficient Solution to the Five-Point Relative Pose Problem", IEEE TPAMI, 2004.
* Y. Ding, V. Larsson, et al., "RePoseD: Efficient Relative Pose Estimation With Known Depth Information", ICCV 2025.
