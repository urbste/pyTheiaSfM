# Structure-from-motion benchmark

pyTheia against COLMAP's global mapper (GLOMAP), COLMAP's incremental mapper and
OpenMVG-rs, on the ETH3D high-resolution multi-view training scenes.

The published results are in [results/report.md](results/report.md), with the raw
data of every run next to it. Files named `*-smoke.json`, and everything
`report.py` labels **PRELIMINARY**, test the harness and are not results.

## Same features and matches for every tool

The benchmark compares the SfM pipelines, not feature extractors. pycolmap extracts SIFT features and matches all pairs on
the CPU, once per scene and repetition. In each repetition every tool receives
the same keypoints, the same verified inlier matches and the same intrinsics.
The repetitions use different (recorded) seeds for the geometric verification,
so their spread includes the variation of the input, not only of the mapper.
Timed: from matches to poses and points. Reading files and converting them to the tool's input are separate
columns.

| tool | input | two-view geometry it re-estimates |
|---|---|---|
| pyTheia global, incremental | tool-neutral `.npz` | relative poses, from the shared inliers (LO-RANSAC, 5-point); counted as mapping time. `two_view = "colmap"` uses COLMAP's instead |
| COLMAP global (GLOMAP) | the COLMAP database (`two_view_geometries`) | none estimated robustly again: relative poses are decomposed from the stored matrices |
| COLMAP incremental | the COLMAP database | initial pair and image registration only |
| OpenMVG-rs global, incremental | OMVG dataset (`openmvg-sfm --matches`) | verifies all pairs again (the shared inliers are its putative matches); counted as mapping time |

The COLMAP mappers therefore use verification work done in the (untimed) front
end, which pyTheia and OpenMVG-rs partly repeat inside their timed part. The
"two-view" column shows how much. The match set is also COLMAP's own: it may suit
COLMAP's mappers best.

**Optional: images to poses** (`--tracks b`, track "b" in the result files). It is
not part of the published comparison, because it mostly measures the feature
extractor. Each tool runs with its default front end, from the same images and intrinsics. pyTheia has no feature extractor, so it uses the pycolmap
SIFT front end. One front-end run per scene and repetition is shared by pyTheia
and both COLMAP mappers; its time and memory count for each of them. OpenMVG-rs
uses its own ALP detector and HNSW matcher.

OpenMVG-rs always runs as its command line program `openmvg-sfm`, built from the tagged
source with the repository's release profile, not the PyPI wheel: the Python
`reconstruct()` call accepts no external matches and reports no phase timings.

## Data and camera model

ETH3D's undistorted DSLR images with their COLMAP-format ground truth
(<https://www.eth3d.net/datasets>). Some scenes have several, slightly different,
pinhole cameras, and not every tool can be given several. All images are therefore
resampled once to one common pinhole camera (crop to the shared field of view,
long edge `long_edge`, Lanczos). This changes intrinsics only, not poses. All
tools read these files. OpenMVG-rs's default front end reduces them further to
1600 px; COLMAP's SIFT works at up to 3200 px.

`intrinsics = "fixed"` (default) keeps the ground-truth K constant everywhere.
`"refine"` lets every tool optimize the focal length (COLMAP and pyTheia: not the
principal point). With `--tracks b`, OpenMVG-rs keeps a `K.txt` calibration fixed in
both modes.

**Licence of the data:** "The data provided here is licensed under the Creative
Commons Attribution-NonCommercial-ShareAlike 4.0 International License"
(<https://www.eth3d.net>). It is not stored in this repository. Publishing images
or point clouds of these scenes requires attribution and is limited to
non-commercial use under the same licence.

## Metrics

One implementation (`evaluate.py`) for all tools, from COLMAP text models.

- registered images / total
- AUC of the pose error at 1°, 3°, 5° over all image pairs: the error of a pair
  is the larger of the relative rotation error and the translation direction
  error; pairs with an unregistered image count as failures. Exact area under the
  recall curve.
- median rotation and camera centre error after a robust Sim(3) alignment
  (registered images only)
- number of points and mean track length (each tool filters points differently,
  so these are descriptive, not a score)
- wall time; peak RSS of the process and its children. pyTheia and COLMAP are
  driven from Python, so their memory and process time include the interpreter
  and their Python bindings; OpenMVG-rs is a native binary.

## Fairness rules

- Same thread count for all (default: physical cores), and each process is pinned
  to that many physical cores.
- No GPU: `CUDA_VISIBLE_DEVICES=""`, GPU options off, and the pycolmap wheel has
  no CUDA.
- Default parameters of every tool except those listed in `config.toml` or here:
  thread counts (at most 4 for COLMAP's SIFT, which needs about 1.9 GB per thread
  and would swap with more), intrinsics mode, pyTheia's track length limits (the defaults of
  its C++ `ReconstructionBuilder`). Nothing is tuned per scene. pyTheia's
  `num_threads` defaults to 1 and is set like the others.
- One process at a time, fresh for every run, random order, timeouts.
- At least 3 repetitions; median and range are reported. Failures are shown as
  failures and score zero.
- The run refuses to start if the 1 minute load average exceeds `max_load`.
  Between runs it samples the CPU use of the machine, waits while it exceeds
  `max_busy_percent`, and marks the run invalid if it does not drop. Runs made
  with `--allow-busy` or `--smoke` are always invalid.
- Versions, CPU, governor, load, build flags and command lines are in the result
  file.

## Limits

- **pyTheia was developed on these scenes.** All 13 were used to find errors in pyTheia 2.0
  and to choose its defaults: how often and how precisely incremental SfM adjusts,
  the MAGSAC++ scoring, the fallback for view graphs which are not parallel
  rigid (designed on meadow), and when weakly connected images are added
  (values chosen on meadow). The defaults are the same for every scene. The
  other tools had no such treatment here, so pyTheia may do relatively worse
  on other data. None of these scenes is an independent test.
- One dataset of 13 small scenes (14 to 76 images), indoor and outdoor, DSLR.
  Nothing here says how the tools scale to thousands of images, or behave on
  video or unordered internet photos.
- Exhaustive matching only.
- pyTheia is a wheel of 2.0.0 built on 2026-12-24 with the release settings. Later
  fixes to 2.0.0, among them the choice of the first image pair and of the position
  estimator, are not in the published numbers. COLMAP is the PyPI wheel, and OpenMVG-rs is built from source (details in the results). Different compiler flags and linear algebra
  libraries affect the times.
- COLMAP's mapping time is the duration of the mapping call minus a separately
  measured database read (which also builds its correspondence graph). The
  database is read inside the call. Likewise, adding the correspondences to
  pyTheia's `TrackBuilder` counts as conversion. OpenMVG-rs's reading cannot be
  separated and is part of its mapping time.
- ETH3D ground truth was itself obtained with the help of SfM tooling and laser
  scans; errors near its accuracy are not meaningful.

## PoSDK is not included

[PoSDK](https://github.com/pose-only-vision/PoSDK) was considered and not
installed (checked 2026-12-22):

- Its licence says "PoCore computation engine is licensed separately under
  closed-source terms. Use of PoCore requires compliance with its own license
  agreement." We found no text of that agreement, so we could not tell whether
  benchmarking is allowed.
- The current release (v3.0.0) is for macOS only ("The Linux (x86_64 AppImage)
  edition is coming soon") and verifies a licence at first start. The only Linux
  binaries are the v1.0.0 `po_core` libraries of November 2025; measuring those
  would not represent PoSDK.

The licence does not forbid benchmarking; it requires citing PoSDK in
publications and a separate licence for commercial use, which includes "Use in
commercial research and development". We are happy to add PoSDK once its authors
or a published PoCore licence make the terms clear.

## Reproduce

Linux, CPython 3.12, about 15 GB of disk, Rust 1.97 or newer for OpenMVG-rs.

```bash
WORK=/path/to/work                       # outside the repository
python3.12 -m venv $WORK/venv && . $WORK/venv/bin/activate
pip install -r benchmarks/requirements.txt

# OpenMVG-rs command line (the only interface that takes external matches)
git clone https://github.com/openMVG/openmvg-rs $WORK/src/openmvg-rs
git -C $WORK/src/openmvg-rs checkout 1265ef1d      # release 0.2.0
CARGO_TARGET_DIR=$WORK/rust/target cargo build --release --locked \
    -p openmvg-cli --bin openmvg-sfm --manifest-path $WORK/src/openmvg-rs/Cargo.toml

python benchmarks/fetch.py --root $WORK/data/eth3d --all

# pyTheia: --pytheia-path is the directory that contains the `pytheia` package
python benchmarks/run.py --work $WORK --pytheia-path /path/to/site-packages
python benchmarks/report.py benchmarks/results/<time>.json
python -m pytest benchmarks/tests
```

For a final measurement: idle machine, `performance` governor, mains power,
nothing else running. Quick harness test:

```bash
python benchmarks/run.py --work $WORK --scenes pipes --long-edge 1600 \
    --threads 4 --repetitions 1 --smoke --allow-busy
```

If you maintain one of these libraries and see it used wrongly or unfavourably,
please open an issue.
