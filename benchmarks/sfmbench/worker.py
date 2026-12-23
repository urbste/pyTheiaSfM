"""One job in a fresh process: ``python -I worker.py job.json``.

Jobs: prepare, frontend, pytheia, colmap, convert_openmvg. Each writes its
phase timings to job["result"]. The pytheia job never imports pycolmap, so the
two C++ libraries are not loaded into one process.
"""
import json
import shutil
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


class Phases(dict):
    def __call__(self, name):
        phases = self

        class Timer:
            def __enter__(self):
                self.t = time.perf_counter()

            def __exit__(self, *exc):
                phases[name] = phases.get(name, 0.0) + time.perf_counter() - self.t

        return Timer()


# ----------------------------------------------------------------- data ------

def prepare(job, phase):
    """Resample all images of a scene to one shared pinhole camera."""
    from PIL import Image

    from sfmbench.colmap_text import read_images, write_images

    scene, out = Path(job["scene_dir"]), Path(job["out"])
    calib = scene / "dslr_calibration_undistorted"
    cameras = {}
    for ln in (calib / "cameras.txt").read_text().splitlines():
        t = ln.split()
        if t and not ln.startswith("#"):
            assert t[1] == "PINHOLE", t[1]
            cameras[t[0]] = (int(t[2]), int(t[3]), *map(float, t[4:8]))
    heads = [ln for ln in (calib / "images.txt").read_text().splitlines()
             if not ln.startswith("#")][0::2]
    files = {}
    for ln in heads:
        t = ln.split()
        if t:
            files[Path(t[9]).name] = (t[9], cameras[t[8]])

    # Field of view shared by all cameras, in normalized image coordinates.
    cams = [c for _, c in files.values()]
    xmin = max(-cx / fx for w, h, fx, fy, cx, cy in cams)
    xmax = min((w - cx) / fx for w, h, fx, fy, cx, cy in cams)
    ymin = max(-cy / fy for w, h, fx, fy, cx, cy in cams)
    ymax = min((h - cy) / fy for w, h, fx, fy, cx, cy in cams)
    edge = job["long_edge"]
    f = edge / max(xmax - xmin, ymax - ymin)
    width, height = int((xmax - xmin) * f + 1e-6), int((ymax - ymin) * f + 1e-6)
    K = dict(width=width, height=height, fx=f, fy=f, cx=-xmin * f, cy=-ymin * f)

    tmp = out.with_name(out.name + ".partial")
    shutil.rmtree(tmp, ignore_errors=True)
    (tmp / "images").mkdir(parents=True)
    for name, (rel, (w, h, fx, fy, cx, cy)) in sorted(files.items()):
        x0, y0 = max(cx + xmin * fx, 0.0), max(cy + ymin * fy, 0.0)
        x1, y1 = min(x0 + width / f * fx, w), min(y0 + height / f * fy, h)
        with Image.open(scene / "images" / rel) as image:
            assert image.size == (w, h), (name, image.size)
            image.resize((width, height), Image.LANCZOS, box=(x0, y0, x1, y1)).save(
                tmp / "images" / name, quality=job["jpeg_quality"])
    (tmp / "K.json").write_text(json.dumps(K))
    # K.txt for openMVG, which puts the centre of the top-left pixel at (0, 0).
    (tmp / "K.txt").write_text(
        f"{f} 0 {K['cx'] - 0.5}\n0 {f} {K['cy'] - 0.5}\n0 0 1\n")
    write_images(tmp / "gt", read_images(calib))
    tmp.rename(out)


def frontend(job, phase):
    """pycolmap SIFT + exhaustive matching; export a tool-neutral match set."""
    import pycolmap

    data, out = Path(job["data"]), Path(job["out"])
    out.mkdir(parents=True, exist_ok=True)
    db_path = out / "database.db"
    db_path.unlink(missing_ok=True)
    K = json.loads((data / "K.json").read_text())

    reader = pycolmap.ImageReaderOptions()
    reader.camera_model = "PINHOLE"
    reader.camera_params = ",".join(repr(K[k]) for k in ("fx", "fy", "cx", "cy"))
    extraction = pycolmap.FeatureExtractionOptions()
    extraction.num_threads = min(job["threads"], job["max_extraction_threads"])
    extraction.use_gpu = False
    extraction.sift.max_num_features = job["max_num_features"]
    with phase("features_s"):
        pycolmap.extract_features(db_path, data / "images",
                                  camera_mode=pycolmap.CameraMode.SINGLE,
                                  reader_options=reader, extraction_options=extraction,
                                  device=pycolmap.Device.cpu)
    matching = pycolmap.FeatureMatchingOptions()
    matching.num_threads = job["threads"]
    matching.use_gpu = False
    verification = pycolmap.TwoViewGeometryOptions()
    verification.ransac.random_seed = job["seed"]
    with phase("matching_s"):
        pycolmap.match_exhaustive(db_path, matching_options=matching,
                                  verification_options=verification,
                                  device=pycolmap.Device.cpu)

    with phase("export_s"):
        export_matches(pycolmap, db_path, K, out / "matches.npz")


def export_matches(pycolmap, db_path, K, path):
    db = pycolmap.Database.open(db_path)
    cameras = db.read_all_cameras()
    assert len(cameras) == 1 and cameras[0].has_prior_focal_length
    camera = cameras[0]
    images = sorted(db.read_all_images(), key=lambda im: im.name)
    index = {im.image_id: i for i, im in enumerate(images)}
    keypoints = [np.asarray(db.read_keypoints(im.image_id))[:, :2] for im in images]

    pairs, offsets, matches, rotations, translations = [], [0], [], [], []
    for pair_id, geometry in zip(*db.read_two_view_geometries()):
        inliers = np.asarray(geometry.inlier_matches)
        if len(inliers) == 0:
            continue
        id1, id2 = pycolmap.pair_id_to_image_pair(pair_id)
        i, j = index[id1], index[id2]
        ok = pycolmap.estimate_two_view_geometry_pose(
            camera, keypoints[i], camera, keypoints[j], geometry)
        pose = geometry.cam2_from_cam1 if ok else None
        R = pose.rotation.matrix() if pose else np.full((3, 3), np.nan)
        t = np.array(pose.translation) if pose else np.full(3, np.nan)
        if i > j:  # store every pair with first < second
            i, j, inliers = j, i, inliers[:, ::-1]
            R, t = R.T, -R.T @ t
        pairs.append((i, j))
        matches.append(inliers)
        offsets.append(offsets[-1] + len(inliers))
        rotations.append(R)
        translations.append(t)
    db.close()
    np.savez(path, names=np.array([im.name for im in images]),
             K=np.array([K[k] for k in ("width", "height", "fx", "fy", "cx", "cy")]),
             num_keypoints=np.array([len(k) for k in keypoints]),
             keypoints=np.concatenate(keypoints), pairs=np.array(pairs).reshape(-1, 2),
             offsets=np.array(offsets), matches=np.concatenate(matches),
             R=np.array(rotations), t=np.array(translations))


def load_matches(path):
    with np.load(path) as z:
        data = {k: z[k] for k in z.files}
    data["keypoints"] = np.split(data["keypoints"], np.cumsum(data["num_keypoints"])[:-1])
    return data


# ----------------------------------------------------------------- tools -----

def pytheia_job(job, phase):
    sys.path.insert(0, job["pytheia_path"])
    with phase("import_s"):
        import pytheia as pt
        from scipy.spatial.transform import Rotation

    with phase("read_s"):
        data = load_matches(job["matches"])
    names, keypoints = data["names"], data["keypoints"]
    width, height, fx, fy, cx, cy = data["K"]
    pairs, offsets, matches = data["pairs"], data["offsets"], data["matches"]
    threads = job["threads"]

    with phase("convert_s"):
        prior = pt.sfm.CameraIntrinsicsPrior()
        prior.focal_length.value = [fx]
        prior.aspect_ratio.value = [fy / fx]
        prior.principal_point.value = [cx, cy]
        prior.image_width, prior.image_height = int(width), int(height)
        prior.camera_intrinsics_model_type = "PINHOLE"
        recon = pt.sfm.Reconstruction()
        view_ids = []
        for i, name in enumerate(names):
            vid = recon.AddView(str(name), 0, float(i))
            recon.MutableView(vid).SetCameraIntrinsicsPrior(prior)
            view_ids.append(vid)
        pt.sfm.SetCameraIntrinsicsFromPriors(recon)
        pts1 = np.concatenate([keypoints[i][matches[a:b, 0]] for (i, j), a, b
                               in zip(pairs, offsets[:-1], offsets[1:])])
        pts2 = np.concatenate([keypoints[j][matches[a:b, 1]] for (i, j), a, b
                               in zip(pairs, offsets[:-1], offsets[1:])])

    infos = []
    with phase("two_view_s"):
        if job["two_view"] == "own":
            bulk = pt.sfm.BulkEstimateTwoViewInfo(
                offsets.astype(np.uint64), pts1, pts2, prior, prior,
                pt.sfm.EstimateTwoViewInfoOptions(), num_threads=threads)
            success = bulk["success"]
            rotations, positions = bulk["orientations"], bulk["positions"]
            num_inliers = np.diff(bulk["inlier_offsets"].astype(np.int64))
        else:
            success = ~np.isnan(data["R"]).any(axis=(1, 2))
            R = np.where(success[:, None, None], data["R"], np.eye(3))
            rotations = Rotation.from_matrix(R).as_rotvec()
            positions = -np.einsum("nij,ni->nj", R, np.nan_to_num(data["t"]))
            positions /= np.maximum(np.linalg.norm(positions, axis=1), 1e-12)[:, None]
            num_inliers = np.diff(offsets)
        for k in range(len(pairs)):
            if not success[k]:
                continue
            info = pt.sfm.TwoViewInfo()
            info.focal_length_1 = info.focal_length_2 = fx
            info.rotation_2 = rotations[k]
            info.position_2 = positions[k]
            info.num_verified_matches = int(num_inliers[k])
            infos.append((k, info))

    with phase("convert_s"):
        view_graph = pt.sfm.ViewGraph()
        builder = pt.sfm.TrackBuilder(job["min_track_length"], job["max_track_length"])
        features = [None] * len(names)
        for i, kp in enumerate(keypoints):
            features[i] = [pt.sfm.Feature(p) for p in kp.astype(np.float64)]
        for k, info in infos:
            i, j = pairs[k]
            view_graph.AddEdge(view_ids[i], view_ids[j], info)
            for a, b in matches[offsets[k]:offsets[k + 1]]:
                builder.AddFeatureCorrespondence(view_ids[i], features[i][a],
                                                 view_ids[j], features[j][b])

    options = pt.sfm.ReconstructionEstimatorOptions()
    options.num_threads = threads
    options.intrinsics_to_optimize = (
        pt.sfm.OptimizeIntrinsicsType.NONE if job["intrinsics"] == "fixed"
        else pt.sfm.OptimizeIntrinsicsType.FOCAL_LENGTH)
    with phase("tracks_s"):
        builder.BuildTracks(recon)
    estimator = {"global": pt.sfm.GlobalReconstructionEstimator,
                 "incremental": pt.sfm.IncrementalReconstructionEstimator}[job["engine"]]
    with phase("estimate_s"):
        summary = estimator(options).Estimate(view_graph, recon)
    phase["mapping_s"] = phase["two_view_s"] + phase["tracks_s"] + phase["estimate_s"]
    if not summary.success:
        raise RuntimeError("pyTheia estimator reported failure")
    with phase("write_s"):
        Path(job["model"]).mkdir(parents=True, exist_ok=True)
        pt.io.WriteColmapFiles(recon, job["model"])


def colmap_job(job, phase):
    with phase("import_s"):
        import pycolmap

    model = Path(job["model"])
    model.mkdir(parents=True, exist_ok=True)
    db_path = model.parent / "database.db"
    with phase("convert_s"):
        shutil.copy(job["database"], db_path)
    fixed = job["intrinsics"] == "fixed"
    threads = job["threads"]

    # Reading alone, measured separately: the mapping calls read the database
    # themselves, so this is subtracted from their duration below.
    with phase("read_s"):
        db = pycolmap.Database.open(db_path)
        pycolmap.DatabaseCache.create(db, pycolmap.DatabaseCacheOptions())
        db.close()

    if job["engine"] == "global":
        options = pycolmap.GlobalPipelineOptions()
        options.num_threads = threads
        options.mapper.num_threads = threads
        options.mapper.global_positioning.use_gpu = False
        ba = options.mapper.bundle_adjustment
        ba.ceres.use_gpu = False
        ba.refine_focal_length = not fixed
        ba.refine_principal_point = False
        ba.refine_extra_params = not fixed
        run = pycolmap.global_mapping
    else:
        options = pycolmap.IncrementalPipelineOptions()
        options.num_threads = threads
        options.mapper.num_threads = threads
        options.ba_use_gpu = False
        options.ba_refine_focal_length = not fixed
        options.ba_refine_principal_point = False
        options.ba_refine_extra_params = not fixed
        options.mapper.abs_pose_refine_focal_length = not fixed
        options.mapper.abs_pose_refine_extra_params = not fixed
        run = pycolmap.incremental_mapping
    with phase("call_s"):
        models = run(db_path, job["images"], model.parent / "sparse", options)
    phase["mapping_s"] = max(phase["call_s"] - phase["read_s"], 0.0)
    if not models:
        raise RuntimeError("COLMAP produced no reconstruction")
    phase["num_models"] = len(models)
    with phase("write_s"):
        max(models.values(), key=lambda r: r.num_reg_images()).write_text(model)


def convert_openmvg(job, phase):
    """The shared match set as an OMVG dataset (openmvg-sfm --matches)."""
    sys.path.insert(0, job["omvg_reference"])
    import omvg

    with phase("read_s"):
        data = load_matches(job["matches"])
    with phase("convert_s"):
        names, keypoints = data["names"], data["keypoints"]
        width, height, fx, fy, cx, cy = data["K"]
        n = len(names)
        source = "calibration" if job["intrinsics"] == "fixed" else "metadata"
        counts = data["num_keypoints"]
        per_pair = np.diff(data["offsets"])
        all_kp = np.concatenate(keypoints).astype(np.float64) - 0.5
        tables = {
            "cameras": {"id": [0], "model": ["PINHOLE"], "width": [int(width)],
                        "height": [int(height)], "fx": [fx], "fy": [fy],
                        "cx": [cx - 0.5], "cy": [cy - 0.5],
                        "intrinsics_source": [source]},
            "views": {"id": np.arange(n), "camera_id": np.zeros(n, np.int64),
                      "pose_id": np.arange(n), "image": [str(s) for s in names]},
            "keypoints": {
                "view_id": np.repeat(np.arange(n), counts),
                "feature": np.concatenate([np.arange(c) for c in counts]).astype(np.int32),
                "x": all_kp[:, 0], "y": all_kp[:, 1]},
            "matches": {
                "view_first": np.repeat(data["pairs"][:, 0], per_pair),
                "view_second": np.repeat(data["pairs"][:, 1], per_pair),
                "feature_first": data["matches"][:, 0].astype(np.int32),
                "feature_second": data["matches"][:, 1].astype(np.int32)},
        }
        shutil.rmtree(job["out"], ignore_errors=True)
        omvg.write(job["out"], tables, profiles=["dataset"])


JOBS = {"prepare": prepare, "frontend": frontend, "pytheia": pytheia_job,
        "colmap": colmap_job, "convert_openmvg": convert_openmvg}


def main():
    job = json.loads(Path(sys.argv[1]).read_text())
    phase = Phases()
    try:
        JOBS[job["kind"]](job, phase)
    finally:
        Path(job["result"]).write_text(json.dumps(phase))


if __name__ == "__main__":
    main()
