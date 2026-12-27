"""Tests for native variable-intrinsics Schur BA across all 11 camera models."""

import os
import subprocess
import sys

import numpy as np
import pytest

pt = pytest.importorskip("pytheia")

ALL_MODELS = [
    pt.sfm.CameraIntrinsicsModelType.PINHOLE,
    pt.sfm.CameraIntrinsicsModelType.PINHOLE_RADIAL_TANGENTIAL,
    pt.sfm.CameraIntrinsicsModelType.FISHEYE,
    pt.sfm.CameraIntrinsicsModelType.FOV,
    pt.sfm.CameraIntrinsicsModelType.DIVISION_UNDISTORTION,
    pt.sfm.CameraIntrinsicsModelType.DOUBLE_SPHERE,
    pt.sfm.CameraIntrinsicsModelType.EXTENDED_UNIFIED,
    pt.sfm.CameraIntrinsicsModelType.FULL_OPENCV,
    pt.sfm.CameraIntrinsicsModelType.RADIAL_FISHEYE,
    pt.sfm.CameraIntrinsicsModelType.THIN_PRISM_FISHEYE,
    pt.sfm.CameraIntrinsicsModelType.RAD_TAN_THIN_PRISM_FISHEYE,
]


def _make_camera_template(model_type):
    cam = pt.sfm.Camera(model_type)
    cam.SetImageSize(960, 720)
    cam.SetFocalLength(520.0)
    cam.SetPrincipalPoint(480.0, 360.0)
    intr = cam.CameraIntrinsics()
    if model_type == pt.sfm.CameraIntrinsicsModelType.PINHOLE:
        intr.SetParameter(5, -0.08)
        intr.SetParameter(6, 0.01)
    elif model_type == pt.sfm.CameraIntrinsicsModelType.PINHOLE_RADIAL_TANGENTIAL:
        intr.SetParameter(5, -0.08)
        intr.SetParameter(6, 0.01)
        intr.SetParameter(8, 0.001)
        intr.SetParameter(9, -0.001)
    elif model_type == pt.sfm.CameraIntrinsicsModelType.FISHEYE:
        intr.SetParameter(5, -0.03)
        intr.SetParameter(6, 0.005)
    elif model_type == pt.sfm.CameraIntrinsicsModelType.FOV:
        intr.SetParameter(4, 0.7)
    elif model_type == pt.sfm.CameraIntrinsicsModelType.DIVISION_UNDISTORTION:
        intr.SetParameter(4, -1.0e-6)
    elif model_type == pt.sfm.CameraIntrinsicsModelType.DOUBLE_SPHERE:
        intr.SetParameter(5, -0.15)
        intr.SetParameter(6, 0.55)
    elif model_type == pt.sfm.CameraIntrinsicsModelType.EXTENDED_UNIFIED:
        intr.SetParameter(5, 0.6)
        intr.SetParameter(6, 1.05)
    elif model_type == pt.sfm.CameraIntrinsicsModelType.FULL_OPENCV:
        intr.SetParameter(4, -0.06)
        intr.SetParameter(5, 0.01)
    elif model_type == pt.sfm.CameraIntrinsicsModelType.RADIAL_FISHEYE:
        intr.SetParameter(4, -0.04)
        intr.SetParameter(5, 0.005)
    elif model_type == pt.sfm.CameraIntrinsicsModelType.THIN_PRISM_FISHEYE:
        intr.SetParameter(4, -0.04)
        intr.SetParameter(5, 0.005)
    elif model_type == pt.sfm.CameraIntrinsicsModelType.RAD_TAN_THIN_PRISM_FISHEYE:
        intr.SetParameter(4, -0.04)
        intr.SetParameter(5, 0.005)
    return cam


def _build_scene(model_type, num_cams=10, pts_per_view=20, shared_group=True, seed=11):
    rng = np.random.default_rng(seed)
    recon = pt.sfm.Reconstruction()
    tmpl = _make_camera_template(model_type)

    vids = []
    for i in range(num_cams):
        gid = 0 if shared_group else i
        vid = recon.AddView(f"v{i}.jpg", gid, float(i))
        vids.append(vid)
        v = recon.MutableView(vid)
        v.SetIsEstimated(True)
        if not shared_group or i == 0:
            v.MutableCamera().DeepCopy(tmpl)
        pos = np.array([0.4 * i, 0.15 * np.sin(0.3 * i), 0.1 * np.cos(0.2 * i)])
        aa = np.array([0.04 * np.sin(0.2 * i), 0.06 * np.cos(0.2 * i), 0.02 * np.sin(0.1 * i)])
        v.MutableCamera().SetPosition(pos)
        v.MutableCamera().SetOrientationFromAngleAxis(aa)

    # For shared_group, copy intrinsics from view 0 (they share the same group
    # in Theia, so setting intrinsics on view 0 already sets all of them).
    for i in range(num_cams - 2):
        ref_cam = recon.View(vids[i]).Camera()
        R_ref = ref_cam.GetOrientationAsRotationMatrix()
        c_ref = ref_cam.GetPosition()
        for _ in range(pts_per_view):
            pt_cam = np.array([rng.uniform(-2.5, 2.5), rng.uniform(-2.0, 2.0), rng.uniform(4.0, 10.0)])
            pt_w = R_ref.T @ pt_cam + c_ref
            tid = recon.AddTrack()
            tr = recon.MutableTrack(tid)
            tr.SetIsEstimated(True)
            p4 = np.array([pt_w[0], pt_w[1], pt_w[2], 1.0])
            tr.SetPoint(p4 / np.linalg.norm(p4))

            obs = 0
            for j in range(i, min(num_cams, i + 5)):
                depth, px = recon.View(vids[j]).Camera().ProjectPoint(tr.Point())
                if depth > 0.5 and 20 < px[0] < 940 and 20 < px[1] < 700:
                    noisy = px + rng.normal(0.0, 0.2, size=2)
                    recon.AddObservation(vids[j], tid, pt.sfm.Feature(noisy))
                    obs += 1
            if obs < 2:
                recon.RemoveTrack(tid)

    return recon, vids


def _perturb_with_intrinsics(recon, vids, shared_group=True, seed=99):
    rng = np.random.default_rng(seed)
    for idx, vid in enumerate(vids):
        v = recon.MutableView(vid)
        cam = v.MutableCamera()
        if idx > 1:
            cam.SetPosition(cam.GetPosition() + rng.normal(0.0, 0.03, size=3))
            cam.SetOrientationFromAngleAxis(
                cam.GetOrientationAsAngleAxis() + rng.normal(0.0, 0.008, size=3)
            )
        if not shared_group or idx == 0:
            cam.SetFocalLength(cam.FocalLength() * (1.0 + rng.uniform(-0.08, 0.08)))
    for tid in recon.TrackIds():
        tr = recon.MutableTrack(tid)
        p = tr.Point()
        p = p / p[3]
        p[:3] += rng.normal(0.0, 0.04, size=3)
        tr.SetPoint(p / np.linalg.norm(p))


def _clone_recon(src):
    dst = pt.sfm.Reconstruction()
    vid_map = {}
    seen_groups = set()
    for vid in src.ViewIds():
        v = src.View(vid)
        gid = src.CameraIntrinsicsGroupIdFromViewId(vid)
        nvid = dst.AddView(v.Name(), gid, v.GetTimestamp())
        vid_map[vid] = nvid
        nv = dst.MutableView(nvid)
        nv.SetIsEstimated(v.IsEstimated())
        cam = nv.MutableCamera()
        if gid not in seen_groups:
            seen_groups.add(gid)
            cam.DeepCopy(v.Camera())
        else:
            # Preserve the shared CameraIntrinsicsModel pointer for this group!
            cam.SetPosition(v.Camera().GetPosition())
            cam.SetOrientationFromAngleAxis(
                v.Camera().GetOrientationAsAngleAxis()
            )
            cam.SetImageSize(v.Camera().ImageWidth(), v.Camera().ImageHeight())
    for tid in src.TrackIds():
        tr = src.Track(tid)
        ntid = dst.AddTrack()
        ntr = dst.MutableTrack(ntid)
        ntr.SetIsEstimated(tr.IsEstimated())
        ntr.SetPoint(tr.Point())
        for vid in tr.ViewIds():
            feat = src.View(vid).GetFeature(tid)
            dst.AddObservation(vid_map[vid], ntid, feat)
    return dst


@pytest.mark.parametrize("model_type", ALL_MODELS)
@pytest.mark.parametrize("shared_group", [True, False])
def test_all_11_camera_models_native_var_intrinsics(model_type, shared_group):
    recon, vids = _build_scene(model_type, num_cams=8, pts_per_view=18, shared_group=shared_group)
    _perturb_with_intrinsics(recon, vids, shared_group=shared_group)

    r_fast = _clone_recon(recon)
    r_gen = _clone_recon(recon)

    def make_opts(backend):
        opts = pt.sfm.BundleAdjustmentOptions()
        opts.backend = backend
        opts.loss_function_type = pt.sfm.LossFunctionType.HUBER
        opts.robust_loss_width = 1.345
        opts.intrinsics_to_optimize = (
            pt.sfm.OptimizeIntrinsicsType.FOCAL_LENGTH_RADIAL_DISTORTION
        )
        opts.use_inner_iterations = False
        opts.max_num_iterations = 25
        opts.num_threads = 4
        return opts

    s_fast = pt.sfm.BundleAdjustReconstruction(
        make_opts(pt.sfm.BundleAdjustmentBackend.FAST_NATIVE), r_fast
    )
    s_gen = pt.sfm.BundleAdjustReconstruction(
        make_opts(pt.sfm.BundleAdjustmentBackend.GENERAL), r_gen
    )

    assert s_fast.success
    assert s_gen.success
    assert s_fast.initial_cost == pytest.approx(s_gen.initial_cost, rel=1e-4)
    assert s_fast.final_cost < 0.25 * s_fast.initial_cost
    # Fast native must match or beat general solver cost closely
    assert s_fast.final_cost <= s_gen.final_cost * 1.15 + 1.0


@pytest.mark.parametrize("shared_group", [True, False])
@pytest.mark.parametrize("mixed", [False, True])
def test_native_var_intrinsics_iterative_schur_pcg(shared_group, mixed):
    recon, vids = _build_scene(
        pt.sfm.CameraIntrinsicsModelType.PINHOLE,
        num_cams=12,
        pts_per_view=20,
        shared_group=shared_group,
        seed=23,
    )
    _perturb_with_intrinsics(recon, vids, shared_group=shared_group, seed=77)

    opts = pt.sfm.BundleAdjustmentOptions()
    opts.backend = pt.sfm.BundleAdjustmentBackend.FAST_NATIVE
    opts.linear_solver_type = pt.sfm.LinearSolverType.ITERATIVE_SCHUR
    opts.use_mixed_precision_solves = mixed
    opts.loss_function_type = pt.sfm.LossFunctionType.HUBER
    opts.robust_loss_width = 1.345
    opts.intrinsics_to_optimize = (
        pt.sfm.OptimizeIntrinsicsType.FOCAL_LENGTH_RADIAL_DISTORTION
    )
    opts.use_inner_iterations = False
    opts.max_num_iterations = 25
    opts.num_threads = 4

    s = pt.sfm.BundleAdjustReconstruction(opts, recon)
    assert s.success
    assert s.final_cost < 0.2 * s.initial_cost


# ---------------------------------------------------------------------------
# AVX2 against scalar. The solver reads THEIA_DISABLE_AVX2_BA once per process,
# so this file runs itself twice as a script.
# ---------------------------------------------------------------------------

# Distortion parameters by their index in the intrinsics of the model.
_DISTORTION = {
    "PINHOLE": {5: -0.03, 6: 0.004},
    "PINHOLE_RADIAL_TANGENTIAL": {5: -0.03, 6: 0.004, 7: -5e-4, 8: 1e-3, 9: -8e-4},
    "FISHEYE": {5: 0.02, 6: -0.003, 7: 4e-4, 8: -5e-5},
    "FOV": {4: 0.35},
    "DIVISION_UNDISTORTION": {4: -1.3e-7},
    "DOUBLE_SPHERE": {5: -0.2, 6: 0.55},
    "EXTENDED_UNIFIED": {5: 0.55, 6: 1.1},
    "FULL_OPENCV": dict(
        zip(range(4, 12), [-0.03, 0.004, 1e-3, -8e-4, -5e-4, 0.01, -1e-3, 1e-4])
    ),
    "RADIAL_FISHEYE": {4: 0.02, 5: -0.003},
    "THIN_PRISM_FISHEYE": dict(
        zip(range(4, 12), [0.02, -0.003, 1e-3, -8e-4, 4e-4, -5e-5, 6e-4, -4e-4])
    ),
    "RAD_TAN_THIN_PRISM_FISHEYE": dict(
        zip(
            range(4, 16),
            [0.02, -0.003, 4e-4, -5e-5, 6e-6, -1e-6]
            + [1e-3, -8e-4, 6e-4, -1e-4, -4e-4, 1e-4],
        )
    ),
}
_MODELS = list(_DISTORTION)
_LOSSES = ["TRIVIAL", "HUBER", "SOFTLONE", "CAUCHY", "ARCTAN", "TUKEY"]


def _simd_cases():
    cases = {}
    # "camera": one intrinsics group per camera (per camera LM). "model": one
    # group per model, "pairs": mixed group sizes (both shared border LM).
    for model in _MODELS:
        for groups in ("camera", "model"):
            cases[f"{groups}-{model}"] = dict(models=[model], groups=groups)
            cases[f"{groups}-all-{model}"] = dict(
                models=[model], groups=groups, optimize="ALL"
            )
    for groups in ("camera", "model"):
        for loss in _LOSSES:
            cases[f"{groups}-loss-{loss}"] = dict(
                models=["PINHOLE_RADIAL_TANGENTIAL"],
                groups=groups,
                loss=loss,
                cov=True,
                depth=True,
            )
        for optimize in (
            "FOCAL_LENGTH",
            "PRINCIPAL_POINTS",
            "ASPECT_RATIO",
            "RADIAL_DISTORTION",
            "FOCAL_LENGTH_DISTORTION",
        ):
            cases[f"{groups}-optimize-{optimize}"] = dict(
                models=["FULL_OPENCV"], groups=groups, optimize=optimize
            )
        cases[f"{groups}-mixed-models"] = dict(models=_MODELS, groups=groups)
        cases[f"{groups}-mixed-model-runs"] = dict(
            models=["PINHOLE"] * 7 + ["FISHEYE"] * 7, groups=groups
        )
        cases[f"{groups}-priors"] = dict(
            models=_MODELS,
            groups=groups,
            cov=True,
            depth=True,
            point_prior=True,
            camera_priors=True,
        )
        # Observations no model can project.
        for name, models in (
            ("division", ["DIVISION_UNDISTORTION"]),
            ("double-sphere", ["DOUBLE_SPHERE"]),
            ("mixed", ["DOUBLE_SPHERE", "DIVISION_UNDISTORTION"]),
        ):
            cases[f"{groups}-invalid-{name}"] = dict(
                models=models, groups=groups, invalid=True, cov=True, depth=True
            )
        for fix in ("position", "orientation"):
            cases[f"{groups}-fixed-{fix}"] = dict(
                models=["FOV"], groups=groups, depth=True, fix=fix
            )
        cases[f"{groups}-float"] = dict(
            models=["PINHOLE"], groups=groups, mixed=True, cov=True, depth=True
        )
        cases[f"{groups}-float-all-models"] = dict(
            models=_MODELS, groups=groups, mixed=True, optimize="ALL"
        )
        cases[f"{groups}-iterative"] = dict(
            models=["PINHOLE"],
            groups=groups,
            depth=True,
            linear_solver="ITERATIVE_SCHUR",
        )
        cases[f"{groups}-long-tracks"] = dict(
            models=["PINHOLE"],
            groups=groups,
            num_cams=90,
            per_start=2,
            long_tracks=True,
        )
        # More than one chunk of tracks.
        cases[f"{groups}-chunks"] = dict(
            models=["FISHEYE"], groups=groups, per_start=90
        )
    # Unprojectable observations in more than one chunk of tracks.
    for groups in ("camera", "model"):
        cases[f"{groups}-invalid-chunks"] = dict(
            models=["DOUBLE_SPHERE", "DIVISION_UNDISTORTION"],
            groups=groups,
            invalid=True,
            per_start=90,
        )
    cases["pairs"] = dict(models=_MODELS, groups="pairs", depth=True)
    cases["camera-block-sparse"] = dict(
        models=["DOUBLE_SPHERE"],
        groups="camera",
        num_cams=140,
        per_start=3,
        bandwidth=1,
    )
    cases["model-block-sparse"] = dict(
        models=["PINHOLE"],
        groups="model",
        num_cams=140,
        per_start=3,
        bandwidth=1,
    )
    return cases


def _simd_scene(
    models,
    groups,
    cov=False,
    depth=False,
    invalid=False,
    num_cams=14,
    per_start=8,
    long_tracks=False,
    point_prior=False,
    camera_priors=False,
    seed=5,
):
    """Tracks of 2 to 9 observations (and some longer than a block)."""
    rng = np.random.default_rng(seed)
    recon = pt.sfm.Reconstruction()
    vids = []
    used_groups = set()
    for i in range(num_cams):
        model = models[i % len(models)]
        gid = {"camera": i, "model": _MODELS.index(model), "pairs": i}[groups]
        if groups == "pairs" and i % len(models) < 4:
            gid = 100 + (i % len(models)) // 2
            model = models[(i % len(models)) // 2 * 2]
        vid = recon.AddView(f"{i}.jpg", gid, 0.1 * i)
        vids.append(vid)
        view = recon.MutableView(vid)
        view.SetIsEstimated(True)
        camera = view.MutableCamera()
        if gid not in used_groups:
            used_groups.add(gid)
            template = pt.sfm.Camera(
                getattr(pt.sfm.CameraIntrinsicsModelType, model)
            )
            template.SetImageSize(960, 720)
            template.SetFocalLength(460.0 + 0.5 * i)
            template.SetPrincipalPoint(481.0, 362.0)
            for index, value in _DISTORTION[model].items():
                template.CameraIntrinsics().SetParameter(index, value)
            camera.DeepCopy(template)
        step = 2.0 / num_cams
        position = np.array([step * i, 0.1 * np.sin(i), 0.05 * np.cos(i)])
        angle_axis = 0.04 * np.array([np.sin(i), np.cos(i), np.sin(0.5 * i)])
        camera.SetPosition(position)
        camera.SetOrientationFromAngleAxis(angle_axis)
        if camera_priors:
            view.SetPositionPrior(
                position + rng.normal(0.0, 0.02, size=3), 20.0 * np.eye(3)
            )
            view.SetOrientationPrior(
                angle_axis + rng.normal(0.0, 0.005, size=3), 50.0 * np.eye(3)
            )
            gravity = camera.GetOrientationAsRotationMatrix() @ [0.0, 0.0, -1.0]
            view.SetGravityPrior(gravity, 30.0 * np.eye(3))

    def add_track(point, observers, bad=False):
        tid = recon.AddTrack()
        recon.MutableTrack(tid).SetIsEstimated(True)
        hom = np.append(point, 1.0)
        recon.MutableTrack(tid).SetPoint(hom / np.linalg.norm(hom))
        if point_prior and tid % 5 == 0:
            recon.MutableTrack(tid).SetPositionPrior(
                point + rng.normal(0.0, 0.01, size=3), 3.0 * np.eye(3)
            )
        for j in observers:
            camera = recon.View(vids[j]).Camera()
            d, px = camera.ProjectPoint(recon.Track(tid).Point())
            if bad:
                px = np.array([1e5, 1e5])
            feat = pt.sfm.Feature(px + rng.normal(0.0, 0.7, size=2))
            if cov:
                a = rng.uniform(-0.5, 0.5, size=(2, 2))
                feat.covariance = a @ a.T + 0.5 * np.eye(2)
            if depth and (tid + j) % 3 == 0:
                feat.depth_prior = abs(d) * rng.uniform(0.98, 1.02) + 1e-3
                feat.depth_prior_variance = 0.25
            recon.AddObservation(vids[j], tid, feat)

    lengths = 0
    for start in range(num_cams - 1):
        for _ in range(per_start):
            length = 2 + lengths % 8
            lengths += 1
            if long_tracks and lengths % 40 == 0:
                length = 80  # longer than a block
            first = min(start, max(0, num_cams - length))
            point = np.array(
                [first * 2.0 / num_cams + rng.uniform(-2, 2), rng.uniform(-2, 2), 0]
            )
            point[2] = rng.uniform(4, 10)
            add_track(point, range(first, min(num_cams, first + length)))
    return recon, vids, add_track


def _simd_solve(name, case):
    case = dict(case)
    loss = case.pop("loss", "HUBER")
    mixed = case.pop("mixed", False)
    fix = case.pop("fix", None)
    linear_solver = case.pop("linear_solver", None)
    bandwidth = case.pop("bandwidth", None)
    optimize = case.pop("optimize", "FOCAL_LENGTH_RADIAL_DISTORTION")
    recon, vids, add_track = _simd_scene(**case)
    rng = np.random.default_rng(3)
    for vid in vids[2:]:
        camera = recon.MutableView(vid).MutableCamera()
        camera.SetPosition(camera.GetPosition() + rng.normal(0.0, 0.01, size=3))
        camera.SetOrientationFromAngleAxis(
            camera.GetOrientationAsAngleAxis() + rng.normal(0.0, 0.003, size=3)
        )
    for tid in recon.TrackIds():
        point = recon.Track(tid).Point()
        xyz = point[:3] / point[3] + rng.normal(0.0, 0.03, size=3)
        recon.MutableTrack(tid).SetPoint(np.append(xyz, 1.0))
    if case.get("invalid"):
        # Behind a DOUBLE_SPHERE camera, exactly in the principal plane of a
        # DIVISION_UNDISTORTION camera. The pixel is far off and the point has
        # no other observer.
        for j, vid in enumerate(vids):
            model = case["models"][j % len(case["models"])]
            camera = recon.MutableView(vid).MutableCamera()
            if model == "DIVISION_UNDISTORTION" and j < 2:
                camera.SetOrientationFromAngleAxis(np.zeros(3))
            c = camera.GetPosition()
            R = camera.GetOrientationAsRotationMatrix()
            if model == "DOUBLE_SPHERE":
                add_track(c + R.T @ np.array([0.1, 0.1, -5.0]), [j], bad=True)
            elif j < 2:
                add_track(c + np.array([1.5, 1.0, 0.0]), [j], bad=True)

    opts = pt.sfm.BundleAdjustmentOptions()
    opts.backend = pt.sfm.BundleAdjustmentBackend.FAST_NATIVE
    opts.use_mixed_precision_solves = mixed
    opts.loss_function_type = getattr(pt.sfm.LossFunctionType, loss)
    opts.robust_loss_width = 2.0
    opts.intrinsics_to_optimize = getattr(pt.sfm.OptimizeIntrinsicsType, optimize)
    opts.use_inner_iterations = False
    opts.max_num_iterations = 4
    opts.function_tolerance = 0.0
    opts.num_threads = 2
    opts.verbose = True
    opts.use_depth_priors = bool(case.get("depth"))
    opts.use_point_priors = bool(case.get("point_prior"))
    opts.robust_loss_width_point_prior = 1.0
    opts.use_position_priors = bool(case.get("camera_priors"))
    opts.use_orientation_priors = bool(case.get("camera_priors"))
    opts.use_gravity_priors = bool(case.get("camera_priors"))
    opts.constant_camera_position = fix == "position"
    opts.constant_camera_orientation = fix == "orientation"
    if linear_solver:
        opts.linear_solver_type = getattr(pt.sfm.LinearSolverType, linear_solver)
    if bandwidth is not None:
        opts.fast_ba_max_avg_bandwidth = bandwidth
    summary = pt.sfm.BundleAdjustPartialViewsConstant(opts, vids[2:], vids[:2], recon)
    assert summary.success, name

    params = []
    intrinsics = []
    for vid in vids:
        camera = recon.View(vid).Camera()
        params.extend(camera.GetPosition())
        params.extend(camera.GetOrientationAsAngleAxis())
        model = camera.CameraIntrinsics()
        intrinsics.extend(
            model.GetParameter(i) for i in range(model.NumParameters())
        )
    for tid in sorted(recon.TrackIds()):
        point = recon.Track(tid).Point()
        params.extend(point[:3] / point[3])
    return (
        np.array([summary.initial_cost, summary.final_cost]),
        np.array(params),
        np.array(intrinsics),
    )


def _simd_worker(path):
    out = {}
    for name, case in _simd_cases().items():
        print(f"CASE {name}", file=sys.stderr, flush=True)
        cost, params, intrinsics = _simd_solve(name, case)
        out[f"{name}/cost"] = cost
        out[f"{name}/params"] = params
        out[f"{name}/intrinsics"] = intrinsics
    np.savez(path, **out)


@pytest.fixture(scope="module")
def simd_results(tmp_path_factory):
    results = []
    for disable in ("0", "1"):
        path = tmp_path_factory.mktemp("simd") / f"{disable}.npz"
        env = dict(os.environ, THEIA_DISABLE_AVX2_BA=disable)
        env["PYTHONPATH"] = os.pathsep.join(p for p in sys.path if p)
        env.pop("THEIA_MINLOGLEVEL", None)
        run = subprocess.run(
            [sys.executable, __file__, str(path)],
            env=env,
            capture_output=True,
            text=True,
        )
        assert run.returncode == 0, run.stderr[-4000:]
        solver = [l for l in run.stderr.splitlines() if "VarIntrinsics (" in l]
        assert len(solver) == len(_simd_cases())
        if disable == "1":
            assert all("scalar" in line for line in solver)
        for path_name in ("PerCam-DenseLLT", "PerCam-BlockSparse", "PerCam-Schur"):
            assert any(path_name in line for line in solver), path_name
        assert any("shared_k=" in line for line in solver)
        results.append(np.load(path))
    return results


@pytest.mark.parametrize("name", list(_simd_cases()))
def test_fast_native_var_intrinsics_avx2_matches_scalar(simd_results, name):
    avx2, scalar = simd_results
    cost_a, cost_s = avx2[f"{name}/cost"], scalar[f"{name}/cost"]
    case = _simd_cases()[name]
    mixed = case.get("mixed", False)
    assert 0.0 < cost_s[1] < cost_s[0]
    np.testing.assert_allclose(cost_a[0], cost_s[0], rtol=1e-11)
    # Rounding differences grow where the step is badly determined: in float,
    # with TUKEY, which gives rejected observations no weight, and with the
    # truncated conjugate gradients of the shared border.
    loose = mixed or name.endswith("loss-TUKEY") or name == "model-iterative"
    np.testing.assert_allclose(cost_a[1], cost_s[1], rtol=1e-3 if loose else 1e-6)
    for what in ("params", "intrinsics"):
        a, s = avx2[f"{name}/{what}"], scalar[f"{name}/{what}"]
        np.testing.assert_allclose(
            a, s, rtol=1e-2 if loose else 1e-6, atol=2e-2 if loose else 1e-6
        )


# ---------------------------------------------------------------------------
# Unprojectable observations. Each is skipped by itself, and the solver takes
# no step which adds one. Run in both modes, like the comparison above.
# ---------------------------------------------------------------------------

_GROUPS = ["camera", "model"]  # intrinsics per camera, shared
_THREADS = [1, 2, 4]
_PRIOR_OFFSET = 0.1
_PRIOR_SQRT_INFO = 3.0


def _ds_radius(q, xi, alpha):
    """Normalized radius of the double sphere projection, and whether the
    model can project the camera point q."""
    d1 = np.linalg.norm(q)
    w1 = (1.0 - alpha) / alpha if alpha > 0.5 else alpha / (1.0 - alpha)
    w2 = (w1 + xi) / np.sqrt(2.0 * w1 * xi + xi * xi + 1.0)
    k = xi * d1 + q[2]
    d2 = np.sqrt(q[0] ** 2 + q[1] ** 2 + k * k)
    radius = np.hypot(q[0], q[1]) / (alpha * d2 + (1.0 - alpha) * k)
    return radius, bool(q[2] > -w2 * d1)


def _to_camera(camera, point):
    R = camera.GetOrientationAsRotationMatrix()
    return R @ (point - camera.GetPosition())


def _point(recon, tid):
    point = recon.Track(tid).Point()
    return point[:3] / point[3]


def _invalid_scene(groups, bad, edge=False, per_start=180):
    """A DOUBLE_SPHERE scene, the same for every value of bad and edge apart
    from what they add:
    bad: tracks behind a camera, and observations of a camera which looks
    backwards added to tracks of the scene.
    edge: tracks close to the limit of the projection, observed beyond it.
    """
    recon, vids, add_track = _simd_scene(
        ["DOUBLE_SPHERE"], groups, per_start=per_start, depth=True
    )
    rng = np.random.default_rng(3)
    for vid in vids[2:]:
        camera = recon.MutableView(vid).MutableCamera()
        camera.SetPosition(camera.GetPosition() + rng.normal(0.0, 0.01, size=3))
        camera.SetOrientationFromAngleAxis(
            camera.GetOrientationAsAngleAxis() + rng.normal(0.0, 0.003, size=3)
        )
    tids = sorted(recon.TrackIds())
    for tid in tids:
        xyz = _point(recon, tid) + rng.normal(0.0, 0.03, size=3)
        recon.MutableTrack(tid).SetPoint(np.append(xyz, 1.0))

    # A further constant view, in the first intrinsics group.
    gid = recon.CameraIntrinsicsGroupIdFromViewId(vids[0])
    if groups == "camera":
        gid = len(vids)
    backwards = recon.AddView("backwards.jpg", gid, 100.0)
    view = recon.MutableView(backwards)
    view.SetIsEstimated(True)
    camera = view.MutableCamera()
    if groups == "camera":
        camera.DeepCopy(recon.View(vids[0]).Camera())
    camera.SetPosition(np.zeros(3))
    camera.SetOrientationFromAngleAxis(np.array([0.0, np.pi, 0.0]))

    xi, alpha = _DISTORTION["DOUBLE_SPHERE"][5], _DISTORTION["DOUBLE_SPHERE"][6]
    bad_tids, edge_obs = [], []
    if bad:
        for j, vid in enumerate(vids):
            camera = recon.View(vid).Camera()
            R = camera.GetOrientationAsRotationMatrix()
            behind = camera.GetPosition() + R.T @ np.array([0.1, 0.1, -5.0])
            add_track(behind, [j], bad=True)
            bad_tids.append(max(recon.TrackIds()))
        camera = recon.View(backwards).Camera()
        added = 0
        for tid in tids[::7]:
            q = _to_camera(camera, _point(recon, tid))
            if not _ds_radius(q, xi, alpha)[1]:
                feature = pt.sfm.Feature(np.array([1e5, 1e5]))
                feature.depth_prior = 5.0
                feature.depth_prior_variance = 0.25
                recon.AddObservation(backwards, tid, feature)
                added += 1
        assert added > len(tids) // 20
    if edge:
        # 130 degrees from the optical axis, the limit is at 137. The observed
        # radius is larger than the one at the limit.
        theta = np.radians(130.0)
        limit = np.radians(137.0)
        radius = 1.3 * _ds_radius(
            np.array([np.sin(limit), 0.0, np.cos(limit)]), xi, alpha
        )[0]
        for j in range(2, len(vids)):
            camera = recon.View(vids[j]).Camera()
            intr = camera.CameraIntrinsics()
            phi = 0.5 * j
            direction = np.array([np.cos(phi), np.sin(phi)])
            q = 5.0 * np.append(np.sin(theta) * direction, np.cos(theta))
            R = camera.GetOrientationAsRotationMatrix()
            point = camera.GetPosition() + R.T @ q
            tid = recon.AddTrack()
            recon.MutableTrack(tid).SetIsEstimated(True)
            recon.MutableTrack(tid).SetPoint(np.append(point, 1.0))
            pixel = np.array([intr.GetParameter(3), intr.GetParameter(4)])
            pixel += intr.GetParameter(0) * radius * direction
            recon.AddObservation(vids[j], tid, pt.sfm.Feature(pixel))
            edge_obs.append((vids[j], tid))
    return recon, vids + [backwards], tids, bad_tids, edge_obs


def _invalid_options(threads, intrinsics="FOCAL_LENGTH_RADIAL_DISTORTION"):
    opts = pt.sfm.BundleAdjustmentOptions()
    opts.backend = pt.sfm.BundleAdjustmentBackend.FAST_NATIVE
    opts.loss_function_type = pt.sfm.LossFunctionType.HUBER
    opts.robust_loss_width = 2.0
    opts.intrinsics_to_optimize = getattr(pt.sfm.OptimizeIntrinsicsType, intrinsics)
    opts.use_inner_iterations = False
    opts.max_num_iterations = 10
    opts.num_threads = threads
    opts.use_depth_priors = True
    opts.verbose = True
    return opts


def _summary(s):
    return np.array([s.success, s.initial_cost, s.final_cost])


def _solve_variable(groups, bad, threads):
    recon, vids, _, _, _ = _invalid_scene(groups, bad)
    constant = vids[:2] + vids[-1:]
    return _summary(
        pt.sfm.BundleAdjustPartialViewsConstant(
            _invalid_options(threads), vids[2:-1], constant, recon
        )
    )


def _solve_constant_tracks(groups, bad, how, prior=False):
    """The tracks of bad are constant: "listed" passes them as such, "unlisted"
    leaves them out of the tracks to optimize."""
    recon, vids, tids, bad_tids, _ = _invalid_scene(groups, bad, per_start=8)
    opts = _invalid_options(2)
    if how == "listed":
        return _summary(
            pt.sfm.BundleAdjustReconstructionWithConstantTracks(
                opts, bad_tids, recon
            )
        )
    if prior:
        # The point prior of a variable track counts without any projectable
        # observation.
        opts.use_point_priors = True
        opts.robust_loss_width_point_prior = 1.0
        tid = bad_tids[0]
        offset = np.array([_PRIOR_OFFSET, 0.0, 0.0])
        recon.MutableTrack(tid).SetPositionPrior(
            _point(recon, tid) + offset, _PRIOR_SQRT_INFO * np.eye(3)
        )
        tids = tids + [tid]
    return _summary(
        pt.sfm.BundleAdjustPartialReconstruction(
            opts, set(vids), set(tids), recon
        )
    )


def _solve_edge(groups, threads, intrinsics="FOCAL_LENGTH"):
    recon, vids, _, _, edge_obs = _invalid_scene(
        groups, bad=False, edge=True, per_start=8
    )
    # xi and alpha stay constant, and with them the limit of the projection.
    opts = _invalid_options(threads, intrinsics)
    opts.use_depth_priors = False
    opts.max_num_iterations = 30
    constant = vids[:2] + vids[-1:]
    summary = pt.sfm.BundleAdjustPartialViewsConstant(
        opts, vids[2:-1], constant, recon
    )
    projectable = []
    for vid, tid in edge_obs:
        camera = recon.View(vid).Camera()
        intr = camera.CameraIntrinsics()
        q = _to_camera(camera, _point(recon, tid))
        projectable.append(
            _ds_radius(q, intr.GetParameter(5), intr.GetParameter(6))[1]
        )
    return np.append(_summary(summary), [sum(projectable), len(projectable)])


def _invalid_worker(path):
    out = {}
    for groups in _GROUPS:
        for bad in (False, True):
            for threads in _THREADS:
                out[f"{groups}/variable/{bad}/{threads}"] = _solve_variable(
                    groups, bad, threads
                )
            for how in ("listed", "unlisted"):
                out[f"{groups}/{how}/{bad}"] = _solve_constant_tracks(
                    groups, bad, how
                )
        out[f"{groups}/prior"] = _solve_constant_tracks(
            groups, True, "unlisted", prior=True
        )
        for threads in _THREADS:
            out[f"{groups}/edge/{threads}"] = _solve_edge(groups, threads)
            # The solver with constant intrinsics.
            out[f"{groups}/fixed-edge/{threads}"] = _solve_edge(
                groups, threads, "NONE"
            )
    np.savez(path, **out)


@pytest.fixture(scope="module", params=["0", "1"], ids=["avx2", "scalar"])
def invalid_results(request, tmp_path_factory):
    path = tmp_path_factory.mktemp("invalid") / "results.npz"
    env = dict(os.environ, THEIA_DISABLE_AVX2_BA=request.param)
    env["PYTHONPATH"] = os.pathsep.join(p for p in sys.path if p)
    env.pop("THEIA_MINLOGLEVEL", None)
    run = subprocess.run(
        [sys.executable, __file__, "--invalid", str(path)],
        env=env,
        capture_output=True,
        text=True,
    )
    assert run.returncode == 0, run.stderr[-4000:]
    results = np.load(path)
    solver = [
        l
        for l in run.stderr.splitlines()
        if "VarIntrinsics (" in l or "FastBundleAdjuster (" in l
    ]
    assert len(solver) == len(results.files)
    if request.param == "1":
        assert all("scalar" in line for line in solver)
    return results


@pytest.mark.parametrize("groups", _GROUPS)
def test_unprojectable_observation_changes_nothing_else(invalid_results, groups):
    clean = invalid_results[f"{groups}/variable/False/1"]
    for threads in _THREADS:
        success, initial, final = invalid_results[
            f"{groups}/variable/True/{threads}"
        ]
        assert success
        assert initial == pytest.approx(clean[1], rel=1e-12)
        assert 0.0 < final < 0.5 * initial
        assert final == pytest.approx(clean[2], rel=1e-6)


@pytest.mark.parametrize("how", ["listed", "unlisted"])
@pytest.mark.parametrize("groups", _GROUPS)
def test_unprojectable_observation_of_constant_track(
    invalid_results, groups, how
):
    success, initial, final = invalid_results[f"{groups}/{how}/True"]
    clean = invalid_results[f"{groups}/{how}/False"]
    assert success
    assert initial == pytest.approx(clean[1], rel=1e-12)
    if how == "unlisted":
        assert final == pytest.approx(clean[2], rel=1e-6)
    assert 0.0 < final < 0.5 * initial


@pytest.mark.parametrize("groups", _GROUPS)
def test_point_prior_without_projectable_observation(invalid_results, groups):
    success, initial, _ = invalid_results[f"{groups}/prior"]
    clean = invalid_results[f"{groups}/unlisted/False"]
    assert success
    # HUBER is the identity up to the loss width.
    prior = 0.5 * (_PRIOR_SQRT_INFO * _PRIOR_OFFSET) ** 2
    assert initial - clean[1] == pytest.approx(prior, rel=1e-6)


@pytest.mark.parametrize("edge", ["edge", "fixed-edge"])
@pytest.mark.parametrize("groups", _GROUPS)
def test_no_step_makes_observations_unprojectable(
    invalid_results, groups, edge
):
    for threads in _THREADS:
        success, initial, final, projectable, total = invalid_results[
            f"{groups}/{edge}/{threads}"
        ]
        assert success
        assert 0.0 < final < initial
        assert projectable == total


if __name__ == "__main__":
    if sys.argv[1] == "--invalid":
        _invalid_worker(sys.argv[2])
    else:
        _simd_worker(sys.argv[1])
