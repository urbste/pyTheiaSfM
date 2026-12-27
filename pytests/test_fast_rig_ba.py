"""Tests for fast native rig-constrained bundle adjustment."""

import os
import subprocess
import sys

import numpy as np
import pytest

pt = pytest.importorskip("pytheia")

FOCAL = 500.0
PP = (320.0, 240.0)
BASELINE = 0.6


def _skew_free_rodrigues(aa: np.ndarray) -> np.ndarray:
    th = np.linalg.norm(aa)
    if th < 1e-12:
        return np.eye(3)
    k = aa / th
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    return np.eye(3) + np.sin(th) * K + (1.0 - np.cos(th)) * (K @ K)


def _build_rig_scene(
    num_captures: int = 10,
    num_points: int = 300,
    multi_cam: bool = False,
    add_non_rig_views: bool = False,
    add_priors: bool = False,
    add_depth_priors: bool = False,
    add_point_priors: bool = False,
    noise_px: float = 0.3,
    seed: int = 7,
):
    rng = np.random.default_rng(seed)
    recon = pt.sfm.Reconstruction()
    rig = pt.sfm.CameraRig("multi_cam" if multi_cam else "stereo")
    left = rig.AddSensor("left", np.array([-BASELINE / 2, 0.0, 0.0]), np.zeros(3))
    right = rig.AddSensor(
        "right",
        np.array([BASELINE / 2, 0.0, 0.0]),
        np.array([0.02, -0.04, 0.01]) if multi_cam else np.zeros(3),
    )
    sensors = [left, right]
    if multi_cam:
        top = rig.AddSensor(
            "top",
            np.array([0.0, -0.25, 0.05]),
            np.array([-0.05, 0.03, 0.02]),
        )
        sensors.append(top)
    rig_id = recon.AddCameraRig(rig)

    gt_poses = []
    cap_ids = []
    for i in range(num_captures):
        c = np.array([0.1 * i, 0.05 * np.sin(0.2 * i), 0.8 * i])
        aa = np.array([0.02 * np.sin(0.1 * i), 0.03 * i, 0.01 * np.cos(0.1 * i)])
        gt_poses.append((c, aa))
        view_map = {s: f"cam{s}_{i}.png" for s in sensors}
        cid = recon.AddRigCapture(rig_id, float(i), view_map)
        cap_ids.append(cid)
        cap = recon.MutableRigCapture(cid)
        cap.SetPosition(c)
        cap.SetOrientationFromAngleAxis(aa)
        cap.SetEstimated(True)
        pt.sfm.PropagateCameraPosesForCapture(cid, recon)
        for s in sensors:
            vid = cap.ViewIdForCamera(s)
            v = recon.MutableView(vid)
            cam = v.MutableCamera()
            cam.SetFocalLength(FOCAL)
            cam.SetPrincipalPoint(*PP)
            cam.SetImageSize(640, 480)
        if add_priors:
            vid0 = cap.ViewIdForCamera(left)
            v0 = recon.MutableView(vid0)
            R0 = v0.Camera().GetOrientationAsRotationMatrix()
            v0.SetGravityPrior(R0 @ np.array([0.0, 0.0, -1.0]), np.eye(3) * 2.0)
            v0.SetPositionPrior(v0.Camera().GetPosition(), np.eye(3) * 1.5)
            v0.SetOrientationPrior(
                v0.Camera().GetOrientationAsAngleAxis(), np.eye(3) * 2.0
            )

    non_rig_vids = []
    if add_non_rig_views:
        for k in range(3):
            vid = recon.AddView(f"mono_{k}.png", k + 100, float(k) + 0.5)
            non_rig_vids.append(vid)
            v = recon.MutableView(vid)
            v.SetIsEstimated(True)
            cam = v.MutableCamera()
            cam.SetFocalLength(FOCAL)
            cam.SetPrincipalPoint(*PP)
            cam.SetImageSize(640, 480)
            pos = np.array([0.15 * k + 0.05, 0.1, 0.8 * k + 0.4])
            aa = np.array([0.01, 0.03 * k + 0.015, 0.0])
            cam.SetPosition(pos)
            cam.SetOrientationFromAngleAxis(aa)
            if add_priors:
                R = cam.GetOrientationAsRotationMatrix()
                v.SetGravityPrior(R @ np.array([0.0, 0.0, -1.0]), np.eye(3) * 2.0)
                v.SetPositionPrior(pos, np.eye(3) * 1.5)
                v.SetOrientationPrior(aa, np.eye(3) * 2.0)

    all_vids = []
    for cid in cap_ids:
        cap = recon.GetRigCapture(cid)
        for s in sensors:
            all_vids.append(cap.ViewIdForCamera(s))
    all_vids.extend(non_rig_vids)

    for p_idx in range(num_points):
        z_base = 0.8 * (p_idx % max(1, num_captures - 2))
        X = np.array(
            [
                rng.uniform(-3.5, 3.5),
                rng.uniform(-2.5, 2.5),
                z_base + rng.uniform(4.0, 11.0),
            ]
        )
        obs = []
        for vid in all_vids:
            cam = recon.View(vid).Camera()
            R = cam.GetOrientationAsRotationMatrix()
            Xc = R @ (X - cam.GetPosition())
            if Xc[2] < 1.0:
                continue
            px = FOCAL * Xc[:2] / Xc[2] + np.array(PP)
            if not (10.0 <= px[0] < 630.0 and 10.0 <= px[1] < 470.0):
                continue
            noisy = px + rng.normal(0.0, noise_px, size=2) if noise_px > 0 else px
            feat = pt.sfm.Feature(noisy)
            if add_depth_priors:
                feat.depth_prior = float(Xc[2])
                feat.depth_prior_variance = 0.25
            obs.append((vid, feat))
        if len(obs) < 3:
            continue
        tid = recon.AddTrack(obs)
        tr = recon.MutableTrack(tid)
        tr.SetIsEstimated(True)
        tr.SetPoint(np.append(X, 1.0))
        if add_point_priors and (p_idx % 10 == 0):
            tr.SetPositionPrior(X, np.eye(3) * 1.0)

    return recon, cap_ids, non_rig_vids, sensors, gt_poses


def _perturb_rig(recon, cap_ids, non_rig_vids, pos_s=0.12, rot_s=0.01, pt_s=0.08, seed=42):
    rng = np.random.default_rng(seed)
    for cid in cap_ids[1:]:
        cap = recon.MutableRigCapture(cid)
        cap.SetPosition(np.array(cap.GetPosition()) + rng.normal(0.0, pos_s, 3))
        cap.SetOrientationFromAngleAxis(
            np.array(cap.GetOrientationAsAngleAxis()) + rng.normal(0.0, rot_s, 3)
        )
        pt.sfm.PropagateCameraPosesForCapture(cid, recon)
    for vid in non_rig_vids:
        cam = recon.MutableView(vid).MutableCamera()
        cam.SetPosition(np.array(cam.GetPosition()) + rng.normal(0.0, pos_s, 3))
        cam.SetOrientationFromAngleAxis(
            np.array(cam.GetOrientationAsAngleAxis()) + rng.normal(0.0, rot_s, 3)
        )
    for tid in recon.TrackIds():
        tr = recon.MutableTrack(tid)
        if not tr.IsEstimated():
            continue
        p = np.array(tr.Point())
        p = p / p[3]
        p[:3] += rng.normal(0.0, pt_s, 3)
        tr.SetPoint(p)


def _opts(backend, mixed=False, **kw):
    opts = pt.sfm.BundleAdjustmentOptions()
    opts.backend = backend
    opts.use_mixed_precision_solves = mixed
    opts.loss_function_type = pt.sfm.LossFunctionType.HUBER
    opts.robust_loss_width = 1.345
    opts.intrinsics_to_optimize = pt.sfm.OptimizeIntrinsicsType.NONE
    opts.use_inner_iterations = False
    opts.max_num_iterations = 35
    opts.num_threads = 4
    for k, v in kw.items():
        setattr(opts, k, v)
    return opts


@pytest.mark.parametrize("mixed", [False, True])
def test_fast_rig_ba_stereo_cost_and_pose_parity(mixed):
    r_gen, cap_ids, non_rig, (left, right), gt = _build_rig_scene(
        num_captures=10, num_points=250, seed=5
    )
    r_fast, _, _, _, _ = _build_rig_scene(num_captures=10, num_points=250, seed=5)
    _perturb_rig(r_gen, cap_ids, non_rig)
    _perturb_rig(r_fast, cap_ids, non_rig)

    s_gen = pt.sfm.BundleAdjustRigReconstruction(
        _opts(pt.sfm.BundleAdjustmentBackend.GENERAL, mixed=mixed), r_gen
    )
    s_fast = pt.sfm.BundleAdjustRigReconstruction(
        _opts(pt.sfm.BundleAdjustmentBackend.FAST_NATIVE, mixed=mixed), r_fast
    )

    assert s_gen.success
    assert s_fast.success
    assert s_fast.initial_cost == pytest.approx(s_gen.initial_cost, rel=1e-6)
    assert s_fast.final_cost <= s_gen.final_cost * 1.02

    err_gen = pt.sfm.ComputeMeanReprojectionError(r_gen)
    err_fast = pt.sfm.ComputeMeanReprojectionError(r_fast)
    assert abs(err_fast - err_gen) < 0.02

    # Check sensor rigidity & metric trajectory distances against GT.
    est = []
    for cid in cap_ids:
        cap = r_fast.GetRigCapture(cid)
        cl = np.array(r_fast.View(cap.ViewIdForCamera(left)).Camera().GetPosition())
        cr = np.array(r_fast.View(cap.ViewIdForCamera(right)).Camera().GetPosition())
        assert np.linalg.norm(cr - cl) == pytest.approx(BASELINE, abs=1e-9)
        est.append(np.array(cap.GetPosition()))

    d_est = np.linalg.norm(np.diff(est, axis=0), axis=1)
    d_gt = np.linalg.norm(np.diff([g[0] for g in gt], axis=0), axis=1)
    np.testing.assert_allclose(d_est, d_gt, rtol=0.02)


def test_fast_rig_ba_multicam_mixed_views_and_priors():
    kw = dict(
        num_captures=8,
        num_points=300,
        multi_cam=True,
        add_non_rig_views=True,
        add_priors=True,
        add_depth_priors=True,
        add_point_priors=True,
        seed=13,
    )
    r_gen, cap_ids, non_rig, _, _ = _build_rig_scene(**kw)
    r_fast, _, _, _, _ = _build_rig_scene(**kw)
    _perturb_rig(r_gen, cap_ids, non_rig, pos_s=0.1, rot_s=0.01, pt_s=0.05)
    _perturb_rig(r_fast, cap_ids, non_rig, pos_s=0.1, rot_s=0.01, pt_s=0.05)

    extra = dict(
        use_gravity_priors=True,
        gravity_prior_error_type=pt.sfm.GravityPriorErrorType.DIRECTION_CROSS,
        use_position_priors=True,
        use_orientation_priors=True,
        use_depth_priors=True,
        use_point_priors=True,
    )
    s_gen = pt.sfm.BundleAdjustRigReconstruction(
        _opts(pt.sfm.BundleAdjustmentBackend.GENERAL, **extra), r_gen
    )
    s_fast = pt.sfm.BundleAdjustRigReconstruction(
        _opts(pt.sfm.BundleAdjustmentBackend.FAST_NATIVE, **extra), r_fast
    )

    assert s_gen.success
    assert s_fast.success
    assert s_fast.initial_cost == pytest.approx(s_gen.initial_cost, rel=1e-6)
    assert s_fast.final_cost == pytest.approx(s_gen.final_cost, rel=0.02)

    pos_gen = np.array([r_gen.GetRigCapture(c).GetPosition() for c in cap_ids])
    pos_fast = np.array([r_fast.GetRigCapture(c).GetPosition() for c in cap_ids])
    np.testing.assert_allclose(pos_fast, pos_gen, atol=2e-2)

    mono_gen = np.array([r_gen.View(v).Camera().GetPosition() for v in non_rig])
    mono_fast = np.array([r_fast.View(v).Camera().GetPosition() for v in non_rig])
    np.testing.assert_allclose(mono_fast, mono_gen, atol=2e-2)


@pytest.mark.parametrize(
    "extra_opts",
    [
        {"fast_ba_max_avg_bandwidth": 1},  # BlockSparse-AMD
        {"linear_solver_type": pt.sfm.LinearSolverType.ITERATIVE_SCHUR},  # PCG
    ],
)
def test_fast_rig_ba_block_sparse_and_pcg(extra_opts):
    kw = dict(num_captures=135, num_points=600, seed=19)
    r_gen, cap_ids, non_rig, _, _ = _build_rig_scene(**kw)
    r_fast, _, _, _, _ = _build_rig_scene(**kw)
    _perturb_rig(r_gen, cap_ids, non_rig, pos_s=0.05, rot_s=0.005, pt_s=0.05)
    _perturb_rig(r_fast, cap_ids, non_rig, pos_s=0.05, rot_s=0.005, pt_s=0.05)

    s_gen = pt.sfm.BundleAdjustRigReconstruction(
        _opts(pt.sfm.BundleAdjustmentBackend.GENERAL), r_gen
    )
    s_fast = pt.sfm.BundleAdjustRigReconstruction(
        _opts(pt.sfm.BundleAdjustmentBackend.FAST_NATIVE, mixed=True, **extra_opts),
        r_fast,
    )

    assert s_fast.success
    assert s_fast.final_cost < s_fast.initial_cost * 0.2
    err_gen = pt.sfm.ComputeMeanReprojectionError(r_gen)
    err_fast = pt.sfm.ComputeMeanReprojectionError(r_fast)
    assert abs(err_fast - err_gen) < 0.05


def test_fast_rig_ba_falls_back_on_intrinsics():
    recon, cap_ids, non_rig, _, _ = _build_rig_scene(num_captures=6, num_points=200)
    _perturb_rig(recon, cap_ids, non_rig, pos_s=0.05, rot_s=0.005, pt_s=0.05)

    summary = pt.sfm.BundleAdjustRigReconstruction(
        _opts(
            pt.sfm.BundleAdjustmentBackend.FAST_NATIVE,
            intrinsics_to_optimize=pt.sfm.OptimizeIntrinsicsType.FOCAL_LENGTH,
        ),
        recon,
    )
    assert summary.success
    assert summary.final_cost < summary.initial_cost


# ---------------------------------------------------------------------------
# AVX2 and scalar residual loops must agree. The CPU check is made once per
# process, so every case is solved in two subprocesses, one of them with
# THEIA_DISABLE_AVX2_BA=1. Run as a script this module is that subprocess.
# The extrinsics are constant in this solver and every rig pose is free.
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

_SENSORS = [  # position and angle axis in the rig frame
    ([-0.3, 0.0, 0.0], [0.0, 0.0, 0.0]),
    ([0.3, 0.0, 0.0], [0.02, -0.04, 0.01]),
    ([0.0, -0.25, 0.05], [-0.05, 0.03, 0.02]),
]


def _simd_cases():
    cases = {}
    for model in _MODELS:
        # One camera per rig with shared intrinsics; three with distinct ones.
        cases[f"mono-{model}"] = dict(models=[model], num_sensors=1)
        cases[f"multi-{model}"] = dict(models=[model], distinct=True)
    for loss in ["TRIVIAL", "HUBER", "SOFTLONE", "CAUCHY", "ARCTAN", "TUKEY"]:
        cases[f"loss-{loss}"] = dict(
            models=["PINHOLE_RADIAL_TANGENTIAL"], loss=loss, cov=True, depth=True
        )
    # A model per sensor, and a model per view.
    # At the default width TUKEY rejects so many observations that some points
    # are undetermined, and rounding moves them.
    cases["loss-TUKEY"]["width"] = 6.0
    cases["mixed-sensors"] = dict(models=["FISHEYE", "PINHOLE", "DOUBLE_SPHERE"])
    cases["mixed-views"] = dict(models=_MODELS)
    cases["mixed-model-groups"] = dict(models=["PINHOLE"] * 12 + ["FOV"] * 12)
    cases["non-rig-views"] = dict(models=["FISHEYE"], non_rig=5, depth=True)
    cases["priors"] = dict(
        models=_MODELS,
        non_rig=3,
        cov=True,
        depth=True,
        point_prior=True,
        pose_priors=True,
    )
    cases["priors-direction-cross"] = dict(
        models=["PINHOLE"], pose_priors=True, gravity="DIRECTION_CROSS"
    )
    # Behind a DOUBLE_SPHERE camera stays invalid while the poses move; at the
    # camera center and in its principal plane needs constant poses.
    cases["invalid-behind"] = dict(
        models=["DOUBLE_SPHERE"], invalid="behind", depth=True
    )
    for model in ["PINHOLE", "DIVISION_UNDISTORTION", "DOUBLE_SPHERE", "FISHEYE"]:
        cases[f"invalid-center-{model}"] = dict(
            models=[model], invalid="center", depth=True, fix="both"
        )
    cases["invalid-center-mixed"] = dict(
        models=["DIVISION_UNDISTORTION", "DOUBLE_SPHERE", "FISHEYE"],
        invalid="center",
        cov=True,
        fix="both",
    )
    cases["fixed-position"] = dict(models=["FOV"], depth=True, fix="position")
    cases["fixed-orientation"] = dict(
        models=["FULL_OPENCV"], depth=True, fix="orientation"
    )
    cases["float"] = dict(models=["PINHOLE"], mixed=True, cov=True, depth=True)
    cases["float-mixed-views"] = dict(models=_MODELS, mixed=True)
    cases["iterative"] = dict(
        models=["PINHOLE"], depth=True, linear_solver="ITERATIVE_SCHUR"
    )
    cases["block-sparse"] = dict(
        models=["DOUBLE_SPHERE"], num_captures=140, per_start=3, bandwidth=1
    )
    cases["long-tracks"] = dict(
        models=["PINHOLE"], num_captures=40, per_start=4, long_tracks=True
    )
    cases["long-tracks-mixed"] = dict(
        models=["FISHEYE", "PINHOLE", "DOUBLE_SPHERE"],
        num_captures=40,
        per_start=4,
        long_tracks=True,
    )
    cases["long-tracks-mono"] = dict(
        models=["PINHOLE"],
        num_sensors=1,
        num_captures=90,
        per_start=2,
        long_tracks=True,
    )
    return cases


def _simd_solve(name, case):
    case = dict(case)
    models = case.pop("models")
    num_sensors = case.pop("num_sensors", 3)
    num_captures = case.pop("num_captures", 9)
    per_start = case.pop("per_start", 14)
    distinct = case.pop("distinct", False)
    cov = case.pop("cov", False)
    depth = case.pop("depth", False)
    point_prior = case.pop("point_prior", False)
    pose_priors = case.pop("pose_priors", False)
    invalid = case.pop("invalid", None)
    long_tracks = case.pop("long_tracks", False)
    non_rig = case.pop("non_rig", 0)
    loss = case.pop("loss", "HUBER")
    width = case.pop("width", 2.0)
    mixed = case.pop("mixed", False)
    fix = case.pop("fix", None)
    gravity = case.pop("gravity", None)
    linear_solver = case.pop("linear_solver", None)
    bandwidth = case.pop("bandwidth", None)
    assert not case, case

    rng = np.random.default_rng(5)
    recon = pt.sfm.Reconstruction()
    rig = pt.sfm.CameraRig("rig")
    sensors = [
        rig.AddSensor(f"s{k}", np.array(position), np.array(angle_axis))
        for k, (position, angle_axis) in enumerate(_SENSORS[:num_sensors])
    ]
    rig_id = recon.AddCameraRig(rig)
    step = 0.25

    def set_camera(vid, k):
        model = models[k % len(models)]
        cam = pt.sfm.Camera(getattr(pt.sfm.CameraIntrinsicsModelType, model))
        cam.SetImageSize(960, 720)
        cam.SetFocalLength(460.0 + (0.5 * k if distinct else 0.0))
        cam.SetPrincipalPoint(481.0, 362.0)
        for index, value in _DISTORTION[model].items():
            scale = 1.0 + 0.001 * k if distinct else 1.0
            cam.CameraIntrinsics().SetParameter(index, value * scale)
        recon.MutableView(vid).MutableCamera().DeepCopy(cam)

    cap_ids, vids = [], []
    for i in range(num_captures):
        cid = recon.AddRigCapture(
            rig_id, float(i), {s: f"{s}_{i}.png" for s in sensors}
        )
        cap_ids.append(cid)
        cap = recon.MutableRigCapture(cid)
        views = [cap.ViewIdForCamera(s) for s in sensors]
        for vid in views:
            set_camera(vid, len(vids))
            vids.append(vid)
        cap.SetPosition(np.array([step * i, 0.1 * np.sin(i), 0.05 * np.sin(2 * i)]))
        # The first capture is axis aligned, for the invalid observations.
        cap.SetOrientationFromAngleAxis(
            0.04 * np.array([np.sin(i), np.sin(2 * i), np.sin(0.5 * i)])
        )
        cap.SetEstimated(True)
        pt.sfm.PropagateCameraPosesForCapture(cid, recon)

    non_rig_vids = []
    for k in range(non_rig):
        vid = recon.AddView(f"mono_{k}.png", k + 100, k + 0.5)
        set_camera(vid, k)
        view = recon.MutableView(vid)
        view.SetIsEstimated(True)
        view.MutableCamera().SetPosition(np.array([step * (k + 0.5), 0.1, 0.0]))
        view.MutableCamera().SetOrientationFromAngleAxis(np.array([0.01, 0.02, 0.0]))
        non_rig_vids.append(vid)
        vids.insert((k + 1) * num_sensors + k, vid)

    if pose_priors:
        for vid in vids[::4]:
            camera = recon.View(vid).Camera()
            R = camera.GetOrientationAsRotationMatrix()
            view = recon.MutableView(vid)
            g = R @ np.array([0.0, 0.0, -1.0]) + rng.normal(0.0, 0.01, size=3)
            view.SetGravityPrior(g, 2.0 * np.eye(3))
            view.SetPositionPrior(
                camera.GetPosition() + rng.normal(0.0, 0.01, size=3), 1.5 * np.eye(3)
            )
            view.SetOrientationPrior(
                camera.GetOrientationAsAngleAxis() + rng.normal(0.0, 0.01, size=3),
                2.0 * np.eye(3),
            )

    def new_track(point):
        tid = recon.AddTrack()
        recon.MutableTrack(tid).SetIsEstimated(True)
        recon.MutableTrack(tid).SetPoint(np.append(point, 1.0))
        return tid

    # Tracks of 2 to 9 observations in consecutive views, some longer than a
    # block of 64.
    lengths = 0
    for start in range(len(vids) - 1):
        for _ in range(max(1, per_start // num_sensors)):
            length = 2 + lengths % 8
            lengths += 1
            if long_tracks and lengths % 40 == 0:
                length = 80
            first = min(start, max(0, len(vids) - length))
            x = step * first / num_sensors
            point = np.array(
                [x + rng.uniform(-2, 2), rng.uniform(-2, 2), rng.uniform(4, 10)]
            )
            tid = new_track(point)
            if point_prior and tid % 5 == 0:
                recon.MutableTrack(tid).SetPositionPrior(
                    point + rng.normal(0.0, 0.01, size=3), 3.0 * np.eye(3)
                )
            for j, vid in enumerate(vids[first : first + length]):
                d, px = recon.View(vid).Camera().ProjectPoint(recon.Track(tid).Point())
                feat = pt.sfm.Feature(px + rng.normal(0.0, 0.7, size=2))
                if cov:
                    a = rng.uniform(-0.5, 0.5, size=(2, 2))
                    feat.covariance = a @ a.T + 0.5 * np.eye(2)
                if depth and (tid + j) % 3 == 0:
                    feat.depth_prior = abs(d) * rng.uniform(0.98, 1.02) + 1e-3
                    feat.depth_prior_variance = 0.25
                recon.AddObservation(vid, tid, feat)

    _perturb_rig(recon, cap_ids, non_rig_vids, pos_s=0.01, rot_s=0.003, pt_s=0.03)

    if invalid:
        # Observations which cannot be projected. The pixel is far off, so that
        # using one would dominate the cost. Each such point has no other
        # observer, so that it stays where it is.
        def add_bad(vid, point):
            recon.AddObservation(vid, new_track(point), pt.sfm.Feature([1e5, 1e5]))

        # The first capture is axis aligned and not perturbed.
        for k in range(num_sensors):
            vid = recon.GetRigCapture(cap_ids[0]).ViewIdForCamera(sensors[k])
            camera = recon.View(vid).Camera()
            c = camera.GetPosition()
            R = camera.GetOrientationAsRotationMatrix()
            model = models[k % len(models)]
            if invalid == "behind":
                add_bad(vid, c + R.T @ np.array([0.1, 0.1, -5.0]))
                continue
            add_bad(vid, c.copy())  # no model projects the camera center
            # Exactly in the principal plane of the unrotated first sensor.
            if k == 0 and model in ("PINHOLE", "DIVISION_UNDISTORTION"):
                add_bad(vid, c + np.array([1.5, 1.0, 0.0]))

    opts = _opts(pt.sfm.BundleAdjustmentBackend.FAST_NATIVE, mixed=mixed)
    opts.loss_function_type = getattr(pt.sfm.LossFunctionType, loss)
    opts.robust_loss_width = width
    opts.max_num_iterations = 4
    opts.function_tolerance = 0.0
    opts.num_threads = 2
    opts.use_depth_priors = depth
    opts.use_point_priors = point_prior
    opts.robust_loss_width_point_prior = 1.0
    opts.use_gravity_priors = pose_priors
    opts.use_position_priors = pose_priors
    opts.use_orientation_priors = pose_priors
    if gravity:
        opts.gravity_prior_error_type = getattr(pt.sfm.GravityPriorErrorType, gravity)
    opts.constant_camera_position = fix in ("position", "both")
    opts.constant_camera_orientation = fix in ("orientation", "both")
    opts.verbose = True
    if linear_solver:
        opts.linear_solver_type = getattr(pt.sfm.LinearSolverType, linear_solver)
    if bandwidth is not None:
        opts.fast_ba_max_avg_bandwidth = bandwidth
    summary = pt.sfm.BundleAdjustRigReconstruction(opts, recon)
    assert summary.success, name

    params = []
    for cid in cap_ids:
        cap = recon.GetRigCapture(cid)
        params.extend(cap.GetPosition())
        params.extend(cap.GetOrientationAsAngleAxis())
    # The member views carry the extrinsics.
    for vid in vids:
        camera = recon.View(vid).Camera()
        params.extend(camera.GetPosition())
        params.extend(camera.GetOrientationAsAngleAxis())
    for tid in sorted(recon.TrackIds()):
        point = recon.Track(tid).Point()
        params.extend(point[:3] / point[3])
    return np.array([summary.initial_cost, summary.final_cost]), np.array(params)


def _simd_worker(path):
    out = {}
    for name, case in _simd_cases().items():
        out[f"{name}/cost"], out[f"{name}/params"] = _simd_solve(name, case)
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
        # The native solver ran, with the requested loops.
        assert "FastRigBundleAdjuster" in run.stderr
        if disable == "1":
            assert "AVX2+FMA" not in run.stderr
        results.append(np.load(path))
    return results


@pytest.mark.parametrize("name", list(_simd_cases()))
def test_fast_rig_ba_avx2_matches_scalar(simd_results, name):
    avx2, scalar = simd_results
    cost_a, cost_s = avx2[f"{name}/cost"], scalar[f"{name}/cost"]
    mixed = _simd_cases()[name].get("mixed", False)
    assert cost_s[1] < cost_s[0]
    if "invalid" in name:
        assert cost_s[0] < 1e7  # the far off observations are skipped
    np.testing.assert_allclose(cost_a[0], cost_s[0], rtol=1e-11)
    np.testing.assert_allclose(cost_a[1], cost_s[1], rtol=1e-3 if mixed else 1e-6)
    np.testing.assert_allclose(
        avx2[f"{name}/params"],
        scalar[f"{name}/params"],
        rtol=0,
        atol=2e-2 if mixed else 1e-6,
    )


if __name__ == "__main__":
    _simd_worker(sys.argv[1])
