"""Tests for fast native rig-constrained bundle adjustment."""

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
