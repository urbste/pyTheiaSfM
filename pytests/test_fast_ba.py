"""Tests for the native SIMD Schur-Skyline bundle adjustment backend."""

import numpy as np
import pytest

pt = pytest.importorskip("pytheia")


def _build_trail_scene(
    num_cams: int = 20,
    pts_per_view: int = 25,
    camera_type=None,
    add_priors: bool = False,
    add_depth_priors: bool = False,
    seed: int = 7,
):
    rng = np.random.default_rng(seed)
    recon = pt.sfm.Reconstruction()
    cam_type = (
        camera_type
        if camera_type is not None
        else pt.sfm.CameraIntrinsicsModelType.DIVISION_UNDISTORTION
    )

    tmpl = pt.sfm.Camera(cam_type)
    tmpl.SetImageSize(960, 720)
    tmpl.SetFocalLength(461.1)
    tmpl.SetPrincipalPoint(482.3, 363.3)
    if cam_type == pt.sfm.CameraIntrinsicsModelType.DIVISION_UNDISTORTION:
        intr = tmpl.CameraIntrinsics()
        intr.SetParameter(1, 0.9975)
        intr.SetParameter(4, -1.3e-6)

    vids = []
    for i in range(num_cams):
        vid = recon.AddView(f"{i}.jpg", i, float(i) * 0.04)
        vids.append(vid)
        v = recon.MutableView(vid)
        v.SetIsEstimated(True)
        v.MutableCamera().DeepCopy(tmpl)
        pos = np.array([0.5 * i, 0.2 * np.sin(0.2 * i), 0.1 * np.cos(0.15 * i)])
        aa = np.array(
            [0.05 * np.sin(0.1 * i), 0.08 * np.cos(0.1 * i), 0.03 * np.sin(0.05 * i)]
        )
        v.MutableCamera().SetPosition(pos)
        v.MutableCamera().SetOrientationFromAngleAxis(aa)
        if add_priors:
            R = v.Camera().GetOrientationAsRotationMatrix()
            v.SetGravityPrior(R @ np.array([0.0, 0.0, -1.0]), np.eye(3) * 2.0)
            v.SetPositionPrior(pos, np.eye(3) * 1.5)
            v.SetOrientationPrior(aa, np.eye(3) * 2.0)

    for i in range(num_cams - 3):
        ref_cam = recon.View(vids[i]).Camera()
        R_ref = ref_cam.GetOrientationAsRotationMatrix()
        c_ref = ref_cam.GetPosition()
        for _ in range(pts_per_view):
            pt_cam = np.array(
                [rng.uniform(-4, 4), rng.uniform(-4, 4), rng.uniform(3, 12)]
            )
            pt_w = R_ref.T @ pt_cam + c_ref
            tid = recon.AddTrack()
            tr = recon.MutableTrack(tid)
            tr.SetIsEstimated(True)
            pt4 = np.array([pt_w[0], pt_w[1], pt_w[2], 1.0])
            tr.SetPoint(pt4 / np.linalg.norm(pt4))

            obs = 0
            for j in range(i, min(num_cams, i + 6)):
                depth, px = recon.View(vids[j]).Camera().ProjectPoint(tr.Point())
                if depth > 0.5 and 10 < px[0] < 950 and 10 < px[1] < 710:
                    noisy = px + rng.normal(0.0, 0.3, size=2)
                    feat = pt.sfm.Feature(noisy)
                    if add_depth_priors:
                        feat.depth_prior = float(depth)
                        feat.depth_prior_variance = 0.25
                    recon.AddObservation(vids[j], tid, feat)
                    obs += 1
            if obs < 2:
                recon.RemoveTrack(tid)

    return recon, vids


def _perturb(recon, fixed_vids, pos_s=0.05, rot_s=0.01, pt_s=0.08, seed=42):
    rng = np.random.default_rng(seed)
    fixed = set(fixed_vids)
    for vid in recon.ViewIds():
        if vid in fixed:
            continue
        v = recon.MutableView(vid)
        if not v.IsEstimated():
            continue
        cam = v.MutableCamera()
        cam.SetPosition(cam.GetPosition() + rng.normal(0.0, pos_s, size=3))
        cam.SetOrientationFromAngleAxis(
            cam.GetOrientationAsAngleAxis() + rng.normal(0.0, rot_s, size=3)
        )
    for tid in recon.TrackIds():
        tr = recon.MutableTrack(tid)
        if not tr.IsEstimated():
            continue
        p = tr.Point()
        p = p / p[3]
        p[:3] += rng.normal(0.0, pt_s, size=3)
        tr.SetPoint(p / np.linalg.norm(p))


def _base_opts(backend, mixed=False):
    opts = pt.sfm.BundleAdjustmentOptions()
    opts.backend = backend
    opts.use_mixed_precision_solves = mixed
    opts.loss_function_type = pt.sfm.LossFunctionType.HUBER
    opts.robust_loss_width = 1.345
    opts.intrinsics_to_optimize = pt.sfm.OptimizeIntrinsicsType.NONE
    opts.use_inner_iterations = False
    opts.max_num_iterations = 25
    opts.num_threads = 4
    return opts


@pytest.mark.parametrize("mixed", [False, True])
def test_fast_native_matches_ceres_division(mixed):
    r_ceres, vids = _build_trail_scene()
    r_fast, _ = _build_trail_scene()
    fixed = vids[:2]
    free = vids[2:]
    _perturb(r_ceres, fixed)
    _perturb(r_fast, fixed)

    s_ceres = pt.sfm.BundleAdjustPartialViewsConstant(
        _base_opts(pt.sfm.BundleAdjustmentBackend.CERES, mixed=mixed),
        free,
        fixed,
        r_ceres,
    )
    s_fast = pt.sfm.BundleAdjustPartialViewsConstant(
        _base_opts(pt.sfm.BundleAdjustmentBackend.FAST_NATIVE, mixed=mixed),
        free,
        fixed,
        r_fast,
    )

    assert s_fast.success
    err_ceres = pt.sfm.ComputeMeanReprojectionError(r_ceres)
    err_fast = pt.sfm.ComputeMeanReprojectionError(r_fast)
    assert abs(err_fast - err_ceres) < 0.05
    assert s_fast.final_cost <= s_ceres.final_cost * 1.02


def test_fast_native_all_priors_and_position_only():
    r_ceres, vids = _build_trail_scene(add_priors=True, add_depth_priors=True)
    r_fast, _ = _build_trail_scene(add_priors=True, add_depth_priors=True)
    fixed = vids[:2]
    free = vids[2:]
    _perturb(r_ceres, fixed)
    _perturb(r_fast, fixed)

    for backend, recon in (
        (pt.sfm.BundleAdjustmentBackend.CERES, r_ceres),
        (pt.sfm.BundleAdjustmentBackend.FAST_NATIVE, r_fast),
    ):
        opts = _base_opts(backend)
        opts.use_gravity_priors = True
        opts.gravity_prior_error_type = pt.sfm.GravityPriorErrorType.DIRECTION_CROSS
        opts.use_position_priors = True
        opts.use_orientation_priors = True
        opts.use_depth_priors = True
        summary = pt.sfm.BundleAdjustPartialViewsConstant(opts, free, fixed, recon)
        assert summary.success

    assert (
        abs(
            pt.sfm.ComputeMeanReprojectionError(r_fast)
            - pt.sfm.ComputeMeanReprojectionError(r_ceres)
        )
        < 0.05
    )


def test_fast_native_falls_back_cleanly_on_intrinsics():
    recon, vids = _build_trail_scene(num_cams=12)
    fixed = vids[:2]
    free = vids[2:]
    _perturb(recon, fixed, pos_s=0.03, rot_s=0.005, pt_s=0.05)

    opts = _base_opts(pt.sfm.BundleAdjustmentBackend.FAST_NATIVE)
    opts.intrinsics_to_optimize = pt.sfm.OptimizeIntrinsicsType.PRINCIPAL_POINTS
    summary = pt.sfm.BundleAdjustPartialViewsConstant(opts, free, fixed, recon)
    assert summary.success
    assert summary.final_cost < summary.initial_cost


def test_fast_native_block_sparse_amd_loop_closure():
    """Force BlockSparse-AMD path on >128 cameras with wide loop-closure bandwidth."""
    r_gen, vids = _build_trail_scene(num_cams=140, pts_per_view=8, seed=11)
    r_fast, _ = _build_trail_scene(num_cams=140, pts_per_view=8, seed=11)
    fixed = vids[:2]
    free = vids[2:]
    _perturb(r_gen, fixed, pos_s=0.03, rot_s=0.005, pt_s=0.05)
    _perturb(r_fast, fixed, pos_s=0.03, rot_s=0.005, pt_s=0.05)

    opts_fast = _base_opts(pt.sfm.BundleAdjustmentBackend.FAST_NATIVE, mixed=True)
    opts_fast.fast_ba_max_avg_bandwidth = 1  # forces BlockSparse-AMD Cholesky
    s_fast = pt.sfm.BundleAdjustPartialViewsConstant(opts_fast, free, fixed, r_fast)

    opts_gen = _base_opts(pt.sfm.BundleAdjustmentBackend.GENERAL, mixed=False)
    s_gen = pt.sfm.BundleAdjustPartialViewsConstant(opts_gen, free, fixed, r_gen)

    assert s_fast.success
    assert s_fast.final_cost < s_fast.initial_cost * 0.2
    err_gen = pt.sfm.ComputeMeanReprojectionError(r_gen)
    err_fast = pt.sfm.ComputeMeanReprojectionError(r_fast)
    assert abs(err_fast - err_gen) < 0.05
