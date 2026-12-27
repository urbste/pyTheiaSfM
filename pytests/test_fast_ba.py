"""Tests for the native SIMD Schur-Skyline bundle adjustment backend."""

import os
import subprocess
import sys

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


# ---------------------------------------------------------------------------
# AVX2 and scalar residual loops must agree. The CPU check is made once per
# process, so every case is solved in two subprocesses, one of them with
# THEIA_DISABLE_AVX2_BA=1. Run as a script this module is that subprocess.
# ---------------------------------------------------------------------------

_MODELS = [
    "PINHOLE",
    "PINHOLE_RADIAL_TANGENTIAL",
    "FISHEYE",
    "FOV",
    "DIVISION_UNDISTORTION",
    "DOUBLE_SPHERE",
    "EXTENDED_UNIFIED",
    "FULL_OPENCV",
    "RADIAL_FISHEYE",
    "THIN_PRISM_FISHEYE",
    "RAD_TAN_THIN_PRISM_FISHEYE",
]

_LOSSES = [
    "TRIVIAL",
    "HUBER",
    "SOFTLONE",
    "CAUCHY",
    "ARCTAN",
    "TUKEY",
]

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


def _simd_cases():
    cases = {}
    for model in _MODELS:
        cases[f"shared-{model}"] = dict(models=[model])
        cases[f"distinct-{model}"] = dict(models=[model], distinct=True)
    for loss in _LOSSES:
        cases[f"loss-{loss}"] = dict(
            models=["PINHOLE_RADIAL_TANGENTIAL"], loss=loss, cov=True, depth=True
        )
    cases["mixed-models"] = dict(models=_MODELS)
    cases["mixed-model-groups"] = dict(models=["PINHOLE"] * 7 + ["FISHEYE"] * 7)
    cases["mixed-priors"] = dict(
        models=_MODELS, cov=True, depth=True, point_prior=True
    )
    cases["point-priors"] = dict(models=["PINHOLE"], point_prior=True)
    cases["invalid-division"] = dict(
        models=["DIVISION_UNDISTORTION"], invalid=True, depth=True
    )
    cases["invalid-double-sphere"] = dict(models=["DOUBLE_SPHERE"], invalid=True)
    cases["invalid-mixed"] = dict(
        models=["DOUBLE_SPHERE", "DIVISION_UNDISTORTION"], invalid=True, cov=True
    )
    cases["covariance"] = dict(models=["PINHOLE"], cov=True)
    cases["depth"] = dict(models=["FISHEYE"], depth=True)
    cases["fixed-position"] = dict(models=["FOV"], depth=True, fix="position")
    cases["fixed-orientation"] = dict(
        models=["FULL_OPENCV"], depth=True, fix="orientation"
    )
    cases["float"] = dict(models=["PINHOLE"], mixed=True, cov=True, depth=True)
    cases["float-mixed-models"] = dict(models=_MODELS, mixed=True)
    cases["iterative"] = dict(
        models=["PINHOLE"], depth=True, linear_solver="ITERATIVE_SCHUR"
    )
    cases["block-sparse"] = dict(
        models=["DOUBLE_SPHERE"], num_cams=140, per_start=3, bandwidth=1
    )
    cases["long-tracks"] = dict(
        models=["PINHOLE"], num_cams=90, per_start=2, long_tracks=True
    )
    cases["long-tracks-mixed"] = dict(
        models=_MODELS, num_cams=90, per_start=2, long_tracks=True
    )
    return cases


def _simd_scene(
    models,
    distinct=False,
    cov=False,
    depth=False,
    invalid=False,
    num_cams=14,
    per_start=8,
    long_tracks=False,
    point_prior=False,
    seed=5,
):
    """Tracks of 2 to 9 observations (and some longer than a block)."""
    rng = np.random.default_rng(seed)
    recon = pt.sfm.Reconstruction()
    vids = []
    for i in range(num_cams):
        model = models[i % len(models)]
        cam_type = getattr(pt.sfm.CameraIntrinsicsModelType, model)
        cam = pt.sfm.Camera(cam_type)
        cam.SetImageSize(960, 720)
        cam.SetFocalLength(460.0 + (3.0 * i if distinct else 0.0))
        cam.SetPrincipalPoint(481.0, 362.0)
        for index, value in _DISTORTION[model].items():
            scale = 1.0 + 0.01 * i if distinct else 1.0
            cam.CameraIntrinsics().SetParameter(index, value * scale)
        vid = recon.AddView(f"{i}.jpg", i, 0.1 * i)
        vids.append(vid)
        view = recon.MutableView(vid)
        view.SetIsEstimated(True)
        view.MutableCamera().DeepCopy(cam)
        step = 2.0 / num_cams
        view.MutableCamera().SetPosition(
            np.array([step * i, 0.1 * np.sin(i), 0.05 * np.cos(i)])
        )
        view.MutableCamera().SetOrientationFromAngleAxis(
            0.04 * np.array([np.sin(i), np.cos(i), np.sin(0.5 * i)])
        )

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
    recon, vids, add_track = _simd_scene(**case)
    fixed = vids[:2]
    _perturb(recon, fixed, pos_s=0.01, rot_s=0.003, pt_s=0.03)
    if case.get("invalid"):
        # Observations no model can project: behind a DOUBLE_SPHERE camera,
        # exactly in the principal plane of a DIVISION_UNDISTORTION camera.
        # The pixel is far off, so that using one would dominate the cost. Each
        # such point has no other observer, so that it stays where it is.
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

    opts = _base_opts(pt.sfm.BundleAdjustmentBackend.FAST_NATIVE, mixed=mixed)
    opts.loss_function_type = getattr(pt.sfm.LossFunctionType, loss)
    # With TUKEY and a width of 2 one point loses so many observations that
    # rounding alone moves it by 0.2.
    opts.robust_loss_width = 4.0 if loss == "TUKEY" else 2.0
    opts.max_num_iterations = 4
    opts.function_tolerance = 0.0
    opts.num_threads = 2
    opts.use_depth_priors = bool(case.get("depth"))
    opts.use_point_priors = bool(case.get("point_prior"))
    opts.robust_loss_width_point_prior = 1.0
    opts.constant_camera_position = fix == "position"
    opts.constant_camera_orientation = fix == "orientation"
    opts.verbose = True
    if linear_solver:
        opts.linear_solver_type = getattr(pt.sfm.LinearSolverType, linear_solver)
    if bandwidth is not None:
        opts.fast_ba_max_avg_bandwidth = bandwidth
    summary = pt.sfm.BundleAdjustPartialViewsConstant(opts, vids[2:], fixed, recon)
    assert summary.success, name

    params = []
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
        env = dict(
            os.environ,
            THEIA_DISABLE_AVX2_BA=disable,
            THEIA_DISABLE_NEON_BA=disable,
        )
        env["PYTHONPATH"] = os.pathsep.join(p for p in sys.path if p)
        env.pop("THEIA_MINLOGLEVEL", None)
        run = subprocess.run(
            [sys.executable, __file__, str(path)],
            env=env,
            capture_output=True,
            text=True,
        )
        assert run.returncode == 0, run.stderr[-4000:]
        if disable == "1":
            assert "AVX2+FMA" not in run.stderr
            assert "NEON" not in run.stderr
            assert "scalar" in run.stderr
        results.append(np.load(path))
    return results


@pytest.mark.parametrize("name", list(_simd_cases()))
def test_fast_native_avx2_matches_scalar(simd_results, name):
    avx2, scalar = simd_results
    cost_a, cost_s = avx2[f"{name}/cost"], scalar[f"{name}/cost"]
    mixed = _simd_cases()[name].get("mixed", False)
    assert cost_s[1] < cost_s[0]
    if "invalid" in name:
        assert cost_s[0] < 1e7  # the far off observations are skipped
    np.testing.assert_allclose(cost_a[0], cost_s[0], rtol=1e-11)
    np.testing.assert_allclose(cost_a[1], cost_s[1], rtol=1e-3 if mixed else 1e-6)
    # TUKEY gives rejected observations no weight, so that some points are less
    # well determined. In long-tracks-mixed rounding decides between two results
    # for one point, 1.5e-5 apart and with costs equal to 1e-9; the scalar code
    # alone does the same if its input changes by 1e-14.
    loose = name in ("loss-TUKEY", "long-tracks-mixed")
    atol = 2e-2 if mixed else 1e-4 if loose else 1e-6
    np.testing.assert_allclose(
        avx2[f"{name}/params"],
        scalar[f"{name}/params"],
        rtol=0,
        atol=atol,
    )


if __name__ == "__main__":
    _simd_worker(sys.argv[1])
