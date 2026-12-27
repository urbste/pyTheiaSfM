"""Regression tests of bundle adjustment: the native solvers against GENERAL,
with and without AVX2, and the reference solver itself."""

import os
import subprocess
import sys

import numpy as np
import pytest

pt = pytest.importorskip("pytheia")

_DEPTH_SCALE = 1.1  # the depth priors disagree with the initial scene
_INTRINSICS = ["NONE", "shared", "camera"]  # per camera: focal length per view
_SOLVERS = ["direct", "pcg"]


def _scene(groups="shared", depth=(), num_points=150, seed=1):
    """6 PINHOLE cameras which all see all points. The tracks with an index in
    depth have depth priors."""
    rng = np.random.default_rng(seed)
    recon = pt.sfm.Reconstruction()
    vids = []
    for i in range(6):
        vid = recon.AddView(f"{i}.jpg", i if groups == "camera" else 0, float(i))
        vids.append(vid)
        view = recon.MutableView(vid)
        view.SetIsEstimated(True)
        camera = view.MutableCamera()
        camera.SetImageSize(1000, 800)
        camera.SetFocalLength(500.0)
        camera.SetPrincipalPoint(500.0, 400.0)
        camera.SetPosition(np.array([0.5 * i, 0.05 * i * i % 0.3, 0.0]))
        camera.SetOrientationFromAngleAxis(np.zeros(3))

    tids = []
    for k in range(num_points):
        x = np.array(
            [rng.uniform(-1, 4), rng.uniform(-2, 2), rng.uniform(5, 9)]
        )
        tid = recon.AddTrack()
        tids.append(tid)
        recon.MutableTrack(tid).SetIsEstimated(True)
        recon.MutableTrack(tid).SetPoint(np.append(x, 1.0))
        for vid in vids:
            camera = recon.View(vid).Camera()
            _, pixel = camera.ProjectPoint(np.append(x, 1.0))
            feature = pt.sfm.Feature(pixel + rng.normal(0.0, 0.3, size=2))
            if k in depth:
                z = (x - camera.GetPosition())[2]
                feature.depth_prior = z * _DEPTH_SCALE
                feature.depth_prior_variance = 0.001
            recon.AddObservation(vid, tid, feature)
    return recon, vids, tids


def _options(backend="FAST_NATIVE", intrinsics="NONE", solver="direct"):
    opts = pt.sfm.BundleAdjustmentOptions()
    opts.backend = getattr(pt.sfm.BundleAdjustmentBackend, backend)
    opts.loss_function_type = pt.sfm.LossFunctionType.TRIVIAL
    opts.use_inner_iterations = False
    opts.num_threads = 2
    opts.max_num_iterations = 100
    opts.function_tolerance = 1e-12
    if intrinsics != "NONE":
        opts.intrinsics_to_optimize = (
            pt.sfm.OptimizeIntrinsicsType.FOCAL_LENGTH
        )
    if solver == "pcg":
        opts.linear_solver_type = pt.sfm.LinearSolverType.ITERATIVE_SCHUR
    opts.verbose = True
    return opts


def _summary(s, recon=None, vids=()):
    positions = [recon.View(v).Camera().GetPosition() for v in vids]
    return np.concatenate(
        [[s.success, s.initial_cost, s.final_cost]] + positions
    )


def _constant_depth(backend, intrinsics, solver, how):
    """Depth priors on the first half of the tracks, which are constant."""
    groups = "camera" if intrinsics == "camera" else "shared"
    recon, vids, tids = _scene(groups, depth=range(75))
    opts = _options(backend, intrinsics, solver)
    opts.use_depth_priors = True
    opts.robust_loss_width_depth_prior = 1.0
    if how == "listed":
        s = pt.sfm.BundleAdjustReconstructionWithConstantTracks(
            opts, tids[:75], recon
        )
    else:
        s = pt.sfm.BundleAdjustPartialReconstruction(
            opts, set(vids), set(tids[75:]), recon
        )
    return _summary(s, recon, vids)


def _infinity(backend, intrinsics, how):
    """A constant track at infinity, observed away from its projection."""
    recon, vids, tids = _scene()
    tid = recon.AddTrack()
    point = np.array([0.1, 0.05, 1.0, 0.0])
    recon.MutableTrack(tid).SetIsEstimated(True)
    recon.MutableTrack(tid).SetPoint(point / np.linalg.norm(point))
    for vid in vids:
        _, pixel = recon.View(vid).Camera().ProjectPoint(point)
        recon.AddObservation(vid, tid, pt.sfm.Feature(pixel + 3.0))
    opts = _options(backend, intrinsics)
    if how == "listed":
        s = pt.sfm.BundleAdjustReconstructionWithConstantTracks(
            opts, [tid], recon
        )
    else:
        s = pt.sfm.BundleAdjustPartialReconstruction(
            opts, set(vids), set(tids), recon
        )
    return _summary(s)


def _point_priors(backend, intrinsics, homogeneous):
    recon, _, tids = _scene()
    for tid in tids[:10]:
        xyz = recon.Track(tid).Point()[:3]
        recon.MutableTrack(tid).SetPositionPrior(xyz + 0.1, 30.0 * np.eye(3))
    opts = _options(backend, intrinsics)
    opts.use_point_priors = True
    opts.use_homogeneous_point_parametrization = homogeneous
    return _summary(pt.sfm.BundleAdjustReconstruction(opts, recon))


def _worker(path):
    out = {}
    for intrinsics in _INTRINSICS:
        for how in ("listed", "unlisted"):
            for solver in _SOLVERS:
                out[f"depth/{intrinsics}/{solver}/{how}"] = _constant_depth(
                    "FAST_NATIVE", intrinsics, solver, how
                )
            out[f"infinity/{intrinsics}/{how}"] = _infinity(
                "FAST_NATIVE", intrinsics, how
            )
        for homogeneous in (True, False):
            out[f"prior/{intrinsics}/{homogeneous}"] = _point_priors(
                "FAST_NATIVE", intrinsics, homogeneous
            )
    np.savez(path, **out)


@pytest.fixture(scope="module", params=["0", "1"], ids=["avx2", "scalar"])
def native(request, tmp_path_factory):
    path = tmp_path_factory.mktemp("fixes") / "results.npz"
    env = dict(os.environ, THEIA_DISABLE_AVX2_BA=request.param)
    env["PYTHONPATH"] = os.pathsep.join(p for p in sys.path if p)
    run = subprocess.run(
        [sys.executable, __file__, str(path)],
        env=env,
        capture_output=True,
        text=True,
    )
    assert run.returncode == 0, run.stderr[-4000:]
    return np.load(path)


@pytest.mark.parametrize("how", ["listed", "unlisted"])
@pytest.mark.parametrize("solver", _SOLVERS)
@pytest.mark.parametrize("intrinsics", _INTRINSICS)
def test_depth_priors_of_constant_tracks(native, intrinsics, solver, how):
    ref = _constant_depth("GENERAL", intrinsics, "direct", how)
    res = native[f"depth/{intrinsics}/{solver}/{how}"]
    assert res[0]
    assert res[1] == pytest.approx(ref[1], rel=1e-9)
    assert res[2] == pytest.approx(ref[2], rel=1e-3)
    np.testing.assert_allclose(res[3:], ref[3:], atol=1e-2)


@pytest.mark.parametrize("how", ["listed", "unlisted"])
@pytest.mark.parametrize("intrinsics", _INTRINSICS)
def test_constant_track_at_infinity(native, intrinsics, how):
    ref = _infinity("GENERAL", intrinsics, how)
    res = native[f"infinity/{intrinsics}/{how}"]
    assert res[1] == pytest.approx(ref[1], rel=1e-9)
    assert res[2] == pytest.approx(ref[2], rel=1e-3)


@pytest.mark.parametrize("homogeneous", [True, False])
@pytest.mark.parametrize("intrinsics", _INTRINSICS)
def test_point_priors_as_general(native, intrinsics, homogeneous):
    """Point priors need the homogeneous parametrization on every path."""
    ref = _point_priors("GENERAL", intrinsics, homogeneous)
    res = native[f"prior/{intrinsics}/{homogeneous}"]
    assert res[1] == pytest.approx(ref[1], rel=1e-9)
    assert res[2] == pytest.approx(ref[2], rel=1e-3)


@pytest.mark.parametrize("backend", ["GENERAL", "FAST_NATIVE"])
def test_block_without_information_does_not_block_others(backend):
    """With TUKEY, a point of which every observation is rejected has no
    information. It must not make the steps of the other points fail."""

    def solve(with_outliers):
        recon, vids, _ = _scene(seed=3)
        rng = np.random.default_rng(5)
        for vid in vids[2:]:
            camera = recon.MutableView(vid).MutableCamera()
            camera.SetPosition(
                camera.GetPosition() + rng.normal(0.0, 0.05, size=3)
            )
        if with_outliers:
            tid = recon.AddTrack()
            recon.MutableTrack(tid).SetIsEstimated(True)
            recon.MutableTrack(tid).SetPoint(np.array([0.0, 0.0, 6.0, 1.0]))
            for k, vid in enumerate(vids[:3]):
                pixel = np.array([10.0 + 300 * k, 790.0 - 200 * k])
                recon.AddObservation(vid, tid, pt.sfm.Feature(pixel))
        opts = _options(backend)
        opts.loss_function_type = pt.sfm.LossFunctionType.TUKEY
        opts.robust_loss_width = 4.0
        opts.function_tolerance = 1e-6
        opts.max_num_iterations = 50
        return pt.sfm.BundleAdjustReconstruction(opts, recon)

    clean, outliers = solve(False), solve(True)
    assert outliers.num_iterations <= clean.num_iterations + 2
    # Three rejected observations add a constant cost of a^2 / 6 each.
    assert outliers.final_cost == pytest.approx(
        clean.final_cost + 3 * 16.0 / 6.0, abs=1e-3
    )


@pytest.mark.parametrize("backend", ["GENERAL", "FAST_NATIVE"])
def test_depth_prior_without_variance_is_ignored(backend):
    def solve(depth):
        recon, vids, tids = _scene(depth=depth)
        for tid in depth:
            for vid in vids:
                feature = recon.View(vid).GetFeature(tid)
                feature.depth_prior_variance = 0.0
                recon.MutableView(vid).UpdateFeature(tid, feature)
        opts = _options(backend)
        opts.use_depth_priors = True
        # The first view is constant, its observations are those of AddTrack.
        return pt.sfm.BundleAdjustReconstructionWithConstantTracks(
            opts, tids[:75], recon
        )

    without, zero = solve(()), solve(range(150))
    assert zero.success
    assert zero.initial_cost == pytest.approx(without.initial_cost, rel=1e-12)
    assert zero.final_cost == pytest.approx(without.final_cost, rel=1e-9)


def test_no_iterations_is_no_failure():
    recon, _, _ = _scene()
    opts = _options("GENERAL")
    opts.max_num_iterations = 0
    summary = pt.sfm.BundleAdjustReconstruction(opts, recon)
    assert summary.success
    assert summary.final_cost == summary.initial_cost


@pytest.mark.parametrize("several", [False, True], ids=["view", "views"])
@pytest.mark.parametrize("constant", ["position", "orientation"])
def test_covariance_of_view_with_constant_part(constant, several):
    recon, vids, _ = _scene()
    opts = _options("GENERAL")
    setattr(opts, f"constant_camera_{constant}", True)
    if several:
        summary, covs, _ = pt.sfm.BundleAdjustViewsWithCov(
            recon, opts, vids[2:4]
        )
        covs = list(covs.values())
    else:
        summary, cov, _ = pt.sfm.BundleAdjustViewWithCov(recon, opts, vids[2])
        covs = [cov]
    assert summary.success
    fixed = slice(0, 3) if constant == "position" else slice(3, 6)
    free = slice(3, 6) if constant == "position" else slice(0, 3)
    for cov in covs:
        np.testing.assert_array_equal(cov[fixed, :], 0.0)
        np.testing.assert_array_equal(cov[:, fixed], 0.0)
        np.testing.assert_allclose(cov[free, free], cov[free, free].T)
        assert np.all(np.linalg.eigvalsh(cov[free, free]) > 0.0)


def _reference_track(recon, vids, tid):
    """(J^T J)^-1 of the reprojection errors by the Euclidean point, their
    squared sum and their redundancy."""
    point = recon.Track(tid).Point()
    point = point[:3] / point[3]

    def residuals(x):
        return np.concatenate(
            [
                recon.View(v).Camera().ProjectPoint(np.append(x, 1.0))[1]
                - recon.View(v).GetFeature(tid).point
                for v in vids
            ]
        )

    jacobian = np.stack(
        [
            (residuals(point + d) - residuals(point - d)) / 2e-6
            for d in 1e-6 * np.eye(3)
        ],
        axis=1,
    )
    r = residuals(point)
    return np.linalg.inv(jacobian.T @ jacobian), r @ r, 2 * len(vids) - 3


@pytest.mark.parametrize("scale", [1.0, 5.0])
@pytest.mark.parametrize("several", [False, True], ids=["track", "tracks"])
def test_covariance_of_track_is_euclidean(several, scale):
    recon, vids, tids = _scene()
    tids = tids[:3] if several else tids[:1]
    for tid in tids:
        recon.MutableTrack(tid).SetPoint(scale * recon.Track(tid).Point())
    opts = _options("GENERAL")
    if several:
        summary, covs, _ = pt.sfm.BundleAdjustTracksWithCov(recon, opts, tids)
    else:
        summary, cov, _ = pt.sfm.BundleAdjustTrackWithCov(recon, opts, tids[0])
        covs = {tids[0]: cov}
    assert summary.success
    refs = [_reference_track(recon, vids, t) for t in tids]
    # One variance factor for all of them.
    factor = sum(r[1] for r in refs) / sum(r[2] for r in refs)
    for tid, (inverse, _, _) in zip(tids, refs):
        np.testing.assert_allclose(covs[tid], factor * inverse, rtol=1e-3)


@pytest.mark.parametrize(
    "intrinsics, constant, num_parameters",
    [
        ("NONE", None, 6),
        ("NONE", "position", 3),
        ("NONE", "orientation", 3),
        ("FOCAL_LENGTH", "position", 4),
    ],
)
@pytest.mark.parametrize("num_views", [1, 2])
def test_variance_factor_of_views(
    num_views, intrinsics, constant, num_parameters
):
    recon, vids, _ = _scene("camera")
    opts = _options("GENERAL")
    opts.intrinsics_to_optimize = getattr(
        pt.sfm.OptimizeIntrinsicsType, intrinsics
    )
    if constant:
        setattr(opts, f"constant_camera_{constant}", True)
    if num_views == 1:
        summary, _, factor = pt.sfm.BundleAdjustViewWithCov(
            recon, opts, vids[2]
        )
    else:
        summary, _, factor = pt.sfm.BundleAdjustViewsWithCov(
            recon, opts, vids[2:4]
        )
    assert summary.success
    redundancy = num_views * (2 * 150 - num_parameters)
    assert factor == pytest.approx(2.0 * summary.final_cost / redundancy)


def _constant_view_depth(backend, use_depth_priors):
    """Only the constant views have depth priors."""
    recon, vids, tids = _scene(depth=range(150))
    for vid in vids[2:]:
        for tid in tids:
            feature = recon.View(vid).GetFeature(tid)
            feature.depth_prior = 0.0
            recon.MutableView(vid).UpdateFeature(tid, feature)
    opts = _options(backend)
    opts.use_depth_priors = use_depth_priors
    opts.robust_loss_width_depth_prior = 1.0
    return pt.sfm.BundleAdjustPartialViewsConstant(
        opts, vids[2:], vids[:2], recon
    )


def test_depth_priors_of_constant_views():
    without = _constant_view_depth("GENERAL", False)
    general = _constant_view_depth("GENERAL", True)
    native = _constant_view_depth("FAST_NATIVE", True)
    assert general.success
    assert general.initial_cost > 2.0 * without.initial_cost
    assert general.initial_cost == pytest.approx(native.initial_cost, rel=1e-9)


@pytest.mark.xfail(
    strict=True,
    reason="The GENERAL depth prior residual is w * z - d, not z - d, for a "
    "homogeneous point (X, w).",
)
def test_depth_priors_with_homogeneous_points_converge_as_native():
    general = _constant_view_depth("GENERAL", True)
    native = _constant_view_depth("FAST_NATIVE", True)
    assert general.final_cost == pytest.approx(native.final_cost, rel=1e-3)


def test_depth_priors_refine_a_track():
    def solve(use_depth_priors):
        recon, _, tids = _scene(depth=range(150))
        opts = _options("GENERAL")
        opts.use_depth_priors = use_depth_priors
        opts.robust_loss_width_depth_prior = 1.0
        summary = pt.sfm.BundleAdjustTrack(recon, opts, tids[0])
        assert summary.success
        return summary.initial_cost

    assert solve(True) > 2.0 * solve(False)


if __name__ == "__main__":
    _worker(sys.argv[1])
