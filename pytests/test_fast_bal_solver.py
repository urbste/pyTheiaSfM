"""Tests for direct BAL file bundle adjustment (BundleAdjustBALFile)."""

import json
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

pt = pytest.importorskip("pytheia")
from pytheia.importers import read_bal_file


def _rodrigues(aa: np.ndarray) -> np.ndarray:
    th = float(np.linalg.norm(aa))
    if th < 1e-12:
        return np.eye(3)
    k = aa / th
    K = np.array(
        [[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]],
        dtype=np.float64,
    )
    return np.eye(3) + np.sin(th) * K + (1.0 - np.cos(th)) * (K @ K)


def _write_synthetic_bal(path, num_cams=6, num_pts=45, seed=17, poses=None):
    """Generates a perturbed synthetic BAL problem in standard Bundler -Z format."""
    rng = np.random.default_rng(seed)

    # Ground-truth cameras looking down -Z (BAL convention: P = R * X + t).
    gt_cams = []
    for cam in range(num_cams):
        # With many cameras the poses repeat, so that all of them see the points.
        i = cam % poses if poses else cam
        aa = np.array(
            [0.04 * np.sin(0.5 * i), -0.12 + 0.05 * i, 0.02 * np.cos(0.4 * i)],
            dtype=np.float64,
        )
        # Camera center along X with small Y/Z variation, looking towards Z = -6.
        c = np.array(
            [-1.5 + 0.6 * i, 0.15 * np.sin(i), 0.1 * np.cos(i)], dtype=np.float64
        )
        R = _rodrigues(aa)
        t = -R @ c
        f = 500.0 + 10.0 * i
        k1 = -0.04
        k2 = 0.005
        gt_cams.append((aa, t, f, k1, k2))

    # Ground-truth 3D points in front of cameras (negative Z in BAL).
    gt_pts = np.column_stack(
        [
            rng.uniform(-2.0, 2.0, size=num_pts),
            rng.uniform(-1.5, 1.5, size=num_pts),
            rng.uniform(-8.0, -4.5, size=num_pts),
        ]
    )

    obs = []
    for ci, (aa, t, f, k1, k2) in enumerate(gt_cams):
        R = _rodrigues(aa)
        for pi, X in enumerate(gt_pts):
            P = R @ X + t
            if P[2] >= -0.5:
                continue
            px = -P[0] / P[2]
            py = -P[1] / P[2]
            r2 = px * px + py * py
            d = 1.0 + k1 * r2 + k2 * r2 * r2
            u = f * d * px + rng.normal(0.0, 0.25)
            v = f * d * py + rng.normal(0.0, 0.25)
            obs.append((ci, pi, u, v))

    # Perturb initial cameras (keep camera 0 close to fix gauge mildly) and points.
    init_cams = []
    for ci, (aa, t, f, k1, k2) in enumerate(gt_cams):
        if ci == 0:
            init_cams.append(np.concatenate([aa, t, [f, k1, k2]]))
        else:
            p_aa = aa + rng.normal(0.0, 0.015, size=3)
            p_t = t + rng.normal(0.0, 0.05, size=3)
            p_f = f * (1.0 + rng.uniform(-0.04, 0.04))
            p_k1 = k1 + rng.normal(0.0, 0.005)
            p_k2 = k2 + rng.normal(0.0, 0.001)
            init_cams.append(np.concatenate([p_aa, p_t, [p_f, p_k1, p_k2]]))

    init_pts = gt_pts + rng.normal(0.0, 0.06, size=gt_pts.shape)

    lines = [f"{len(init_cams)} {len(init_pts)} {len(obs)}"]
    for ci, pi, u, v in obs:
        lines.append(f"{ci} {pi} {u:.12f} {v:.12f}")
    for c in init_cams:
        for val in c:
            lines.append(f"{val:.12f}")
    for X in init_pts:
        for val in X:
            lines.append(f"{val:.12f}")
    path.write_text("\n".join(lines) + "\n", encoding="ascii")


def _call_bundle_adjust_bal_file(bal_path, opts):
    res = pt.sfm.BundleAdjustBALFile(str(bal_path), opts)
    if isinstance(res, tuple):
        ok, summary = res
        assert ok
        return summary
    return res


@pytest.mark.parametrize("optimize_intrinsics", [False, True])
@pytest.mark.parametrize(
    "linear_solver",
    [
        pt.sfm.LinearSolverType.SPARSE_SCHUR,
        pt.sfm.LinearSolverType.ITERATIVE_SCHUR,
    ],
)
def test_fast_bal_solver_cost_parity(tmp_path, optimize_intrinsics, linear_solver):
    bal_path = tmp_path / "synth_bal.txt"
    _write_synthetic_bal(bal_path, num_cams=6, num_pts=45, seed=17)

    def make_opts(backend):
        opts = pt.sfm.BundleAdjustmentOptions()
        opts.backend = backend
        opts.linear_solver_type = linear_solver
        opts.loss_function_type = pt.sfm.LossFunctionType.HUBER
        opts.robust_loss_width = 1.345
        opts.intrinsics_to_optimize = (
            pt.sfm.OptimizeIntrinsicsType.FOCAL_LENGTH_RADIAL_DISTORTION
            if optimize_intrinsics
            else pt.sfm.OptimizeIntrinsicsType.NONE
        )
        opts.use_inner_iterations = False
        opts.max_num_iterations = 40
        opts.num_threads = 2
        return opts

    # Reference solve via ReadBALFile + BundleAdjustReconstruction
    recon = read_bal_file(str(bal_path))
    s_ref = pt.sfm.BundleAdjustReconstruction(
        make_opts(pt.sfm.BundleAdjustmentBackend.FAST_NATIVE), recon
    )
    assert s_ref.success

    # Direct streaming solve via BundleAdjustBALFile
    s_bal = _call_bundle_adjust_bal_file(
        bal_path, make_opts(pt.sfm.BundleAdjustmentBackend.FAST_NATIVE)
    )
    assert s_bal.success

    # Exact initial cost parity (same S-rotated PINHOLE model & loss)
    assert s_bal.initial_cost == pytest.approx(s_ref.initial_cost, rel=1e-6)
    # Strong cost reduction and close final cost parity
    assert s_bal.final_cost < 0.1 * s_bal.initial_cost
    assert s_bal.final_cost <= s_ref.final_cost * 1.15 + 1e-3


def test_fast_bal_solver_mixed_precision_and_trivial_loss(tmp_path):
    bal_path = tmp_path / "synth_bal_mp.txt"
    _write_synthetic_bal(bal_path, num_cams=6, num_pts=40, seed=31)

    opts = pt.sfm.BundleAdjustmentOptions()
    opts.linear_solver_type = pt.sfm.LinearSolverType.ITERATIVE_SCHUR
    opts.use_mixed_precision_solves = True
    opts.loss_function_type = pt.sfm.LossFunctionType.TRIVIAL
    opts.intrinsics_to_optimize = (
        pt.sfm.OptimizeIntrinsicsType.FOCAL_LENGTH_RADIAL_DISTORTION
    )
    opts.use_inner_iterations = False
    opts.max_num_iterations = 40
    opts.num_threads = 2

    recon = read_bal_file(str(bal_path))
    s_ref = pt.sfm.BundleAdjustReconstruction(opts, recon)
    s_bal = _call_bundle_adjust_bal_file(bal_path, opts)

    assert s_ref.success
    assert s_bal.success
    assert s_bal.initial_cost == pytest.approx(s_ref.initial_cost, rel=1e-6)
    assert s_bal.final_cost < 0.1 * s_bal.initial_cost
    assert s_bal.final_cost <= s_ref.final_cost * 1.15 + 1e-3


# ---------------------------------------------------------------------------
# The AVX2 kernels against the scalar code. THEIA_DISABLE_AVX2_BA is read once
# per process, so every solve runs in its own interpreter. On machines without
# AVX2 both runs are scalar.
# ---------------------------------------------------------------------------

_SOLVE_SCRIPT = """
import json, sys
import pytheia as pt

path, cfg = sys.argv[1], json.loads(sys.argv[2])
results = []
for case in cfg:
    opts = pt.sfm.BundleAdjustmentOptions()
    opts.use_inner_iterations = False
    opts.num_threads = 2
    opts.function_tolerance = 0.0
    opts.robust_loss_width = 1.345
    opts.max_num_iterations = case["iterations"]
    opts.linear_solver_type = getattr(pt.sfm.LinearSolverType, case["solver"])
    opts.loss_function_type = getattr(pt.sfm.LossFunctionType, case["loss"])
    opts.use_mixed_precision_solves = case["mixed"]
    opts.constant_camera_position = case["fix_position"]
    opts.constant_camera_orientation = case["fix_orientation"]
    opts.intrinsics_to_optimize = (
        pt.sfm.OptimizeIntrinsicsType.FOCAL_LENGTH_RADIAL_DISTORTION
        if case["intrinsics"]
        else pt.sfm.OptimizeIntrinsicsType.NONE
    )
    res = pt.sfm.BundleAdjustBALFile(path, opts)
    s = res[1] if isinstance(res, tuple) else res
    results.append([s.success, s.initial_cost, s.final_cost])
print(json.dumps(results))
"""


def _case(**kwargs):
    case = dict(
        iterations=1,
        solver="ITERATIVE_SCHUR",
        loss="HUBER",
        mixed=False,
        intrinsics=False,
        fix_position=False,
        fix_orientation=False,
    )
    case.update(kwargs)
    return case


def _solve_in_subprocess(bal_path, cases, disable_avx2, max_cached_obs=None):
    env = dict(os.environ)
    env.pop("THEIA_DISABLE_AVX2_BA", None)
    env.pop("THEIA_BAL_MAX_CACHED_OBS", None)
    if disable_avx2:
        env["THEIA_DISABLE_AVX2_BA"] = "1"
    if max_cached_obs is not None:
        env["THEIA_BAL_MAX_CACHED_OBS"] = str(max_cached_obs)
    env["PYTHONPATH"] = os.pathsep.join(
        [str(Path(pt.__file__).parent.parent), env.get("PYTHONPATH", "")]
    )
    out = subprocess.run(
        [sys.executable, "-c", _SOLVE_SCRIPT, str(bal_path), json.dumps(cases)],
        env=env,
        check=True,
        capture_output=True,
        text=True,
    )
    return json.loads(out.stdout.strip().splitlines()[-1])


def _assert_avx2_matches_scalar(bal_path, cases, max_cached_obs=None, rel=1e-6):
    avx2 = _solve_in_subprocess(bal_path, cases, False, max_cached_obs)
    scalar = _solve_in_subprocess(bal_path, cases, True, max_cached_obs)
    for case, (ok_a, init_a, final_a), (ok_s, init_s, final_s) in zip(
        cases, avx2, scalar
    ):
        assert ok_a and ok_s, case
        assert init_a == pytest.approx(init_s, rel=1e-11), case
        assert final_a == pytest.approx(final_s, rel=rel), case
        assert final_a < init_a, case


# Uncached Jacobians are only used by PCG.
_STORAGE = [
    ("SPARSE_SCHUR", None),
    ("ITERATIVE_SCHUR", None),
    ("ITERATIVE_SCHUR", 0),
]
_LOSSES = [
    "TRIVIAL",
    "HUBER",
    "SOFTLONE",
    "CAUCHY",
    "ARCTAN",
    "TUKEY",
]


@pytest.mark.parametrize("solver,max_cached_obs", _STORAGE)
def test_fast_bal_solver_avx2_matches_scalar(tmp_path, solver, max_cached_obs):
    bal_path = tmp_path / "synth_bal.txt"
    # More than one block of 256 observations, track lengths of all remainders.
    _write_synthetic_bal(bal_path, num_cams=7, num_pts=101, seed=5)
    cases = [
        _case(solver=solver, loss=loss, mixed=mixed, intrinsics=intrinsics)
        for loss in _LOSSES
        for mixed in (False, True)
        for intrinsics in (False, True)
    ]
    # One LM iteration: longer runs amplify rounding differences. TRUNCATED is
    # not exposed to Python.
    _assert_avx2_matches_scalar(bal_path, cases, max_cached_obs)


@pytest.mark.parametrize("solver,max_cached_obs", _STORAGE)
def test_fast_bal_solver_avx2_converges_like_scalar(
    tmp_path, solver, max_cached_obs
):
    bal_path = tmp_path / "synth_bal.txt"
    _write_synthetic_bal(bal_path, num_cams=7, num_pts=101, seed=5)
    cases = [
        _case(
            solver=solver,
            mixed=mixed,
            intrinsics=intrinsics,
            iterations=40,
        )
        for mixed in (False, True)
        for intrinsics in (False, True)
    ]
    _assert_avx2_matches_scalar(bal_path, cases, max_cached_obs, rel=1e-3)


@pytest.mark.parametrize("solver,max_cached_obs", _STORAGE)
def test_fast_bal_solver_avx2_fixed_camera_blocks(
    tmp_path, solver, max_cached_obs
):
    bal_path = tmp_path / "synth_bal.txt"
    _write_synthetic_bal(bal_path, num_cams=6, num_pts=45, seed=3)
    cases = [
        _case(
            solver=solver,
            # The dense solver rejects the first steps with free intrinsics.
            iterations=8,
            intrinsics=intrinsics,
            fix_position=position,
            fix_orientation=orientation,
        )
        for intrinsics in (False, True)
        for position, orientation in [(True, False), (False, True), (True, True)]
    ]
    _assert_avx2_matches_scalar(bal_path, cases, max_cached_obs, rel=1e-4)


@pytest.mark.parametrize("max_cached_obs", [None, 0])
def test_fast_bal_solver_avx2_long_tracks(tmp_path, max_cached_obs):
    # Tracks which are longer than a block of observations.
    bal_path = tmp_path / "synth_bal_long.txt"
    _write_synthetic_bal(bal_path, num_cams=300, num_pts=9, seed=11, poses=7)
    cases = [
        _case(intrinsics=intrinsics, iterations=3)
        for intrinsics in (False, True)
    ]
    _assert_avx2_matches_scalar(bal_path, cases, max_cached_obs, rel=1e-5)


@pytest.mark.parametrize("value", ["0.0", "nan", "1e300"])
def test_fast_bal_solver_invalid_observation_gives_infinite_cost(
    tmp_path, value
):
    # One camera at the origin, the point of the last observation in its
    # principal plane (0.0) or not finite.
    camera = "0 0 0 0 0 0 500 0 0"
    points = ["0.1 0.2 -5"] * 5 + [f"0.3 0.1 {value}"]
    lines = ["1 6 6"] + [f"0 {i} 1.0 2.0" for i in range(6)]
    lines += camera.split() + " ".join(points).split()
    bal_path = tmp_path / "invalid.txt"
    bal_path.write_text("\n".join(lines) + "\n", encoding="ascii")
    for disable_avx2 in (False, True):
        ((ok, initial, _),) = _solve_in_subprocess(
            bal_path, [_case()], disable_avx2
        )
        if value == "1e300":
            assert ok and np.isfinite(initial)
        else:
            assert not ok and initial == np.inf


@pytest.mark.parametrize("bad_index", ["6 0", "-1 0", "0 45", "0 -1"])
def test_bal_file_with_an_unknown_index_is_rejected(tmp_path, bad_index):
    path = tmp_path / "bad.txt"
    _write_synthetic_bal(path, num_cams=6, num_pts=45)
    lines = path.read_text(encoding="ascii").splitlines()
    lines[1] = bad_index + " " + " ".join(lines[1].split()[2:])
    path.write_text("\n".join(lines) + "\n", encoding="ascii")
    options = pt.sfm.BundleAdjustmentOptions()
    assert not pt.sfm.BundleAdjustBALFile(str(path), options).success
    assert not pt.io.ReadBALFile(str(path))[0]
