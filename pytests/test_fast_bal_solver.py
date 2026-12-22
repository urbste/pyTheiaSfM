"""Tests for direct BAL file bundle adjustment (BundleAdjustBALFile)."""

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


def _write_synthetic_bal(path, num_cams=6, num_pts=45, seed=17):
    """Generates a perturbed synthetic BAL problem in standard Bundler -Z format."""
    rng = np.random.default_rng(seed)

    # Ground-truth cameras looking down -Z (BAL convention: P = R * X + t).
    gt_cams = []
    for i in range(num_cams):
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
