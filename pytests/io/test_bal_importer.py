"""Tests for the BAL (Bundle Adjustment in the Large) importer."""

import bz2
import numpy as np
import pytest

pt = pytest.importorskip("pytheia")
from pytheia.importers import read_bal_file


def _write_mini_bal(path, compress=False):
    # 2 cameras looking down -Z (BAL convention) observing 4 3D points at z=-5.
    pts = np.array(
        [
            [-1.0, -0.5, -5.0],
            [1.0, -0.5, -5.0],
            [-1.0, 0.5, -5.0],
            [1.0, 0.5, -5.0],
        ],
        dtype=np.float64,
    )
    cams = [
        np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 500.0, -0.05, 0.01]),
        np.array([0.0, 0.05, 0.0, -0.5, 0.0, 0.0, 500.0, -0.05, 0.01]),
    ]
    obs = []
    for ci, c in enumerate(cams):
        # Rodrigues rotation for tiny angle-axis
        th = np.linalg.norm(c[:3])
        if th > 1e-12:
            k = c[:3] / th
            K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
            R = np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * (K @ K)
        else:
            R = np.eye(3)
        for pi, X in enumerate(pts):
            P = R @ X + c[3:6]
            px, py = -P[0] / P[2], -P[1] / P[2]
            r2 = px * px + py * py
            d = 1.0 + c[7] * r2 + c[8] * r2 * r2
            u = c[6] * d * px
            v = c[6] * d * py
            obs.append((ci, pi, u, v))

    lines = [f"{len(cams)} {len(pts)} {len(obs)}"]
    for ci, pi, u, v in obs:
        lines.append(f"{ci} {pi} {u:.12f} {v:.12f}")
    for c in cams:
        for val in c:
            lines.append(f"{val:.12f}")
    for X in pts:
        for val in X:
            lines.append(f"{val:.12f}")
    payload = ("\n".join(lines) + "\n").encode("ascii")
    if compress:
        path.write_bytes(bz2.compress(payload))
    else:
        path.write_bytes(payload)


@pytest.mark.parametrize("compress", [False, True])
def test_read_bal_file_zero_reprojection_error(tmp_path, compress):
    p = tmp_path / ("mini.txt.bz2" if compress else "mini.txt")
    _write_mini_bal(p, compress=compress)
    recon = read_bal_file(str(p))
    assert recon.NumViews() == 2
    assert recon.NumTracks() == 4
    err = pt.sfm.ComputeMeanReprojectionError(recon)
    assert err < 1e-9
