# Copyright (C) 2026 The pyTheiaSfM Authors.
"""Round-trip and size tests for the compact Reconstruction binary format.

Reconstruction v2 / View v1 / Track v1 / Feature v1 write less data than the
legacy v1 layout. Files written by older builds (legacy_v1.recon) must still
load to exactly the same content.
"""

import json
import os
import re
import sys

import numpy as np
import pytest

pt = pytest.importorskip("pytheia")

DATA_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "data")
sys.path.insert(0, DATA_DIR)
from dump_recon import dump  # noqa: E402

LEGACY_RECON = os.path.join(DATA_DIR, "legacy_v1.recon")
LEGACY_EXPECTED = os.path.join(DATA_DIR, "legacy_v1_expected.json")


def _load_expected():
    with open(LEGACY_EXPECTED, encoding="utf-8") as f:
        return json.load(f)


def _read(path):
    ok, recon = pt.io.ReadReconstruction(path)
    assert ok, f"ReadReconstruction failed for {path}"
    return recon


def test_legacy_file_loads_exactly():
    recon = _read(LEGACY_RECON)
    assert dump(recon) == _load_expected()


def test_new_format_round_trip_is_lossless(tmp_path):
    recon = _read(LEGACY_RECON)
    out = str(tmp_path / "compact.recon")
    assert pt.io.WriteReconstruction(recon, out)
    assert dump(_read(out)) == _load_expected()


def test_new_format_is_smaller_than_legacy(tmp_path):
    recon = _read(LEGACY_RECON)
    out = str(tmp_path / "compact.recon")
    assert pt.io.WriteReconstruction(recon, out)
    assert os.path.getsize(out) < os.path.getsize(LEGACY_RECON)


# Each observation costs ~13 bytes (track id, flags, float32 x/y) and each track ~84 bytes
# (point, bearing, colour, inverse depth, reference view, descriptor header), so 7 views
# per track land at ~27.5 B/obs; the legacy layout was ~191 B/obs.
def test_synthetic_reconstruction_under_30_bytes_per_observation(tmp_path):
    rng = np.random.default_rng(1234)
    num_views, num_tracks, views_per_track = 50, 2000, 7

    recon = pt.sfm.Reconstruction()
    view_ids = []
    for i in range(num_views):
        vid = recon.AddView(f"img_{i}.png", 0, float(i) * 0.1)
        recon.MutableView(vid).SetIsEstimated(True)
        view_ids.append(vid)

    num_obs = 0
    for t in range(num_tracks):
        chosen = rng.choice(num_views, size=views_per_track, replace=False)
        obs = []
        for v in chosen:
            # float32-exact pixel coordinates, default covariance / depth prior
            xy = rng.uniform(0.0, 4000.0, size=2).astype(np.float32).astype(np.float64)
            obs.append((view_ids[v], pt.sfm.Feature(xy)))
        num_obs += len(obs)
        tid = recon.AddTrack(obs)
        track = recon.MutableTrack(tid)
        track.SetIsEstimated(True)
        track.SetPoint(np.array([rng.normal(), rng.normal(), 5.0 + rng.uniform(), 1.0]))

    out = str(tmp_path / "synthetic.recon")
    assert pt.io.WriteReconstruction(recon, out)
    bytes_per_obs = os.path.getsize(out) / num_obs
    print(f"synthetic: {os.path.getsize(out)} bytes, {num_obs} obs, {bytes_per_obs:.2f} B/obs")
    assert bytes_per_obs < 30.0


def _without_orientation_priors(data):
    """The View layout of files written before August 2025, which has the same
    version number: no orientation prior after the position and gravity priors."""
    prior = rb"\x03\0\0\0\x01\0\0\0.{24}\x03\0\0\0\x03\0\0\0.{72}[\0\x01]"
    return re.subn(b"(" + prior + prior + b")" + prior, rb"\1", data, flags=re.DOTALL)


def test_file_without_orientation_priors_loads(tmp_path):
    with open(LEGACY_RECON, "rb") as f:
        data, num_views = _without_orientation_priors(f.read())
    expected = _load_expected()
    assert num_views == _read(LEGACY_RECON).NumViews() > 0
    path = tmp_path / "early_2025.recon"
    path.write_bytes(data)
    recon = _read(str(path))
    assert not any(recon.View(v).HasOrientationPrior() for v in recon.ViewIds())
    actual = dump(recon)
    assert _drop_orientation_priors(actual) == _drop_orientation_priors(expected)


def _drop_orientation_priors(value):
    if isinstance(value, dict):
        return {k: _drop_orientation_priors(v) for k, v in value.items() if "orientation_prior" not in k}
    if isinstance(value, list):
        return [_drop_orientation_priors(v) for v in value]
    return value


@pytest.mark.parametrize("compact", [False, True])
def test_broken_files_are_rejected(tmp_path, compact):
    source = LEGACY_RECON
    if compact:
        source = str(tmp_path / "compact.recon")
        assert pt.io.WriteReconstruction(_read(LEGACY_RECON), source)
    with open(source, "rb") as f:
        data = f.read()
    path = tmp_path / "broken.recon"
    for size in [0, 1, 5, 20, len(data) // 3, len(data) // 2, len(data) - 1]:
        path.write_bytes(data[:size])
        ok, recon = pt.io.ReadReconstruction(str(path))
        assert not ok
        assert recon.NumViews() == recon.NumTracks() == 0
    path.write_bytes(b"\x01" + b"\xff" * 1000)
    assert not pt.io.ReadReconstruction(str(path))[0]


def test_broken_view_graph_is_rejected(tmp_path):
    graph = pt.sfm.ViewGraph()
    graph.AddEdge(0, 1, pt.sfm.TwoViewInfo())
    path = tmp_path / "graph.bin"
    assert graph.WriteToDisk(str(path))
    data = path.read_bytes()
    path.write_bytes(data[: len(data) // 2])
    assert not pt.sfm.ViewGraph().ReadFromDisk(str(path))


def test_new_view_gets_its_own_intrinsics_group(tmp_path):
    recon = pt.sfm.Reconstruction()
    recon.AddView("a", 0, 0.0)
    recon.AddView("b", 1, 1.0)
    path = str(tmp_path / "groups.recon")
    assert pt.io.WriteReconstruction(recon, path, True)
    for r in (recon, _read(path)):
        view_id = r.AddView("c", 2.0)
        assert r.CameraIntrinsicsGroupIdFromViewId(view_id) == 2
