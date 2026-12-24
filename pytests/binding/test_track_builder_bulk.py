"""TrackBuilder.AddFeatureCorrespondences, the array form of
AddFeatureCorrespondence."""

import numpy as np
import pytest

pt = pytest.importorskip("pytheia")


def _reconstruction(num_views):
    recon = pt.sfm.Reconstruction()
    ids = [recon.AddView(str(i), 0, float(i)) for i in range(num_views)]
    return recon, ids


def _tracks(recon):
    return sorted(
        tuple(sorted(
            (view_id, tuple(recon.View(view_id).GetFeature(track_id).point))
            for view_id in recon.Track(track_id).ViewIds()))
        for track_id in recon.TrackIds())


def _matches():
    rng = np.random.default_rng(3)
    points = rng.uniform(0, 1000, (3, 40, 2))
    pairs = [(0, 1), (1, 2), (0, 2)]
    matches = []
    for i, j in pairs:
        rows = rng.permutation(40)[:30]
        matches.append((i, j, points[i][rows], points[j][rows]))
    return matches


@pytest.mark.parametrize("convert", [
    np.asarray,
    np.asfortranarray,
    lambda a: a.astype(np.float32),
])
def test_same_tracks_as_single_calls(convert):
    single, ids = _reconstruction(3)
    bulk, _ = _reconstruction(3)
    single_builder = pt.sfm.TrackBuilder(2, 50)
    bulk_builder = pt.sfm.TrackBuilder(2, 50)
    for i, j, p, q in _matches():
        p, q = convert(p), convert(q)
        for a, b in zip(p, q):
            single_builder.AddFeatureCorrespondence(
                ids[i], pt.sfm.Feature(a), ids[j], pt.sfm.Feature(b))
        bulk_builder.AddFeatureCorrespondences(ids[i], ids[j], p, q)
    single_builder.BuildTracks(single)
    bulk_builder.BuildTracks(bulk)
    assert single.NumTracks() > 0
    assert _tracks(single) == _tracks(bulk)


def test_empty_arrays_add_nothing():
    recon, ids = _reconstruction(2)
    builder = pt.sfm.TrackBuilder(2, 50)
    builder.AddFeatureCorrespondences(ids[0], ids[1], np.empty((0, 2)), np.empty((0, 2)))
    builder.BuildTracks(recon)
    assert recon.NumTracks() == 0


def test_invalid_arguments():
    _, ids = _reconstruction(2)
    builder = pt.sfm.TrackBuilder(2, 50)
    with pytest.raises(ValueError):
        builder.AddFeatureCorrespondences(ids[0], ids[0], np.zeros((2, 2)), np.ones((2, 2)))
    with pytest.raises(ValueError):
        builder.AddFeatureCorrespondences(ids[0], ids[1], np.zeros((2, 2)), np.ones((3, 2)))
    with pytest.raises(TypeError):
        builder.AddFeatureCorrespondences(ids[0], ids[1], np.zeros((2, 3)), np.ones((2, 3)))
