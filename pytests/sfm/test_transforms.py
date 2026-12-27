import numpy as np
import pytest

import pytheia as pt


def test_TransformReconstruction():
    recon = pt.sfm.Reconstruction()
    # add a view
    view_id = recon.AddView("v1", 0, 0)
    view = recon.View(view_id)
    view.SetIsEstimated(True)
    camera = view.MutableCamera()
    cam_pos = np.array([0, 0, 10])
    camera.SetPosition(cam_pos)

    # add a track
    track_id = recon.AddTrack()
    point = np.array([0, 1, 0, 1], dtype=np.float32)
    track = recon.MutableTrack(track_id)
    track.SetPoint(point)
    track.SetIsEstimated(True)

    # transform reconstruction
    scale = 2.0
    rotation = np.eye(3, dtype=np.float32)
    translation = np.array([1, 1, 1])
    pt.sfm.TransformReconstruction(recon, rotation, translation, scale)

    point_transformed = recon.Track(track_id).Point()
    point_transformed = point_transformed[0:3] / point_transformed[3]

    assert (scale * rotation @ point[0:3]
            + translation == point_transformed).any()
    assert (scale * rotation @ cam_pos + translation
            == recon.View(view_id).Camera().GetPosition()).any()


def test_AlignReconstructions():
    scale = 2.0
    rotation = np.eye(3, dtype=np.float32)
    translation = np.array([1, 1, 1])
    nr_cams = 10
    recon_fix = pt.sfm.Reconstruction()
    recon_to_align = pt.sfm.Reconstruction()

    # generate random cam poses
    X = np.random.random((nr_cams, 3))
    for i in range(nr_cams):
        view_id = recon_fix.AddView(str(i), 0, i)
        view = recon_fix.View(view_id)
        view.SetIsEstimated(True)
        view.MutableCamera().SetPosition(X[i, :])
        # add a track
        track_id = recon_fix.AddTrack()
        point = np.array([0, i, 0, 1], dtype=np.float32)
        track = recon_fix.MutableTrack(track_id)
        track.SetPoint(point)
        track.SetIsEstimated(True)

    for i in range(nr_cams):
        view_id = recon_to_align.AddView(str(i), 0, i)
        view = recon_to_align.View(view_id)
        view.SetIsEstimated(True)
        view.MutableCamera().SetPosition(X[i, :])

        # add a track
        track_id = recon_to_align.AddTrack()
        point = np.array([0, i, 0, 1], dtype=np.float32)
        track = recon_to_align.MutableTrack(track_id)
        track.SetPoint(point)
        track.SetIsEstimated(True)

    pt.sfm.TransformReconstruction(recon_fix, rotation, translation, scale)

    pt.sfm.AlignReconstructions(recon_fix, recon_to_align)

    track_ids = recon_to_align.TrackIds()
    for i in track_ids:
        assert np.linalg.norm(recon_to_align.Track(
            i).Point() - recon_fix.Track(i).Point()) < 1e-10

    view_ids = recon_to_align.ViewIds()
    for i in view_ids:
        assert np.linalg.norm(recon_to_align.View(i).Camera(
        ).GetPosition() - recon_fix.View(i).Camera().GetPosition()) < 1e-10


def _rotation(angle_axis):
    angle = np.linalg.norm(angle_axis)
    k = np.asarray(angle_axis) / angle
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * K @ K


@pytest.mark.parametrize("extent", [1e-4, 1.0, 1e4])
@pytest.mark.parametrize("offset", [0.0, 5e6])
@pytest.mark.parametrize("planar", [False, True])
def test_umeyama_coplanar_units_and_offsets(extent, offset, planar):
    rng = np.random.default_rng(0)
    local = rng.uniform(-0.5, 0.5, (20, 3)) * extent
    if planar:
        local[:, 2] = 0.0
    origin = np.array([offset, offset, 0.0])
    left = origin + local
    R = _rotation([0.3, -0.2, 1.1])
    scale = 1.7
    # |target| stays near |origin|, so that the rounding of the data does.
    right = origin + scale * local @ R.T

    R_est, t_est, s_est = pt.sfm.AlignPointCloudsUmeyama(list(left), list(right))

    tolerance = 1e-9 + 20 * np.spacing(offset) / extent
    assert np.linalg.det(R_est) == pytest.approx(1.0)
    np.testing.assert_allclose(R_est, R, atol=tolerance)
    assert s_est == pytest.approx(scale, rel=tolerance)
    residual = s_est * left @ R_est.T + t_est - right
    assert np.abs(residual).max() <= 1e-6 * extent + 20 * np.spacing(offset)


def test_umeyama_mirrored_plane_gives_a_rotation():
    left = np.random.default_rng(1).uniform(-1, 1, (10, 3))
    left[:, 2] = 0.0
    right = left * [1.0, -1.0, 1.0]
    R, t, s = pt.sfm.AlignPointCloudsUmeyama(list(left), list(right))
    assert np.linalg.det(R) == pytest.approx(1.0)
    np.testing.assert_allclose(s * left @ R.T + t, right, atol=1e-12)


@pytest.mark.parametrize("points", [
    [[0, 0, 0]],
    [[0, 0, 0], [1, 0, 0]],
    [[i, 2 * i, 3 * i] for i in range(6)],
    [[5e6 + 0.1 * i, 5e6 + 0.3 * i, 7 * i] for i in range(6)],
    [[5e6 + 0.1, 5e6 + 0.2, 0.3]] * 7,
    [],
])
def test_umeyama_degenerate_points_give_identity(points):
    left = [np.array(p, dtype=np.float64) for p in points]
    right = [2.0 * p + 1.0 for p in left]
    R, t, s = pt.sfm.AlignPointCloudsUmeyama(left, right)
    np.testing.assert_array_equal(R, np.eye(3))
    np.testing.assert_array_equal(t, np.zeros(3))
    assert s == 1.0


def _cameras(positions):
    recon = pt.sfm.Reconstruction()
    for i, position in enumerate(positions):
        view_id = recon.AddView(str(i), 0, i)
        view = recon.MutableView(view_id)
        view.SetIsEstimated(True)
        view.MutableCamera().SetPosition(position)
    return recon


def _positions(recon):
    return np.array([recon.View(v).Camera().GetPosition()
                     for v in sorted(recon.ViewIds())])


@pytest.mark.parametrize("robust", [False, True])
def test_align_reconstructions_coplanar_cameras(robust):
    positions = np.random.default_rng(2).uniform(-5, 5, (12, 3))
    positions[:, 2] = 100.0
    R = _rotation([0.1, 0.2, 2.0])
    fixed = _cameras(3.0 * positions @ R.T + [10.0, 20.0, 30.0])
    variable = _cameras(positions)
    if robust:
        pt.sfm.AlignReconstructionsRobust(0.01, fixed, variable)
    else:
        pt.sfm.AlignReconstructions(fixed, variable)
    np.testing.assert_allclose(_positions(variable), _positions(fixed),
                               atol=1e-8)


@pytest.mark.parametrize("robust", [False, True])
@pytest.mark.parametrize("num_views", [0, 2, 3, 8])
def test_align_reconstructions_reports_failure(robust, num_views):
    # Cameras on a line; 0 to 3 views are also too few for the robust variant.
    positions = np.array([[i, 0.0, 0.0] for i in range(num_views)])
    fixed = _cameras(positions * 2.0 + 1.0)
    variable = _cameras(positions)
    with pytest.raises(RuntimeError, match="unchanged"):
        if robust:
            pt.sfm.AlignReconstructionsRobust(0.1, fixed, variable)
        else:
            pt.sfm.AlignReconstructions(fixed, variable)
    if num_views:
        np.testing.assert_array_equal(_positions(variable), positions)


def test_align_reconstructions_robust_without_consensus():
    # Unrelated camera positions: no model has as many inliers as a sample.
    rng = np.random.default_rng(3)
    positions = rng.uniform(-5, 5, (8, 3))
    fixed = _cameras(rng.uniform(-5, 5, (8, 3)))
    variable = _cameras(positions)
    with pytest.raises(RuntimeError, match="unchanged"):
        pt.sfm.AlignReconstructionsRobust(1e-6, fixed, variable)
    np.testing.assert_array_equal(_positions(variable), positions)


if __name__ == "__main__":
    test_TransformReconstruction()
    test_AlignReconstructions()
