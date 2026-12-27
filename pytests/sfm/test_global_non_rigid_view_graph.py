"""Global SfM on a view graph whose relative translations do not determine all
camera positions, and with view pairs which are wrong but look consistent."""

import numpy as np
import pytest
import pytheia as pt

FOCAL = 1000.0
SIZE = 1000


def _rotation(angle_y):
    c, s = np.cos(angle_y), np.sin(angle_y)
    return np.array([[c, 0.0, -s], [0.0, 1.0, 0.0], [s, 0.0, c]])


def _angle_axis(R):
    angle = np.arccos(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0))
    if angle < 1e-12:
        return np.zeros(3)
    axis = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return angle * axis / (2.0 * np.sin(angle))


def _prior():
    prior = pt.sfm.CameraIntrinsicsPrior()
    prior.focal_length.value = [FOCAL]
    prior.principal_point.value = [SIZE / 2.0, SIZE / 2.0]
    prior.image_width = prior.image_height = SIZE
    prior.camera_intrinsics_model_type = "PINHOLE"
    return prior


def _scene(pairs, wrong_pairs=(), num_views=7, num_points=200, spacing=1.5, points_of_pair=None, centers=None):
    """Cameras which all see the same points, with view pairs for `pairs` only.

    The pairs in `wrong_pairs` have a relative pose which is off by about 25
    degrees although they have as many matches as the correct ones.
    """
    rng = np.random.default_rng(0)
    points = rng.uniform(-2.0, 2.0, (num_points, 3))
    poses, features = [], []
    for i in range(num_views):
        center = np.array([spacing * (i - 3) + 0.4 * rng.uniform(), rng.uniform(-1, 1), -8.0 - (i % 3)])
        if centers is not None:
            center = np.array([centers[i], 0.0, -8.0])
        R = _rotation(np.arctan2(center[0], 8.0))
        x = (points - center) @ R.T
        poses.append((R, center))
        pixels = x[:, :2] / x[:, 2:] * FOCAL + SIZE / 2.0 + 0.3 * rng.normal(size=(num_points, 2))
        features.append([pt.sfm.Feature(p) for p in pixels])

    recon = pt.sfm.Reconstruction()
    ids = []
    for i in range(num_views):
        view_id = recon.AddView(str(i), 0, float(i))
        recon.MutableView(view_id).SetCameraIntrinsicsPrior(_prior())
        ids.append(view_id)
    pt.sfm.SetCameraIntrinsicsFromPriors(recon)

    graph = pt.sfm.ViewGraph()
    builder = pt.sfm.TrackBuilder(2, 50)
    for i, j in pairs:
        (Ri, Ci), (Rj, Cj) = poses[i], poses[j]
        rotation, position = Rj @ Ri.T, Ri @ (Cj - Ci)
        if (i, j) in wrong_pairs:
            rotation = _rotation(0.45) @ rotation
            position = _rotation(-0.5) @ position
        info = pt.sfm.TwoViewInfo()
        info.focal_length_1 = info.focal_length_2 = FOCAL
        info.rotation_2 = _angle_axis(rotation)
        info.position_2 = position / np.linalg.norm(position)
        info.num_verified_matches = num_points
        graph.AddEdge(ids[i], ids[j], info)
        # A different subset of the points per pair, so that the tracks which
        # link the two groups of views come from the shared views.
        for k in range(points_of_pair(i, j) if points_of_pair else num_points):
            builder.AddFeatureCorrespondence(ids[i], features[i][k], ids[j], features[j][k])
    builder.BuildTracks(recon)
    return graph, recon, ids, poses


# Two complete groups of views which share only view 3.
GROUPS = [(i, j) for g in ((0, 1, 2, 3), (3, 4, 5, 6)) for i in g for j in g if i < j]


def _max_pair_error_degrees(recon, ids, poses):
    cameras = []
    for view_id in ids:
        view = recon.View(view_id)
        assert view.IsEstimated
        camera = view.Camera()
        cameras.append((camera.GetOrientationAsRotationMatrix(), camera.GetPosition()))
    worst = 0.0
    for i in range(len(ids)):
        for j in range(i + 1, len(ids)):
            (R1, c1), (R2, c2) = cameras[i], cameras[j]
            (G1, d1), (G2, d2) = poses[i], poses[j]
            rotation = (R2 @ R1.T) @ (G2 @ G1.T).T
            worst = max(worst, np.degrees(np.linalg.norm(_angle_axis(rotation))))
            a, b = R1 @ (c2 - c1), G1 @ (d2 - d1)
            cosine = a @ b / np.linalg.norm(a) / np.linalg.norm(b)
            worst = max(worst, np.degrees(np.arccos(np.clip(cosine, -1.0, 1.0))))
    return worst


@pytest.mark.parametrize("wrong_pairs", [(), ((0, 2), (4, 6))])
def test_views_sharing_one_view_are_placed_from_the_tracks(wrong_pairs):
    graph, recon, ids, poses = _scene(GROUPS, wrong_pairs)
    assert not pt.sfm.IsViewGraphParallelRigid(graph.GetAllEdges())
    options = pt.sfm.ReconstructionEstimatorOptions()
    options.intrinsics_to_optimize = pt.sfm.OptimizeIntrinsicsType.NONE
    summary = pt.sfm.GlobalReconstructionEstimator(options).Estimate(graph, recon)
    assert summary.success
    assert _max_pair_error_degrees(recon, ids, poses) < 0.5


# A large complete group and two more views which share only view 0 with it.
FEW_LOOSE = [(i, j) for i in range(20) for j in range(i + 1, 20)] + [(0, 20), (0, 21), (20, 21)]


def _global_positions(**values):
    # The view pairs of the two loose views share only a few of the tracks.
    graph, recon, ids, _ = _scene(FEW_LOOSE, num_views=22, num_points=100, spacing=0.3,
                                  points_of_pair=lambda i, j: 10 if j >= 20 else 100)
    options = pt.sfm.ReconstructionEstimatorOptions()
    options.intrinsics_to_optimize = pt.sfm.OptimizeIntrinsicsType.NONE
    options.num_threads = 1
    for name, value in values.items():
        setattr(options, name, value)
    assert pt.sfm.GlobalReconstructionEstimator(options).Estimate(graph, recon).success
    return np.array([recon.View(v).Camera().GetPosition() for v in ids])


def test_the_tracks_are_not_used_for_a_few_loose_views():
    without_tracks = _global_positions(use_tracks_for_non_rigid_view_graph=False)
    np.testing.assert_array_equal(_global_positions(), without_tracks)
    # With a limit of 0 ART places the views, which gives other positions.
    with_tracks = _global_positions(min_loose_view_fraction_for_tracks=0.0)
    assert not np.array_equal(with_tracks, without_tracks)


def test_a_model_without_views_is_no_success():
    graph, recon, _, _ = _scene(GROUPS)
    options = pt.sfm.ReconstructionEstimatorOptions()
    # No point can be triangulated, so no view stays estimated.
    options.triangulation_max_reprojection_error_in_pixels = 1e-9
    options.bundle_adjust_tracks = False
    summary = pt.sfm.GlobalReconstructionEstimator(options).Estimate(graph, recon)
    assert not summary.success


@pytest.mark.parametrize(
    "position_estimator", ["LEAST_UNSQUARED_DEVIATION", "NONLINEAR"]
)
def test_cameras_on_a_line_are_spaced_from_the_tracks(position_estimator):
    centers = [-1.5, -1.3, -0.6, -0.4, 1.1, 1.3]
    pairs = [(i, j) for i in range(6) for j in range(i + 1, 6)]
    graph, recon, ids, poses = _scene(pairs, num_views=6, centers=centers)
    # Parallel rigid for cameras in general configuration.
    assert pt.sfm.IsViewGraphParallelRigid(graph.GetAllEdges())
    options = pt.sfm.ReconstructionEstimatorOptions()
    options.intrinsics_to_optimize = pt.sfm.OptimizeIntrinsicsType.NONE
    options.global_position_estimator_type = getattr(
        pt.sfm.GlobalPositionEstimatorType, position_estimator
    )
    summary = pt.sfm.GlobalReconstructionEstimator(options).Estimate(graph, recon)
    assert summary.success
    assert all(recon.View(v).IsEstimated() for v in ids)
    found = np.array([recon.View(v).Camera().GetPosition() for v in ids])
    gaps = np.linalg.norm(np.diff(found, axis=0), axis=1)
    np.testing.assert_allclose(gaps / gaps.sum(), np.diff(centers) / np.sum(np.diff(centers)), atol=0.01)


def _edges(pairs):
    return {(i, j): pt.sfm.TwoViewInfo() for i, j in pairs}


def _cycle(n):
    return [(i, i + 1) for i in range(n - 1)] + [(0, n - 1)]


@pytest.mark.parametrize(
    "pairs, rigid",
    [
        ([(0, 1)], True),
        ([(0, 1), (1, 2), (0, 2)], True),
        ([(0, 1), (1, 2)], False),
        # A view with a single edge.
        ([(0, 1), (1, 2), (0, 2), (2, 3)], False),
        # Two triangles which share one view.
        ([(0, 1), (1, 2), (0, 2), (2, 3), (3, 4), (2, 4)], False),
        # In three dimensions a cycle of up to four views is rigid, longer ones
        # are not.
        (_cycle(4), True),
        (_cycle(5), False),
        # Rigid, but no view has two edges into a rigid part of the graph.
        ([(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4),
          (0, 4), (1, 5), (2, 6), (3, 7)], True),
        # Two disconnected pairs.
        ([(0, 1), (2, 3)], False),
    ],
)
def test_parallel_rigidity(pairs, rigid):
    assert pt.sfm.IsViewGraphParallelRigid(_edges(pairs)) == rigid


def test_parallel_rigidity_of_a_large_graph():
    pairs = [(i, j) for i in range(2000) for j in (i + 1, i + 2) if j < 2000]
    assert pt.sfm.IsViewGraphParallelRigid(_edges(pairs))
    assert not pt.sfm.IsViewGraphParallelRigid(_edges(pairs + [(1999, 2000)]))
