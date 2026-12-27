"""The initial view pair of incremental SfM on photos with a near duplicate."""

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


def _scene(num_views=6):
    """Cameras spread around a distant object, and a near duplicate of view 0.

    The duplicate pair also sees points close to the cameras which no other view
    sees, so it has the most matches. Only those close points are triangulated
    from it: a model which no other view can be added to.
    """
    rng = np.random.default_rng(0)
    object_points = rng.uniform(-2.0, 2.0, (300, 3))
    poses = []
    for angle in np.linspace(-0.9, 0.9, num_views):
        center = 10.0 * np.array([np.sin(angle), 0.02 * angle, -np.cos(angle)])
        poses.append((_rotation(-angle), center))
    R0, C0 = poses[0]
    poses.append((R0, C0 + R0.T @ np.array([0.1, 0.0, 0.0])))
    duplicate = num_views
    # Points 1 to 1.5 units in front of the duplicates: about 5 degrees.
    near = rng.uniform([-0.4, -0.4, 1.0], [0.4, 0.4, 1.5], (200, 3)) @ R0 + C0

    recon = pt.sfm.Reconstruction()
    ids = []
    for i in range(num_views + 1):
        view_id = recon.AddView(str(i), i, float(i))
        prior = pt.sfm.CameraIntrinsicsPrior()
        prior.focal_length.value = [FOCAL]
        prior.principal_point.value = [SIZE / 2.0, SIZE / 2.0]
        prior.image_width = prior.image_height = SIZE
        prior.camera_intrinsics_model_type = "PINHOLE"
        recon.MutableView(view_id).SetCameraIntrinsicsPrior(prior)
        ids.append(view_id)
    pt.sfm.SetCameraIntrinsicsFromPriors(recon)

    def project(i, points):
        R, C = poses[i]
        x = (points - C) @ R.T
        pixels = x[:, :2] / x[:, 2:] * FOCAL + SIZE / 2.0 + 0.3 * rng.normal(size=(len(points), 2))
        return [pt.sfm.Feature(p) for p in pixels]

    object_features = [project(i, object_points) for i in range(num_views + 1)]
    near_features = [project(i, near) for i in (0, duplicate)]

    graph = pt.sfm.ViewGraph()
    builder = pt.sfm.TrackBuilder(2, 50)
    for i in range(num_views + 1):
        for j in range(i + 1, num_views + 1):
            (Ri, Ci), (Rj, Cj) = poses[i], poses[j]
            position = Ri @ (Cj - Ci)
            info = pt.sfm.TwoViewInfo()
            info.focal_length_1 = info.focal_length_2 = FOCAL
            info.rotation_2 = _angle_axis(Rj @ Ri.T)
            info.position_2 = position / np.linalg.norm(position)
            matches = [(object_features[i][k], object_features[j][k]) for k in range(len(object_points))]
            if (i, j) == (0, duplicate):
                matches += list(zip(*near_features))
            info.num_verified_matches = len(matches)
            graph.AddEdge(ids[i], ids[j], info)
            for f1, f2 in matches:
                builder.AddFeatureCorrespondence(ids[i], f1, ids[j], f2)
    builder.BuildTracks(recon)
    return graph, recon, ids, poses


def _max_pair_error_degrees(recon, ids, poses):
    worst = 0.0
    cameras = [recon.View(v).Camera() for v in ids]
    cameras = [(c.GetOrientationAsRotationMatrix(), c.GetPosition()) for c in cameras]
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


def _estimate(min_angle=None):
    graph, recon, ids, poses = _scene()
    options = pt.sfm.ReconstructionEstimatorOptions()
    options.intrinsics_to_optimize = pt.sfm.OptimizeIntrinsicsType.NONE
    if min_angle is not None:
        options.min_initial_pair_triangulation_angle_degrees = min_angle
    summary = pt.sfm.IncrementalReconstructionEstimator(options).Estimate(graph, recon)
    assert summary.success
    return recon, ids, poses


def test_a_near_duplicate_pair_is_not_the_initial_pair():
    recon, ids, poses = _estimate()
    assert all(recon.View(v).IsEstimated() for v in ids)
    assert _max_pair_error_degrees(recon, ids, poses) < 0.5


def test_without_the_angle_limit_the_pair_with_most_matches_is_taken():
    recon, ids, _ = _estimate(min_angle=0.0)
    assert sum(recon.View(v).IsEstimated() for v in ids) < len(ids)


@pytest.mark.parametrize("min_angle", [60.0, 170.0])
def test_the_limit_is_relaxed_if_no_pair_reaches_it(min_angle):
    recon, ids, poses = _estimate(min_angle)
    assert all(recon.View(v).IsEstimated() for v in ids)
    assert _max_pair_error_degrees(recon, ids, poses) < 0.5


def test_a_model_without_views_is_no_success():
    graph, recon, ids, _ = _scene()
    options = pt.sfm.ReconstructionEstimatorOptions()
    options.intrinsics_to_optimize = pt.sfm.OptimizeIntrinsicsType.NONE
    assert pt.sfm.IncrementalReconstructionEstimator(options).Estimate(graph, recon).success
    # Continue from the model with a limit which no observation meets: every
    # point is removed and with it every view.
    options.max_reprojection_error_in_pixels = 1e-9
    summary = pt.sfm.IncrementalReconstructionEstimator(options).Estimate(graph, recon)
    assert sum(recon.View(v).IsEstimated() for v in ids) < 2
    assert not summary.success
