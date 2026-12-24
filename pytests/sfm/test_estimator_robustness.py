"""Robustness tests for the SfM estimators on small synthetic scenes."""

import subprocess
import sys
import textwrap

import numpy as np
import pytest
import pytheia as pt

FOCAL = 1000.0
SIZE = 1000


def _rotation(angle_y):
    c, s = np.cos(angle_y), np.sin(angle_y)
    return np.array([[c, 0.0, -s], [0.0, 1.0, 0.0], [s, 0.0, c]])


def _prior():
    prior = pt.sfm.CameraIntrinsicsPrior()
    prior.focal_length.value = [FOCAL]
    prior.principal_point.value = [SIZE / 2.0, SIZE / 2.0]
    prior.image_width = prior.image_height = SIZE
    prior.camera_intrinsics_model_type = "PINHOLE"
    return prior


def _angle_axis(R):
    angle = np.arccos(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0))
    if angle < 1e-12:
        return np.zeros(3)
    axis = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return angle * axis / (2.0 * np.sin(angle))


def _scene(num_views=6, num_points=200, noise=0.0, weak_match=False, last_view_points=None):
    """Cameras on a line, all looking at the same points.

    With weak_match, the first and last view are only connected by a view pair
    with 10 verified matches: wrong matches between features that no other view
    pair uses.
    """
    rng = np.random.default_rng(0)
    points = rng.uniform(-2.0, 2.0, (num_points, 3))
    poses, pixels = [], []
    for i in range(num_views):
        center = np.array([i - (num_views - 1) / 2.0, rng.uniform(-0.2, 0.2), -8.0])
        R = _rotation(np.arctan2(center[0], 8.0))
        x = (points - center) @ R.T
        poses.append((R, center))
        pixels.append(
            x[:, :2] / x[:, 2:] * FOCAL + SIZE / 2.0 + noise * rng.normal(size=(num_points, 2))
        )

    recon = pt.sfm.Reconstruction()
    ids = []
    for i in range(num_views):
        view_id = recon.AddView(str(i), 0, float(i))
        recon.MutableView(view_id).SetCameraIntrinsicsPrior(_prior())
        ids.append(view_id)
    pt.sfm.SetCameraIntrinsicsFromPriors(recon)

    graph = pt.sfm.ViewGraph()
    builder = pt.sfm.TrackBuilder(2, 50)
    features = [[pt.sfm.Feature(p) for p in view] for view in pixels]
    for i in range(num_views):
        for j in range(i + 1, num_views):
            weak = weak_match and i == 0 and j == num_views - 1
            (Ri, Ci), (Rj, Cj) = poses[i], poses[j]
            info = pt.sfm.TwoViewInfo()
            info.focal_length_1 = info.focal_length_2 = FOCAL
            info.rotation_2 = _angle_axis(Rj @ Ri.T)
            position = Ri @ (Cj - Ci)
            info.position_2 = position / np.linalg.norm(position)
            info.num_verified_matches = 10 if weak else num_points
            graph.AddEdge(ids[i], ids[j], info)
            if weak:
                for _ in range(10):
                    first, second = (pt.sfm.Feature(p) for p in rng.uniform(0, SIZE, (2, 2)))
                    builder.AddFeatureCorrespondence(ids[i], first, ids[j], second)
                continue
            last = j == num_views - 1 and last_view_points is not None
            for k in range(last_view_points if last else num_points):
                builder.AddFeatureCorrespondence(ids[i], features[i][k], ids[j], features[j][k])
    builder.BuildTracks(recon)
    return graph, recon, ids


ESTIMATORS = {
    "global": pt.sfm.GlobalReconstructionEstimator,
    "incremental": pt.sfm.IncrementalReconstructionEstimator,
    "hybrid": pt.sfm.HybridReconstructionEstimator,
}


@pytest.mark.parametrize("first", ["global", "incremental", "hybrid"])
@pytest.mark.parametrize("second", ["global", "incremental", "hybrid"])
def test_estimate_on_estimated_reconstruction(first, second):
    # Run in a subprocess: a failed CHECK aborts the whole process.
    code = textwrap.dedent(
        f"""
        import runpy, sys
        ns = runpy.run_path({__file__!r})
        graph, recon, _ = ns["_scene"]()
        options = ns["pt"].sfm.ReconstructionEstimatorOptions()
        ns["ESTIMATORS"]["{first}"](options).Estimate(graph, recon)
        summary = ns["ESTIMATORS"]["{second}"](options).Estimate(graph, recon)
        assert summary.success
        assert len(summary.estimated_views) == 6, len(summary.estimated_views)
        assert len(summary.estimated_tracks) == 200, len(summary.estimated_tracks)
        """
    )
    result = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr[-2000:]


@pytest.mark.parametrize("engine", ["global", "incremental"])
def test_weak_view_pairs_do_not_contribute_to_tracks(engine):
    graph, recon, ids = _scene(weak_match=True)
    num_edges = graph.NumEdges()
    assert recon.NumTracks() == 210
    options = pt.sfm.ReconstructionEstimatorOptions()
    summary = ESTIMATORS[engine](options).Estimate(graph, recon)
    assert summary.success
    assert len(summary.estimated_views) == 6
    assert graph.NumEdges() == num_edges - 1
    assert recon.NumTracks() == 200


def test_incremental_ends_with_full_bundle_adjustment():
    graph, recon, _ = _scene(num_views=8, noise=1.0)
    options = pt.sfm.ReconstructionEstimatorOptions()
    options.intrinsics_to_optimize = pt.sfm.OptimizeIntrinsicsType.NONE
    # Never run a full bundle adjustment while views are added.
    options.full_bundle_adjustment_growth_percent = 1e9
    options.partial_bundle_adjustment_num_views = 0
    summary = pt.sfm.IncrementalReconstructionEstimator(options).Estimate(graph, recon)
    assert len(summary.estimated_views) == 8
    assert len(summary.estimated_tracks) == 200
    errors = []
    for track_id in summary.estimated_tracks:
        track = recon.Track(track_id)
        for view_id in track.ViewIds():
            view = recon.View(view_id)
            _, pixel = view.Camera().ProjectPoint(track.Point())
            errors.append(np.sum((pixel - view.GetFeature(track_id).point) ** 2))
    # Noise of 1 pixel per coordinate: the RMS error of a converged adjustment
    # is below sqrt(2).
    assert np.sqrt(np.mean(errors)) < 1.45


def test_relative_position_with_outliers():
    rng = np.random.default_rng(1)
    center = np.array([1.0, 0.2, 0.1])
    num_inliers, num_outliers = 200, 25
    points = rng.uniform([-6.0, -4.0, 4.0], [6.0, 4.0, 8.0], (num_inliers, 3))
    x1 = points[:, :2] / points[:, 2:]
    x2 = (points - center)[:, :2] / (points - center)[:, 2:]
    # Wrong matches far from the image centre.
    y1 = rng.uniform(-1.5, 1.5, (num_outliers, 2))
    y2 = rng.uniform(-1.5, 1.5, (num_outliers, 2))
    matches = [
        pt.matching.FeatureCorrespondence(pt.sfm.Feature(a), pt.sfm.Feature(b))
        for a, b in zip(np.vstack([x1, y1]), np.vstack([x2, y2]))
    ]
    success, position = pt.sfm.OptimizeRelativePositionWithKnownRotation(
        matches, np.zeros(3), np.zeros(3)
    )
    assert success
    cosine = position @ center / np.linalg.norm(center)
    assert np.degrees(np.arccos(np.clip(cosine, -1.0, 1.0))) < 0.5


def test_two_view_visibility_score():
    rng = np.random.default_rng(2)
    points = rng.uniform([-3.0, -3.0, 6.0], [3.0, 3.0, 10.0], (100, 3))
    pixels1 = points[:, :2] / points[:, 2:] * FOCAL + SIZE / 2.0
    moved = points - np.array([1.0, 0.0, 0.0])
    pixels2 = moved[:, :2] / moved[:, 2:] * FOCAL + SIZE / 2.0
    matches = [
        pt.matching.FeatureCorrespondence(pt.sfm.Feature(a), pt.sfm.Feature(b))
        for a, b in zip(pixels1, pixels2)
    ]
    success, info, inliers = pt.sfm.EstimateTwoViewInfo(
        pt.sfm.EstimateTwoViewInfoOptions(), _prior(), _prior(), matches
    )
    assert success and len(inliers) > 90
    assert info.visibility_score > 0


def test_incremental_default_localizes_views_with_few_points():
    graph, recon, _ = _scene(last_view_points=20)
    options = pt.sfm.ReconstructionEstimatorOptions()
    summary = pt.sfm.IncrementalReconstructionEstimator(options).Estimate(graph, recon)
    assert len(summary.estimated_views) == 6


def test_incremental_localizes_views_with_few_points():
    # The last view sees 20 points, fewer than 30.
    graph, recon, _ = _scene(last_view_points=20)
    options = pt.sfm.ReconstructionEstimatorOptions()
    options.min_num_absolute_pose_inliers = 15
    summary = pt.sfm.IncrementalReconstructionEstimator(options).Estimate(graph, recon)
    assert len(summary.estimated_views) == 6


def test_localize_view_from_python():
    graph, recon, ids = _scene()
    options = pt.sfm.ReconstructionEstimatorOptions()
    assert pt.sfm.IncrementalReconstructionEstimator(options).Estimate(graph, recon).success
    view = recon.MutableView(ids[-1])
    expected = view.Camera().GetPosition()
    view.MutableCamera().SetPosition(expected + 1.0)
    view.SetIsEstimated(False)
    summary = pt.solvers.RansacSummary()
    assert pt.sfm.LocalizeViewToReconstruction(
        ids[-1], pt.sfm.LocalizeViewToReconstructionOptions(), recon, summary)
    assert len(summary.inliers) == 200
    np.testing.assert_allclose(view.Camera().GetPosition(), expected, atol=1e-3)


@pytest.mark.parametrize("num_partial_views", [1, 3, 20])
def test_incremental_with_partial_bundle_adjustments_only(num_partial_views):
    # The partial adjustments optimize the newest view and the views which share
    # the most tracks with it.
    graph, recon, _ = _scene(num_views=8, noise=0.5)
    options = pt.sfm.ReconstructionEstimatorOptions()
    options.intrinsics_to_optimize = pt.sfm.OptimizeIntrinsicsType.NONE
    options.full_bundle_adjustment_growth_percent = 1e9
    options.partial_bundle_adjustment_num_views = num_partial_views
    summary = pt.sfm.IncrementalReconstructionEstimator(options).Estimate(graph, recon)
    assert summary.success
    assert len(summary.estimated_views) == 8
    assert len(summary.estimated_tracks) == 200


def test_localization_uses_p3p_by_default():
    assert pt.sfm.ReconstructionEstimatorOptions().localization_pnp_type == pt.sfm.PnPType.KNEIP


@pytest.mark.parametrize("enabled", [True, False])
def test_incremental_localizes_views_with_very_few_points_at_the_end(enabled):
    # The last view sees 10 points, fewer than min_num_absolute_pose_inliers.
    graph, recon, ids = _scene(noise=0.5, last_view_points=10)
    options = pt.sfm.ReconstructionEstimatorOptions()
    assert options.min_num_absolute_pose_inliers > 10
    options.localize_views_with_few_correspondences = enabled
    summary = pt.sfm.IncrementalReconstructionEstimator(options).Estimate(graph, recon)
    assert summary.success
    assert len(summary.estimated_views) == (6 if enabled else 5)
    if enabled:
        # Cameras on a line, 1 apart.
        positions = [recon.View(i).Camera().GetPosition() for i in ids]
        step = np.linalg.norm(positions[1] - positions[0])
        np.testing.assert_allclose(
            np.linalg.norm(positions[5] - positions[4]) / step, 1.0, atol=0.3
        )
