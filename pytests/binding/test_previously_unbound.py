"""Calls which raised TypeError or could not be written before, because a type
in their signature was not bound."""

import gc

import numpy as np
import pytest

pt = pytest.importorskip("pytheia")


def test_geometric_verification_options():
    options = pt.matching.FeatureMatcherOptions()
    verification = options.geometric_verification_options
    assert isinstance(verification, pt.sfm.TwoViewMatchGeometricVerificationOptions)
    verification.min_num_inlier_matches = 17
    verification.guided_matching = True
    verification.estimate_twoview_info_options.max_ransac_iterations = 123
    again = options.geometric_verification_options
    assert again.min_num_inlier_matches == 17
    assert again.guided_matching is True
    assert again.estimate_twoview_info_options.max_ransac_iterations == 123

    other = pt.sfm.TwoViewMatchGeometricVerificationOptions()
    other.final_max_reprojection_error = 2.5
    options.geometric_verification_options = other
    assert options.geometric_verification_options.final_max_reprojection_error == 2.5


# A 90 degree rotation around z, as [w, x, y, z].
QUATERNION = np.array([np.sqrt(0.5), 0.0, 0.0, np.sqrt(0.5)])
ROTATION = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])


def test_sim3_quaternion():
    sim3 = pt.math.Sim3d(QUATERNION, np.zeros(3), 2.0)
    assert np.allclose(sim3.quaternion(), QUATERNION)
    assert np.isclose(sim3.scale(), 2.0)

    other = pt.math.Sim3d(np.eye(3), np.zeros(3), 3.0)
    other.set_quaternion(5.0 * QUATERNION)
    assert np.allclose(other.quaternion(), QUATERNION)
    assert np.isclose(other.scale(), 3.0)
    with pytest.raises(ValueError):
        other.set_quaternion(np.zeros(4))


def test_se3_set_quaternion():
    se3 = pt.math.SE3d()
    se3.set_quaternion(QUATERNION)
    assert np.allclose(se3.rotation_matrix(), ROTATION)
    with pytest.raises(ValueError):
        se3.set_quaternion(np.zeros(4))


def _triplet_scene():
    centers = [np.zeros(3), np.array([1.0, 0.0, 0.0]), np.array([0.0, 2.0, 0.0])]
    points = [
        np.array([x, y, 5.0 + 0.1 * x]) for x in (-1.0, 0.5, 1.5) for y in (-1.0, 1.0)
    ]
    features = [
        [pt.sfm.Feature((X - c)[:2] / (X - c)[2]) for X in points] for c in centers
    ]

    triplet = pt.sfm.ViewTriplet()
    triplet.view_ids = (0, 1, 2)
    for name, i, j in (
        ("info_one_two", 0, 1),
        ("info_one_three", 0, 2),
        ("info_two_three", 1, 2),
    ):
        info = pt.sfm.TwoViewInfo()
        info.rotation_2 = np.zeros(3)
        baseline = centers[j] - centers[i]
        info.position_2 = baseline / np.linalg.norm(baseline)
        setattr(triplet, name, info)
    return triplet, features


def test_compute_triplet_baseline_ratios():
    triplet, features = _triplet_scene()
    assert triplet.view_ids == (0, 1, 2)
    success, baselines = pt.sfm.ComputeTripletBaselineRatios(triplet, *features)
    assert success
    assert np.allclose(baselines, [1.0, 2.0, np.sqrt(5.0)], atol=1e-6)
    with pytest.raises(ValueError):
        pt.sfm.ComputeTripletBaselineRatios(
            triplet, features[0], features[1], features[2][:-1]
        )


def test_estimate_radial_homography_matrix():
    focal, distortion = 1000.0, -0.1

    def distort(u):
        r2 = u @ u
        if r2 == 0.0:
            return u
        return u * (1.0 - np.sqrt(1.0 - 4.0 * distortion * r2)) / (
            2.0 * distortion * r2
        )

    correspondences = []
    for i in range(-4, 5):
        for j in range(-4, 5):
            X = np.array([i, j, 3.0])
            left = distort(X[:2] / X[2])
            Y = X + np.array([-1.3, 0.0, 0.0])
            right = distort(Y[:2] / Y[2])
            c = pt.sfm.RadialDistortionFeatureCorrespondence()
            c.feature_left = focal * left
            c.feature_right = focal * right
            c.normalized_feature_left = left
            c.normalized_feature_right = right
            c.focal_length_estimate_left = focal
            c.focal_length_estimate_right = focal
            correspondences.append(c)

    params = pt.solvers.RansacParameters()
    params.rng = pt.solvers.RandomNumberGenerator(42)
    params.error_thresh = 3.0
    params.failure_probability = 0.01
    params.min_iterations = 1
    params.max_iterations = 1000
    success, result, summary = pt.sfm.EstimateRadialHomographyMatrix(
        params, pt.sfm.RansacType.RANSAC, correspondences
    )
    assert success
    assert isinstance(result, pt.sfm.RadialHomographyResult)
    assert result.H.shape == (3, 3)
    assert np.isclose(result.l1, distortion, rtol=0.1)
    assert np.isclose(result.l2, distortion, rtol=0.1)
    assert len(summary.inliers) > 0
    with pytest.raises(AttributeError):
        result.l1 = 0.0


def test_bundle_adjuster_from_python():
    rng = np.random.default_rng(3)
    recon = pt.sfm.Reconstruction()
    view_ids = []
    for i in range(3):
        view_id = recon.AddView(f"{i}.jpg", 0, float(i))
        view = recon.MutableView(view_id)
        view.SetIsEstimated(True)
        camera = view.MutableCamera()
        camera.SetImageSize(640, 480)
        camera.SetFocalLength(500.0)
        camera.SetPrincipalPoint(320.0, 240.0)
        camera.SetPosition(np.array([0.5 * i, 0.0, 0.0]))
        view_ids.append(view_id)

    track_ids = []
    for _ in range(30):
        point = np.array([*rng.uniform(-1.0, 1.0, 2), rng.uniform(4.0, 6.0), 1.0])
        track_id = recon.AddTrack()
        track = recon.MutableTrack(track_id)
        track.SetPoint(point)
        track.SetIsEstimated(True)
        for view_id in view_ids:
            _, pixel = recon.View(view_id).Camera().ProjectPoint(point)
            recon.AddObservation(
                view_id, track_id, pt.sfm.Feature(pixel + rng.normal(0.0, 0.5, 2))
            )
        track_ids.append(track_id)

    adjuster = pt.sfm.BundleAdjuster(pt.sfm.BundleAdjustmentOptions(), recon)
    for view_id in view_ids:
        adjuster.AddView(view_id)
    for track_id in track_ids:
        adjuster.AddTrack(track_id)

    # The adjuster keeps the reconstruction alive.
    del recon, view, camera, track
    gc.collect()
    summary = adjuster.Optimize()
    assert summary.success
    assert summary.final_cost < summary.initial_cost
