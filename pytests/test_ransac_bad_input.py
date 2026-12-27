"""RANSAC estimators report failure for input they cannot fit a model to."""

import numpy as np
import pytest
import pytheia as pt

NAN = float("nan")


def _params(**kwargs):
    params = pt.solvers.RansacParameters()
    params.error_thresh = 1e-4
    params.rng = pt.solvers.RandomNumberGenerator(1)
    params.max_iterations = 200
    for name, value in kwargs.items():
        setattr(params, name, value)
    return params


def _match(p1, p2):
    return pt.matching.FeatureCorrespondence(
        pt.sfm.Feature(p1[0], p1[1], 1.0), pt.sfm.Feature(p2[0], p2[1], 1.0)
    )


def _matches(n, value):
    return [_match((value, value), (value, value)) for _ in range(n)]


def _matches_2d3d(n, value):
    return [
        pt.sfm.FeatureCorrespondence2D3D(np.full(2, value), np.full(3, value))
        for _ in range(n)
    ]


def _camera_matches(n, value):
    matches = []
    for _ in range(n):
        match = pt.sfm.CameraAndFeatureCorrespondence2D3D()
        match.observation = pt.sfm.Feature(value, value)
        match.point3d = np.array([value, value, value, 1.0])
        matches.append(match)
    return matches


def _radial_matches(n, value):
    matches = []
    for _ in range(n):
        match = pt.sfm.RadialDistortionFeatureCorrespondence()
        match.feature_left = np.full(2, value)
        match.feature_right = np.full(2, value)
        matches.append(match)
    return matches


RANSAC = pt.sfm.RansacType.RANSAC

# name: (run(params, ransac_type, number of data, value of all coordinates),
#        sample size)
ESTIMATORS = {
    "homography": (lambda p, t, n, v: pt.sfm.EstimateHomography(p, t, _matches(n, v)), 4),
    "essential": (lambda p, t, n, v: pt.sfm.EstimateEssentialMatrix(p, t, _matches(n, v)), 5),
    "fundamental": (lambda p, t, n, v: pt.sfm.EstimateFundamentalMatrix(p, t, _matches(n, v)), 7),
    "relative_pose": (lambda p, t, n, v: pt.sfm.EstimateRelativePose(p, t, _matches(n, v)), 5),
    "known_orientation_relative": (
        lambda p, t, n, v: pt.sfm.EstimateRelativePoseWithKnownOrientation(p, t, _matches(n, v)),
        2,
    ),
    "uncalibrated_relative": (
        lambda p, t, n, v: pt.sfm.EstimateUncalibratedRelativePose(
            p, t, _matches(n, v), np.array([100.0, 5000.0])
        ),
        8,
    ),
    "monodepth": (lambda p, t, n, v: pt.sfm.EstimateMonoDepthRelativePose(p, t, _matches(n, v)), 3),
    "monodepth_shared": (
        lambda p, t, n, v: pt.sfm.EstimateMonoDepthRelativePoseSharedFocal(p, t, _matches(n, v)),
        3,
    ),
    "monodepth_varying": (
        lambda p, t, n, v: pt.sfm.EstimateMonoDepthRelativePoseVaryingFocal(p, t, _matches(n, v)),
        3,
    ),
    "calibrated_absolute": (
        lambda p, t, n, v: pt.sfm.EstimateCalibratedAbsolutePose(
            p, t, pt.sfm.PnPType.KNEIP, _matches_2d3d(n, v)
        ),
        3,
    ),
    "uncalibrated_absolute": (
        lambda p, t, n, v: pt.sfm.EstimateUncalibratedAbsolutePose(p, t, _matches_2d3d(n, v)),
        4,
    ),
    "radial_dist_absolute": (
        lambda p, t, n, v: pt.sfm.EstimateRadialDistUncalibratedAbsolutePose(
            p, t, _matches_2d3d(n, v), pt.sfm.RadialDistUncalibratedAbsolutePoseMetaData()
        ),
        4,
    ),
    "known_orientation_absolute": (
        lambda p, t, n, v: pt.sfm.EstimateAbsolutePoseWithKnownOrientation(
            p, t, np.zeros(3), _matches_2d3d(n, v)
        ),
        2,
    ),
    "rigid_2d3d": (
        lambda p, t, n, v: pt.sfm.EstimateRigidTransformation2D3D(p, t, _camera_matches(n, v)),
        4,
    ),
    "similarity_2d3d": (
        lambda p, t, n, v: pt.sfm.EstimateSimilarityTransformation2D3D(p, t, _camera_matches(n, v)),
        4,
    ),
    "radial_homography": (
        lambda p, t, n, v: pt.sfm.EstimateRadialHomographyMatrix(p, t, _radial_matches(n, v)),
        6,
    ),
    "plane": (
        lambda p, t, n, v: pt.sfm.EstimateDominantPlaneFromPoints(p, t, [np.full(3, v)] * n),
        3,
    ),
}


@pytest.mark.parametrize("name", ESTIMATORS)
@pytest.mark.parametrize("count", ["empty", "one_too_few"])
def test_too_few_data(name, count):
    run, sample_size = ESTIMATORS[name]
    n = 0 if count == "empty" else sample_size - 1
    success, _, summary = run(_params(), RANSAC, n, 0.1)
    assert not success
    assert list(summary.inliers) == []
    assert summary.num_iterations == 0


@pytest.mark.parametrize("name", ESTIMATORS)
@pytest.mark.parametrize("ransac_type", ["RANSAC", "PROSAC", "LMED"])
def test_nan_data(name, ransac_type):
    run, _ = ESTIMATORS[name]
    success, _, summary = run(_params(), getattr(pt.sfm.RansacType, ransac_type), 30, NAN)
    assert not success
    assert list(summary.inliers) == []


@pytest.mark.parametrize("name", ESTIMATORS)
def test_identical_data_does_not_crash(name):
    run, sample_size = ESTIMATORS[name]
    success, _, summary = run(_params(), RANSAC, 30, 0.1)
    # Coinciding data fit some models exactly, so success is possible.
    assert not success or len(summary.inliers) >= sample_size


def test_radial_homography_result_is_returned():
    _, result, _ = pt.sfm.EstimateRadialHomographyMatrix(_params(), RANSAC, [])
    np.testing.assert_array_equal(result.H, np.eye(3))
    assert result.l1 == 0.0 and result.l2 == 0.0


def test_identical_correspondences_give_no_homography():
    success, homography, summary = pt.sfm.EstimateHomography(_params(), RANSAC, _matches(30, 0.1))
    assert not success
    assert list(summary.inliers) == []
    assert np.all(np.isfinite(homography))


def test_returned_models_are_initialized():
    _, homography, _ = pt.sfm.EstimateHomography(_params(), RANSAC, [])
    np.testing.assert_array_equal(homography, np.eye(3))
    _, essential, _ = pt.sfm.EstimateEssentialMatrix(_params(), RANSAC, [])
    np.testing.assert_array_equal(essential, np.zeros((3, 3)))
    _, pose, _ = pt.sfm.EstimateUncalibratedAbsolutePose(_params(), RANSAC, [])
    np.testing.assert_array_equal(pose.rotation, np.eye(3))
    np.testing.assert_array_equal(pose.position, np.zeros(3))
    assert pose.focal_length == 0.0
    relative = pt.sfm.RelativePose()
    np.testing.assert_array_equal(relative.rotation, np.eye(3))
    np.testing.assert_array_equal(relative.position, np.zeros(3))


def _homography_matches(n):
    rng = np.random.default_rng(0)
    homography = np.array([[1.0, 0.05, 0.1], [-0.02, 0.95, -0.05], [0.03, 0.01, 1.0]])
    matches = []
    for point in rng.uniform(-0.5, 0.5, (n, 2)):
        mapped = homography @ np.append(point, 1.0)
        matches.append(_match(point, mapped[:2] / mapped[2]))
    return matches, homography


@pytest.mark.parametrize("ransac_type", ["RANSAC", "PROSAC", "LMED"])
@pytest.mark.parametrize("n", [4, 5, 50])
def test_exact_data_succeeds(ransac_type, n):
    if ransac_type == "LMED" and n == 5:
        # The median of five residuals only makes three of them sure inliers. The
        # fourth, which success needs, depends on the rounding of an exact fit.
        n = 6
    matches, expected = _homography_matches(n)
    success, homography, summary = pt.sfm.EstimateHomography(
        _params(), getattr(pt.sfm.RansacType, ransac_type), matches
    )
    assert success
    # LMed derives its threshold from the residuals, here only rounding errors.
    assert len(summary.inliers) >= (4 if ransac_type == "LMED" else n)
    np.testing.assert_allclose(homography / homography[2, 2], expected, atol=1e-6)


@pytest.mark.parametrize("ransac_type", ["RANSAC", "LMED"])
def test_max_iterations_below_min_iterations(ransac_type):
    matches, _ = _homography_matches(50)
    params = _params(max_iterations=50)
    assert params.min_iterations == 100
    success, _, summary = pt.sfm.EstimateHomography(
        params, getattr(pt.sfm.RansacType, ransac_type), matches
    )
    assert success
    assert summary.num_iterations == 50


def test_no_iterations():
    matches, _ = _homography_matches(50)
    success, _, summary = pt.sfm.EstimateHomography(
        _params(min_iterations=0, max_iterations=0), RANSAC, matches
    )
    assert not success
    assert list(summary.inliers) == []


@pytest.mark.parametrize("max_iterations", [20, 50])
def test_relative_rig_respects_max_iterations(max_iterations):
    rng = np.random.default_rng(0)
    matches = []
    for _ in range(20):
        match = pt.sfm.GeneralizedRayCorrespondence()
        for name in ("origin1", "origin2"):
            setattr(match, name, rng.uniform(-1, 1, 3))
        for name in ("direction1", "direction2"):
            direction = rng.uniform(-1, 1, 3)
            setattr(match, name, direction / np.linalg.norm(direction))
        matches.append(match)
    params = _params(max_iterations=max_iterations, error_thresh=1e-12)
    _, _, summary = pt.sfm.EstimateRelativeRigInfo(params, matches, matches)
    assert summary.num_iterations <= max_iterations
