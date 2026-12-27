"""Scoring of two-view geometries with the MAGSAC++ loss."""

import numpy as np
import pytheia as pt

FOCAL = 1000.0


def _prior():
    prior = pt.sfm.CameraIntrinsicsPrior()
    prior.focal_length.value = [FOCAL]
    prior.principal_point.value = [500.0, 500.0]
    prior.image_width = prior.image_height = 1000
    prior.camera_intrinsics_model_type = "PINHOLE"
    return prior


def _pose_error_degrees(seed, use_magsac):
    """Matches with 0.3 pixel noise, a fifth of them off by 1 to 6 pixels in one
    direction: close enough to the epipolar line to count as inliers."""
    rng = np.random.default_rng(seed)
    points = rng.uniform([-3.0, -3.0, 6.0], [3.0, 3.0, 10.0], (200, 3))
    c, s = np.cos(0.15), np.sin(0.15)
    rotation = np.array([[c, 0.0, -s], [0.0, 1.0, 0.0], [s, 0.0, c]])
    center = np.array([1.0, 0.0, 0.0])
    moved = (points - center) @ rotation.T
    pixels1 = points[:, :2] / points[:, 2:] * FOCAL + 500.0
    pixels2 = moved[:, :2] / moved[:, 2:] * FOCAL + 500.0
    pixels1 += 0.3 * rng.normal(size=pixels1.shape)
    pixels2 += 0.3 * rng.normal(size=pixels2.shape)
    pixels2[:40, 1] += rng.uniform(1.0, 6.0, 40)
    matches = [
        pt.matching.FeatureCorrespondence(pt.sfm.Feature(a), pt.sfm.Feature(b))
        for a, b in zip(pixels1, pixels2)
    ]
    options = pt.sfm.EstimateTwoViewInfoOptions()
    options.use_magsac = use_magsac
    pt.solvers.SetDefaultRandomSeed(seed)
    try:
        success, info, inliers = pt.sfm.EstimateTwoViewInfo(
            options, _prior(), _prior(), matches
        )
    finally:
        pt.solvers.ClearDefaultRandomSeed()
    assert success and len(inliers) > 150
    angle = np.linalg.norm(info.rotation_2)
    axis = info.rotation_2 / angle
    x, y, z = axis
    cross = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    estimated = np.eye(3) + np.sin(angle) * cross + (1.0 - np.cos(angle)) * cross @ cross
    cosines = [
        (np.trace(estimated @ rotation.T) - 1.0) / 2.0,
        info.position_2 @ center,
    ]
    return np.degrees(np.arccos(np.clip(cosines, -1.0, 1.0))).max()


def test_marginalized_scoring_downweights_inaccurate_matches():
    assert pt.sfm.EstimateTwoViewInfoOptions().use_magsac
    assert not pt.solvers.RansacParameters().use_magsac
    magsac = np.mean([_pose_error_degrees(seed, True) for seed in range(20)])
    truncated = np.mean([_pose_error_degrees(seed, False) for seed in range(20)])
    assert magsac < 0.3
    assert magsac < 0.7 * truncated
