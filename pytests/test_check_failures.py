"""A failed CHECK raises RuntimeError instead of aborting the interpreter."""

import numpy as np
import pytest
import pytheia as pt


def test_default_ransac_parameters():
    with pytest.raises(RuntimeError, match=r"sample_consensus_estimator\.h:\d+.*error_thresh"):
        pt.sfm.EstimateHomography(pt.solvers.RansacParameters(), pt.sfm.RansacType.RANSAC, [])


@pytest.mark.parametrize("num_threads", [1, 4])
def test_check_in_worker_threads(num_threads):
    prior = pt.sfm.CameraIntrinsicsPrior()
    prior.focal_length.value = [1000.0]
    prior.principal_point.value = [500.0, 500.0]
    prior.image_width = prior.image_height = 1000
    options = pt.sfm.EstimateTwoViewInfoOptions()
    options.expected_ransac_confidence = 1.0  # failure_probability 0
    points = np.random.default_rng(0).uniform(0, 1000, (400, 2)).astype(np.float32)
    offsets = np.arange(0, 401, 50, dtype=np.uint64)
    with pytest.raises(RuntimeError, match="failure_probability"):
        pt.sfm.BulkEstimateTwoViewInfo(
            offsets, points, points, prior, prior, options, num_threads
        )
    # The library stays usable.
    options.expected_ransac_confidence = 0.99
    pt.sfm.BulkEstimateTwoViewInfo(offsets, points, points, prior, prior, options, num_threads)


@pytest.mark.parametrize("method", ["AddView", "AddTrack"])
def test_bundle_adjuster_unknown_id(method):
    reconstruction = pt.sfm.Reconstruction()
    adjuster = pt.sfm.BundleAdjuster(pt.sfm.BundleAdjustmentOptions(), reconstruction)
    with pytest.raises(RuntimeError, match="Must be non NULL"):
        getattr(adjuster, method)(123)
