"""Position estimation reports failure instead of aborting."""

import pytheia as pt

from test_global_non_rigid_view_graph import _scene


def test_linear_triplet_on_two_views():
    graph, recon, _, _ = _scene([(0, 1)], num_views=2)
    options = pt.sfm.ReconstructionEstimatorOptions()
    options.global_position_estimator_type = pt.sfm.GlobalPositionEstimatorType.LINEAR_TRIPLET
    options.use_tracks_for_non_rigid_view_graph = False
    summary = pt.sfm.GlobalReconstructionEstimator(options).Estimate(graph, recon)
    assert not summary.success
