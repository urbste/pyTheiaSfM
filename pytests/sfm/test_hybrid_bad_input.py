"""HybridReconstructionEstimator reports failure instead of aborting."""

import pytest
import pytheia as pt

from test_global_non_rigid_view_graph import _scene


@pytest.mark.parametrize("num_views", [0, 1, 3])
def test_view_graph_without_edges(num_views):
    recon = pt.sfm.Reconstruction()
    for i in range(num_views):
        recon.AddView(str(i), 0, float(i))
    options = pt.sfm.ReconstructionEstimatorOptions()
    summary = pt.sfm.HybridReconstructionEstimator(options).Estimate(pt.sfm.ViewGraph(), recon)
    assert not summary.success
    assert len(summary.estimated_views) == 0


def test_successful_reconstruction_has_two_views_or_more():
    pairs = [(i, j) for i in range(5) for j in range(i + 1, 5)]
    graph, recon, _, _ = _scene(pairs, num_views=5)
    options = pt.sfm.ReconstructionEstimatorOptions()
    options.intrinsics_to_optimize = pt.sfm.OptimizeIntrinsicsType.NONE
    summary = pt.sfm.HybridReconstructionEstimator(options).Estimate(graph, recon)
    assert summary.success
    assert len(summary.estimated_views) >= 2
