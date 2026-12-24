"""Termination of the Levenberg-Marquardt bundle adjustment solvers."""

import pytest

pt = pytest.importorskip("pytheia")

from test_fast_ba import _base_opts, _build_trail_scene, _perturb  # noqa: E402

INTRINSICS = ["NONE", "FOCAL_LENGTH"]


def _solve(recon, intrinsics, **kwargs):
    opts = _base_opts(pt.sfm.BundleAdjustmentBackend.FAST_NATIVE)
    opts.intrinsics_to_optimize = getattr(pt.sfm.OptimizeIntrinsicsType, intrinsics)
    opts.max_num_iterations = 100
    for name, value in kwargs.items():
        setattr(opts, name, value)
    summary = pt.sfm.BundleAdjustReconstruction(opts, recon)
    assert summary.success
    return summary


@pytest.mark.parametrize("intrinsics", INTRINSICS)
def test_converged_problem_stops_within_a_few_iterations(intrinsics):
    recon, vids = _build_trail_scene(num_cams=12, camera_type=pt.sfm.CameraIntrinsicsModelType.PINHOLE)
    _perturb(recon, vids[:2])
    first = _solve(recon, intrinsics)
    assert first.final_cost < first.initial_cost

    # At the minimum most steps are rejected because the cost only changes by
    # rounding errors; the solver must not run on until max_num_iterations.
    for _ in range(3):
        again = _solve(recon, intrinsics)
        assert 1 <= again.num_iterations <= 6
        assert again.final_cost <= again.initial_cost
        assert again.final_cost == pytest.approx(first.final_cost, rel=1e-3)


@pytest.mark.parametrize("intrinsics", INTRINSICS)
def test_rejected_steps_end_a_converged_solve(intrinsics):
    """With a tolerance of zero no rejected step ends the solve, otherwise one does."""
    recon, vids = _build_trail_scene(num_cams=12, camera_type=pt.sfm.CameraIntrinsicsModelType.PINHOLE)
    _perturb(recon, vids[:2])
    _solve(recon, intrinsics)
    _solve(recon, intrinsics, function_tolerance=0.0)

    strict = _solve(recon, intrinsics, function_tolerance=0.0)
    normal = _solve(recon, intrinsics)
    assert normal.num_iterations < strict.num_iterations


@pytest.mark.parametrize("intrinsics", INTRINSICS)
def test_looser_tolerance_needs_no_more_iterations(intrinsics):
    recon, vids = _build_trail_scene(num_cams=12, camera_type=pt.sfm.CameraIntrinsicsModelType.PINHOLE)
    _perturb(recon, vids[:2])
    other, other_vids = _build_trail_scene(num_cams=12, camera_type=pt.sfm.CameraIntrinsicsModelType.PINHOLE)
    _perturb(other, other_vids[:2])

    tight = _solve(recon, intrinsics, function_tolerance=1e-6)
    loose = _solve(other, intrinsics, function_tolerance=1e-3)
    assert loose.num_iterations <= tight.num_iterations
    assert loose.final_cost < loose.initial_cost


def test_intermediate_tolerance_options():
    options = pt.sfm.ReconstructionEstimatorOptions()
    assert options.intermediate_bundle_adjustment_function_tolerance == 1e-3
    assert options.intermediate_bundle_adjustment_max_num_iterations == 50
    options.intermediate_bundle_adjustment_function_tolerance = 1e-5
    options.intermediate_bundle_adjustment_max_num_iterations = 7
    assert options.intermediate_bundle_adjustment_function_tolerance == 1e-5
    assert options.intermediate_bundle_adjustment_max_num_iterations == 7
