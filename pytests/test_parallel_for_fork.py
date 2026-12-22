"""fork() after the ParallelFor worker pool has been started.

A forked child inherits the pool's bookkeeping but none of its threads, so it
must not wait on (or join) them. Every scenario runs in a fresh interpreter in
its own process group: on timeout the whole group, forked children included, is
killed, so a regression fails instead of hanging the test suite.
"""

import multiprocessing
import os
import signal
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np
import pytest

pt = pytest.importorskip("pytheia")

TIMEOUT_S = 60
NUM_POINTS = 100


def _estimate_tracks(num_threads):
    """Triangulates a small scene; num_threads > 1 runs on the worker pool."""
    recon = pt.sfm.Reconstruction()
    points = np.random.default_rng(0).uniform(-2, 2, (NUM_POINTS, 3)) + [0, 0, 8]
    view_ids = []
    for i in range(4):
        view_id = recon.AddView(f"v{i}", 0, i)
        view = recon.MutableView(view_id)
        camera = view.MutableCamera()
        camera.SetFocalLength(800.0)
        camera.SetPrincipalPoint(500.0, 500.0)
        camera.SetImageSize(1000, 1000)
        camera.SetPosition(np.array([i * 0.5, 0.0, 0.0]))
        view.SetIsEstimated(True)
        view_ids.append(view_id)
    for point in points:
        track_id = recon.AddTrack()
        for view_id in view_ids:
            pixel = recon.View(view_id).Camera().ProjectPoint(np.append(point, 1.0))[1]
            recon.AddObservation(view_id, track_id, pt.sfm.Feature(pixel))
    options = pt.sfm.TrackEstimatorOptions()
    options.num_threads = num_threads
    summary = pt.sfm.TrackEstimator(options, recon).EstimateAllTracks()
    return len(summary.estimated_tracks)


def _check_pool():
    assert _estimate_tracks(4) == NUM_POINTS


def _wait_for_success(pid):
    status = os.waitpid(pid, 0)[1]
    assert status == 0, f"forked child failed with wait status {status}"


def _scenario_fork():
    """The child uses the pool and leaves without running destructors."""
    _check_pool()
    pid = os.fork()
    if pid == 0:
        code = 1
        try:
            _check_pool()
            _check_pool()  # the child's own pool is reused
            code = 0
        finally:
            os._exit(code)
    _wait_for_success(pid)
    _check_pool()


def _scenario_normal_exit(child_uses_pool):
    """The child exits through interpreter shutdown and static destructors."""
    _check_pool()
    pid = os.fork()
    if pid == 0:
        if child_uses_pool:
            _check_pool()
        sys.exit(0)
    _wait_for_success(pid)
    _check_pool()


def _scenario_nested_fork():
    """A child that started its own pool forks again."""
    _check_pool()
    pid = os.fork()
    if pid == 0:
        _scenario_fork()
        sys.exit(0)
    _wait_for_success(pid)
    _check_pool()


def _scenario_process_pool_executor():
    _check_pool()
    context = multiprocessing.get_context("fork")
    with ProcessPoolExecutor(max_workers=2, mp_context=context) as executor:
        assert list(executor.map(_estimate_tracks, [4] * 4)) == [NUM_POINTS] * 4
    _check_pool()


SCENARIOS = {
    "fork": _scenario_fork,
    "normal_exit_after_using_pool": lambda: _scenario_normal_exit(True),
    "normal_exit_without_using_pool": lambda: _scenario_normal_exit(False),
    "nested_fork": _scenario_nested_fork,
    "process_pool_executor": _scenario_process_pool_executor,
}


@pytest.mark.skipif(not hasattr(os, "fork"), reason="requires os.fork")
@pytest.mark.parametrize("scenario", SCENARIOS)
def test_parallel_for_after_fork(scenario):
    env = dict(os.environ)
    # The interpreter below must import the same pytheia as this one.
    package_root = os.path.dirname(os.path.dirname(os.path.abspath(pt.__file__)))
    env["PYTHONPATH"] = os.pathsep.join(
        p for p in (package_root, env.get("PYTHONPATH")) if p
    )
    process = subprocess.Popen(
        [sys.executable, "-u", os.path.abspath(__file__), scenario],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )
    try:
        output = process.communicate(timeout=TIMEOUT_S)[0]
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        output = process.communicate()[0]
        pytest.fail(f"{scenario}: hung for {TIMEOUT_S} s\n{output[-4000:]}")
    assert process.returncode == 0, f"{scenario}:\n{output[-4000:]}"


if __name__ == "__main__":
    SCENARIOS[sys.argv[1]]()
