"""Long calls release the GIL, and different objects may be used from
different threads (docs/content/threading.md).

The tests run on normal and on free-threaded builds. Results of concurrent runs
are compared with the results of the same calls made one after another.
"""

import os
import signal
import subprocess
import sys
import threading

import numpy as np
import pytest

from random_recon_gen import RandomReconGenerator
from test_art_position_estimator import _synthetic_pipeline_input

pt = pytest.importorskip("pytheia")

NUM_THREADS = 4
TIMEOUT_S = 120


def gil_enabled():
    return getattr(sys, "_is_gil_enabled", lambda: True)()


def run_in_threads(calls, repeat=1):
    """Starts all calls at the same time, one thread each. Returns their results
    and raises the first exception of any of them."""
    barrier = threading.Barrier(len(calls))
    results = [None] * len(calls)
    errors = []

    def run(i):
        try:
            barrier.wait()
            for _ in range(repeat):
                results[i] = calls[i]()
        except BaseException as error:  # noqa: B036
            errors.append(error)

    threads = [threading.Thread(target=run, args=(i,)) for i in range(len(calls))]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    if errors:
        raise errors[0]
    return results


@pytest.fixture
def fixed_seed():
    pt.solvers.SetDefaultRandomSeed(7)
    yield
    pt.solvers.ClearDefaultRandomSeed()


# ---------------------------------------------------------------------------
# Scenes and jobs
# ---------------------------------------------------------------------------

def make_scene(seed, nr_views=6, nr_tracks=300):
    """A noisy scene. The same seed gives the same scene. Not thread safe, as it
    uses numpy's global generator."""
    gen = RandomReconGenerator(seed=seed)
    recon = gen.generate_random_recon(nr_views=nr_views, nr_tracks=nr_tracks,
                                      pixel_noise=0.5)
    gen.add_noise_to_views(noise_pos=1e-2, noise_angle=0.2)
    gen.add_noise_to_tracks(noise_track=1e-2)
    return recon


def state(recon):
    """All estimated parameters of a reconstruction."""
    values = []
    for view_id in sorted(recon.ViewIds()):
        camera = recon.View(view_id).Camera()
        values.append(np.asarray(camera.GetPosition()))
        values.append(np.asarray(camera.GetOrientationAsAngleAxis()))
        values.append([camera.FocalLength()])
    for track_id in sorted(recon.TrackIds()):
        track = recon.Track(track_id)
        values.append(np.asarray(track.Point()))
        values.append([float(track.IsEstimated())])
    return np.concatenate(values)


def bundle_adjust(recon, num_threads=1):
    options = pt.sfm.BundleAdjustmentOptions()
    options.num_threads = num_threads
    options.max_num_iterations = 30
    assert pt.sfm.BundleAdjustReconstruction(options, recon).success
    return state(recon)


def triangulate(recon, num_threads=1):
    for track_id in recon.TrackIds():
        recon.MutableTrack(track_id).SetIsEstimated(False)
    options = pt.sfm.TrackEstimatorOptions()
    options.num_threads = num_threads
    summary = pt.sfm.TrackEstimator(options, recon).EstimateAllTracks()
    assert summary.estimated_tracks
    return state(recon)


def make_correspondences(seed, num=400):
    """Two views of random points, a fifth of the matches are outliers."""
    rng = np.random.default_rng(seed)
    points = rng.uniform(-2, 2, (num, 3)) + [0, 0, 8]
    angle = 0.1
    rotation = np.array([[np.cos(angle), 0, np.sin(angle)], [0, 1, 0],
                         [-np.sin(angle), 0, np.cos(angle)]])
    position = np.array([1.0, 0.1, 0.0])
    first = points[:, :2] / points[:, 2:]
    local = (points - position) @ rotation.T
    second = local[:, :2] / local[:, 2:] + rng.normal(0, 1e-4, (num, 2))
    second[: num // 5] = rng.uniform(-0.3, 0.3, (num // 5, 2))
    return [pt.matching.FeatureCorrespondence(pt.sfm.Feature(a), pt.sfm.Feature(b))
            for a, b in zip(first, second)]


def ransac(correspondences):
    params = pt.solvers.RansacParameters()
    params.error_thresh = 1e-6
    params.max_iterations = 500
    success, pose, summary = pt.sfm.EstimateRelativePose(
        params, pt.sfm.RansacType.RANSAC, correspondences)
    assert success
    return np.concatenate([pose.rotation.ravel(), pose.position,
                           np.asarray(summary.inliers, dtype=float)])


def global_estimate(graph, recon):
    options = pt.sfm.ReconstructionEstimatorOptions()
    options.global_position_estimator_type = pt.sfm.GlobalPositionEstimatorType.ART
    options.refine_rotations_with_rotation_only_error = True
    summary = pt.sfm.GlobalReconstructionEstimator(options).Estimate(graph, recon)
    assert summary.success, summary.message
    return state(recon)


def bundle_adjust_jobs(num_threads=1):
    scenes = [make_scene(seed) for seed in range(NUM_THREADS)]
    return [lambda r=r: bundle_adjust(r, num_threads) for r in scenes]


def triangulate_jobs(num_threads=1):
    scenes = [make_scene(seed) for seed in range(NUM_THREADS)]
    return [lambda r=r: triangulate(r, num_threads) for r in scenes]


def ransac_jobs():
    matches = [make_correspondences(seed) for seed in range(NUM_THREADS)]
    return [lambda m=m: ransac(m) for m in matches]


def estimator_jobs():
    inputs = [_synthetic_pipeline_input(seed=seed) for seed in range(NUM_THREADS)]
    return [lambda g=graph, r=recon: global_estimate(g, r)
            for recon, graph, _ in inputs]


# ---------------------------------------------------------------------------
# The GIL is released
# ---------------------------------------------------------------------------

def runs_other_thread(call, attempts=200):
    """Whether another Python thread gets to run while `call` executes.

    With a switch interval this long, the interpreter never takes the GIL away
    from the calling thread, so the other thread can only run if `call` releases
    it. There is no timing threshold: a call which is too short to be overtaken
    is repeated.
    """
    go = threading.Event()
    ran = threading.Event()
    stop = False

    def other():
        while True:
            go.wait()
            go.clear()
            if stop:
                return
            ran.set()

    thread = threading.Thread(target=other)
    interval = sys.getswitchinterval()
    thread.start()
    try:
        sys.setswitchinterval(1000)
        for _ in range(attempts):
            ran.clear()
            go.set()
            call()
            # Read before anything which could release the GIL.
            if ran.is_set():
                return True
        return False
    finally:
        sys.setswitchinterval(interval)
        stop = True
        go.set()
        thread.join()


@pytest.mark.skipif(not gil_enabled(), reason="there is no GIL")
def test_gil_check_detects_a_held_gil():
    assert not runs_other_thread(lambda: sum(range(100_000)), attempts=20)


def _long_calls(tmp_path):
    scene = make_scene(0, nr_views=8, nr_tracks=1000)
    path = str(tmp_path / "scene.bin")
    assert pt.io.WriteReconstruction(scene, path, True)
    matches = make_correspondences(0, num=2000)
    recon, graph, _ = _synthetic_pipeline_input()
    return {
        "bundle_adjustment": lambda: bundle_adjust(scene),
        "triangulation": lambda: pt.sfm.TrackEstimator(
            pt.sfm.TrackEstimatorOptions(), scene).EstimateAllTracks(),
        "ransac": lambda: ransac(matches),
        "estimator": lambda: global_estimate(graph, recon),
        "reading": lambda: pt.io.ReadReconstruction(path),
        "writing": lambda: pt.io.WriteReconstruction(scene, path, True),
        "reprojection_error":
            lambda: pt.sfm.ComputeMeanReprojectionError(scene),
    }


@pytest.mark.parametrize("name", [
    "bundle_adjustment", "triangulation", "ransac", "estimator", "reading",
    "writing", "reprojection_error"])
def test_long_call_releases_the_gil(tmp_path, name):
    assert runs_other_thread(_long_calls(tmp_path)[name])


# ---------------------------------------------------------------------------
# Concurrent use of different objects
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("make_jobs", [
    bundle_adjust_jobs, triangulate_jobs, ransac_jobs, estimator_jobs])
def test_concurrent_equals_sequential(fixed_seed, make_jobs):
    expected = [job() for job in make_jobs()]
    actual = run_in_threads(make_jobs())
    for a, b in zip(expected, actual):
        np.testing.assert_array_equal(a, b)


@pytest.mark.parametrize("make_jobs", [bundle_adjust_jobs, triangulate_jobs])
def test_concurrent_callers_of_the_thread_pool(fixed_seed, make_jobs):
    """With num_threads > 1 one caller gets the worker pool and the others run
    their loops themselves. Sums may then be added up in another order."""
    expected = [job() for job in make_jobs(num_threads=4)]
    actual = run_in_threads(make_jobs(num_threads=4))
    for a, b in zip(expected, actual):
        np.testing.assert_allclose(a, b, rtol=1e-6, atol=1e-8)


def test_concurrent_mixed_calls(fixed_seed):
    def jobs():
        return [bundle_adjust_jobs()[0], triangulate_jobs()[1],
                ransac_jobs()[2], estimator_jobs()[3]]

    expected = [job() for job in jobs()]
    actual = run_in_threads(jobs())
    for a, b in zip(expected, actual):
        np.testing.assert_allclose(a, b, rtol=1e-12, atol=1e-12)


# ---------------------------------------------------------------------------
# Concurrent reads of one object
# ---------------------------------------------------------------------------

def _observations(recon):
    return [(view_id, track_id, recon.View(view_id).GetFeature(track_id))
            for view_id in recon.ViewIds()
            for track_id in recon.View(view_id).TrackIds()]


def _estimated_part(recon):
    sub = pt.sfm.Reconstruction()
    pt.sfm.CreateEstimatedSubreconstruction(recon, sub)
    return state(sub)


def test_concurrent_reads_of_one_reconstruction(tmp_path):
    scene = make_scene(0)
    observations = _observations(scene)
    error = pt.sfm.ComputeMeanReprojectionError(scene)
    expected = state(scene)
    expected_part = _estimated_part(scene)
    path = str(tmp_path / "scene.bin")
    assert pt.io.WriteReconstruction(scene, path, True)

    for round_ in range(5):
        # A fresh copy each round: GetTrack() builds a cache on its first call,
        # here in several threads at once.
        _, recon = pt.io.ReadReconstruction(path)

        def look_up():
            return [recon.View(v).GetTrack(f) for v, _, f in observations]

        def write(name):
            out = str(tmp_path / f"{name}_{round_}.bin")
            assert pt.io.WriteReconstruction(recon, out, True)
            success, copy = pt.io.ReadReconstruction(out)
            assert success
            return state(copy)

        results = run_in_threads([
            look_up,
            look_up,
            lambda: pt.sfm.ComputeMeanReprojectionError(recon),
            lambda: write("first"),
            lambda: write("second"),
            lambda: _estimated_part(recon),
            lambda: state(recon),
        ])
        track_ids = [t for _, t, _ in observations]
        assert results[0] == track_ids
        assert results[1] == track_ids
        assert results[2] == error
        np.testing.assert_array_equal(results[3], expected)
        np.testing.assert_array_equal(results[4], expected)
        np.testing.assert_array_equal(results[5], expected_part)
        np.testing.assert_array_equal(results[6], expected)


def test_concurrent_view_graph_io(tmp_path):
    _, graph, _ = _synthetic_pipeline_input()

    def round_trip(name):
        path = str(tmp_path / name)
        assert graph.WriteToDisk(path)
        other = pt.sfm.ViewGraph()
        assert other.ReadFromDisk(path)
        return other.NumEdges()

    calls = [lambda i=i: round_trip(f"graph{i}") for i in range(NUM_THREADS)]
    assert run_in_threads(calls, repeat=5) == [graph.NumEdges()] * NUM_THREADS


# ---------------------------------------------------------------------------
# Exceptions
# ---------------------------------------------------------------------------

def test_exception_thrown_without_the_gil():
    """These throw std::invalid_argument while the GIL is released."""
    problem = pt.sfm.OseProblem()
    options = pt.sfm.InitFreeOptions()
    options.alpha = 2.0

    def fail():
        with pytest.raises(ValueError, match="alpha must be in"):
            pt.sfm.EvaluateOseCost(problem, options, [])
        with pytest.raises(ValueError, match="points must be"):
            pt.sfm.UpgradeToMetricCalibrated(problem, [], np.zeros((2, 5)))
        return True

    assert fail()
    assert run_in_threads([fail] * NUM_THREADS, repeat=20) == [True] * NUM_THREADS


# ---------------------------------------------------------------------------
# fork() after concurrent use
# ---------------------------------------------------------------------------

def _fork_after_threads():
    """Runs in its own interpreter, see test_fork_after_concurrent_use."""
    def use():
        run_in_threads(triangulate_jobs(num_threads=4))
        run_in_threads(bundle_adjust_jobs(num_threads=4))

    use()
    pid = os.fork()
    if pid == 0:
        code = 1
        try:
            use()
            code = 0
        finally:
            os._exit(code)
    status = os.waitpid(pid, 0)[1]
    assert status == 0, f"forked child failed with wait status {status}"
    use()


@pytest.mark.skipif(not hasattr(os, "fork"), reason="requires os.fork")
def test_fork_after_concurrent_use():
    env = dict(os.environ)
    here = os.path.dirname(os.path.abspath(__file__))
    package_root = os.path.dirname(os.path.dirname(os.path.abspath(pt.__file__)))
    env["PYTHONPATH"] = os.pathsep.join(
        p for p in (package_root, os.path.join(here, "sfm"),
                    env.get("PYTHONPATH")) if p)
    process = subprocess.Popen(
        [sys.executable, "-u", os.path.abspath(__file__)],
        env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        start_new_session=True)
    try:
        output = process.communicate(timeout=TIMEOUT_S)[0]
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        output = process.communicate()[0]
        pytest.fail(f"hung for {TIMEOUT_S} s\n{output[-4000:]}")
    assert process.returncode == 0, output[-4000:]


if __name__ == "__main__":
    _fork_after_threads()
