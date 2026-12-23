import json
import sys

import numpy as np
from PIL import Image

import report
from sfmbench import measure, worker
from sfmbench.colmap_text import write_images


def test_prepare_gives_one_camera_for_all(tmp_path):
    """A marker on a known viewing ray must land where the shared K puts it."""
    scene = tmp_path / "scene"
    calib = scene / "dslr_calibration_undistorted"
    (scene / "images").mkdir(parents=True)
    cameras = {1: (640, 480, 500.0, 505.0, 325.0, 238.0),
               2: (636, 478, 498.0, 503.0, 312.0, 244.0)}
    write_images(calib, {f"c{i}.jpg": (np.eye(3), np.zeros(3)) for i in cameras})
    text = (calib / "images.txt").read_text().split("\n")
    text = [ln.replace(" 1 c2.jpg", " 2 c2.jpg") for ln in text]
    (calib / "images.txt").write_text("\n".join(text))
    (calib / "cameras.txt").write_text("".join(
        f"{i} PINHOLE " + " ".join(map(str, c)) + "\n" for i, c in cameras.items()))
    ray = np.array([0.21, -0.13])
    for i, (w, h, fx, fy, cx, cy) in cameras.items():
        u, v = fx * ray[0] + cx, fy * ray[1] + cy
        x, y = np.meshgrid(np.arange(w) + 0.5, np.arange(h) + 0.5)
        blob = 255 * np.exp(-((x - u) ** 2 + (y - v) ** 2) / (2 * 4.0 ** 2))
        Image.fromarray(blob.astype(np.uint8)).save(scene / "images" / f"c{i}.jpg",
                                                    quality=100)
    out = tmp_path / "out"
    worker.prepare({"scene_dir": str(scene), "out": str(out), "long_edge": 320,
                    "jpeg_quality": 100}, worker.Phases())
    K = json.loads((out / "K.json").read_text())
    assert K["width"] == 320
    for i in cameras:
        a = np.asarray(Image.open(out / "images" / f"c{i}.jpg"), dtype=float)
        a[a < 20] = 0
        y, x = np.mgrid[:a.shape[0], :a.shape[1]] + 0.5
        found = np.array([(a * x).sum(), (a * y).sum()]) / a.sum()
        expected = [K["fx"] * ray[0] + K["cx"], K["fy"] * ray[1] + K["cy"]]
        assert np.abs(found - expected).max() < 0.1


def test_measure_counts_children_and_timeouts(tmp_path):
    child = "x = bytearray(200 * 2**20); import time; time.sleep(0.5)"
    parent = f"import subprocess, sys; subprocess.run([sys.executable, '-c', {child!r}])"
    r = measure.run([sys.executable, "-c", parent], tmp_path / "log", 30)
    assert r["status"] == "ok" and r["peak_rss_mb"] > 200
    r = measure.run([sys.executable, "-c", "import time; time.sleep(30)"],
                    tmp_path / "log", 0.3)
    assert r["status"] == "timeout" and r["wall_s"] < 10
    r = measure.run([sys.executable, "-c", "raise SystemExit(3)"], tmp_path / "log", 30)
    assert r["status"] == "failed" and r["returncode"] == 3


def fake_result(smoke):
    metrics = {"registered": 4, "total": 4, "auc_1": 50.0, "auc_3": 70.0, "auc_5": 80.0,
               "median_rotation_deg": 0.1, "median_center_m": 0.01, "points": 100,
               "mean_track_length": 3.0}
    ok = {"track": "a", "scene": "s", "tool": "colmap-global", "status": "ok",
          "valid": not smoke, "wall_s": 2.0, "peak_rss_mb": 100.0, "metrics": metrics,
          "phases": {"mapping_s": 1.0, "read_s": 0.1, "convert_s": 0.1}}
    bad = dict(ok, tool="pytheia-global", status="timeout", phases={})
    del bad["metrics"]
    return {"smoke": smoke, "runs": [ok, bad],
            "system": {"cpu": "cpu", "governor": "performance"},
            "settings": {"threads": 4, "long_edge": 1600, "intrinsics": "fixed",
                         "repetitions": 1, "scenes": ["s"],
                         "tools": {"a": ["pytheia-global", "colmap-global"]},
                         "config": {"pytheia": {"two_view": "own"}}}}


def test_report_labels_smoke_runs_and_shows_failures():
    text, svg = report.markdown(fake_result(True)), report.chart(fake_result(True))
    assert "PRELIMINARY" in text and "PRELIMINARY" in svg
    assert all("PRELIMINARY" in ln for ln in text.splitlines()
               if ln.startswith(("## ", "<details>")))
    assert "**timeout**" in text and "failed" in svg
    assert "PRELIMINARY" not in report.markdown(fake_result(False))
