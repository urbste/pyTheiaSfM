#!/usr/bin/env python3
"""Micro-benchmarks for pyTheia Python binding call overhead.

Usage:
  PYTHONPATH=src python dev/benchmarks/binding_call_overhead.py
  PYTHONPATH=src python dev/benchmarks/binding_call_overhead.py --iterations 50000
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import numpy as np

_REPO = Path(__file__).resolve().parents[2]
if str(_REPO / "pytests" / "sfm") not in sys.path:
    sys.path.insert(0, str(_REPO / "pytests" / "sfm"))

import pytheia as pt
from random_recon_gen import RandomReconGenerator


def _detect_backend() -> str:
    """pybind11 and nanobind give their classes different metaclasses."""
    name = type(pt.sfm.Camera).__name__
    return "pybind11" if name.startswith("pybind11") else f"nanobind ({name})"


def _timeit(name: str, fn, iterations: int, repeats: int) -> dict:
    """Best of ``repeats`` runs, which is the least disturbed one."""
    for _ in range(200):
        fn()
    best = float("inf")
    for _ in range(repeats):
        t0 = time.perf_counter()
        for _ in range(iterations):
            fn()
        best = min(best, time.perf_counter() - t0)
    return {
        "name": name,
        "iterations": iterations,
        "per_call_ns": best / iterations * 1e9,
    }


def _fixtures():
    gen = RandomReconGenerator(seed=0)
    recon = gen.generate_random_recon(nr_views=6, nr_tracks=80)
    vid = next(iter(recon.ViewIds()))
    view = recon.View(vid)
    cam = view.Camera()
    point3d = np.array([0.1, 0.2, 5.0, 1.0], dtype=np.float64)
    rot = np.eye(3)
    trans = np.array([1.0, 2.0, 3.0])
    return recon, vid, view, cam, point3d, rot, trans


def run_benchmarks(iterations: int, repeats: int) -> list[dict]:
    recon, vid, view, cam, point3d, rot, trans = _fixtures()
    as_list = [1.0, 2.0, 3.0]
    cases = [
        # no Eigen conversion
        ("Camera.FocalLength", lambda: cam.FocalLength(), 1),
        ("Reconstruction.View", lambda: recon.View(vid), 1),
        # Eigen in and out
        ("Camera.GetPosition", lambda: cam.GetPosition(), 1),
        ("Camera.GetOrientationAsRotationMatrix",
         lambda: cam.GetOrientationAsRotationMatrix(), 1),
        ("Camera.SetPosition(array)", lambda: cam.SetPosition(trans), 1),
        ("Camera.SetPosition(list)", lambda: cam.SetPosition(as_list), 1),
        ("Camera.ProjectPoint", lambda: cam.ProjectPoint(point3d), 1),
        ("View.MutableCamera + SetPosition",
         lambda: recon.MutableView(vid).MutableCamera().SetPosition(trans), 4),
        ("math.SE3d construct", lambda: pt.math.SE3d(rot, trans), 1),
        ("math.SE3d * point", lambda: pt.math.SE3d(rot, trans) * trans, 1),
        ("mvs.ViewSelectionMVSNet",
         lambda: pt.mvs.ViewSelectionMVSNet(recon, 3, 5.0, 1.0, 10.0), 200),
    ]
    return [
        _timeit(name, fn, max(iterations // divisor, 50), repeats)
        for name, fn, divisor in cases
    ]


def main() -> int:
    parser = argparse.ArgumentParser(description="pyTheia binding call overhead benchmark")
    parser.add_argument("--iterations", type=int, default=50_000)
    parser.add_argument("--repeats", type=int, default=7)
    parser.add_argument("--label", type=str, default=None, help="Backend label for output")
    args = parser.parse_args()

    print(f"backend: {args.label or _detect_backend()}")
    print(f"python: {sys.version.split()[0]}")
    print()
    print(f"{'benchmark':<40} {'iter':>8} {'ns/call':>10}")
    print("-" * 60)
    for row in run_benchmarks(args.iterations, args.repeats):
        print(f"{row['name']:<40} {row['iterations']:8d} {row['per_call_ns']:10.1f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
