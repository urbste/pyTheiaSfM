"""Minimal reader and writer for COLMAP text models (the common output format)."""
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def read_images(model_dir):
    """{image base name: (R, t)} with x_cam = R x_world + t."""
    lines = [ln for ln in (Path(model_dir) / "images.txt").read_text().splitlines()
             if not ln.startswith("#")]
    poses = {}
    # Two lines per image; the second (observations) may be empty.
    for head in lines[0::2]:
        tok = head.split()
        if not tok:
            continue
        qw, qx, qy, qz, tx, ty, tz = (float(v) for v in tok[1:8])
        name = Path(" ".join(tok[9:])).name
        poses[name] = (Rotation.from_quat([qx, qy, qz, qw]).as_matrix(),
                       np.array([tx, ty, tz]))
    return poses


def read_point_stats(model_dir):
    """(number of points, mean track length)."""
    path = Path(model_dir) / "points3D.txt"
    lengths = []
    if path.exists():
        with open(path) as f:
            for ln in f:
                if ln.strip() and not ln.startswith("#"):
                    lengths.append((len(ln.split()) - 8) // 2)
    return len(lengths), float(np.mean(lengths)) if lengths else 0.0


def write_images(model_dir, poses):
    """Write images.txt for {name: (R, t)} (used for ground truth and tests)."""
    model_dir = Path(model_dir)
    model_dir.mkdir(parents=True, exist_ok=True)
    with open(model_dir / "images.txt", "w") as f:
        for i, (name, (R, t)) in enumerate(sorted(poses.items()), 1):
            qx, qy, qz, qw = Rotation.from_matrix(R).as_quat()
            values = " ".join(repr(float(v)) for v in (qw, qx, qy, qz, *t))
            f.write(f"{i} {values} 1 {name}\n\n")
