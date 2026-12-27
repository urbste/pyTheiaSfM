#!/usr/bin/env python3
"""Download the ETH3D high-res multi-view scenes (undistorted JPG).

ETH3D data is licensed CC BY-NC-SA 4.0 (https://www.eth3d.net, section
"License"): non-commercial use, with attribution. It is not part of this
repository and must not be committed to it.

    python fetch.py --root DIR courtyard pipes      # selected scenes
    python fetch.py --root DIR --all                # all 13 (about 5.5 GB)
    python fetch.py --root DIR --test               # the 12 test scenes (4.9 GB)

Layout: DIR/<scene>/images/dslr_images_undistorted/*.JPG
        DIR/<scene>/dslr_calibration_undistorted/{cameras,images,points3D}.txt
"""
import argparse
import hashlib
import json
import shutil
import subprocess
import sys
import urllib.request
from pathlib import Path

SCENES = ["courtyard", "delivery_area", "electro", "facade", "kicker", "meadow",
          "office", "pipes", "playground", "relief", "relief_2", "terrace",
          "terrains"]
# The ETH3D test split. Its camera poses are public too; pyTheia was not
# developed on these scenes.
TEST_SCENES = ["botanical_garden", "boulders", "bridge", "door", "exhibition_hall",
               "lecture_room", "living_room", "lounge", "observatory",
               "old_computer", "statue", "terrace_2"]
URL = "https://www.eth3d.net/data/{scene}_dslr_undistorted.7z"
MIN_FREE_GB = 10.0


def free_gb(path):
    return shutil.disk_usage(path).free / 1e9


def is_complete(root, scene):
    d = root / scene
    return (d / ".complete").exists() or (
        (d / "dslr_calibration_undistorted" / "images.txt").exists()
        and (d / "images").is_dir())


def fetch(root, scene, min_free_gb):
    if is_complete(root, scene):
        print(f"{scene}: present")
        return
    url = URL.format(scene=scene)
    with urllib.request.urlopen(urllib.request.Request(url, method="HEAD")) as r:
        size_gb = int(r.headers["Content-Length"]) / 1e9
    # Archive plus extracted copy (JPGs hardly compress) must fit.
    if free_gb(root) - 2.2 * size_gb < min_free_gb:
        sys.exit(f"{scene}: not enough disk space ({free_gb(root):.1f} GB free, "
                 f"archive {size_gb:.1f} GB, keep {min_free_gb} GB free)")
    archive = root / f"{scene}.7z"
    print(f"{scene}: downloading {size_gb:.2f} GB")
    digest = hashlib.sha256()
    with urllib.request.urlopen(url) as r, open(archive, "wb") as f:
        while block := r.read(1 << 20):
            f.write(block)
            digest.update(block)
    # Extract into a new empty directory; the archive holds <scene>/...
    tmp = root / f".extract_{scene}"
    shutil.rmtree(tmp, ignore_errors=True)
    tmp.mkdir()
    if tool := shutil.which("bsdtar"):
        subprocess.run([tool, "-xf", str(archive), "-C", str(tmp)], check=True)
    else:
        import py7zr
        with py7zr.SevenZipFile(archive) as z:
            z.extractall(tmp)
    source = tmp / scene if (tmp / scene).is_dir() else tmp
    shutil.rmtree(root / scene, ignore_errors=True)
    source.rename(root / scene)
    shutil.rmtree(tmp, ignore_errors=True)
    archive.unlink()
    (root / scene / ".complete").write_text(
        json.dumps({"url": url, "sha256": digest.hexdigest()}) + "\n")
    print(f"{scene}: done, {free_gb(root):.1f} GB free")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("scenes", nargs="*", help=f"any of: {', '.join(SCENES + TEST_SCENES)}")
    ap.add_argument("--all", action="store_true", help="all training scenes")
    ap.add_argument("--test", action="store_true", help="all test scenes")
    ap.add_argument("--root", type=Path, required=True)
    ap.add_argument("--min-free-gb", type=float, default=MIN_FREE_GB)
    a = ap.parse_args()
    scenes = a.scenes + SCENES * a.all + TEST_SCENES * a.test
    if not scenes or set(scenes) - set(SCENES + TEST_SCENES):
        ap.error("name scenes from the list, or pass --all or --test")
    a.root.mkdir(parents=True, exist_ok=True)
    for scene in scenes:
        fetch(a.root, scene, a.min_free_gb)


if __name__ == "__main__":
    main()
