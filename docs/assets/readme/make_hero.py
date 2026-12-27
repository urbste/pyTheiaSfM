"""Draws the README hero image from a real pyTheia bundle adjustment.

Reads a Bundle Adjustment in the Large problem, optimizes it with
``BundleAdjustReconstruction`` and renders the points and cameras. Needs
pytheia, numpy and Pillow. Data: https://grail.cs.washington.edu/projects/bal/

    python docs/assets/readme/make_hero.py problem-356-226730-pre.txt.bz2
"""
import argparse
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

import pytheia as pt
from pytheia.importers import read_bal_file

W, H, SCALE = 1280, 640, 2  # output size and supersampling
BACKGROUND = np.array([13, 17, 23], float)
CAMERA_COLOR = (255, 176, 66)
# Colour ramp over the height above ground: blue - teal - sand - white.
RAMP = np.array([[92, 140, 240], [72, 208, 220], [160, 232, 160],
                 [250, 220, 140], [255, 246, 230]], float)


def optimize(path, num_threads):
    recon = read_bal_file(path)
    options = pt.sfm.BundleAdjustmentOptions()
    options.loss_function_type = pt.sfm.LossFunctionType.HUBER
    options.intrinsics_to_optimize = (
        pt.sfm.OptimizeIntrinsicsType.FOCAL_LENGTH_RADIAL_DISTORTION)
    options.max_num_iterations = 50
    options.num_threads = num_threads
    before = pt.sfm.ComputeMeanReprojectionError(recon)
    assert pt.sfm.BundleAdjustReconstruction(options, recon).success
    return recon, before, pt.sfm.ComputeMeanReprojectionError(recon)


def normalized(v):
    return v / np.linalg.norm(v)


def render(recon, azimuth_deg, elevation_deg, zoom):
    points = np.array([recon.Track(i).Point() for i in recon.TrackIds()])
    points = points[:, :3] / points[:, 3:]
    cameras = [recon.View(i).Camera() for i in recon.ViewIds()]
    centers = np.array([c.GetPosition() for c in cameras])
    rotations = np.array([c.GetOrientationAsRotationMatrix() for c in cameras])

    # World frame for drawing: "up" is the mean up direction of the cameras.
    up = normalized(-rotations[:, 1].mean(0))
    middle = np.median(points, 0)
    flat = (points - middle) - np.outer((points - middle) @ up, up)
    keep = np.linalg.norm(flat, axis=1) < np.percentile(
        np.linalg.norm(flat, axis=1), 97)
    axis_a = np.linalg.svd(flat[keep][::20], full_matrices=False)[2][0]
    axis_b = np.cross(up, axis_a)

    # Orbit camera around the middle of the scene.
    az, el = np.radians([azimuth_deg, elevation_deg])
    to_eye = (np.cos(el) * (np.cos(az) * axis_a + np.sin(az) * axis_b)
              + np.sin(el) * up)
    radius = np.percentile(np.linalg.norm(flat[keep], axis=1), 85)
    distance = 6.0 * radius
    forward = -to_eye
    right = normalized(np.cross(forward, up))
    down = np.cross(forward, right)
    view = np.array([right, down, forward])
    eye = middle + distance * to_eye
    focal = zoom * W * SCALE * distance / (2.0 * radius)

    def project(x):
        c = (x - eye) @ view.T
        return focal * c[..., :2] / c[..., 2:] + [W * SCALE / 2, H * SCALE / 2], c[..., 2]

    # Points, far to near, as small squares.
    uv, depth = project(points[keep])
    height = (points[keep] - middle) @ up
    # Rank of the height, so that the whole ramp is used.
    t = np.argsort(np.argsort(height)) / (len(height) - 1) * (len(RAMP) - 1)
    k = np.minimum(t.astype(int), len(RAMP) - 2)
    color = RAMP[k] + (t - k)[:, None] * (RAMP[k + 1] - RAMP[k])
    fog = np.clip((depth - np.percentile(depth, 5)) /
                  np.ptp(np.percentile(depth, [5, 95])), 0, 1)[:, None]
    color += 0.3 * fog * (BACKGROUND - color)

    canvas = np.tile(BACKGROUND, (H * SCALE, W * SCALE, 1))
    order = np.argsort(-depth)
    pixel = np.round(uv[order]).astype(int)
    color = color[order]
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            x, y = pixel[:, 0] + dx, pixel[:, 1] + dy
            inside = (x >= 0) & (x < W * SCALE) & (y >= 0) & (y < H * SCALE)
            alpha = 0.95 if dx == 0 and dy == 0 else 0.45
            canvas[y[inside], x[inside]] += alpha * (
                color[inside] - canvas[y[inside], x[inside]])

    image = Image.fromarray(np.clip(canvas, 0, 255).astype(np.uint8))
    draw = ImageDraw.Draw(image)
    size = 0.022 * radius
    for c, R in zip(centers, rotations):
        corners = np.array([[-1, -0.75, 1.4], [1, -0.75, 1.4],
                            [1, 0.75, 1.4], [-1, 0.75, 1.4]]) * size
        world = np.vstack([c, c + corners @ R])
        p, z = project(world)
        if np.any(z <= 0):
            continue
        for a, b in ((0, 1), (0, 2), (0, 3), (0, 4), (1, 2), (2, 3), (3, 4), (4, 1)):
            draw.line([tuple(p[a]), tuple(p[b])], fill=CAMERA_COLOR, width=2)
    return image.resize((W, H), Image.LANCZOS)


def caption(image, text):
    draw = ImageDraw.Draw(image)
    try:
        font = ImageFont.load_default(size=20)
    except TypeError:  # Pillow < 10.1
        font = ImageFont.load_default()
    draw.text((28, H - 42), text, font=font, fill=(170, 180, 192))


def rounded(image, radius=18):
    mask = Image.new("L", (W * 4, H * 4), 0)
    ImageDraw.Draw(mask).rounded_rectangle(
        [0, 0, W * 4 - 1, H * 4 - 1], radius * 4, fill=255)
    out = image.convert("RGBA")
    out.putalpha(mask.resize((W, H), Image.LANCZOS))
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("bal_file")
    parser.add_argument("--out", default=str(Path(__file__).with_name("hero.png")))
    parser.add_argument("--threads", type=int, default=4)
    parser.add_argument("--azimuth", type=float, default=150.0)
    parser.add_argument("--elevation", type=float, default=45.0)
    parser.add_argument("--zoom", type=float, default=0.95)
    args = parser.parse_args()

    recon, before, after = optimize(args.bal_file, args.threads)
    image = render(recon, args.azimuth, args.elevation, args.zoom)
    caption(image, f"BAL Dubrovnik, {recon.NumViews()} cameras, "
                   f"{recon.NumTracks():,} points. pyTheia bundle adjustment: "
                   f"mean reprojection error {before:.2f} px to {after:.2f} px")
    # A 256 colour palette keeps the file small.
    rounded(image).quantize(256, method=Image.Quantize.FASTOCTREE,
                            dither=Image.Dither.NONE).save(args.out, optimize=True)
    print(args.out, Path(args.out).stat().st_size // 1024, "KB")


if __name__ == "__main__":
    main()
