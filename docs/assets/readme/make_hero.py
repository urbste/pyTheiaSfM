"""Draws the three README hero images from real pyTheia bundle adjustments.

Reads a Bundle Adjustment in the Large problem, optimizes it with
``BundleAdjustReconstruction`` and renders the points and cameras. Needs
pytheia, numpy and Pillow. Data: https://grail.cs.washington.edu/projects/bal/

    python docs/assets/readme/make_hero.py trafalgar problem-257-65132-pre.txt.bz2
    python docs/assets/readme/make_hero.py ladybug problem-1723-156502-pre.txt.bz2
    python docs/assets/readme/make_hero.py dubrovnik problem-356-226730-pre.txt.bz2

Each run writes hero_<scene>.png next to this script and prints the numbers
for the caption in README.md.
"""
import argparse
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

import pytheia as pt
from pytheia.importers import read_bal_file

W, H, SCALE = 800, 600, 2  # output size and supersampling
# The view of each scene: the orbit around the middle of the scene, the zoom and
# the point looked at, as an offset (right, down) from that middle in scene radii.
SCENES = {
    "trafalgar": dict(azimuth=200, elevation=35, zoom=1.0, offset=(0, 0.18)),
    "ladybug": dict(azimuth=45, elevation=45, zoom=0.9, offset=(0.05, 0)),
    "dubrovnik": dict(azimuth=135, elevation=52, zoom=0.74,
                      offset=(-0.14, -0.3)),
}
# The sizes on screen, in output pixels, are the same in all images.
POINT_REACH = 2  # a point covers 2 * POINT_REACH + 1 supersampled pixels
CAMERA_PIXELS = 18  # image plane diagonal of a camera in the middle of the scene
BACKGROUND = np.array([13, 17, 23], float)
CAMERA_COLOR = (255, 176, 66)
LINE_WIDTH, LINE_ALPHA, FILL_ALPHA = 1.2, 0.8, 0.45  # width in output pixels
FILL_COLOR = (70, 46, 24)  # dims what is behind, so that dense groups stay legible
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


def scene_arrays(recon):
    """Points, camera centres, world to camera rotations, focal lengths and
    image half extents. BAL has no image size and the principal point is zero,
    so the half extents are those of the observations of each view."""
    points = np.array([recon.Track(i).Point() for i in recon.TrackIds()])
    views = [recon.View(i) for i in recon.ViewIds()]
    cameras = [v.Camera() for v in views]
    half_extents = [np.abs([v.GetFeature(t).point for t in v.TrackIds()]).max(0)
                    for v in views]
    return (points[:, :3] / points[:, 3:],
            np.array([c.GetPosition() for c in cameras]),
            np.array([c.GetOrientationAsRotationMatrix() for c in cameras]),
            np.array([c.FocalLength() for c in cameras]),
            np.array(half_extents))


def frusta(centers, rotations, focals, half_extents, diagonal):
    """World coordinates of the apex and the image corners of each camera.

    All image planes have the same diagonal. The field of view follows the
    focal length, clamped so that a badly estimated one stays drawable."""
    tangents = half_extents / focals[:, None]
    norm = np.linalg.norm(tangents, axis=1, keepdims=True)
    limited = np.clip(norm, *np.tan(np.radians([10, 40])))  # half diagonal
    rays = np.ones((len(centers), 4, 3))
    rays[..., :2] = [[-1, -1], [1, -1], [1, 1], [-1, 1]]
    rays[..., :2] *= (tangents * limited / norm)[:, None]
    corners = rays * (0.5 * diagonal / limited)[:, None]
    return np.concatenate(
        [centers[:, None], centers[:, None] + corners @ rotations], 1)


def draw_frustum(image, pixels):
    """Alpha blends one antialiased frustum, given by its projected apex and
    image corners, onto the RGBA image."""
    origin = np.floor(pixels.min(0)).astype(int) - 2 * SCALE
    size = np.ceil(pixels.max(0)).astype(int) + 2 * SCALE - origin
    if np.any(origin + size < 0) or np.any(origin > image.size):
        return
    patch = Image.new("RGBA", tuple(int(v) for v in 2 * size), CAMERA_COLOR + (0,))
    draw = ImageDraw.Draw(patch)
    p = [tuple(q) for q in 2 * (pixels - origin)]
    draw.polygon(p[1:], fill=FILL_COLOR + (round(255 * FILL_ALPHA),))
    color = CAMERA_COLOR + (round(255 * LINE_ALPHA),)
    for a, b in ((0, 1), (0, 2), (0, 3), (0, 4), (1, 2), (2, 3), (3, 4), (4, 1)):
        draw.line([p[a], p[b]], fill=color, width=round(2 * SCALE * LINE_WIDTH))
    patch = patch.resize(tuple(int(v) for v in size), Image.BOX)
    # alpha_composite does not accept a negative destination.
    offset = np.maximum(-origin, 0)
    image.alpha_composite(patch, tuple(int(v) for v in origin + offset),
                          tuple(int(v) for v in offset))


def render(points, centers, rotations, focals, half_extents,
           azimuth, elevation, zoom, offset):
    # World frame for drawing: "up" is the mean up direction of the cameras.
    up = normalized(-rotations[:, 1].mean(0))
    middle = np.median(points, 0)
    flat = (points - middle) - np.outer((points - middle) @ up, up)
    keep = np.linalg.norm(flat, axis=1) < np.percentile(
        np.linalg.norm(flat, axis=1), 97)
    axis_a = np.linalg.svd(flat[keep][::20], full_matrices=False)[2][0]
    axis_b = np.cross(up, axis_a)

    # Orbit camera around the middle of the scene.
    az, el = np.radians([azimuth, elevation])
    to_eye = (np.cos(el) * (np.cos(az) * axis_a + np.sin(az) * axis_b)
              + np.sin(el) * up)
    radius = np.percentile(np.linalg.norm(flat[keep], axis=1), 85)
    distance = 6.0 * radius
    forward = -to_eye
    right = normalized(np.cross(forward, up))
    down = np.cross(forward, right)
    view = np.array([right, down, forward])
    eye = middle + distance * to_eye + radius * (offset[0] * right
                                                 + offset[1] * down)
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
    reach = range(-POINT_REACH, POINT_REACH + 1)
    for dy in reach:
        for dx in reach:
            x, y = pixel[:, 0] + dx, pixel[:, 1] + dy
            inside = (x >= 0) & (x < W * SCALE) & (y >= 0) & (y < H * SCALE)
            alpha = 0.9 if max(abs(dx), abs(dy)) <= 1 else 0.25
            canvas[y[inside], x[inside]] += alpha * (
                color[inside] - canvas[y[inside], x[inside]])

    image = Image.fromarray(np.clip(canvas, 0, 255).astype(np.uint8)).convert("RGBA")
    # Cameras, far to near. A few diverge in the adjustment (focal length or
    # position far off). They are not drawn, but the caption counts them.
    valid = (np.isfinite(focals) & (focals > 0)
             & (np.linalg.norm(centers - middle, axis=1) < 20 * radius))
    pixels, depth = project(frusta(centers[valid], rotations[valid],
                                   focals[valid], half_extents[valid],
                                   CAMERA_PIXELS * SCALE * distance / focal))
    for i in np.argsort(-depth[:, 0]):
        if np.all(depth[i] > 0):
            draw_frustum(image, pixels[i])
    return image.convert("RGB").resize((W, H), Image.LANCZOS)


def rounded(image, radius=18):
    mask = Image.new("L", (W * 4, H * 4), 0)
    ImageDraw.Draw(mask).rounded_rectangle(
        [0, 0, W * 4 - 1, H * 4 - 1], radius * 4, fill=255)
    out = image.convert("RGBA")
    out.putalpha(mask.resize((W, H), Image.LANCZOS))
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("scene", choices=SCENES)
    parser.add_argument("bal_file")
    parser.add_argument("--out", help="default: hero_<scene>.png")
    parser.add_argument("--threads", type=int, default=2)
    args = parser.parse_args()

    out = Path(args.out or
               Path(__file__).with_name(f"hero_{args.scene}.png"))
    recon, before, after = optimize(args.bal_file, args.threads)
    image = render(*scene_arrays(recon), **SCENES[args.scene])
    print(f"{recon.NumViews()} cameras, {recon.NumTracks():,} points, "
          f"mean reprojection error {before:.2f} px -> {after:.2f} px")
    # A 256 colour palette keeps the file small.
    rounded(image).quantize(256, method=Image.Quantize.FASTOCTREE,
                            dither=Image.Dither.NONE).save(out, optimize=True)
    print(out, out.stat().st_size // 1024, "KB")


if __name__ == "__main__":
    main()
