import numpy as np
import pytest
from scipy.spatial.transform import Rotation

import evaluate as ev
from sfmbench.colmap_text import read_images, write_images


def look_at_scene(n=8, seed=0):
    """Cameras on a ring, {name: (R, t)}."""
    rng = np.random.default_rng(seed)
    poses = {}
    for i in range(n):
        R = Rotation.from_rotvec(rng.normal(0, 0.3, 3)).as_matrix()
        angle = 2 * np.pi * i / n
        C = np.array([5 * np.cos(angle), 5 * np.sin(angle), rng.normal()])
        poses[f"img{i:02d}.jpg"] = (R, -R @ C)
    return poses


def similarity(poses, s=2.5, rotvec=(0.3, -1.0, 0.5), shift=(4.0, 5.0, -6.0)):
    """The same poses in another world frame and scale."""
    W = Rotation.from_rotvec(rotvec).as_matrix()
    out = {}
    for name, (R, t) in poses.items():
        C = s * W @ (-R.T @ t) + np.array(shift)
        R2 = R @ W.T
        out[name] = (R2, -R2 @ C)
    return out


def test_perfect_poses_in_another_frame():
    gt = look_at_scene()
    m = ev.evaluate_poses(gt, similarity(gt))
    assert m["registered"] == m["total"] == 8
    for t in (1, 3, 5):
        assert m[f"auc_{t}"] == pytest.approx(100.0, abs=1e-4)
    assert m["median_rotation_deg"] < 1e-5
    assert m["median_center_m"] < 1e-8


def test_known_rotation_perturbation():
    gt = look_at_scene()
    name = "img05.jpg"
    R, t = gt[name]
    C = -R.T @ t
    # Roll by 2 degrees about an axis in the camera frame, centre unchanged.
    R2 = Rotation.from_rotvec(np.deg2rad(2) * np.array([0, 0, 1.0])).as_matrix() @ R
    est = dict(gt, **{name: (R2, -R2 @ C)})
    errors = ev.pair_errors(gt, est)
    affected = errors[errors > 1e-6]
    assert len(affected) == 7
    assert affected == pytest.approx(np.full(7, 2.0), abs=1e-6)
    fraction = 7 / 28
    assert ev.auc(errors, 1) == pytest.approx(100 * (1 - fraction))
    assert ev.auc(errors, 5) == pytest.approx(100 * (1 - fraction * 2 / 5))


def test_translation_direction_counts():
    gt = {"a": (np.eye(3), np.zeros(3)), "b": (np.eye(3), np.array([-1.0, 0, 0]))}
    moved = np.array([-np.cos(np.deg2rad(3)), -np.sin(np.deg2rad(3)), 0])
    est = {"a": gt["a"], "b": (np.eye(3), moved)}
    assert ev.pair_errors(gt, est) == pytest.approx([3.0])
    flipped = {"a": gt["a"], "b": (np.eye(3), np.array([1.0, 0, 0]))}
    assert ev.pair_errors(gt, flipped) == pytest.approx([180.0])


def test_missing_images_are_punished():
    gt = look_at_scene(8)
    est = {k: v for k, v in gt.items() if k < "img06"}
    m = ev.evaluate_poses(gt, est)
    assert m["registered"] == 6
    assert m["auc_5"] == pytest.approx(100 * 15 / 28)
    assert ev.evaluate_poses(gt, {})["auc_5"] == 0


def test_alignment_ignores_a_gross_outlier():
    gt = look_at_scene(12)
    est = similarity(gt)
    R, t = est["img03.jpg"]
    est["img03.jpg"] = (R, t + np.array([30.0, 0, 0]))
    rotation, centers = ev.alignment_errors(gt, est)
    assert np.median(centers) < 1e-8 and (centers > 1).sum() == 1
    assert rotation.max() < 1e-5


def test_text_round_trip(tmp_path):
    gt = look_at_scene()
    write_images(tmp_path, gt)
    back = read_images(tmp_path)
    assert back.keys() == gt.keys()
    for name in gt:
        assert back[name][0] == pytest.approx(gt[name][0])
        assert back[name][1] == pytest.approx(gt[name][1])


def test_against_pycolmap(tmp_path):
    """Same errors as COLMAP's own alignment and comparison functions."""
    pycolmap = pytest.importorskip("pycolmap")
    gt = look_at_scene(10)
    rng = np.random.default_rng(1)
    noisy = {}
    for name, (R, t) in gt.items():
        C = -R.T @ t + rng.normal(0, 0.01, 3)
        R2 = Rotation.from_rotvec(rng.normal(0, 0.005, 3)).as_matrix() @ R
        noisy[name] = (R2, -R2 @ C)
    est = similarity(noisy)

    def reconstruction(poses):
        rec = pycolmap.Reconstruction()
        camera = pycolmap.Camera(model="PINHOLE", width=100, height=100,
                                 params=[50, 50, 50, 50], camera_id=1)
        rec.add_camera_with_trivial_rig(camera)
        for i, (name, (R, t)) in enumerate(sorted(poses.items()), 1):
            image = pycolmap.Image(name=name, camera_id=1, image_id=i)
            rec.add_image_with_trivial_frame(
                image, pycolmap.Rigid3d(pycolmap.Rotation3d(R), t))
        return rec

    theirs = pycolmap.compare_reconstructions(
        reconstruction(est), reconstruction(gt), alignment_error="proj_center",
        max_proj_center_error=0.1)
    rotation, centers = ev.alignment_errors(gt, est)
    their_rot = [e.rotation_error_deg for e in theirs["errors"]]
    their_center = [e.proj_center_error for e in theirs["errors"]]
    # Different robust fits of the same noisy data: close, not identical.
    assert np.median(rotation) == pytest.approx(np.median(their_rot), rel=0.2, abs=0.05)
    assert np.median(centers) == pytest.approx(np.median(their_center), rel=0.3)

    # Relative pose errors (which need no alignment) must agree exactly.
    rec_gt, rec_est = reconstruction(gt), reconstruction(est)
    expected = []
    ids = sorted(rec_gt.images)
    for k, i in enumerate(ids):
        for j in ids[k + 1:]:
            def relative(rec):
                return (rec.images[j].cam_from_world()
                        * rec.images[i].cam_from_world().inverse())
            a, b = relative(rec_gt), relative(rec_est)
            angle = np.rad2deg(a.rotation.angle_to(b.rotation))
            u = a.translation / np.linalg.norm(a.translation)
            v = b.translation / np.linalg.norm(b.translation)
            expected.append(max(angle, np.rad2deg(np.arccos(np.clip(u @ v, -1, 1)))))
    assert ev.pair_errors(gt, est) == pytest.approx(expected, abs=1e-5)
