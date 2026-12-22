#!/usr/bin/env python3
"""Pose evaluation, identical for every tool, from COLMAP text models.

    python evaluate.py GT_MODEL_DIR ESTIMATED_MODEL_DIR

AUC@T: over ALL image pairs of the ground truth, e = max(angle of the relative
rotation error, angle between the true and estimated translation directions in
degrees). A pair with an unregistered image has e = infinity. AUC@T is the exact
area under the recall(e) step curve on [0, T], divided by T:
mean(max(0, 1 - e / T)), in percent.

Rotation and camera centre medians are computed over registered images only,
after a robust Sim(3) alignment of the camera centres (so always read them
together with the number of registered images).
"""
import argparse
import itertools
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sfmbench.colmap_text import read_images, read_point_stats  # noqa: E402

THRESHOLDS = (1.0, 3.0, 5.0)


def angle_deg(R):
    """Rotation angle of R, accurate also near zero."""
    s = np.linalg.norm([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return float(np.degrees(np.arctan2(s, np.trace(R) - 1.0)))


def vector_angle_deg(a, b):
    return float(np.degrees(np.arctan2(np.linalg.norm(np.cross(a, b)), a @ b)))


def center(pose):
    R, t = pose
    return -R.T @ t


def pair_errors(gt, est):
    """Pose error in degrees for every unordered pair of ground-truth images."""
    names = sorted(gt)
    centers = np.array([center(gt[n]) for n in names])
    scale = np.linalg.norm(centers - centers.mean(0), axis=1).max() if names else 0.0
    errors = []
    for a, b in itertools.combinations(names, 2):
        if a not in est or b not in est:
            errors.append(np.inf)
            continue
        (Ra, ta), (Rb, tb) = gt[a], gt[b]
        (Ea, ua), (Eb, ub) = est[a], est[b]
        R_gt, R_est = Rb @ Ra.T, Eb @ Ea.T
        error = angle_deg(R_est @ R_gt.T)
        t_gt, t_est = tb - R_gt @ ta, ub - R_est @ ua
        # Without a baseline the translation direction is undefined.
        if np.linalg.norm(t_gt) > 1e-6 * scale:
            if np.linalg.norm(t_est) == 0:
                error = np.inf
            else:
                error = max(error, vector_angle_deg(t_gt, t_est))
        errors.append(error)
    return np.array(errors)


def auc(errors, threshold):
    if len(errors) == 0:
        return 0.0
    return float(100.0 * np.mean(np.clip(1.0 - errors / threshold, 0.0, None)))


def umeyama(src, dst):
    """Least squares s, R, t with dst ~ s R src + t."""
    mu_s, mu_d = src.mean(0), dst.mean(0)
    xs, xd = src - mu_s, dst - mu_d
    U, d, Vt = np.linalg.svd(xd.T @ xs / len(src))
    sign = np.array([1.0, 1.0, np.sign(np.linalg.det(U) * np.linalg.det(Vt))])
    R = U @ np.diag(sign) @ Vt
    variance = (xs ** 2).sum() / len(src)
    s = float((d * sign).sum() / variance) if variance > 0 else 0.0
    return s, R, mu_d - s * R @ mu_s


def robust_sim3(src, dst, iterations=1000, seed=0):
    """Least median of squares over 3-point samples, then a fit to the inliers."""
    n = len(src)
    if n < 3:
        return None
    rng = np.random.default_rng(seed)
    best, best_median = None, np.inf
    samples = [np.arange(n)] + [rng.choice(n, 3, replace=False) for _ in range(iterations)]
    for idx in samples:
        s, R, t = umeyama(src[idx], dst[idx])
        if not s > 0:
            continue
        residuals = np.linalg.norm(s * src @ R.T + t - dst, axis=1)
        median = np.median(residuals)
        if median < best_median:
            best, best_median = residuals, median
    if best is None:
        return None
    inliers = best <= max(2.5 * best_median, 1e-9)
    if inliers.sum() < 3:
        inliers = np.argsort(best)[:3]
    return umeyama(src[inliers], dst[inliers])


def alignment_errors(gt, est):
    """Per registered image: rotation error (deg) and centre error (GT units)."""
    names = sorted(set(gt) & set(est))
    if len(names) < 3:
        return np.array([]), np.array([])
    src = np.array([center(est[n]) for n in names])
    dst = np.array([center(gt[n]) for n in names])
    sim = robust_sim3(src, dst)
    if sim is None:
        return np.array([]), np.array([])
    s, R, t = sim
    rotation = np.array([angle_deg(est[n][0] @ R.T @ gt[n][0].T) for n in names])
    return rotation, np.linalg.norm(s * src @ R.T + t - dst, axis=1)


def evaluate_poses(gt, est):
    errors = pair_errors(gt, est)
    rotation, centers = alignment_errors(gt, est)
    result = {
        "registered": len(set(gt) & set(est)),
        "total": len(gt),
        "median_rotation_deg": float(np.median(rotation)) if len(rotation) else None,
        "median_center_m": float(np.median(centers)) if len(centers) else None,
    }
    result.update({f"auc_{int(t)}": auc(errors, t) for t in THRESHOLDS})
    return result


def evaluate(gt_dir, est_dir):
    result = evaluate_poses(read_images(gt_dir), read_images(est_dir))
    result["points"], result["mean_track_length"] = read_point_stats(est_dir)
    return result


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("gt")
    ap.add_argument("estimate")
    a = ap.parse_args()
    print(json.dumps(evaluate(a.gt, a.estimate), indent=2))
