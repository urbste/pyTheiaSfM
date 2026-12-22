"""End-to-end convergence and accuracy tests for analytic cost functions.

Exercises the analytic SizedCostFunction implementations through pytheia's
public Python API:
  - BA priors: PositionError, OrientationPriorError, GravityError (VECTOR_DIFF),
    GravityDirectionError (DIRECTION_CROSS), DepthPriorError, PointPriorError
  - Global pose estimation: NonlinearRotationEstimator (PairwiseRotationError),
    NonlinearPositionEstimator (PairwiseTranslationError with unit direction and
    with positive scale_estimate)
  - Sim(3) alignment: OptimizeAlignmentSim3 (Sim3PointToPointError,
    Sim3PointToPlaneError)
"""

import numpy as np
import pytest

pt = pytest.importorskip("pytheia")


def _rodrigues(aa: np.ndarray) -> np.ndarray:
    th = np.linalg.norm(aa)
    if th < 1e-12:
        return np.eye(3)
    k = aa / th
    K = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    return np.eye(3) + np.sin(th) * K + (1.0 - np.cos(th)) * (K @ K)


def _build_pinhole_scene(num_cams=10, num_points=80, seed=11):
    rng = np.random.default_rng(seed)
    recon = pt.sfm.Reconstruction()

    tmpl = pt.sfm.Camera(pt.sfm.CameraIntrinsicsModelType.PINHOLE)
    tmpl.SetImageSize(800, 600)
    tmpl.SetFocalLength(600.0)
    tmpl.SetPrincipalPoint(400.0, 300.0)

    gt_positions = {}
    gt_orientations = {}
    vids = []
    for i in range(num_cams):
        vid = recon.AddView(f"view_{i}.png", i, float(i))
        vids.append(vid)
        v = recon.MutableView(vid)
        v.SetIsEstimated(True)
        cam = v.MutableCamera()
        cam.DeepCopy(tmpl)
        pos = np.array([0.4 * i, 0.15 * np.sin(0.4 * i), 0.1 * np.cos(0.3 * i)])
        aa = np.array(
            [0.08 * np.sin(0.3 * i), 0.12 * np.cos(0.25 * i), 0.05 * np.sin(0.2 * i)]
        )
        cam.SetPosition(pos)
        cam.SetOrientationFromAngleAxis(aa)
        gt_positions[vid] = pos
        gt_orientations[vid] = aa

    gt_points = {}
    for _ in range(num_points):
        xyz = np.array(
            [rng.uniform(-1.5, 4.5), rng.uniform(-2.0, 2.0), rng.uniform(4.0, 10.0)]
        )
        obs = []
        for vid in vids:
            cam = recon.View(vid).Camera()
            depth, px = cam.ProjectPoint(np.append(xyz, 1.0))
            if depth > 0.5 and 10.0 < px[0] < 790.0 and 10.0 < px[1] < 590.0:
                feat = pt.sfm.Feature(px)
                feat.depth_prior = float(depth)
                feat.depth_prior_variance = 0.04
                obs.append((vid, feat))
        if len(obs) < 3:
            continue
        tid = recon.AddTrack()
        for vid, feat in obs:
            recon.AddObservation(vid, tid, feat)
        tr = recon.MutableTrack(tid)
        tr.SetIsEstimated(True)
        tr.SetPoint(np.append(xyz, 1.0))
        gt_points[tid] = xyz

    return recon, vids, gt_positions, gt_orientations, gt_points


@pytest.mark.parametrize(
    "gravity_type",
    [
        pt.sfm.GravityPriorErrorType.VECTOR_DIFF,
        pt.sfm.GravityPriorErrorType.DIRECTION_CROSS,
    ],
)
def test_ba_priors_converge_accurately(gravity_type):
    recon, vids, gt_pos, gt_aa, gt_pts = _build_pinhole_scene()
    g_world = np.array([0.0, -1.0, 0.0])

    # Attach exact position, orientation, gravity, and track point priors.
    for vid in vids:
        v = recon.MutableView(vid)
        v.SetPositionPrior(gt_pos[vid], np.eye(3) * 10.0)
        v.SetOrientationPrior(gt_aa[vid], np.eye(3) * 10.0)
        R = _rodrigues(gt_aa[vid])
        v.SetGravityPrior(R @ g_world, np.eye(3) * 10.0)

    for tid, xyz in gt_pts.items():
        tr = recon.MutableTrack(tid)
        tr.SetPositionPrior(xyz, np.eye(3) * 5.0)

    # Perturb cameras and 3D points away from ground truth.
    rng = np.random.default_rng(123)
    for vid in vids:
        cam = recon.MutableView(vid).MutableCamera()
        cam.SetPosition(gt_pos[vid] + rng.normal(0.0, 0.15, size=3))
        cam.SetOrientationFromAngleAxis(gt_aa[vid] + rng.normal(0.0, 0.05, size=3))
    for tid, xyz in gt_pts.items():
        p = xyz + rng.normal(0.0, 0.15, size=3)
        recon.MutableTrack(tid).SetPoint(np.append(p, 1.0))

    opts = pt.sfm.BundleAdjustmentOptions()
    opts.num_threads = 1
    opts.verbose = False
    opts.loss_function_type = pt.sfm.LossFunctionType.TRIVIAL
    opts.use_inner_iterations = False
    opts.max_num_iterations = 100
    opts.intrinsics_to_optimize = pt.sfm.OptimizeIntrinsicsType.NONE
    opts.use_position_priors = True
    opts.use_orientation_priors = True
    opts.use_gravity_priors = True
    opts.gravity_world_direction = g_world
    opts.gravity_prior_error_type = gravity_type
    opts.use_depth_priors = True
    opts.use_point_priors = True

    summary = pt.sfm.BundleAdjustReconstruction(opts, recon)
    assert summary.success
    assert summary.final_cost < 1e-10

    for vid in vids:
        cam = recon.View(vid).Camera()
        np.testing.assert_allclose(cam.GetPosition(), gt_pos[vid], atol=1e-5)
        np.testing.assert_allclose(
            cam.GetOrientationAsAngleAxis(), gt_aa[vid], atol=1e-5
        )
    for tid, xyz in gt_pts.items():
        p = np.asarray(recon.Track(tid).Point())
        np.testing.assert_allclose(p[:3] / p[3], xyz, atol=1e-5)


def test_global_nonlinear_rotation_and_position_estimators():
    recon, vids, gt_pos, gt_aa, _ = _build_pinhole_scene(num_cams=8, num_points=90)

    view_pairs = {}
    for i in range(len(vids)):
        for j in range(i + 1, len(vids)):
            id1, id2 = vids[i], vids[j]
            info = pt.sfm.TwoViewInfo()
            info.focal_length_1 = 600.0
            info.focal_length_2 = 600.0
            info.rotation_2 = pt.math.RelativeRotationFromTwoRotations(
                gt_aa[id1], gt_aa[id2]
            )
            diff = gt_pos[id2] - gt_pos[id1]
            dist = np.linalg.norm(diff)
            R1 = _rodrigues(gt_aa[id1])
            info.position_2 = R1 @ (diff / dist)
            info.scale_estimate = float(dist)
            info.num_verified_matches = 30
            view_pairs[(id1, id2)] = info

    # 1. NonlinearRotationEstimator (PairwiseRotationError).
    rng = np.random.default_rng(7)
    init_rotations = {
        vid: gt_aa[vid] + rng.normal(0.0, 0.25, size=3) for vid in vids
    }
    rot_estimator = pt.sfm.NonlinearRotationEstimator()
    est_rotations = rot_estimator.EstimateRotations(view_pairs, init_rotations)
    aligned_rotations = pt.math.AlignOrientations(gt_aa, est_rotations)
    for vid in vids:
        rel = pt.math.RelativeRotationFromTwoRotations(
            aligned_rotations[vid], gt_aa[vid]
        )
        assert np.linalg.norm(rel) < 1e-5

    # 2. NonlinearPositionEstimator with unit translation directions (scale_estimate = -1).
    view_pairs_unit = {}
    for pair, info in view_pairs.items():
        uinfo = pt.sfm.TwoViewInfo()
        uinfo.focal_length_1 = info.focal_length_1
        uinfo.focal_length_2 = info.focal_length_2
        uinfo.rotation_2 = info.rotation_2
        uinfo.position_2 = info.position_2
        uinfo.scale_estimate = -1.0
        uinfo.num_verified_matches = info.num_verified_matches
        view_pairs_unit[pair] = uinfo

    pos_opts = pt.sfm.NonlinearPositionEstimatorOptions()
    pos_opts.num_threads = 1
    pos_opts.max_num_iterations = 200
    pos_opts.min_num_points_per_view = 0

    pos_estimator = pt.sfm.NonlinearPositionEstimator(pos_opts, recon)
    est_pos_unit = pos_estimator.EstimatePositions(view_pairs_unit, gt_aa)
    assert len(est_pos_unit) == len(vids)
    # Pairwise directions should match ground truth after centering/scaling.
    for (id1, id2), info in view_pairs_unit.items():
        d_est = est_pos_unit[id2] - est_pos_unit[id1]
        d_gt = gt_pos[id2] - gt_pos[id1]
        cos_sim = np.dot(d_est, d_gt) / (
            np.linalg.norm(d_est) * np.linalg.norm(d_gt)
        )
        assert cos_sim > 0.999

    # 3. NonlinearPositionEstimator with positive scale_estimate.
    pos_estimator_metric = pt.sfm.NonlinearPositionEstimator(pos_opts, recon)
    est_pos_metric = pos_estimator_metric.EstimatePositions(view_pairs, gt_aa)
    assert len(est_pos_metric) == len(vids)
    for (id1, id2) in view_pairs:
        d_est = est_pos_metric[id2] - est_pos_metric[id1]
        d_gt = gt_pos[id2] - gt_pos[id1]
        np.testing.assert_allclose(d_est, d_gt, atol=1e-4)


def test_sim3_alignment_point_to_point_and_point_to_plane():
    rng = np.random.default_rng(99)
    source_points = [rng.uniform(-2.0, 2.0, size=3) for _ in range(60)]
    rot_gt = _rodrigues(np.array([0.2, -0.35, 0.4]))
    trans_gt = np.array([1.2, -0.8, 0.6])
    scale_gt = 1.75
    target_points = [scale_gt * (rot_gt @ p) + trans_gt for p in source_points]

    # Point-to-point (Sim3PointToPointError).
    p2p_opts = pt.sfm.Sim3AlignmentOptions()
    p2p_opts.alignment_type = pt.sfm.Sim3AlignmentType.POINT_TO_POINT
    p2p_opts.max_iterations = 100
    p2p_opts.verbose = False
    p2p_summary = pt.sfm.OptimizeAlignmentSim3(
        source_points, target_points, p2p_opts
    )
    assert p2p_summary.success
    assert p2p_summary.final_cost < 1e-8
    r_est, t_est, s_est = pt.sfm.Sim3ToRotationTranslationScale(
        p2p_summary.sim3_params
    )
    np.testing.assert_allclose(r_est, rot_gt, atol=1e-4)
    np.testing.assert_allclose(t_est, trans_gt, atol=1e-4)
    assert abs(s_est - scale_gt) < 1e-4

    # Point-to-plane (Sim3PointToPlaneError) initialized near ground truth.
    normals = []
    for _ in range(len(source_points)):
        n = rng.normal(size=3)
        normals.append(n / np.linalg.norm(n))

    init_rot = _rodrigues(np.array([0.15, -0.3, 0.35]))
    init_trans = np.array([1.1, -0.7, 0.55])
    init_scale = 1.65
    init_sim3 = pt.sfm.Sim3FromRotationTranslationScale(
        init_rot, init_trans, init_scale
    )

    p2pl_opts = pt.sfm.Sim3AlignmentOptions()
    p2pl_opts.alignment_type = pt.sfm.Sim3AlignmentType.POINT_TO_PLANE
    p2pl_opts.max_iterations = 100
    p2pl_opts.verbose = False
    p2pl_opts.set_target_normals(normals)
    p2pl_opts.set_initial_sim3_params(init_sim3)
    p2pl_summary = pt.sfm.OptimizeAlignmentSim3(
        source_points, target_points, p2pl_opts
    )
    assert p2pl_summary.success
    assert p2pl_summary.final_cost < 1e-8
    r_est2, t_est2, s_est2 = pt.sfm.Sim3ToRotationTranslationScale(
        p2pl_summary.sim3_params
    )
    np.testing.assert_allclose(r_est2, rot_gt, atol=1e-4)
    np.testing.assert_allclose(t_est2, trans_gt, atol=1e-4)
    assert abs(s_est2 - scale_gt) < 1e-4
