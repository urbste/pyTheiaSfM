"""Tests for native variable-intrinsics Schur BA across all 11 camera models."""

import numpy as np
import pytest

pt = pytest.importorskip("pytheia")

ALL_MODELS = [
    pt.sfm.CameraIntrinsicsModelType.PINHOLE,
    pt.sfm.CameraIntrinsicsModelType.PINHOLE_RADIAL_TANGENTIAL,
    pt.sfm.CameraIntrinsicsModelType.FISHEYE,
    pt.sfm.CameraIntrinsicsModelType.FOV,
    pt.sfm.CameraIntrinsicsModelType.DIVISION_UNDISTORTION,
    pt.sfm.CameraIntrinsicsModelType.DOUBLE_SPHERE,
    pt.sfm.CameraIntrinsicsModelType.EXTENDED_UNIFIED,
    pt.sfm.CameraIntrinsicsModelType.FULL_OPENCV,
    pt.sfm.CameraIntrinsicsModelType.RADIAL_FISHEYE,
    pt.sfm.CameraIntrinsicsModelType.THIN_PRISM_FISHEYE,
    pt.sfm.CameraIntrinsicsModelType.RAD_TAN_THIN_PRISM_FISHEYE,
]


def _make_camera_template(model_type):
    cam = pt.sfm.Camera(model_type)
    cam.SetImageSize(960, 720)
    cam.SetFocalLength(520.0)
    cam.SetPrincipalPoint(480.0, 360.0)
    intr = cam.CameraIntrinsics()
    if model_type == pt.sfm.CameraIntrinsicsModelType.PINHOLE:
        intr.SetParameter(5, -0.08)
        intr.SetParameter(6, 0.01)
    elif model_type == pt.sfm.CameraIntrinsicsModelType.PINHOLE_RADIAL_TANGENTIAL:
        intr.SetParameter(5, -0.08)
        intr.SetParameter(6, 0.01)
        intr.SetParameter(8, 0.001)
        intr.SetParameter(9, -0.001)
    elif model_type == pt.sfm.CameraIntrinsicsModelType.FISHEYE:
        intr.SetParameter(5, -0.03)
        intr.SetParameter(6, 0.005)
    elif model_type == pt.sfm.CameraIntrinsicsModelType.FOV:
        intr.SetParameter(4, 0.7)
    elif model_type == pt.sfm.CameraIntrinsicsModelType.DIVISION_UNDISTORTION:
        intr.SetParameter(4, -1.0e-6)
    elif model_type == pt.sfm.CameraIntrinsicsModelType.DOUBLE_SPHERE:
        intr.SetParameter(5, -0.15)
        intr.SetParameter(6, 0.55)
    elif model_type == pt.sfm.CameraIntrinsicsModelType.EXTENDED_UNIFIED:
        intr.SetParameter(5, 0.6)
        intr.SetParameter(6, 1.05)
    elif model_type == pt.sfm.CameraIntrinsicsModelType.FULL_OPENCV:
        intr.SetParameter(4, -0.06)
        intr.SetParameter(5, 0.01)
    elif model_type == pt.sfm.CameraIntrinsicsModelType.RADIAL_FISHEYE:
        intr.SetParameter(4, -0.04)
        intr.SetParameter(5, 0.005)
    elif model_type == pt.sfm.CameraIntrinsicsModelType.THIN_PRISM_FISHEYE:
        intr.SetParameter(4, -0.04)
        intr.SetParameter(5, 0.005)
    elif model_type == pt.sfm.CameraIntrinsicsModelType.RAD_TAN_THIN_PRISM_FISHEYE:
        intr.SetParameter(4, -0.04)
        intr.SetParameter(5, 0.005)
    return cam


def _build_scene(model_type, num_cams=10, pts_per_view=20, shared_group=True, seed=11):
    rng = np.random.default_rng(seed)
    recon = pt.sfm.Reconstruction()
    tmpl = _make_camera_template(model_type)

    vids = []
    for i in range(num_cams):
        gid = 0 if shared_group else i
        vid = recon.AddView(f"v{i}.jpg", gid, float(i))
        vids.append(vid)
        v = recon.MutableView(vid)
        v.SetIsEstimated(True)
        if not shared_group or i == 0:
            v.MutableCamera().DeepCopy(tmpl)
        pos = np.array([0.4 * i, 0.15 * np.sin(0.3 * i), 0.1 * np.cos(0.2 * i)])
        aa = np.array([0.04 * np.sin(0.2 * i), 0.06 * np.cos(0.2 * i), 0.02 * np.sin(0.1 * i)])
        v.MutableCamera().SetPosition(pos)
        v.MutableCamera().SetOrientationFromAngleAxis(aa)

    # For shared_group, copy intrinsics from view 0 (they share the same group
    # in Theia, so setting intrinsics on view 0 already sets all of them).
    for i in range(num_cams - 2):
        ref_cam = recon.View(vids[i]).Camera()
        R_ref = ref_cam.GetOrientationAsRotationMatrix()
        c_ref = ref_cam.GetPosition()
        for _ in range(pts_per_view):
            pt_cam = np.array([rng.uniform(-2.5, 2.5), rng.uniform(-2.0, 2.0), rng.uniform(4.0, 10.0)])
            pt_w = R_ref.T @ pt_cam + c_ref
            tid = recon.AddTrack()
            tr = recon.MutableTrack(tid)
            tr.SetIsEstimated(True)
            p4 = np.array([pt_w[0], pt_w[1], pt_w[2], 1.0])
            tr.SetPoint(p4 / np.linalg.norm(p4))

            obs = 0
            for j in range(i, min(num_cams, i + 5)):
                depth, px = recon.View(vids[j]).Camera().ProjectPoint(tr.Point())
                if depth > 0.5 and 20 < px[0] < 940 and 20 < px[1] < 700:
                    noisy = px + rng.normal(0.0, 0.2, size=2)
                    recon.AddObservation(vids[j], tid, pt.sfm.Feature(noisy))
                    obs += 1
            if obs < 2:
                recon.RemoveTrack(tid)

    return recon, vids


def _perturb_with_intrinsics(recon, vids, shared_group=True, seed=99):
    rng = np.random.default_rng(seed)
    for idx, vid in enumerate(vids):
        v = recon.MutableView(vid)
        cam = v.MutableCamera()
        if idx > 1:
            cam.SetPosition(cam.GetPosition() + rng.normal(0.0, 0.03, size=3))
            cam.SetOrientationFromAngleAxis(
                cam.GetOrientationAsAngleAxis() + rng.normal(0.0, 0.008, size=3)
            )
        if not shared_group or idx == 0:
            cam.SetFocalLength(cam.FocalLength() * (1.0 + rng.uniform(-0.08, 0.08)))
    for tid in recon.TrackIds():
        tr = recon.MutableTrack(tid)
        p = tr.Point()
        p = p / p[3]
        p[:3] += rng.normal(0.0, 0.04, size=3)
        tr.SetPoint(p / np.linalg.norm(p))


def _clone_recon(src):
    dst = pt.sfm.Reconstruction()
    vid_map = {}
    seen_groups = set()
    for vid in src.ViewIds():
        v = src.View(vid)
        gid = src.CameraIntrinsicsGroupIdFromViewId(vid)
        nvid = dst.AddView(v.Name(), gid, v.GetTimestamp())
        vid_map[vid] = nvid
        nv = dst.MutableView(nvid)
        nv.SetIsEstimated(v.IsEstimated())
        cam = nv.MutableCamera()
        if gid not in seen_groups:
            seen_groups.add(gid)
            cam.DeepCopy(v.Camera())
        else:
            # Preserve the shared CameraIntrinsicsModel pointer for this group!
            cam.SetPosition(v.Camera().GetPosition())
            cam.SetOrientationFromAngleAxis(
                v.Camera().GetOrientationAsAngleAxis()
            )
            cam.SetImageSize(v.Camera().ImageWidth(), v.Camera().ImageHeight())
    for tid in src.TrackIds():
        tr = src.Track(tid)
        ntid = dst.AddTrack()
        ntr = dst.MutableTrack(ntid)
        ntr.SetIsEstimated(tr.IsEstimated())
        ntr.SetPoint(tr.Point())
        for vid in tr.ViewIds():
            feat = src.View(vid).GetFeature(tid)
            dst.AddObservation(vid_map[vid], ntid, feat)
    return dst


@pytest.mark.parametrize("model_type", ALL_MODELS)
@pytest.mark.parametrize("shared_group", [True, False])
def test_all_11_camera_models_native_var_intrinsics(model_type, shared_group):
    recon, vids = _build_scene(model_type, num_cams=8, pts_per_view=18, shared_group=shared_group)
    _perturb_with_intrinsics(recon, vids, shared_group=shared_group)

    r_fast = _clone_recon(recon)
    r_gen = _clone_recon(recon)

    def make_opts(backend):
        opts = pt.sfm.BundleAdjustmentOptions()
        opts.backend = backend
        opts.loss_function_type = pt.sfm.LossFunctionType.HUBER
        opts.robust_loss_width = 1.345
        opts.intrinsics_to_optimize = (
            pt.sfm.OptimizeIntrinsicsType.FOCAL_LENGTH_RADIAL_DISTORTION
        )
        opts.use_inner_iterations = False
        opts.max_num_iterations = 25
        opts.num_threads = 4
        return opts

    s_fast = pt.sfm.BundleAdjustReconstruction(
        make_opts(pt.sfm.BundleAdjustmentBackend.FAST_NATIVE), r_fast
    )
    s_gen = pt.sfm.BundleAdjustReconstruction(
        make_opts(pt.sfm.BundleAdjustmentBackend.GENERAL), r_gen
    )

    assert s_fast.success
    assert s_gen.success
    assert s_fast.initial_cost == pytest.approx(s_gen.initial_cost, rel=1e-4)
    assert s_fast.final_cost < 0.25 * s_fast.initial_cost
    # Fast native must match or beat general solver cost closely
    assert s_fast.final_cost <= s_gen.final_cost * 1.15 + 1.0


@pytest.mark.parametrize("shared_group", [True, False])
@pytest.mark.parametrize("mixed", [False, True])
def test_native_var_intrinsics_iterative_schur_pcg(shared_group, mixed):
    recon, vids = _build_scene(
        pt.sfm.CameraIntrinsicsModelType.PINHOLE,
        num_cams=12,
        pts_per_view=20,
        shared_group=shared_group,
        seed=23,
    )
    _perturb_with_intrinsics(recon, vids, shared_group=shared_group, seed=77)

    opts = pt.sfm.BundleAdjustmentOptions()
    opts.backend = pt.sfm.BundleAdjustmentBackend.FAST_NATIVE
    opts.linear_solver_type = pt.sfm.LinearSolverType.ITERATIVE_SCHUR
    opts.use_mixed_precision_solves = mixed
    opts.loss_function_type = pt.sfm.LossFunctionType.HUBER
    opts.robust_loss_width = 1.345
    opts.intrinsics_to_optimize = (
        pt.sfm.OptimizeIntrinsicsType.FOCAL_LENGTH_RADIAL_DISTORTION
    )
    opts.use_inner_iterations = False
    opts.max_num_iterations = 25
    opts.num_threads = 4

    s = pt.sfm.BundleAdjustReconstruction(opts, recon)
    assert s.success
    assert s.final_cost < 0.2 * s.initial_cost
