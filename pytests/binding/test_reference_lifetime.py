"""Binding ownership tests for reference_internal return policies.

Every ``return_value_policy::reference_internal`` in the bindings has a test
which keeps the child, deletes the parent and uses the child afterwards, and
writes through references and Eigen fields are checked to reach (or, where a
copy is returned, not to reach) the C++ object. These are the sites at risk in
the nanobind port.
"""

import gc
import sys

import numpy as np
import pytest
import pytheia as pt

from random_recon_gen import RandomReconGenerator


def test_mutable_camera_mutation_visible_via_view():
    recon = RandomReconGenerator(seed=1).generate_random_recon(
        nr_views=3, nr_tracks=10
    )
    vid = next(iter(recon.ViewIds()))
    cam = recon.MutableView(vid).MutableCamera()
    cam.SetPosition(np.array([1.0, 2.0, 3.0]))
    assert np.allclose(recon.View(vid).Camera().GetPosition(), [1.0, 2.0, 3.0])


def test_mutable_track_mutation_round_trip():
    recon = pt.sfm.Reconstruction()
    view_id = recon.AddView("v0", 0.0)
    recon.MutableView(view_id).SetIsEstimated(True)
    track_id = recon.AddTrack()
    point = np.array([1.0, 2.0, 3.0, 1.0], dtype=np.float64)
    recon.MutableTrack(track_id).SetPoint(point)
    recon.MutableTrack(track_id).SetIsEstimated(True)
    assert np.allclose(recon.Track(track_id).Point()[:3], [1.0, 2.0, 3.0])


def test_camera_intrinsics_reference_mutation():
    camera = pt.sfm.Camera()
    camera.SetFocalLength(500.0)
    intrinsics = camera.CameraIntrinsics()
    intrinsics.SetFocalLength(750.0)
    assert camera.FocalLength() == 750.0


def test_mutable_camera_intrinsics_prior_on_view():
    recon = RandomReconGenerator(seed=4).generate_random_recon(
        nr_views=2, nr_tracks=5
    )
    vid = next(iter(recon.ViewIds()))
    prior = recon.MutableView(vid).MutableCameraIntrinsicsPrior()
    prior.image_width = 800
    prior.image_height = 600
    assert recon.View(vid).CameraIntrinsicsPrior().image_width == 800


def test_get_feature_returns_a_copy():
    """Features live in a packed array, so GetFeature must not alias them."""
    recon = pt.sfm.Reconstruction()
    view_id = recon.AddView("v0", 0.0)
    view = recon.MutableView(view_id)
    view.AddFeature(0, pt.sfm.Feature(np.array([1.0, 2.0])))

    feature = view.GetFeature(0)
    feature.point = np.array([9.0, 9.0])
    assert np.allclose(view.GetFeature(0).point, [1.0, 2.0])

    view.AddFeature(1, pt.sfm.Feature(np.array([3.0, 4.0])))
    view.RemoveFeature(0)
    del recon, view
    gc.collect()
    assert np.allclose(feature.point, [9.0, 9.0])


def _build_view_graph_from_recon(recon):
    """Build a ViewGraph with edges between all view pairs (like view_graph_test)."""
    view_graph = pt.sfm.ViewGraph()
    vids = list(recon.ViewIds())
    for i, id1 in enumerate(vids):
        ri = recon.View(id1).Camera().GetOrientationAsAngleAxis()
        for id2 in vids[i:]:
            rj = recon.View(id2).Camera().GetOrientationAsAngleAxis()
            two_view_info = pt.sfm.TwoViewInfo()
            two_view_info.focal_length_1 = 1.0
            two_view_info.focal_length_2 = 1.0
            two_view_info.position_2 = np.zeros(3, dtype=np.float64)
            two_view_info.rotation_2 = pt.math.RelativeRotationFromTwoRotations(
                ri, rj
            )
            view_graph.AddEdge(id1, id2, two_view_info)
    return view_graph


def test_view_graph_get_edge_reference():
    gen = RandomReconGenerator(seed=6)
    gen.generate_random_recon(nr_views=4, nr_tracks=12)
    recon = gen.recon
    vids = list(recon.ViewIds())
    view_graph = _build_view_graph_from_recon(recon)
    id1, id2 = vids[0], vids[1]
    assert view_graph.HasEdge(id1, id2)
    edge = view_graph.GetEdge(id1, id2)
    assert edge is not None
    edge.focal_length_1 = 42.0
    edge2 = view_graph.GetEdge(id1, id2)
    assert edge2.focal_length_1 == 42.0


def test_view_graph_neighbor_ids_reference():
    gen = RandomReconGenerator(seed=7)
    gen.generate_random_recon(nr_views=4, nr_tracks=12)
    recon = gen.recon
    vids = list(recon.ViewIds())
    view_graph = _build_view_graph_from_recon(recon)
    neighbors = view_graph.GetNeighborIdsForView(vids[0])
    assert len(neighbors) >= 1


def test_reference_internal_keeps_parent_alive():
    """reference_internal extends parent lifetime through child references."""
    recon = RandomReconGenerator(seed=8).generate_random_recon(
        nr_views=2, nr_tracks=5
    )
    vid = next(iter(recon.ViewIds()))
    cam = recon.MutableView(vid).MutableCamera()
    cam.SetPosition(np.array([0.0, 0.0, 1.0]))
    del recon
    gc.collect()
    assert np.allclose(cam.GetPosition(), [0.0, 0.0, 1.0])


# ---------------------------------------------------------------------------
# Keep the child, delete the parent, use the child.
# ---------------------------------------------------------------------------


def _collect():
    """Frees what is unreferenced and reuses the memory."""
    gc.collect()
    junk = [pt.sfm.Reconstruction() for _ in range(20)]
    for recon in junk:
        recon.AddView("junk", 0.0)
        recon.AddTrack()
    del junk
    gc.collect()


def _recon_with_view_and_track():
    recon = pt.sfm.Reconstruction()
    view_id = recon.AddView("v0", 12.5)
    track_id = recon.AddTrack()
    recon.MutableTrack(track_id).SetPoint([1.0, 2.0, 3.0, 1.0])
    return recon, view_id, track_id


def _recon_with_rig():
    recon = pt.sfm.Reconstruction()
    rig = pt.sfm.CameraRig("stereo")
    left = rig.AddSensor("left", [-0.5, 0.0, 0.0], [0.0, 0.0, 0.0])
    right = rig.AddSensor("right", [0.5, 0.0, 0.0], [0.0, 0.0, 0.0])
    rig_id = recon.AddCameraRig(rig)
    capture_id = recon.AddRigCapture(rig_id, 3.0, {left: "l.png", right: "r.png"})
    return recon, rig_id, left, capture_id


def test_camera_intrinsics_outlives_camera():
    camera = pt.sfm.Camera()
    camera.SetFocalLength(321.0)
    intrinsics = camera.CameraIntrinsics()
    del camera
    _collect()
    assert intrinsics.FocalLength() == 321.0
    intrinsics.SetFocalLength(123.0)
    assert intrinsics.FocalLength() == 123.0


def test_grandchild_intrinsics_outlives_reconstruction():
    recon, view_id, _ = _recon_with_view_and_track()
    recon.MutableView(view_id).MutableCamera().SetFocalLength(456.0)
    intrinsics = recon.MutableView(view_id).MutableCamera().CameraIntrinsics()
    del recon
    _collect()
    assert intrinsics.FocalLength() == 456.0


@pytest.mark.parametrize("accessor", ["View", "MutableView"])
def test_view_outlives_reconstruction(accessor):
    recon, view_id, _ = _recon_with_view_and_track()
    view = getattr(recon, accessor)(view_id)
    del recon
    _collect()
    assert view.Name() == "v0"
    assert view.GetTimestamp() == 12.5
    view.SetIsEstimated(True)
    assert view.IsEstimated()


@pytest.mark.parametrize("accessor", ["Track", "MutableTrack"])
def test_track_outlives_reconstruction(accessor):
    recon, _, track_id = _recon_with_view_and_track()
    track = getattr(recon, accessor)(track_id)
    del recon
    _collect()
    assert np.allclose(track.Point(), [1.0, 2.0, 3.0, 1.0])
    track.SetColor([1, 2, 3])
    assert np.array_equal(track.Color(), [1, 2, 3])


def test_mutable_camera_outlives_view_and_reconstruction():
    recon, view_id, _ = _recon_with_view_and_track()
    view = recon.MutableView(view_id)
    camera = view.MutableCamera()
    camera.SetPosition([4.0, 5.0, 6.0])
    del view, recon
    _collect()
    assert np.allclose(camera.GetPosition(), [4.0, 5.0, 6.0])


def test_mutable_intrinsics_prior_outlives_reconstruction():
    recon, view_id, _ = _recon_with_view_and_track()
    prior = recon.MutableView(view_id).MutableCameraIntrinsicsPrior()
    prior.image_width = 77
    del recon
    _collect()
    assert prior.image_width == 77


def test_variable_poses_are_copies():
    """set_variable_reconstruction() clears the map in the optimizer, so the
    arrays must not point into it."""
    recon, view_id, _ = _recon_with_view_and_track()
    recon.MutableView(view_id).SetIsEstimated(True)
    optimizer = pt.sfm.CrossReconstructionSim3PoseGraphOptimizer()
    optimizer.set_variable_reconstruction(recon, [view_id])
    poses = optimizer.variable_poses()
    assert list(poses) == [view_id]
    pose = poses[view_id]
    assert pose.shape == (7,)
    expected = pose.copy()
    optimizer.set_initial_variable_poses({view_id: np.arange(7.0) / 10.0})
    assert np.array_equal(pose, expected)
    assert np.allclose(optimizer.variable_poses()[view_id], np.arange(7.0) / 10.0)
    optimizer.set_variable_reconstruction(recon, [])
    assert np.array_equal(pose, expected)


@pytest.mark.parametrize("accessor", ["GetCameraRig", "MutableCameraRig"])
def test_camera_rig_outlives_reconstruction(accessor):
    recon, rig_id, _, _ = _recon_with_rig()
    rig = getattr(recon, accessor)(rig_id)
    del recon
    _collect()
    assert rig.Name() == "stereo"
    assert rig.NumSensors() == 2


@pytest.mark.parametrize("accessor", ["GetSensor", "MutableSensor"])
def test_rig_sensor_outlives_reconstruction(accessor):
    recon, rig_id, left, _ = _recon_with_rig()
    sensor = getattr(recon.MutableCameraRig(rig_id), accessor)(left)
    del recon
    _collect()
    assert sensor.name == "left"
    assert np.allclose(sensor.position, [-0.5, 0.0, 0.0])


def test_view_rig_membership_outlives_reconstruction():
    recon, rig_id, left, capture_id = _recon_with_rig()
    view_id = recon.GetRigCapture(capture_id).ViewIdForCamera(left)
    membership = recon.GetViewRigMembership(view_id)
    del recon
    _collect()
    assert (membership.rig_id, membership.rig_camera_id, membership.capture_id) == (
        rig_id,
        left,
        capture_id,
    )


@pytest.mark.parametrize("accessor", ["GetRigCapture", "MutableRigCapture"])
def test_rig_capture_outlives_reconstruction(accessor):
    recon, rig_id, _, capture_id = _recon_with_rig()
    capture = getattr(recon, accessor)(capture_id)
    del recon
    _collect()
    assert capture.GetRigId() == rig_id
    assert capture.GetTimestamp() == 3.0


def test_view_graph_edge_outlives_view_graph():
    view_graph = pt.sfm.ViewGraph()
    info = pt.sfm.TwoViewInfo()
    info.focal_length_1 = 11.0
    info.position_2 = [1.0, 0.0, 0.0]
    view_graph.AddEdge(0, 1, info)
    edge = view_graph.GetEdge(0, 1)
    neighbors = view_graph.GetNeighborIdsForView(0)
    del view_graph
    _collect()
    assert edge.focal_length_1 == 11.0
    assert np.allclose(edge.position_2, [1.0, 0.0, 0.0])
    assert neighbors == {1}


def test_neighbor_ids_are_a_copy():
    view_graph = pt.sfm.ViewGraph()
    view_graph.AddEdge(0, 1, pt.sfm.TwoViewInfo())
    neighbors = view_graph.GetNeighborIdsForView(0)
    neighbors.add(99)
    assert view_graph.GetNeighborIdsForView(0) == {1}


def test_add_view_returns_a_plain_int():
    """reference_internal on AddView has no effect: the id is copied."""
    recon = pt.sfm.Reconstruction()
    first = recon.AddView("a", 0.0)
    second = recon.AddView("b", 0, 1.0)
    del recon
    _collect()
    assert type(first) is int and type(second) is int
    assert first != second


def test_eigen_field_view_outlives_parent():
    feature = pt.sfm.Feature(np.array([1.0, 2.0]))
    point = feature.point
    del feature
    _collect()
    assert np.allclose(point, [1.0, 2.0])


# ---------------------------------------------------------------------------
# Objects which keep a pointer or reference to a constructor argument.
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    "cls, options",
    [
        ("LinearPositionEstimator", "LinearPositionEstimatorOptions"),
        ("NonlinearPositionEstimator", "NonlinearPositionEstimatorOptions"),
        ("LiGTPositionEstimator", "LiGTPositionEstimatorOptions"),
        ("ARTPositionEstimator", "ARTPositionEstimatorOptions"),
        ("GlomapPositionEstimator", "GlomapPositionEstimatorOptions"),
        ("TrackEstimator", "TrackEstimatorOptions"),
    ],
)
def test_constructor_argument_is_kept_alive(cls, options):
    recon, _, _ = _recon_with_view_and_track()
    before = sys.getrefcount(recon)
    owner = getattr(pt.sfm, cls)(getattr(pt.sfm, options)(), recon)
    assert sys.getrefcount(recon) == before + 1
    del owner
    gc.collect()
    assert sys.getrefcount(recon) == before


def test_track_estimator_outlives_reconstruction():
    recon, _, _ = _recon_with_view_and_track()
    estimator = pt.sfm.TrackEstimator(pt.sfm.TrackEstimatorOptions(), recon)
    del recon
    _collect()
    estimator.EstimateAllTracks()


# ---------------------------------------------------------------------------
# Writes through returned references and Eigen fields.
# ---------------------------------------------------------------------------


def test_writes_through_view_and_track_references():
    recon, view_id, track_id = _recon_with_view_and_track()
    recon.View(view_id).SetIsEstimated(True)
    assert recon.MutableView(view_id).IsEstimated()
    recon.Track(track_id).SetColor([7, 8, 9])
    assert np.array_equal(recon.MutableTrack(track_id).Color(), [7, 8, 9])
    recon.View(view_id).MutableCamera().SetFocalLength(99.0)
    assert recon.View(view_id).Camera().FocalLength() == 99.0


def test_const_camera_and_prior_accessors_return_copies():
    recon, view_id, _ = _recon_with_view_and_track()
    view = recon.MutableView(view_id)

    camera = view.Camera()
    camera.SetPosition([1.0, 1.0, 1.0])
    assert np.allclose(view.Camera().GetPosition(), [0.0, 0.0, 0.0])

    prior = view.CameraIntrinsicsPrior()
    prior.image_width = 5
    assert view.CameraIntrinsicsPrior().image_width != 5


def test_writes_through_rig_references():
    recon, rig_id, left, capture_id = _recon_with_rig()
    recon.GetCameraRig(rig_id).SetName("renamed")
    assert recon.MutableCameraRig(rig_id).Name() == "renamed"

    recon.MutableCameraRig(rig_id).MutableSensor(left).position = [-0.75, 0.0, 0.0]
    assert recon.GetCameraRig(rig_id).GetSensor(left).position[0] == -0.75

    recon.MutableRigCapture(capture_id).SetTimestamp(8.0)
    assert recon.GetRigCapture(capture_id).GetTimestamp() == 8.0

    view_id = recon.GetRigCapture(capture_id).ViewIdForCamera(left)
    recon.GetViewRigMembership(view_id).capture_id = 42
    assert recon.GetViewRigMembership(view_id).capture_id == 42


def test_writes_through_edge_fields():
    view_graph = pt.sfm.ViewGraph()
    view_graph.AddEdge(0, 1, pt.sfm.TwoViewInfo())
    view_graph.GetEdge(0, 1).position_2 = [2.5, 0.0, 0.0]
    view_graph.GetEdge(0, 1).focal_length_1 = 4.0
    assert view_graph.GetEdge(0, 1).position_2[0] == 2.5
    assert view_graph.GetEdge(0, 1).focal_length_1 == 4.0


@pytest.mark.parametrize(
    "make, field, index",
    [
        (pt.sfm.Feature, "point", 0),
        (pt.sfm.Feature, "covariance", (0, 1)),
        (pt.sfm.RigidTransformation, "translation", 2),
        (pt.sfm.TwoViewInfo, "position_2", 0),
        (pt.sfm.RigSensor, "position", 0),
        (pt.sfm.CameraAndFeatureCorrespondence2D3D, "point3d", 0),
    ],
)
def test_eigen_fields_are_writeable_views(make, field, index):
    """Item assignment writes into the C++ object, and so does assignment of
    the whole field."""
    obj = make()
    view = getattr(obj, field)
    assert view.flags.writeable and not view.flags.owndata
    view[index] = 1.5
    assert getattr(obj, field)[index] == 1.5
    replacement = np.full(view.shape, 3.0)
    setattr(obj, field, replacement)
    # The view taken before shows the new C++ value: it is not a copy.
    assert np.array_equal(view, replacement)


def test_nested_option_structs_are_references():
    options = pt.sfm.LocalizeViewToReconstructionOptions()
    options.ba_options.max_num_iterations = 7
    options.ransac_params.max_iterations = 13
    assert options.ba_options.max_num_iterations == 7
    assert options.ransac_params.max_iterations == 13


def test_prior_value_is_a_copy():
    """``Prior.value`` is returned by value: item assignment is silently lost."""
    prior = pt.sfm.CameraIntrinsicsPrior()
    prior.focal_length.value = [900.0]
    value = prior.focal_length.value
    value[0] = 1.0
    prior.focal_length.value[0] = 2.0
    assert prior.focal_length.value[0] == 900.0
    assert value.flags.writeable


def test_container_fields_are_copies():
    match = pt.matching.ImagePairMatch()
    match.correspondences.append(pt.matching.FeatureCorrespondence())
    assert match.correspondences == []
