"""Pins which Python objects the bindings accept as arguments.

Changes to what is accepted are user visible and belong in
docs/content/releases.md.
"""

import operator

import numpy as np
import pytest
import pytheia as pt


def _as_noncontiguous(values):
    data = np.zeros(2 * len(values))
    data[::2] = values
    view = data[::2]
    assert not view.flags.contiguous
    return view


VECTOR_FORMS = {
    "float64": lambda v: np.array(v, dtype=np.float64),
    "float32": lambda v: np.array(v, dtype=np.float32),
    "int64": lambda v: np.array(v, dtype=np.int64),
    "list_float": lambda v: [float(x) for x in v],
    "list_int": lambda v: [int(x) for x in v],
    "tuple": lambda v: tuple(v),
    "noncontiguous": _as_noncontiguous,
    "column": lambda v: np.array(v, dtype=np.float64).reshape(-1, 1),
}

MATRIX = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])


def _noncontiguous_matrix(matrix):
    data = np.zeros((matrix.shape[0] * 2, matrix.shape[1] * 2))
    data[::2, ::2] = matrix
    view = data[::2, ::2]
    assert not (view.flags.c_contiguous or view.flags.f_contiguous)
    return view


MATRIX_FORMS = {
    "c_order": lambda m: np.ascontiguousarray(m),
    "fortran_order": lambda m: np.asfortranarray(m),
    "float32": lambda m: m.astype(np.float32),
    "int64": lambda m: m.astype(np.int64),
    "noncontiguous": _noncontiguous_matrix,
    "nested_list": lambda m: m.tolist(),
    "nested_tuple": lambda m: tuple(tuple(row) for row in m.tolist()),
    "list_of_rows": lambda m: [row for row in m],
}


# ---------------------------------------------------------------------------
# Fixed size Eigen arguments and fields
# ---------------------------------------------------------------------------


@pytest.mark.parametrize("form", VECTOR_FORMS)
def test_vector_argument(form):
    camera = pt.sfm.Camera()
    camera.SetPosition(VECTOR_FORMS[form]([1, 2, 3]))
    position = camera.GetPosition()
    assert position.dtype == np.float64 and position.shape == (3,)
    assert np.array_equal(position, [1.0, 2.0, 3.0])


@pytest.mark.parametrize("form", VECTOR_FORMS)
def test_vector_field(form):
    feature = pt.sfm.Feature()
    feature.point = VECTOR_FORMS[form]([4, 5])
    assert np.array_equal(feature.point, [4.0, 5.0])


@pytest.mark.parametrize("form", VECTOR_FORMS)
def test_prior_value_setter(form):
    prior = pt.sfm.CameraIntrinsicsPrior()
    prior.principal_point.value = VECTOR_FORMS[form]([6, 7])
    assert prior.principal_point.is_set
    assert np.array_equal(prior.principal_point.value, [6.0, 7.0])


@pytest.mark.parametrize(
    "value",
    [[1, 2], [1, 2, 3, 4], np.zeros((1, 3)), np.zeros((3, 3)), "123", 1.0, None],
    ids=["short", "long", "row", "matrix", "str", "scalar", "none"],
)
def test_vector_argument_rejected(value):
    with pytest.raises(TypeError):
        pt.sfm.Camera().SetPosition(value)


def test_big_endian_rejected():
    value = np.array([1, 2, 3], dtype=">f8")
    feature = pt.sfm.Feature()
    prior = pt.sfm.CameraIntrinsicsPrior()
    with pytest.raises(TypeError):
        pt.sfm.Camera().SetPosition(value)
    with pytest.raises(TypeError):
        pt.sfm.Camera().ProjectPoint(value)
    with pytest.raises(TypeError):
        feature.point = value[:2]
    with pytest.raises(TypeError):
        prior.principal_point.value = value[:2]


@pytest.mark.parametrize("form", MATRIX_FORMS)
def test_matrix_argument(form):
    camera = pt.sfm.Camera()
    camera.SetOrientationFromRotationMatrix(MATRIX_FORMS[form](MATRIX))
    assert np.allclose(camera.GetOrientationAsRotationMatrix(), MATRIX)


@pytest.mark.parametrize("form", MATRIX_FORMS)
def test_matrix_field(form):
    feature = pt.sfm.Feature()
    matrix = np.array([[1.0, 2.0], [3.0, 4.0]])
    feature.covariance = MATRIX_FORMS[form](matrix)
    assert np.array_equal(feature.covariance, matrix)


@pytest.mark.parametrize("form", VECTOR_FORMS)
def test_project_point_overloads(form):
    """The 4-vector overload is registered before the 3-vector one."""
    camera = pt.sfm.Camera()
    camera.SetFocalLength(100.0)
    make = VECTOR_FORMS[form]
    depth_h, pixel_h = camera.ProjectPoint(make([2, 4, 4, 2]))
    depth_3, pixel_3 = camera.ProjectPoint(make([1, 2, 2]))
    assert depth_h == depth_3 == 2.0
    assert np.allclose(pixel_h, pixel_3)


def test_returned_matrix_layout():
    """Returned Eigen matrices keep their column major storage."""
    matrix = pt.sfm.Camera().GetOrientationAsRotationMatrix()
    assert matrix.flags.f_contiguous and matrix.flags.writeable
    # Fields are writeable views into the object.
    field = pt.sfm.Feature().covariance
    assert field.flags.f_contiguous and field.flags.writeable
    assert not field.flags.owndata


# ---------------------------------------------------------------------------
# std::vector<Eigen::...> arguments
# ---------------------------------------------------------------------------

POINTS = np.array([[0.0, 0.0, 1.0], [1.0, 0.0, 2.0], [0.0, 1.0, 3.0], [1.0, 1.0, 1.5]])

SEQUENCE_FORMS = {
    "list_of_arrays": lambda p: [row for row in p],
    "list_of_float32": lambda p: [row.astype(np.float32) for row in p],
    "list_of_lists": lambda p: p.tolist(),
    "tuple_of_tuples": lambda p: tuple(tuple(row) for row in p.tolist()),
    "array_2d": lambda p: p,
    "array_2d_fortran": lambda p: np.asfortranarray(p),
    "array_2d_int": lambda p: (2 * p).astype(np.int64),
}


@pytest.mark.parametrize("form", SEQUENCE_FORMS)
def test_vector_of_eigen(form):
    points = 2 * POINTS
    make = SEQUENCE_FORMS[form]
    source = points if form != "array_2d_int" else POINTS
    rotation, translation, scale = pt.sfm.AlignPointCloudsUmeyama(
        make(source), make(source)
    )
    assert np.allclose(rotation, np.eye(3), atol=1e-6)
    assert np.allclose(translation, 0.0, atol=1e-6)
    assert np.isclose(scale, 1.0)


@pytest.mark.parametrize(
    "value",
    [POINTS.T, [[1.0, 2.0]] * 4, iter(POINTS.tolist())],
    ids=["transposed", "wrong_size", "iterator"],
)
def test_vector_of_eigen_rejected(value):
    with pytest.raises(TypeError):
        pt.sfm.AlignPointCloudsUmeyama(value, value)


# ---------------------------------------------------------------------------
# Scalars
# ---------------------------------------------------------------------------


@pytest.mark.parametrize(
    "value",
    [2, 2.0, np.float32(2.0), np.float64(2.0), np.int64(2), np.array(2.0)],
    ids=["int", "float", "float32", "float64", "int64", "array0d"],
)
def test_float_argument(value):
    camera = pt.sfm.Camera()
    camera.SetFocalLength(value)
    assert camera.FocalLength() == 2.0
    options = pt.solvers.RansacParameters()
    options.error_thresh = value
    assert options.error_thresh == 2.0


@pytest.mark.parametrize("value", ["2.0", None, [2.0]], ids=["str", "none", "list"])
def test_float_argument_rejected(value):
    with pytest.raises(TypeError):
        pt.sfm.Camera().SetFocalLength(value)


@pytest.mark.parametrize(
    "value",
    [640, np.int32(640), np.int64(640), np.uint64(640), np.array(640)],
    ids=["int", "int32", "int64", "uint64", "array0d"],
)
def test_int_argument(value):
    camera = pt.sfm.Camera()
    camera.SetImageSize(value, value)
    assert camera.ImageWidth() == 640
    prior = pt.sfm.CameraIntrinsicsPrior()
    prior.image_width = value
    assert prior.image_width == 640


@pytest.mark.parametrize(
    "value",
    [640.0, np.float64(640.0), "640", None],
    ids=["float", "float64", "str", "none"],
)
def test_int_argument_rejected(value):
    with pytest.raises(TypeError):
        pt.sfm.Camera().SetImageSize(value, value)


def test_int_argument_rejects_float32():
    with pytest.raises(TypeError):
        pt.sfm.Camera().SetImageSize(np.float32(640.7), np.float32(480.2))


@pytest.mark.parametrize("value", [-1, 2**32], ids=["negative", "too_large"])
def test_view_id_out_of_range_rejected(value):
    with pytest.raises(TypeError):
        pt.sfm.Reconstruction().View(value)


@pytest.mark.parametrize(
    "value, expected",
    [(True, True), (False, False), (np.bool_(True), True)],
    ids=["true", "false", "numpy"],
)
def test_bool_argument(value, expected):
    track = pt.sfm.Track()
    track.SetIsEstimated(value)
    assert track.IsEstimated() is expected


def test_bool_argument_accepts_int():
    track = pt.sfm.Track()
    track.SetIsEstimated(1)
    assert track.IsEstimated() is True


@pytest.mark.parametrize("value", [True, 1, np.bool_(True)], ids=["bool", "int", "numpy"])
def test_bool_field_accepts_truth_values(value):
    """Bool fields convert like bool arguments."""
    options = pt.sfm.BundleAdjustmentOptions()
    options.verbose = False
    options.verbose = value
    assert options.verbose is True


def test_bool_argument_and_field_reject_none():
    with pytest.raises(TypeError):
        pt.sfm.Track().SetIsEstimated(None)
    with pytest.raises(TypeError):
        pt.sfm.BundleAdjustmentOptions().verbose = None


@pytest.mark.parametrize(
    "value",
    [set, lambda v: (x for x in v), lambda v: dict.fromkeys(v).keys()],
    ids=["set", "generator", "dict_keys"],
)
def test_vector_argument_accepts_iterables(value):
    """std::vector arguments take any iterable, not only sequences."""
    recon = pt.sfm.Reconstruction()
    view_id = recon.AddView("v0", 0.0)
    recon.MutableView(view_id).SetIsEstimated(True)
    optimizer = pt.sfm.CrossReconstructionSim3PoseGraphOptimizer()
    optimizer.set_variable_reconstruction(recon, value([view_id]))
    assert list(optimizer.variable_poses()) == [view_id]


# ---------------------------------------------------------------------------
# None for optional pointers
# ---------------------------------------------------------------------------


def test_none_for_view_graph_pointer():
    ok, _, error = pt.sfm.BuildOseProblem(
        pt.sfm.Reconstruction(), None, pt.sfm.InitFreeOptions()
    )
    assert ok is False and error


def test_none_for_reference_rejected():
    with pytest.raises(TypeError):
        pt.sfm.NumEstimatedViews(None)
    with pytest.raises(TypeError):
        pt.sfm.Camera().DeepCopy(None)


def test_none_for_optional_return():
    recon = pt.sfm.Reconstruction()
    assert recon.View(5) is None
    assert recon.Track(5) is None
    assert pt.sfm.ViewGraph().GetEdge(0, 1) is None
    assert pt.sfm.ViewGraph().GetNeighborIdsForView(0) is None


# ---------------------------------------------------------------------------
# Enums
# ---------------------------------------------------------------------------

MODEL = pt.sfm.CameraIntrinsicsModelType


def test_enum_comparison():
    assert MODEL.PINHOLE == MODEL.PINHOLE
    assert MODEL.PINHOLE != MODEL.FISHEYE
    assert pt.sfm.PINHOLE == MODEL.PINHOLE
    assert pt.sfm.Camera().GetCameraIntrinsicsModelType() == MODEL.PINHOLE
    assert MODEL.PINHOLE == int(MODEL.PINHOLE)
    assert MODEL.PINHOLE != "PINHOLE"
    assert MODEL.PINHOLE is not None and MODEL.PINHOLE != None  # noqa: E711
    # The enums are IntEnums: same value, different enum types.
    assert pt.sfm.RansacType.RANSAC == pt.sfm.PnPType.KNEIP


def test_enum_ordering():
    assert MODEL.PINHOLE < MODEL.FISHEYE


def test_enum_int_hash_and_construction():
    for name, member in MODEL.__members__.items():
        value = int(member)
        assert member.name == name
        assert member.value == value
        assert operator.index(member) == value
        assert hash(member) == hash(value)
        assert MODEL(value) == member
    assert {MODEL.PINHOLE: 1}[pt.sfm.PINHOLE] == 1
    assert len({MODEL.PINHOLE, pt.sfm.PINHOLE, MODEL.FISHEYE}) == 2


def test_enum_str_and_repr():
    assert str(MODEL.PINHOLE) == "CameraIntrinsicsModelType.PINHOLE"
    assert repr(MODEL.PINHOLE) == "<CameraIntrinsicsModelType.PINHOLE: 0>"


def test_enum_unknown_value_rejected():
    with pytest.raises(ValueError):
        MODEL(1000)


def test_enum_argument():
    camera = pt.sfm.Camera(MODEL.FISHEYE)
    assert camera.GetCameraIntrinsicsModelType() == MODEL.FISHEYE
    with pytest.raises(TypeError):
        camera.SetCameraIntrinsicsModelType(int(MODEL.PINHOLE))
    with pytest.raises(TypeError):
        camera.SetCameraIntrinsicsModelType("PINHOLE")


def test_enum_aliases():
    """Both matching strategies map to the same C++ value."""
    strategy = pt.matching.MatchingStrategy
    assert int(strategy.GLOBAL) == int(strategy.INCREMENTAL)
    assert strategy.GLOBAL == strategy.INCREMENTAL
    assert sorted(strategy.__members__) == ["GLOBAL", "INCREMENTAL"]
