# Pattern file for nanobind's stubgen (see src/pytheia/CMakeLists.txt). It only
# covers what stubgen cannot get right from the signatures.

# The dict returned by the bulk two-view function (see sfm/two_view.cc).
pytheia.pytheia.sfm.__prefix__:
    \from typing import TypedDict
    class BulkTwoViewInfo(TypedDict):
        """What BulkEstimateTwoViewInfo returns. Exists in the stubs only."""

        success: numpy.typing.NDArray[numpy.bool_]
        orientations: numpy.typing.NDArray[numpy.float64]
        positions: numpy.typing.NDArray[numpy.float64]
        inlier_offsets: numpy.typing.NDArray[numpy.uint64]
        inlier_indices: numpy.typing.NDArray[numpy.int64]
        scales: numpy.typing.NDArray[numpy.float64]

# The 3 and 4 vector overloads cannot be told apart by type.
pytheia.pytheia.sfm.Camera.ProjectPoint$:
    def ProjectPoint(self, point: numpy.typing.ArrayLike) -> tuple[float, Annotated[NDArray[numpy.float64], dict(shape=(2), order='C')]]:
        """point is a 3 vector or a homogeneous 4 vector."""

# The array overloads of the constructors.
pytheia.pytheia.math.SE3d.__init__$:
    \from typing import overload
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, rotation_matrix: numpy.typing.ArrayLike, translation: numpy.typing.ArrayLike) -> None: ...

    @overload
    def __init__(self, quaternion: numpy.typing.ArrayLike, translation: numpy.typing.ArrayLike) -> None:
        """quaternion is [w, x, y, z]."""

pytheia.pytheia.math.Sim3d.__init__$:
    \from typing import overload
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, rotation_matrix: numpy.typing.ArrayLike, translation: numpy.typing.ArrayLike, scale: float) -> None: ...

    @overload
    def __init__(self, quaternion: numpy.typing.ArrayLike, translation: numpy.typing.ArrayLike, scale: float) -> None:
        """quaternion is [w, x, y, z]."""

    @overload
    def __init__(self, tangent_vector: numpy.typing.ArrayLike) -> None: ...
