from collections.abc import Iterable, Mapping
from typing import Annotated, overload

import numpy
import numpy.typing
from numpy.typing import NDArray

from pytheia.pytheia.math import Sophus as Sophus


def FindQuadraticPolynomialRoots(polynomial: numpy.typing.ArrayLike, real: numpy.typing.ArrayLike, imaginary: numpy.typing.ArrayLike) -> None: ...

def AlignRotations(gt_rotations: Iterable[numpy.typing.ArrayLike], rotation: Iterable[numpy.typing.ArrayLike]) -> None:
    """
    Solves a nonlinear least squares problem so that: rotations * R = gt_rotations.
    """

def AlignOrientations(gt_rotations: Mapping[int, numpy.typing.ArrayLike], rotations: Mapping[int, numpy.typing.ArrayLike]) -> dict[int, Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]]:
    """
    This functions takes as input a dictionary of view_ids to global orientations that should be aligned. Then it calls AlignRotations internally.
    """

def MultiplyRotations(rotation1: numpy.typing.ArrayLike, rotation2: numpy.typing.ArrayLike) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
    """return R = R1 * R2"""

def RelativeRotationFromTwoRotations(rotation1: numpy.typing.ArrayLike, rotation2: numpy.typing.ArrayLike) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
    """returns R12 = R2 * R1^T"""

def ApplyRelativeRotation(rotation1: numpy.typing.ArrayLike, relative_rotation: numpy.typing.ArrayLike) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
    """returns R2 = R12 * R1"""

def RelativeTranslationFromTwoPositions(position1: numpy.typing.ArrayLike, position2: numpy.typing.ArrayLike, rotation1: numpy.typing.ArrayLike) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
    """returns t12 = R1*(p2-p1)"""

class SE3d:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, rotation_matrix: numpy.typing.ArrayLike, translation: numpy.typing.ArrayLike) -> None: ...

    @overload
    def __init__(self, quaternion: numpy.typing.ArrayLike, translation: numpy.typing.ArrayLike) -> None:
        """quaternion is [w, x, y, z]."""

    def matrix(self) -> Annotated[NDArray[numpy.float64], dict(shape=(4, 4), order='F')]:
        """Get 4x4 transformation matrix"""

    def matrix3x4(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3, 4), order='F')]:
        """Get 3x4 matrix"""

    def rotation_matrix(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3, 3), order='F')]:
        """Get 3x3 rotation matrix"""

    def translation(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
        """Get translation vector"""

    def inverse(self) -> SE3d:
        """Get inverse transformation"""

    def log(self) -> Annotated[NDArray[numpy.float64], dict(shape=(6), order='C')]:
        """Get Lie algebra (tangent vector)"""

    def adjoint(self) -> Annotated[NDArray[numpy.float64], dict(shape=(6, 6), order='F')]:
        """Get adjoint matrix"""

    def params(self) -> Annotated[NDArray[numpy.float64], dict(shape=(7), order='C')]:
        """Get internal parameters"""

    def set_quaternion(self, quat: numpy.typing.ArrayLike) -> None:
        """Set the rotation from a quaternion [w, x, y, z]"""

    def set_rotation_matrix(self, R: numpy.typing.ArrayLike) -> None:
        """Set rotation matrix"""

    @overload
    def __mul__(self, other: SE3d) -> SE3d: ...

    @overload
    def __mul__(self, point: numpy.typing.ArrayLike) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]: ...

    @overload
    def __mul__(self, hpoint: numpy.typing.ArrayLike) -> Annotated[NDArray[numpy.float64], dict(shape=(4), order='C')]: ...

    def __repr__(self) -> str: ...

    @staticmethod
    def exp(tangent: numpy.typing.ArrayLike) -> SE3d:
        """Exponential map"""

    @staticmethod
    def rot_x(x: float) -> SE3d:
        """Rotation around X axis"""

    @staticmethod
    def rot_y(y: float) -> SE3d:
        """Rotation around Y axis"""

    @staticmethod
    def rot_z(z: float) -> SE3d:
        """Rotation around Z axis"""

    @overload
    @staticmethod
    def trans(xyz: numpy.typing.ArrayLike) -> SE3d: ...

    @overload
    @staticmethod
    def trans(x: float, y: float, z: float) -> SE3d:
        """Translation"""

    @staticmethod
    def trans_x(x: float) -> SE3d:
        """Translation along X axis"""

    @staticmethod
    def trans_y(y: float) -> SE3d:
        """Translation along Y axis"""

    @staticmethod
    def trans_z(z: float) -> SE3d:
        """Translation along Z axis"""

class Sim3d:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, rotation_matrix: numpy.typing.ArrayLike, translation: numpy.typing.ArrayLike, scale: float) -> None: ...

    @overload
    def __init__(self, quaternion: numpy.typing.ArrayLike, translation: numpy.typing.ArrayLike, scale: float) -> None:
        """quaternion is [w, x, y, z]."""

    @overload
    def __init__(self, tangent_vector: numpy.typing.ArrayLike) -> None: ...

    def matrix(self) -> Annotated[NDArray[numpy.float64], dict(shape=(4, 4), order='F')]:
        """Get 4x4 transformation matrix"""

    def matrix3x4(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3, 4), order='F')]:
        """Get 3x4 matrix"""

    def quaternion(self) -> Annotated[NDArray[numpy.float64], dict(shape=(4), order='C')]:
        """Rotation as a unit quaternion [w, x, y, z]; see scale() for the scale"""

    def translation(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]:
        """Get translation vector"""

    def scale(self) -> float:
        """Get scale factor"""

    def inverse(self) -> Sim3d:
        """Get inverse transformation"""

    def log(self) -> Annotated[NDArray[numpy.float64], dict(shape=(7), order='C')]:
        """Get Lie algebra (tangent vector)"""

    def adjoint(self) -> Annotated[NDArray[numpy.float64], dict(shape=(7, 7), order='F')]:
        """Get adjoint matrix"""

    def params(self) -> Annotated[NDArray[numpy.float64], dict(shape=(7), order='C')]:
        """Get internal parameters"""

    def set_quaternion(self, quat: numpy.typing.ArrayLike) -> None:
        """Set the rotation from a quaternion [w, x, y, z]; the scale is kept"""

    def set_rotation_matrix(self, R: numpy.typing.ArrayLike) -> None:
        """Set rotation matrix"""

    def set_scaled_rotation_matrix(self, sR: numpy.typing.ArrayLike) -> None:
        """Set scaled rotation matrix"""

    def set_scale(self, scale: float) -> None:
        """Set scale factor"""

    @overload
    def __mul__(self, other: Sim3d) -> Sim3d: ...

    @overload
    def __mul__(self, point: numpy.typing.ArrayLike) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]: ...

    @overload
    def __mul__(self, hpoint: numpy.typing.ArrayLike) -> Annotated[NDArray[numpy.float64], dict(shape=(4), order='C')]: ...

    def __repr__(self) -> str: ...

    @staticmethod
    def exp(tangent: numpy.typing.ArrayLike) -> Sim3d:
        """Exponential map"""

def Sim3FromRotationTranslationScale(rotation: numpy.typing.ArrayLike, translation: numpy.typing.ArrayLike, scale: float) -> Sim3d:
    """Create Sim3 from rotation matrix, translation vector, and scale factor"""

def SE3FromRotationTranslation(rotation: numpy.typing.ArrayLike, translation: numpy.typing.ArrayLike) -> SE3d:
    """Create SE3 from rotation matrix and translation vector"""
