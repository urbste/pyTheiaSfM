from collections.abc import Iterable
from typing import Annotated

import numpy
import numpy.typing
from numpy.typing import NDArray

import pytheia.pytheia.sfm


class BundlerObservation:
    def __init__(self) -> None: ...

    @property
    def camera_index(self) -> int: ...

    @camera_index.setter
    def camera_index(self, arg: int, /) -> None: ...

    @property
    def feature_index(self) -> int: ...

    @feature_index.setter
    def feature_index(self, arg: int, /) -> None: ...

    @property
    def x(self) -> int: ...

    @x.setter
    def x(self, arg: int, /) -> None: ...

    @property
    def y(self) -> int: ...

    @y.setter
    def y(self, arg: int, /) -> None: ...

class BundlerPoint:
    def __init__(self) -> None: ...

    @property
    def position(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]: ...

    @position.setter
    def position(self, arg: numpy.typing.ArrayLike, /) -> None: ...

    @property
    def color(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]: ...

    @color.setter
    def color(self, arg: numpy.typing.ArrayLike, /) -> None: ...

    @property
    def view_list(self) -> list[BundlerObservation]: ...

    @view_list.setter
    def view_list(self, arg: Iterable[BundlerObservation], /) -> None: ...

class BundlerFileReader:
    def __init__(self, lists_filepath: str, bundler_filepath: str) -> None: ...

    def cameras(self) -> list[BundlerCamera]: ...

    def points(self) -> list[BundlerPoint]: ...

    def img_entries(self) -> list[ListImgEntry]: ...

    def ParseBundleFile(self) -> bool: ...

    def ParseListsFile(self) -> bool: ...

class BundlerCamera:
    def __init__(self) -> None: ...

    @property
    def translation(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3), order='C')]: ...

    @translation.setter
    def translation(self, arg: numpy.typing.ArrayLike, /) -> None: ...

    @property
    def rotation(self) -> Annotated[NDArray[numpy.float64], dict(shape=(3, 3), order='F')]: ...

    @rotation.setter
    def rotation(self, arg: numpy.typing.ArrayLike, /) -> None: ...

    @property
    def focal_length(self) -> float: ...

    @focal_length.setter
    def focal_length(self, arg: float, /) -> None: ...

    @property
    def radial_coeff_1(self) -> float: ...

    @radial_coeff_1.setter
    def radial_coeff_1(self, arg: float, /) -> None: ...

    @property
    def radial_coeff_2(self) -> float: ...

    @radial_coeff_2.setter
    def radial_coeff_2(self, arg: float, /) -> None: ...

class ListImgEntry:
    def __init__(self) -> None: ...

    @property
    def filename(self) -> str: ...

    @filename.setter
    def filename(self, arg: str, /) -> None: ...

    @property
    def second_entry(self) -> float: ...

    @second_entry.setter
    def second_entry(self, arg: float, /) -> None: ...

    @property
    def focal_length(self) -> float: ...

    @focal_length.setter
    def focal_length(self, arg: float, /) -> None: ...

def ImportNVMFile(nvm_filepath: str) -> tuple[bool, pytheia.pytheia.sfm.Reconstruction]: ...

def PopulateImageSizesAndPrincipalPoints(image_directory: str) -> tuple[bool, pytheia.pytheia.sfm.Reconstruction]: ...

def Read1DSFM(dataset_directory: str) -> tuple[bool, pytheia.pytheia.sfm.Reconstruction, pytheia.pytheia.sfm.ViewGraph]: ...

def ReadBALFile(bal_file: str) -> tuple[bool, pytheia.pytheia.sfm.Reconstruction]: ...

def ReadBundlerFiles(lists_file: str, bundle_file: str) -> tuple[bool, pytheia.pytheia.sfm.Reconstruction]: ...

def ReadStrechaDataset(dataset_directory: str) -> tuple[bool, pytheia.pytheia.sfm.Reconstruction]: ...

def ReadReconstruction(input_file: str) -> tuple[bool, pytheia.pytheia.sfm.Reconstruction]: ...

class ImportMessages:
    def __init__(self) -> None: ...

    @property
    def error(self) -> str: ...

    @error.setter
    def error(self, arg: str, /) -> None: ...

    @property
    def file_not_found(self) -> bool: ...

    @file_not_found.setter
    def file_not_found(self, arg: bool, /) -> None: ...

    @property
    def warnings(self) -> list[str]: ...

    @warnings.setter
    def warnings(self, arg: Iterable[str], /) -> None: ...

def ReadColmapFiles(path: str, pixel_offset: float = 0.0) -> tuple[bool, pytheia.pytheia.sfm.Reconstruction, ImportMessages]:
    """
    Read a COLMAP sparse model (cameras, images, points3D as .txt or .bin) from path or a folder below it. Returns (success, reconstruction, messages). pixel_offset is subtracted from the observations and the principal point (0.5 gives the OpenCV convention). See theia/io/read_colmap_files.h.
    """

def ReadOpenMVGSfMData(json_path: str) -> tuple[bool, pytheia.pytheia.sfm.Reconstruction, ImportMessages]:
    """
    Read an OpenMVG sfm_data.json. Returns (success, reconstruction, messages). See theia/io/read_openmvg_sfm_data.h.
    """

def WriteReconstruction(reconstruction: pytheia.pytheia.sfm.Reconstruction, output_file: str, write_full_reconstruction: bool = False) -> bool:
    """
    Write reconstruction to binary file. By default writes only estimated views and multi-view tracks (smaller file). Pass write_full_reconstruction=True to save the complete model.
    """

def WriteReconstructionJson(reconstruction: pytheia.pytheia.sfm.Reconstruction, output_json_file: str) -> bool: ...

def WriteBundlerFiles(reconstruction: pytheia.pytheia.sfm.Reconstruction, lists_file: str, bundle_file: str) -> bool: ...

def WriteColmapFiles(reconstruction: pytheia.pytheia.sfm.Reconstruction, output_directory: str, binary: bool = False) -> bool:
    """
    Write COLMAP files for the estimated views and tracks. With binary=False writes cameras.txt, images.txt, points3D.txt. With binary=True writes cameras.bin, images.bin, points3D.bin (COLMAP little-endian binary format).
    """

def WriteNVMFile(nvm_filepath: str, reconstruction: pytheia.pytheia.sfm.Reconstruction) -> bool: ...

def WritePlyFile(ply_file: str, reconstruction: pytheia.pytheia.sfm.Reconstruction, camera_color: numpy.typing.ArrayLike, min_num_observations_per_point: int) -> bool: ...

def WriteRigPlyFile(ply_file: str, reconstruction: pytheia.pytheia.sfm.Reconstruction, sensor_color: numpy.typing.ArrayLike, min_num_observations_per_point: int = 2, capture_color: numpy.typing.ArrayLike = ..., trajectory_color: numpy.typing.ArrayLike = ..., baseline_color: numpy.typing.ArrayLike = ..., edge_samples: int = 24) -> bool:
    """
    Write a PLY with tracks, capture centers, sensor centers, and sampled polylines for the rig trajectory and intra-capture baselines.
    """

def WriteNerfStudio(path_to_images: str, reconstruction: pytheia.pytheia.sfm.Reconstruction, aabb_scale: int, out_json_nerfstudio_file: str) -> bool: ...

def WriteTransformsJson(path_to_images: str, reconstruction: pytheia.pytheia.sfm.Reconstruction, out_json_file: str) -> bool:
    """
    Write transforms.json (instant-ngp / gsplat / Nerfstudio style) with camera-to-world matrices in OpenGL camera axes (y and z flipped relative to OpenCV). See theia/io/write_transforms_json.h.
    """

def WriteSdfStudio(path_to_images: str, reconstruction: pytheia.pytheia.sfm.Reconstruction, nearfar: tuple[float, float], radius: float) -> bool: ...
