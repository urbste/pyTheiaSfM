from collections.abc import Iterable
import enum
from typing import overload

import numpy.typing

import pytheia.pytheia.sfm


def GraphMatch(image_names: Iterable[str], global_descriptors: Iterable[numpy.typing.ArrayLike], num_nearest_neighbors_for_global_descriptor_matching: int) -> list[tuple[str, str]]: ...

class ImagePairMatch:
    def __init__(self) -> None: ...

    @property
    def image1(self) -> str: ...

    @image1.setter
    def image1(self, arg: str, /) -> None: ...

    @property
    def image2(self) -> str: ...

    @image2.setter
    def image2(self, arg: str, /) -> None: ...

    @property
    def twoview_info(self) -> pytheia.pytheia.sfm.TwoViewInfo: ...

    @twoview_info.setter
    def twoview_info(self, arg: pytheia.pytheia.sfm.TwoViewInfo, /) -> None: ...

    @property
    def correspondences(self) -> list[FeatureCorrespondence]: ...

    @correspondences.setter
    def correspondences(self, arg: Iterable[FeatureCorrespondence], /) -> None: ...

class FeatureMatcherOptions:
    def __init__(self) -> None: ...

    @property
    def num_threads(self) -> int: ...

    @num_threads.setter
    def num_threads(self, arg: int, /) -> None: ...

    @property
    def keep_only_symmetric_matches(self) -> bool: ...

    @keep_only_symmetric_matches.setter
    def keep_only_symmetric_matches(self, arg: bool, /) -> None: ...

    @property
    def use_lowes_ratio(self) -> bool: ...

    @use_lowes_ratio.setter
    def use_lowes_ratio(self, arg: bool, /) -> None: ...

    @property
    def lowes_ratio(self) -> float: ...

    @lowes_ratio.setter
    def lowes_ratio(self, arg: float, /) -> None: ...

    @property
    def perform_geometric_verification(self) -> bool: ...

    @perform_geometric_verification.setter
    def perform_geometric_verification(self, arg: bool, /) -> None: ...

    @property
    def min_num_feature_matches(self) -> int: ...

    @min_num_feature_matches.setter
    def min_num_feature_matches(self, arg: int, /) -> None: ...

    @property
    def geometric_verification_options(self) -> pytheia.pytheia.sfm.TwoViewMatchGeometricVerificationOptions: ...

    @geometric_verification_options.setter
    def geometric_verification_options(self, arg: pytheia.pytheia.sfm.TwoViewMatchGeometricVerificationOptions, /) -> None: ...

class IndexedFeatureMatch:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, feature1_ind: int, feature2_ind: int, distance: float) -> None: ...

    @property
    def feature1_ind(self) -> int: ...

    @feature1_ind.setter
    def feature1_ind(self, arg: int, /) -> None: ...

    @property
    def feature2_ind(self) -> int: ...

    @feature2_ind.setter
    def feature2_ind(self, arg: int, /) -> None: ...

    @property
    def distance(self) -> float: ...

    @distance.setter
    def distance(self, arg: float, /) -> None: ...

class FeatureCorrespondence:
    @overload
    def __init__(self) -> None: ...

    @overload
    def __init__(self, feature1: pytheia.pytheia.sfm.Feature, feature2: pytheia.pytheia.sfm.Feature) -> None: ...

    @property
    def feature1(self) -> pytheia.pytheia.sfm.Feature: ...

    @feature1.setter
    def feature1(self, arg: pytheia.pytheia.sfm.Feature, /) -> None: ...

    @property
    def feature2(self) -> pytheia.pytheia.sfm.Feature: ...

    @feature2.setter
    def feature2(self, arg: pytheia.pytheia.sfm.Feature, /) -> None: ...

class MatchingStrategy(enum.IntEnum):
    GLOBAL = 0

    INCREMENTAL = 0

GLOBAL: MatchingStrategy = MatchingStrategy.GLOBAL

INCREMENTAL: MatchingStrategy = MatchingStrategy.GLOBAL
