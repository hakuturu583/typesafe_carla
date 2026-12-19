"""mini-carla's extension (simulator/pyext): the simulator in this process,
and a map's static background (simulator/src/occlusion.rs)."""

from os import PathLike
from pathlib import Path
from typing import Optional, Sequence, Union

__version__: str
VOXEL_M: float
OBSTACLE_MIN_HEIGHT_M: float
OBSTACLE_MAX_HEIGHT_M: float
OCCLUDER_MIN_SIZE_M: float
GROUND_CELL_M: float
END_CLEARANCE_M: float
ASSET_FILE: str

_Point = tuple[float, float, float]

def serve(argv: Sequence[str]) -> int: ...
def pack_pointcloud(pack_dir: Union[str, PathLike[str]], map: str) -> Optional[Path]: ...
def autoware_pointcloud(path: Union[str, PathLike[str]]) -> Optional[Path]: ...

class Occlusion:
    @staticmethod
    def from_files(paths: Sequence[Union[str, PathLike[str]]]) -> Occlusion: ...
    @staticmethod
    def from_points(points: Sequence[_Point]) -> Occlusion: ...
    def ground_at(self, x: float, y: float) -> Optional[float]: ...
    def visible(self, eye: _Point, targets: Sequence[_Point]) -> list[bool]: ...
    def first_blocked(self, start: _Point, end: _Point) -> Optional[float]: ...
    def __len__(self) -> int: ...
