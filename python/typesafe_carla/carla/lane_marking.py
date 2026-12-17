# Lane markings (road::element::LaneMarking). Shared by Waypoint
# (left_lane_marking / right_lane_marking, issue #22) and LaneInvasionEvent (#24).


from __future__ import annotations

from ._enum import _Enum, _finish
from ._ffi import CLaneMarking


@_finish
class LaneMarkingType(_Enum):
    """carla.LaneMarkingType: LibCarla's LaneMarking::Type values."""

    Other = 0
    Broken = 1
    Solid = 2
    SolidSolid = 3
    SolidBroken = 4
    BrokenSolid = 5
    BrokenBroken = 6
    BottsDots = 7
    Grass = 8
    Curb = 9
    NONE = 10


@_finish
class LaneMarkingColor(_Enum):
    """carla.LaneMarkingColor: LibCarla's LaneMarking::Color values."""

    Standard = 0
    Blue = 1
    Green = 2
    Red = 3
    White = 0  # an alias of Standard, as in LibCarla
    Yellow = 4
    Other = 5


@_finish
class LaneChange(_Enum):
    """carla.LaneChange: the lane changes a marking allows (bit flags)."""

    NONE = 0
    Right = 1
    Left = 2
    Both = 3


class LaneMarking:
    """A lane marking (a plain value): LaneMarkingType, LaneMarkingColor and
    LaneChange values, and the width in meters."""

    type: int
    color: int
    lane_change: int
    width: float
    __slots__ = ("type", "color", "lane_change", "width")

    # Defaults: LaneMarkingType.NONE, LaneMarkingColor.Standard, LaneChange.NONE
    # (a method's defaults cannot name module-level values in Codon 0.19; see
    # _enum.codon).
    def __init__(self, type: int = 10, color: int = 0, lane_change: int = 0, width: float = 0.0) -> None:
        self.type = type
        self.color = color
        self.lane_change = lane_change
        self.width = width

    @staticmethod
    def _from_c(c: CLaneMarking) -> LaneMarking:
        return LaneMarking(int(c.type), int(c.color), int(c.lane_change), c.width)

    def __eq__(self, other: object) -> bool:
        if not isinstance(other, LaneMarking):
            return NotImplemented
        return (
            self.type == other.type
            and self.color == other.color
            and self.lane_change == other.lane_change
            and self.width == other.width
        )

    def __ne__(self, other: object) -> bool:
        return not (self == other)

    __hash__ = object.__hash__  # identity, as the Python API's

    def __repr__(self) -> str:
        return (
            f"LaneMarking(type={self.type}, color={self.color}, "
            f"lane_change={self.lane_change}, width={self.width})"
        )
