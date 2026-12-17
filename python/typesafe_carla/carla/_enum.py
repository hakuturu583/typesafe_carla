# The Python API's enumerations: IntEnum classes that also expose `names`
# (str -> member) and `values` (int -> member; for members that share a value,
# the last one declared, as Boost.Python's enum_ builds it). Issue #33.
#
#     class TrafficLightState(_Enum):
#         Red = 0
#         ...
#
# TrafficLightState.Red is a member (an int), as in the Python API.

from __future__ import annotations

from enum import IntEnum, IntFlag
from typing import Any, ClassVar, TypeVar

__all__ = ["_Enum", "_Flag", "_finish"]


class _Enum(IntEnum):
    names: ClassVar[dict[str, Any]]
    values: ClassVar[dict[int, Any]]


class _Flag(IntFlag):
    """A bit flag enumeration (VehicleLightState, MapLayer): members combine with |."""

    names: ClassVar[dict[str, Any]]
    values: ClassVar[dict[int, Any]]


_E = TypeVar("_E", bound=type[_Enum] | type[_Flag])


def _finish(cls: _E) -> _E:
    """Adds `names` and `values` to an enumeration class (a class decorator)."""
    members: list[tuple[str, Any]] = list(cls.__members__.items())
    setattr(cls, "names", dict(members))
    setattr(cls, "values", {int(m): m for _, m in members})
    return cls
