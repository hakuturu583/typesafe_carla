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


def _member_str(member: IntEnum | IntFlag) -> str:
    """The member's name, as the Python API prints it ("Red", not "0" or
    "TrafficLightState.Red"); a combination of flags that has no name of its
    own prints its value."""
    name = member.name
    return name if name else str(int(member))


def _member_format(member: IntEnum | IntFlag, spec: str) -> str:
    """f"{member}" is str(member); a format spec formats the value
    (f"{member:d}", f"{member:03}"), as an int's."""
    return str(member) if not spec else format(int(member), spec)


class _Enum(IntEnum):
    names: ClassVar[dict[str, Any]]
    values: ClassVar[dict[int, Any]]

    def __str__(self) -> str:
        return _member_str(self)

    def __format__(self, format_spec: str) -> str:
        return _member_format(self, format_spec)


class _Flag(IntFlag):
    """A bit flag enumeration (VehicleLightState, MapLayer): members combine with |."""

    names: ClassVar[dict[str, Any]]
    values: ClassVar[dict[int, Any]]

    def __str__(self) -> str:
        return _member_str(self)

    def __format__(self, format_spec: str) -> str:
        return _member_format(self, format_spec)


_E = TypeVar("_E", bound=type[_Enum] | type[_Flag])


def _finish(cls: _E) -> _E:
    """Adds `names` and `values` to an enumeration class (a class decorator)."""
    members: list[tuple[str, Any]] = list(cls.__members__.items())
    setattr(cls, "names", dict(members))
    setattr(cls, "values", {int(m): m for _, m in members})
    return cls
