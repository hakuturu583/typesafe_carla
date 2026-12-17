# Equality with the official semantics (issue #70): LibCarla's operator==,
# field by field. LibCarla stores most fields as float32 and compares them
# exactly, so two values equal in float32 are equal (Location(0.1) ==
# Location(0.1 + 1e-12), as in the Python API). Double fields (geo
# parameters, GeoLocation, WorldSettings' time steps) compare exactly.

from __future__ import annotations

from typing import Any, Protocol, TypeVar

from ._rt import _f32

__all__ = ["_copies", "_f32", "_f32_eq", "_fields", "_fields_eq", "_fields_eq_exact", "_value_eq"]


class _Copyable(Protocol):
    def _copy(self: _C) -> _C: ...


_C = TypeVar("_C", bound=_Copyable)


def _f32_eq(a: float, b: float) -> bool:
    """a == b as LibCarla compares a float field: exactly, in float32."""
    return _f32(a) == _f32(b)


def _copies(xs: list[_C]) -> list[_C]:
    """A new list of copies of value elements (each one's _copy()): the
    official module converts a list field to a std::vector and back by value
    (issue #84)."""
    return [x._copy() for x in xs]


def _fields(obj: object) -> list[str]:
    """obj's fields in declaration order: the `__slots__` of its classes, base
    classes first."""
    cls = type(obj)
    cached = _FIELDS.get(cls)
    if cached is None:
        cached = []
        for c in reversed(cls.__mro__):
            for name in c.__dict__.get("__slots__", ()):
                if name not in cached and not name.startswith("__"):
                    cached.append(name)
        _FIELDS[cls] = cached
    return cached


_FIELDS: dict[type, list[str]] = {}


def _value_eq(a: Any, b: Any) -> bool:
    """One field: a float in float32, a list element by element, anything
    else with its own ==."""
    if isinstance(a, float):
        return _f32_eq(a, b)
    if isinstance(a, list):
        if len(a) != len(b):
            return False
        return all(_value_eq(x, y) for x, y in zip(a, b))
    return bool(a == b)


def _fields_eq_exact(a: object, b: object) -> bool:
    """Every field, in declaration order, with its own == (a float exactly):
    the operator== of LibCarla's structs whose fields are doubles. Another
    type is unequal, as the Python API answers."""
    if type(a) is not type(b):
        return False
    return all(getattr(a, k) == getattr(b, k) for k in _fields(a))


def _fields_eq(a: object, b: object) -> bool:
    """Every field, in declaration order, with _value_eq: the operator== of
    LibCarla's structs whose fields are all float32, ints, bools, strings,
    lists or other value types. Another type is unequal, as the Python API
    answers."""
    if type(a) is not type(b):
        return False
    return all(_value_eq(getattr(a, k), getattr(b, k)) for k in _fields(a))
