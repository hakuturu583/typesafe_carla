"""Small helpers every module of the library uses."""

from __future__ import annotations

import math
import struct
from ctypes import c_float
from typing import TypeVar

__all__ = ["_cobj", "_cstr", "_f32", "_f32_or_none", "_fdiv", "_unwrap"]

#: A native address: a handle, a C string the library owns, NULL as None.
_cobj = int | None

_T = TypeVar("_T")
_F32 = struct.Struct("f")
_pack = _F32.pack
_unpack = _F32.unpack


def _f32(x: float) -> float:
    """x rounded to float32, as a C++ `float` field stores it (issue #81):
    out-of-range values give +-inf, NaN stays NaN."""
    try:
        return _unpack(_pack(x))[0]
    except OverflowError:
        return c_float(x).value
    except struct.error:
        raise TypeError(f"expected a float, got {type(x).__name__}") from None


def _f32_or_none(x: float | None) -> float | None:
    return None if x is None else _f32(x)


def _cstr(s: str) -> tuple[bytes, int]:
    """A str argument of the C ABI (`const char *data, size_t size`): its UTF-8
    bytes and their length."""
    b = s.encode()
    return b, len(b)


def _unwrap(x: _T | None) -> _T:
    """x, which is not None (ValueError otherwise)."""
    if x is None:
        raise ValueError("optional is None")
    return x


def _fdiv(a: float, b: float) -> float:
    """a / b in IEEE arithmetic, as C++ divides floats: a zero divisor gives
    +-inf (NaN for 0 / 0) instead of raising."""
    try:
        return a / b
    except ZeroDivisionError:
        if a != a or a == 0:
            return math.nan
        return math.copysign(math.inf, a) * math.copysign(1.0, b)
