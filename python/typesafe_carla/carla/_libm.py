"""The C library's float32 math functions (cosf, sinf, acosf, asinf, atan2f).

LibCarla computes in float: `std::cos(float)` is libm's cosf, which is not
always `cos` rounded to float32. Calling the same functions keeps results bit
for bit those of the Python API built from the same sources. Where libm
cannot be loaded, the double function rounded to float32 is used (it differs
from cosf in the last bit for a few arguments).
"""

from __future__ import annotations

import ctypes
import ctypes.util
import math
import sys
from collections.abc import Callable

from ._rt import _f32

__all__ = ["acosf", "asinf", "atan2f", "cosf", "sinf"]


def _libm() -> ctypes.CDLL | None:
    candidates: list[str | None] = [None] if sys.platform == "emscripten" else []
    found = ctypes.util.find_library("m")
    candidates += [found, "libm.so.6"] if found else ["libm.so.6"]
    for name in candidates:
        try:
            lib = ctypes.CDLL(name)
            lib.cosf  # noqa: B018 - probe
            return lib
        except (OSError, AttributeError):
            continue
    return None


_LIBM = _libm()


def _unary(name: str, fallback: Callable[[float], float]) -> Callable[[float], float]:
    if _LIBM is not None:
        try:
            f = getattr(_LIBM, name)
            f.restype = ctypes.c_float
            f.argtypes = [ctypes.c_float]
            return f  # type: ignore[no-any-return]
        except AttributeError:
            pass

    def emulated(x: float) -> float:
        try:
            return _f32(fallback(_f32(x)))
        except ValueError:  # outside the domain: C gives NaN
            return math.nan

    return emulated


cosf = _unary("cosf", math.cos)
sinf = _unary("sinf", math.sin)
acosf = _unary("acosf", math.acos)
asinf = _unary("asinf", math.asin)

if _LIBM is not None and hasattr(_LIBM, "atan2f"):
    _atan2f = _LIBM.atan2f
    _atan2f.restype = ctypes.c_float
    _atan2f.argtypes = [ctypes.c_float, ctypes.c_float]
    atan2f: Callable[[float, float], float] = _atan2f
else:

    def atan2f(y: float, x: float) -> float:
        return _f32(math.atan2(_f32(y), _f32(x)))
