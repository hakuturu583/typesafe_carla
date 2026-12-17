"""Helpers of the runtime test programs (tests/unit, tests/integration)."""

from __future__ import annotations

import struct
from collections.abc import Callable, Sequence
from types import ModuleType
from typing import TypeVar

_T = TypeVar("_T")


def unwrap(x: _T | None) -> _T:
    """x, which must not be None."""
    assert x is not None
    return x


def f32(x: float) -> float:
    """x rounded to the nearest float32."""
    return struct.unpack("f", struct.pack("f", x))[0]


def official_cases(name: str) -> ModuleType:
    """tests/compatibility/<name>.py, the cases recorded with the official CARLA
    module, run with typesafe_carla.carla as its `carla`."""
    import importlib
    import sys
    from pathlib import Path

    import typesafe_carla.carla

    sys.modules.setdefault("carla", typesafe_carla.carla)
    compatibility = str(Path(__file__).resolve().parent.parent / "compatibility")
    if compatibility not in sys.path:
        sys.path.insert(0, compatibility)
    return importlib.import_module(name)


def check_cases(got: str, want: str) -> None:
    """assert got == want (";"-separated cases), printing each differing case."""
    if got != want:
        a = got.split(";")
        b = want.split(";")
        for i in range(min(len(a), len(b))):
            if a[i] != b[i]:
                print("case " + str(i) + ": typesafe_carla " + a[i] + "\n!= official " + b[i])
    assert got == want


def mock_hook(name: str, restype: type | None, argtypes: Sequence[type] = ()) -> Callable[..., int]:
    """A test hook of the mock backend (native/mock/include/carla/mock/Mock.h)."""
    from typesafe_carla.carla._loader import LIBRARY

    fn = getattr(LIBRARY, name)
    fn.restype = restype
    fn.argtypes = list(argtypes)
    return fn
