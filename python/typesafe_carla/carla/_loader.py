"""Loads the native library, libtypesafe_carla_ffi (the C ABI over LibCarla).

Natively it is the shared library of the CARLA ref ``TYPESAFE_CARLA_CARLA_REF``
selects (:func:`typesafe_carla.paths.native_library`; ``TYPESAFE_CARLA_LIB``
names one explicitly). In Pyodide it is the package's own extension module,
``_native``, a side module that links LibCarla, the C ABI and mini-carla's
in-process server.

ctypes releases the GIL around each native call, so a call that blocks in
LibCarla (``World.tick()``, ``Client.load_world()``, ...) lets other Python
threads run, and sensor callbacks can run while the main thread waits
(issue #122). ``TYPESAFE_CARLA_HOLD_GIL=1`` keeps it held instead.
"""

from __future__ import annotations

import ctypes
import os
import sys
from collections.abc import Callable, Sequence
from pathlib import Path
from typing import Any

__all__ = ["LIBRARY", "function", "library_path"]


def library_path() -> str:
    """The path of the native library this process loads."""
    if sys.platform == "emscripten":
        here = Path(__file__).resolve().parent
        found = sorted(here.glob("_native*.so"))
        if not found:
            raise ImportError(f"typesafe_carla: no _native extension module in {here}")
        return str(found[0])
    from typesafe_carla import paths

    # The sensor plugin (ABI 5.3) is read by the library when it is first used.
    paths.set_sensor_plugin_environment()
    return str(paths.native_library())


def _load() -> ctypes.CDLL:
    path = library_path()
    if os.environ.get("TYPESAFE_CARLA_HOLD_GIL", "0") not in ("", "0"):
        return ctypes.PyDLL(path)
    return ctypes.CDLL(path)


LIBRARY = _load()


def _missing(name: str) -> Callable[..., Any]:
    def call(*_args: object) -> Any:
        raise RuntimeError(f"{name} is not available in this build of the native library")

    return call


def function(name: str, restype: Any, argtypes: Sequence[Any]) -> Any:
    """The native function `name`, typed with ctypes."""
    try:
        fn = getattr(LIBRARY, name)
    except AttributeError:
        return _missing(name)
    fn.restype = restype
    fn.argtypes = list(argtypes)
    return fn
