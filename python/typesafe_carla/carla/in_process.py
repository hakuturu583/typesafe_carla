"""The in-process simulator: mini-carla linked into the Pyodide build.

In Pyodide there is no process to launch: the package's side module holds
LibCarla's client and a mini-carla server, and every ``carla.Client(host,
port)`` reaches that server through an in-process transport
(``pyodide/README.md``). :class:`InProcessSimulator` is what a launcher uses
in place of starting the ``mini-carla`` executable. It implements the
``InProcessSimulator`` protocol autoware_carla_scenario discovers through the
entry point group ``autoware_carla_scenario.in_process_simulator`` (this
package registers ``mini_carla``)::

    class InProcessSimulator(Protocol):
        def serve_map(self, name: str, xodr_path: str) -> None: ...
        def close(self) -> None: ...

Natively there is no in-process server: constructing one raises
:class:`~typesafe_carla.carla.errors.CarlaError`.
"""

from __future__ import annotations

import ctypes
import os
from ctypes import POINTER, c_char_p, c_int32, c_size_t, c_uint8, c_uint16
from typing import Any

from ._loader import LIBRARY
from .errors import CarlaError

__all__ = ["DEFAULT_PORT", "InProcessSimulator", "available"]

#: The port a client of the default ``carla.Client("localhost", 2000)`` uses.
DEFAULT_PORT = 2000


def available() -> bool:
    """Whether this build has the in-process server (the Pyodide build)."""
    return hasattr(LIBRARY, "mc_inproc_serve_map")


def _functions() -> tuple[Any, Any, Any]:
    serve = LIBRARY.mc_inproc_serve_map
    serve.restype = c_int32
    serve.argtypes = [c_uint16, c_char_p, c_char_p, POINTER(POINTER(c_uint8)), POINTER(c_size_t)]
    stop = LIBRARY.mc_inproc_stop
    stop.restype = c_int32
    stop.argtypes = [c_uint16]
    free = LIBRARY.mc_inproc_free
    free.restype = None
    free.argtypes = [POINTER(c_uint8), c_size_t]
    return serve, stop, free


class InProcessSimulator:
    """mini-carla in this process, serving one map at a time.

    After :meth:`serve_map`, a ``carla.Client`` of any host and port in this
    process connects to it (a client of a port that :meth:`serve_map` was not
    given reaches it too: there is one server to reach). The world is
    synchronous (``fixed_delta_seconds`` 0.05), as ``mini-carla --sync``'s.
    """

    def __init__(self, port: int = DEFAULT_PORT) -> None:
        if not available():
            raise CarlaError(
                "InProcessSimulator: this build of typesafe_carla has no in-process simulator "
                "(only the Pyodide build has one); launch the mini-carla executable instead"
            )
        if not 0 < port < 65535:
            raise ValueError(f"InProcessSimulator: port {port} is not a TCP port")
        self._port = port
        self._serve, self._stop, self._free = _functions()
        self._closed = False

    @property
    def port(self) -> int:
        """The port the server is registered under."""
        return self._port

    def serve_map(self, name: str, xodr_path: str) -> None:
        """Serve the OpenDRIVE file *xodr_path* as the map *name* and load it.

        *name* may be a path ("Carla/Maps/Town01"); its last component is the
        map's short name, under which ``client.load_world(name)`` loads it and
        ``client.get_available_maps()`` lists it. *xodr_path* is a path on this
        process's file system (Pyodide's virtual one). Calling it again
        replaces the map: the world is reloaded with the new one, and the
        actors of the previous one are gone.

        Raises:
            FileNotFoundError: *xodr_path* is not a file.
            CarlaError: the server could not load it (not OpenDRIVE, ...).
        """
        if self._closed:
            raise CarlaError("InProcessSimulator.serve_map: closed")
        if not os.path.isfile(xodr_path):
            raise FileNotFoundError(
                f"serve_map: xodr_path is not an existing file: {xodr_path} (map {name!r})"
            )
        err = POINTER(c_uint8)()
        err_len = c_size_t(0)
        rc = self._serve(
            self._port, name.encode(), os.fsencode(xodr_path), ctypes.byref(err), ctypes.byref(err_len)
        )
        if rc != 0:
            message = (
                ctypes.string_at(err, err_len.value).decode(errors="replace") if err else "unknown error"
            )
            self._free(err, err_len)
            raise CarlaError(f"InProcessSimulator.serve_map: {message}")

    def close(self) -> None:
        """Stop serving: the server is dropped (a later ``carla.Client`` gets a
        fresh default world, GridTown). Closing again does nothing."""
        if not self._closed:
            self._closed = True
            self._stop(self._port)

    def __enter__(self) -> InProcessSimulator:
        return self

    def __exit__(self, *_exc: object) -> None:
        self.close()
