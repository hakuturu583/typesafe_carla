# Debug drawing in the simulator (world.debug), as carla.DebugHelper.


from __future__ import annotations

from ctypes import (
    Array,
)

from ._carla_ref import carla_api_missing_in
from ._ffi import (
    CBoundingBox,
    CColor,
    CRotation,
    ref,
    tsc_debug_clear_shapes,
    tsc_debug_clear_strings,
    tsc_debug_draw_arrow,
    tsc_debug_draw_box,
    tsc_debug_draw_line,
    tsc_debug_draw_point,
    tsc_debug_draw_string,
)
from ._rt import _cstr
from .blueprint import Color
from .errors import _check
from .geometry import BoundingBox, Rotation, Vector3D, _loc
from .world import World


def _color(c: Color) -> Array[CColor]:
    return ref(c._to_c())


class DebugHelper:
    """Shapes drawn in the simulator. life_time < 0 means "until the end".
    persistent_lines=False draws a shape for the current frame only (as carla.DebugHelper)."""

    _world: World
    __slots__ = ("_world",)

    def __init__(self, world: World) -> None:
        self._world = world

    def draw_point(
        self,
        location: Vector3D,
        size: float = 0.1,
        color: Color = Color(255, 0, 0),
        life_time: float = -1.0,
        persistent_lines: bool = True,
    ) -> None:
        p = _loc(location, "[tsc-compat] a Vector3D passed as a Location to debug.draw_point")
        _check(
            tsc_debug_draw_point(
                self._world._h.ptr, p, size, _color(color), life_time, int(int(persistent_lines))
            )
        )

    def draw_line(
        self,
        begin: Vector3D,
        end: Vector3D,
        thickness: float = 0.1,
        color: Color = Color(255, 0, 0),
        life_time: float = -1.0,
        persistent_lines: bool = True,
    ) -> None:
        b = _loc(begin, "[tsc-compat] a Vector3D passed as a Location to debug.draw_line")
        e = _loc(end, "[tsc-compat] a Vector3D passed as a Location to debug.draw_line")
        _check(
            tsc_debug_draw_line(
                self._world._h.ptr, b, e, thickness, _color(color), life_time, int(int(persistent_lines))
            )
        )

    def draw_arrow(
        self,
        begin: Vector3D,
        end: Vector3D,
        thickness: float = 0.1,
        arrow_size: float = 0.1,
        color: Color = Color(255, 0, 0),
        life_time: float = -1.0,
        persistent_lines: bool = True,
    ) -> None:
        b = _loc(begin, "[tsc-compat] a Vector3D passed as a Location to debug.draw_arrow")
        e = _loc(end, "[tsc-compat] a Vector3D passed as a Location to debug.draw_arrow")
        _check(
            tsc_debug_draw_arrow(
                self._world._h.ptr,
                b,
                e,
                thickness,
                arrow_size,
                _color(color),
                life_time,
                int(int(persistent_lines)),
            )
        )

    def draw_box(
        self,
        box: BoundingBox,
        rotation: Rotation,
        thickness: float = 0.1,
        color: Color = Color(255, 0, 0),
        life_time: float = -1.0,
        persistent_lines: bool = True,
    ) -> None:
        b = (CBoundingBox * (1))()
        b[0] = box._to_c()
        r = (CRotation * (1))()
        r[0] = rotation._to_c()
        _check(
            tsc_debug_draw_box(
                self._world._h.ptr, b, r, thickness, _color(color), life_time, int(int(persistent_lines))
            )
        )

    def draw_string(
        self,
        location: Vector3D,
        text: str,
        draw_shadow: bool = False,
        color: Color = Color(255, 0, 0),
        life_time: float = -1.0,
        persistent_lines: bool = True,
    ) -> None:
        p = _loc(location, "[tsc-compat] a Vector3D passed as a Location to debug.draw_string")
        _check(
            tsc_debug_draw_string(
                self._world._h.ptr,
                p,
                *_cstr(text),
                int(int(draw_shadow)),
                _color(color),
                life_time,
                int(int(persistent_lines)),
            )
        )

    def clear_debug_shape(self) -> None:
        """Removes the persistent shapes (LibCarla ue5-dev and a server with this
        RPC; NotImplementedError with a library built for CARLA 0.10.0)."""
        carla_api_missing_in("DebugHelper.clear_debug_shape", "0.10.0")
        _check(tsc_debug_clear_shapes(self._world._h.ptr))

    def clear_debug_string(self) -> None:
        """Removes the persistent strings (as clear_debug_shape)."""
        carla_api_missing_in("DebugHelper.clear_debug_string", "0.10.0")
        _check(tsc_debug_clear_strings(self._world._h.ptr))


def _World__debug(self: World) -> DebugHelper:
    return DebugHelper(self)
