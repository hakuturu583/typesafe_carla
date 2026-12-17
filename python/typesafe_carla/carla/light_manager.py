# The light manager (issue #21): World.get_lightmanager(), LightManager,
# Light, LightGroup and LightState, with the CARLA Python API's names.
#
# A Light is its manager plus an id and a location; every operation goes
# through the manager by id, as LibCarla's client::Light does. Changes reach
# the server at the next tick. The official CARLA 0.10.0 Python API does not
# expose World.get_lightmanager (no night mode in 0.10.0); LibCarla has it.


from __future__ import annotations

from collections.abc import Callable, Sequence
from ctypes import (
    Array,
    c_uint32,
    c_void_p,
)
from typing import Any

from ._enum import _Enum, _finish
from ._ffi import (
    TSC_INVALID_ARGUMENT,
    CLight,
    CLightList,
    CLightState,
    Handle,
    array,
    take_list,
    tsc_light_list_free,
    tsc_light_manager_get_all_lights,
    tsc_light_manager_get_light_states,
    tsc_light_manager_get_turned_off_lights,
    tsc_light_manager_get_turned_on_lights,
    tsc_light_manager_set_active,
    tsc_light_manager_set_color,
    tsc_light_manager_set_day_night_cycle,
    tsc_light_manager_set_intensity,
    tsc_light_manager_set_light_group,
    tsc_light_manager_set_light_state,
    tsc_world_get_light_manager,
)
from ._rt import _f32
from .blueprint import Color
from .errors import CarlaError, _check
from .geometry import Location
from .world import World


@_finish
class LightGroup(_Enum):
    NONE = 0
    Vehicle = 1
    Street = 2
    Building = 3
    Other = 4


class LightState:
    """A light's intensity (lumens), color, group (LightGroup) and on/off state."""

    _intensity: float
    color: Color
    group: int
    active: bool
    __slots__ = ("_intensity", "color", "group", "active")

    def __init__(
        self, intensity: float = 0.0, color: Color = Color(0, 0, 0, 0), group: int = 0, active: bool = False
    ) -> None:  # LightGroup.NONE
        self.intensity = intensity
        self.color = color
        self.group = group
        self.active = active

    @property
    def intensity(self) -> float:
        return self._intensity

    @intensity.setter
    def intensity(self, v: float) -> None:
        self._intensity = _f32(v)

    @staticmethod
    def _from_c(s: CLightState) -> LightState:
        c = s.color
        return LightState(
            s.intensity, Color(int(c.r), int(c.g), int(c.b), int(c.a)), int(s.group), int(s.active) != 0
        )

    def _to_c(self) -> CLightState:
        return CLightState(
            self.intensity, self.color._to_c(), _group(self.group), int(int(self.active)), int(0)
        )

    def __repr__(self) -> str:
        return (
            f"LightState(intensity={self.intensity}, color={self.color}, "
            f"group={self.group}, active={self.active})"
        )


def _group(group: int) -> int:
    if group < LightGroup.NONE or group > LightGroup.Other:
        raise CarlaError(f"light group {group} is not a LightGroup", TSC_INVALID_ARGUMENT)
    return int(group)


class Light:
    """One light of the level (from LightManager.get_all_lights() & co.)."""

    _manager: Handle
    _id: int
    _location: Location
    __slots__ = ("_manager", "_id", "_location")

    def __init__(self, manager: Handle, c: CLight) -> None:
        self._manager = manager
        self._id = int(c.id)
        self._location = Location._from_c(c.location)

    @property
    def id(self) -> int:
        return self._id

    @property
    def location(self) -> Location:
        """A copy, as the Python API's getter returns a value."""
        return Location(self._location)

    @property
    def light_state(self) -> LightState:
        return _states(self._manager, [self])[0]

    @property
    def color(self) -> Color:
        return self.light_state.color

    @property
    def intensity(self) -> float:
        return self.light_state.intensity

    @property
    def light_group(self) -> int:
        return self.light_state.group

    @property
    def is_on(self) -> bool:
        return self.light_state.active

    def set_color(self, color: Color) -> None:
        _set(self._manager, [self], [color._to_c()], tsc_light_manager_set_color)

    def set_intensity(self, intensity: float) -> None:
        _set(self._manager, [self], [intensity], tsc_light_manager_set_intensity)

    def set_light_group(self, light_group: int) -> None:
        _set(self._manager, [self], [_group(light_group)], tsc_light_manager_set_light_group)

    def set_light_state(self, light_state: LightState) -> None:
        _set(self._manager, [self], [light_state._to_c()], tsc_light_manager_set_light_state)

    def turn_on(self) -> None:
        _set(self._manager, [self], [int(1)], tsc_light_manager_set_active)

    def turn_off(self) -> None:
        _set(self._manager, [self], [int(0)], tsc_light_manager_set_active)

    def __repr__(self) -> str:
        return f"Light(id={self._id}, location={self._location})"


def _ids(lights: Sequence[Light]) -> Array[c_uint32]:
    return array(c_uint32, [int(light.id) for light in lights])


def _set(manager: Handle, lights: Sequence[Light], values: Sequence[Any], fn: Any) -> None:
    """fn(manager, ids, count, values): values[i] goes to lights[i]."""
    if len(values) != len(lights):
        raise CarlaError(f"{len(lights)} lights but {len(values)} values", TSC_INVALID_ARGUMENT)
    element = fn.argtypes[3]._type_  # the C type the values array holds
    _check(fn(manager.ptr, _ids(lights), len(lights), array(element, values)))


def _states(manager: Handle, lights: Sequence[Light]) -> list[LightState]:
    out = (CLightState * (len(lights)))()
    _check(tsc_light_manager_get_light_states(manager.ptr, _ids(lights), len(lights), out))
    return [LightState._from_c(out[i]) for i in range(len(lights))]


class LightManager:
    """The episode's lights. Bulk operations take a list of lights; the
    set_*s variants take one value per light (same length, or CarlaError).
    Light ids are the server's: a Light the manager does not know (e.g. one
    from before load_world that no longer exists) raises IndexError, and
    then nothing is changed."""

    _h: Handle
    __slots__ = ("_h",)

    def __init__(self, h: Handle) -> None:
        self._h = h

    def _lights(self, fn: Callable[..., int], light_group: int) -> list[Light]:
        out = (CLightList * (1))()
        _check(fn(self._h.ptr, _group(light_group), out))
        return take_list(out, lambda c: Light(self._h, c), tsc_light_list_free)

    def get_all_lights(self, light_group: int = 0) -> list[Light]:  # LightGroup.NONE
        """Every light, or those of one LightGroup."""
        return self._lights(tsc_light_manager_get_all_lights, light_group)

    def get_turned_on_lights(self, light_group: int = 0) -> list[Light]:  # LightGroup.NONE
        return self._lights(tsc_light_manager_get_turned_on_lights, light_group)

    def get_turned_off_lights(self, light_group: int = 0) -> list[Light]:  # LightGroup.NONE
        return self._lights(tsc_light_manager_get_turned_off_lights, light_group)

    def turn_on(self, lights: list[Light]) -> None:
        _set(self._h, lights, [int(1)] * len(lights), tsc_light_manager_set_active)

    def turn_off(self, lights: list[Light]) -> None:
        _set(self._h, lights, [int(0)] * len(lights), tsc_light_manager_set_active)

    def set_active(self, lights: list[Light], active: list[bool]) -> None:
        _set(self._h, lights, [int(int(a)) for a in active], tsc_light_manager_set_active)

    def is_active(self, lights: list[Light]) -> list[bool]:
        return [s.active for s in _states(self._h, lights)]

    def set_color(self, lights: list[Light], color: Color) -> None:
        _set(self._h, lights, [color._to_c()] * len(lights), tsc_light_manager_set_color)

    def set_colors(self, lights: list[Light], colors: list[Color]) -> None:
        _set(self._h, lights, [c._to_c() for c in colors], tsc_light_manager_set_color)

    def get_color(self, lights: list[Light]) -> list[Color]:
        return [s.color for s in _states(self._h, lights)]

    def set_intensity(self, lights: list[Light], intensity: float) -> None:
        _set(self._h, lights, [intensity] * len(lights), tsc_light_manager_set_intensity)

    def set_intensities(self, lights: list[Light], intensities: list[float]) -> None:
        _set(self._h, lights, intensities, tsc_light_manager_set_intensity)

    def get_intensity(self, lights: list[Light]) -> list[float]:
        return [s.intensity for s in _states(self._h, lights)]

    def set_light_group(self, lights: list[Light], light_group: int) -> None:
        _set(self._h, lights, [_group(light_group)] * len(lights), tsc_light_manager_set_light_group)

    def set_light_groups(self, lights: list[Light], light_groups: list[int]) -> None:
        _set(self._h, lights, [_group(g) for g in light_groups], tsc_light_manager_set_light_group)

    def get_light_group(self, lights: list[Light]) -> list[int]:
        return [s.group for s in _states(self._h, lights)]

    def set_light_state(self, lights: list[Light], light_state: LightState) -> None:
        _set(self._h, lights, [light_state._to_c()] * len(lights), tsc_light_manager_set_light_state)

    def set_light_states(self, lights: list[Light], light_states: list[LightState]) -> None:
        _set(self._h, lights, [s._to_c() for s in light_states], tsc_light_manager_set_light_state)

    def get_light_state(self, lights: list[Light]) -> list[LightState]:
        return _states(self._h, lights)

    def set_day_night_cycle(self, active: bool) -> None:
        """Whether the server switches lights with the time of day."""
        _check(tsc_light_manager_set_day_night_cycle(self._h.ptr, int(int(active))))


def _World__get_lightmanager(self: World) -> LightManager:
    out = (c_void_p * (1))()
    _check(tsc_world_get_light_manager(self._h.ptr, out))
    if not out[0]:
        raise CarlaError("the episode has no light manager")
    return LightManager(Handle(out[0]))
