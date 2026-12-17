# The Traffic Manager (client.get_trafficmanager()), as carla.TrafficManager.
#
# It runs inside LibCarla in this process. In synchronous mode, set
# tm.set_synchronous_mode(True) together with the world's synchronous mode.


from __future__ import annotations

from collections.abc import Sequence
from ctypes import (
    POINTER,
    byref,
    c_int32,
    c_size_t,
    c_uint8,
    c_uint16,
    c_void_p,
)

from ._carla_ref import carla_api_missing_in
from ._ffi import (
    TSC_INVALID_ARGUMENT,
    CVector3D,
    Handle,
    tsc_client_get_traffic_manager,
    tsc_road_options_free,
    tsc_traffic_manager_force_lane_change,
    tsc_traffic_manager_get_all_actions,
    tsc_traffic_manager_get_next_action,
    tsc_traffic_manager_get_port,
    tsc_traffic_manager_set_auto_lane_change,
    tsc_traffic_manager_set_boundaries_respawn_dormant_vehicles,
    tsc_traffic_manager_set_collision_detection,
    tsc_traffic_manager_set_global_distance_to_leading_vehicle,
    tsc_traffic_manager_set_global_lane_offset,
    tsc_traffic_manager_set_global_large_vehicle_wide_turn,
    tsc_traffic_manager_set_global_percentage_speed_difference,
    tsc_traffic_manager_set_hybrid_physics_mode,
    tsc_traffic_manager_set_hybrid_physics_radius,
    tsc_traffic_manager_set_large_vehicle_wide_turn,
    tsc_traffic_manager_set_osm_mode,
    tsc_traffic_manager_set_path,
    tsc_traffic_manager_set_random_device_seed,
    tsc_traffic_manager_set_respawn_dormant_vehicles,
    tsc_traffic_manager_set_route,
    tsc_traffic_manager_set_synchronous_mode,
    tsc_traffic_manager_set_update_vehicle_lights,
    tsc_traffic_manager_set_vehicle_value,
    tsc_traffic_manager_shut_down,
)
from ._rt import _cobj
from .actor import TM_DEFAULT_PORT, Actor, Vehicle
from .client import Client
from .errors import CarlaError, _check, _check_port
from .geometry import Vector3D, _location_ref
from .map import Waypoint, _take_list

_PERCENTAGE_SPEED_DIFFERENCE = 1
_DISTANCE_TO_LEADING_VEHICLE = 2
_RANDOM_LEFT_LANECHANGE = 3
_RANDOM_RIGHT_LANECHANGE = 4
_IGNORE_LIGHTS = 5
_IGNORE_SIGNS = 6
_IGNORE_VEHICLES = 7
_IGNORE_WALKERS = 8
_KEEP_RIGHT = 9
_DESIRED_SPEED = 10
_LANE_OFFSET = 11

# Road options, as the Python API names them (TrafficManager.set_route,
# get_next_action, get_all_actions); the index is LibCarla's RoadOption code.
_ROAD_OPTIONS = [
    "Void",
    "Left",
    "Right",
    "Straight",
    "LaneFollow",
    "ChangeLaneLeft",
    "ChangeLaneRight",
    "RoadEnd",
]


def _road_option_name(code: int) -> str:
    return _ROAD_OPTIONS[code] if 0 <= code < len(_ROAD_OPTIONS) else "[Unknown RoadOption]"


def _road_option_code(name: str) -> int:
    for i in range(len(_ROAD_OPTIONS)):
        if _ROAD_OPTIONS[i] == name:
            return int(i)
    raise CarlaError(f"unknown road option '{name}' (expected one of {_ROAD_OPTIONS})", TSC_INVALID_ARGUMENT)


def _any_actor(actor: Actor) -> _cobj:
    """The handle of an Actor or any subclass."""
    if isinstance(actor, Actor):
        return actor._h.ptr
    raise TypeError("expected an Actor (a Vehicle, Walker, ...)")


class TrafficManager:
    _h: Handle
    __slots__ = ("_h",)

    def __init__(self, h: Handle) -> None:
        self._h = h

    def get_port(self) -> int:
        out = (c_uint16 * (1))()
        _check(tsc_traffic_manager_get_port(self._h.ptr, out))
        return int(out[0])

    def set_synchronous_mode(self, mode_switch: bool = True) -> None:
        _check(tsc_traffic_manager_set_synchronous_mode(self._h.ptr, int(int(mode_switch))))

    def set_random_device_seed(self, value: int) -> None:
        if value < 0:
            raise CarlaError("seed must be non-negative", TSC_INVALID_ARGUMENT)
        _check(tsc_traffic_manager_set_random_device_seed(self._h.ptr, int(value)))

    def set_hybrid_physics_mode(self, enabled: bool = True) -> None:
        _check(tsc_traffic_manager_set_hybrid_physics_mode(self._h.ptr, int(int(enabled))))

    def global_percentage_speed_difference(self, percentage: float) -> None:
        """Percent below the speed limit (negative: above)."""
        _check(tsc_traffic_manager_set_global_percentage_speed_difference(self._h.ptr, percentage))

    def set_global_distance_to_leading_vehicle(self, distance: float) -> None:
        _check(tsc_traffic_manager_set_global_distance_to_leading_vehicle(self._h.ptr, distance))

    def _set(self, actor: Vehicle, setting: int, value: float) -> None:
        _check(tsc_traffic_manager_set_vehicle_value(self._h.ptr, actor._h.ptr, int(setting), value))

    def vehicle_percentage_speed_difference(self, actor: Vehicle, percentage: float) -> None:
        self._set(actor, _PERCENTAGE_SPEED_DIFFERENCE, percentage)

    def distance_to_leading_vehicle(self, actor: Vehicle, distance: float) -> None:
        self._set(actor, _DISTANCE_TO_LEADING_VEHICLE, distance)

    def random_left_lanechange_percentage(self, actor: Vehicle, percentage: float) -> None:
        self._set(actor, _RANDOM_LEFT_LANECHANGE, percentage)

    def random_right_lanechange_percentage(self, actor: Vehicle, percentage: float) -> None:
        self._set(actor, _RANDOM_RIGHT_LANECHANGE, percentage)

    def ignore_lights_percentage(self, actor: Vehicle, perc: float) -> None:
        self._set(actor, _IGNORE_LIGHTS, perc)

    def ignore_signs_percentage(self, actor: Vehicle, perc: float) -> None:
        self._set(actor, _IGNORE_SIGNS, perc)

    def ignore_vehicles_percentage(self, actor: Vehicle, perc: float) -> None:
        self._set(actor, _IGNORE_VEHICLES, perc)

    def ignore_walkers_percentage(self, actor: Vehicle, perc: float) -> None:
        self._set(actor, _IGNORE_WALKERS, perc)

    def keep_right_rule_percentage(self, actor: Vehicle, perc: float) -> None:
        """CARLA 0.10.0's name for keep_slow_lane_rule_percentage."""
        self._set(actor, _KEEP_RIGHT, perc)

    def keep_slow_lane_rule_percentage(self, actor: Vehicle, perc: float) -> None:
        """Percent of the time the vehicle keeps to the slow lane (ue5-dev's name)."""
        self._set(actor, _KEEP_RIGHT, perc)

    def set_desired_speed(self, actor: Vehicle, speed: float) -> None:
        """km/h"""
        self._set(actor, _DESIRED_SPEED, speed)

    def vehicle_lane_offset(self, actor: Vehicle, offset: float) -> None:
        self._set(actor, _LANE_OFFSET, offset)

    def auto_lane_change(self, actor: Vehicle, enable: bool) -> None:
        _check(tsc_traffic_manager_set_auto_lane_change(self._h.ptr, actor._h.ptr, int(int(enable))))

    def force_lane_change(self, actor: Vehicle, direction: bool) -> None:
        """direction: True for left, False for right."""
        _check(tsc_traffic_manager_force_lane_change(self._h.ptr, actor._h.ptr, int(int(direction))))

    def update_vehicle_lights(self, actor: Vehicle, do_update: bool) -> None:
        _check(tsc_traffic_manager_set_update_vehicle_lights(self._h.ptr, actor._h.ptr, int(int(do_update))))

    def global_lane_offset(self, offset: float) -> None:
        """Offset from the lane center for every vehicle, in meters (positive: right)."""
        _check(tsc_traffic_manager_set_global_lane_offset(self._h.ptr, offset))

    def collision_detection(
        self, reference_actor: Vehicle, other_actor: Actor, detect_collision: bool
    ) -> None:
        """Whether `reference_actor` avoids `other_actor` (any actor)."""
        _check(
            tsc_traffic_manager_set_collision_detection(
                self._h.ptr, reference_actor._h.ptr, _any_actor(other_actor), int(int(detect_collision))
            )
        )

    def set_osm_mode(self, mode_switch: bool) -> None:
        _check(tsc_traffic_manager_set_osm_mode(self._h.ptr, int(int(mode_switch))))

    def set_respawn_dormant_vehicles(self, mode_switch: bool) -> None:
        """Not in LibCarla ue58-dev or 1.0 (carla-simulator/carla#10254): NotImplementedError
        with a library built for them."""
        carla_api_missing_in("TrafficManager.set_respawn_dormant_vehicles", "ue58-dev", "1.0")
        _check(tsc_traffic_manager_set_respawn_dormant_vehicles(self._h.ptr, int(int(mode_switch))))

    def set_boundaries_respawn_dormant_vehicles(self, lower_bound: float, upper_bound: float) -> None:
        """Distances (m) from the hero within which dormant vehicles respawn.
        Not in LibCarla ue58-dev or 1.0: NotImplementedError with a library built for them."""
        carla_api_missing_in("TrafficManager.set_boundaries_respawn_dormant_vehicles", "ue58-dev", "1.0")
        _check(
            tsc_traffic_manager_set_boundaries_respawn_dormant_vehicles(self._h.ptr, lower_bound, upper_bound)
        )

    def set_hybrid_physics_radius(self, r: float) -> None:
        _check(tsc_traffic_manager_set_hybrid_physics_radius(self._h.ptr, r))

    def global_large_vehicle_wide_turn(self, enable: bool) -> None:
        """Not in LibCarla 0.10.0: NotImplementedError with a library built for it."""
        carla_api_missing_in("TrafficManager.global_large_vehicle_wide_turn", "0.10.0")
        _check(tsc_traffic_manager_set_global_large_vehicle_wide_turn(self._h.ptr, int(int(enable))))

    def vehicle_large_vehicle_wide_turn(self, actor: Vehicle, enable: bool) -> None:
        """Not in LibCarla 0.10.0: NotImplementedError with a library built for it."""
        carla_api_missing_in("TrafficManager.vehicle_large_vehicle_wide_turn", "0.10.0")
        _check(tsc_traffic_manager_set_large_vehicle_wide_turn(self._h.ptr, actor._h.ptr, int(int(enable))))

    def set_path(self, actor: Vehicle, path: Sequence[Vector3D], empty_buffer: bool = True) -> None:
        """The vehicle follows these locations. path: a list of Location (a
        Vector3D element is accepted with a compatibility warning)."""
        n = len(path)
        buf = (CVector3D * (n if n > 0 else 1))()
        for i, p in enumerate(path):
            buf[i] = _location_ref(
                p, "[tsc-compat] a Vector3D passed as a Location to TrafficManager.set_path"
            )._to_c()
        _check(tsc_traffic_manager_set_path(self._h.ptr, actor._h.ptr, buf, n, int(int(empty_buffer))))

    def set_route(self, actor: Vehicle, path: list[str], empty_buffer: bool = True) -> None:
        """The vehicle follows these road options ("Left", "Right", "Straight", ...).
        An unknown name raises CarlaError (the Python API sends an invalid code)."""
        n = len(path)
        buf = (c_uint8 * (n if n > 0 else 1))()
        for i in range(n):
            buf[i] = _road_option_code(path[i])
        _check(tsc_traffic_manager_set_route(self._h.ptr, actor._h.ptr, buf, n, int(int(empty_buffer))))

    def get_next_action(self, actor: Vehicle) -> tuple[str, Waypoint]:
        """(road option, waypoint) of the vehicle's next action. IndexError when
        there is no plan: this Traffic Manager does not drive the vehicle (yet:
        it plans at its next step) or is shut down. Only for a Traffic Manager
        in this process (LibCarla's remote server does not answer this RPC)."""
        option = (c_int32 * (1))()
        out = (c_void_p * (1))()
        _check(tsc_traffic_manager_get_next_action(self._h.ptr, actor._h.ptr, option, out))
        return (_road_option_name(int(option[0])), Waypoint(Handle(out[0])))

    def get_all_actions(self, actor: Vehicle) -> list[tuple[str, Waypoint]]:
        """Every planned (road option, waypoint), in order. IndexError when there
        is no plan, as get_next_action."""
        options = POINTER(c_uint8)()
        count = c_size_t()
        out = (c_void_p * 1)()
        _check(
            tsc_traffic_manager_get_all_actions(self._h.ptr, actor._h.ptr, byref(options), byref(count), out)
        )
        codes = [int(options[i]) for i in range(count.value)]
        tsc_road_options_free(options)
        waypoints = _take_list(out[0])
        return [(_road_option_name(codes[i]), waypoints[i]) for i in range(len(codes))]

    def shut_down(self) -> None:
        """Stops this Traffic Manager (LibCarla deletes it: later settings are ignored)."""
        _check(tsc_traffic_manager_shut_down(self._h.ptr))

    def __repr__(self) -> str:
        return f"TrafficManager(port={self.get_port()})"


def _Client__get_trafficmanager(self: Client, port: int = TM_DEFAULT_PORT) -> TrafficManager:
    _check_port("port", port)
    out = (c_void_p * (1))()
    _check(tsc_client_get_traffic_manager(self._h.ptr, int(port), out))
    return TrafficManager(Handle(out[0]))
