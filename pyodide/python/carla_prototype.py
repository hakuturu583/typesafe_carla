"""PROTOTYPE `typesafe_carla.carla` for Pyodide: the end-to-end slice only.

The classes here are hand-written stand-ins so that the slice can be run
(Client -> World -> spawn -> tick -> transform, Map -> Waypoint). In the
real package they are pycarla's generated classes (`_runtime.py` and
`_spec.json`, shared with the native build) over a `_carla` module generated
from bindings/*.yaml for the Pyodide backend (pyodide/README.md).
"""

from __future__ import annotations

from . import _native


class Location:
    def __init__(self, x: float = 0.0, y: float = 0.0, z: float = 0.0) -> None:
        self.x, self.y, self.z = float(x), float(y), float(z)

    def __repr__(self) -> str:
        return f"Location(x={self.x:.6f}, y={self.y:.6f}, z={self.z:.6f})"


class Rotation:
    def __init__(self, pitch: float = 0.0, yaw: float = 0.0, roll: float = 0.0) -> None:
        self.pitch, self.yaw, self.roll = float(pitch), float(yaw), float(roll)

    def __repr__(self) -> str:
        return f"Rotation(pitch={self.pitch:.6f}, yaw={self.yaw:.6f}, roll={self.roll:.6f})"


class Transform:
    def __init__(self, location: Location | None = None, rotation: Rotation | None = None) -> None:
        self.location = location or Location()
        self.rotation = rotation or Rotation()

    @staticmethod
    def _of(t: tuple) -> "Transform":
        return Transform(Location(*t[:3]), Rotation(*t[3:]))

    def _tuple(self) -> tuple:
        l, r = self.location, self.rotation
        return (l.x, l.y, l.z, r.pitch, r.yaw, r.roll)

    def __repr__(self) -> str:
        return f"Transform({self.location}, {self.rotation})"


class VehicleControl:
    def __init__(self, throttle: float = 0.0, steer: float = 0.0, brake: float = 0.0) -> None:
        self.throttle, self.steer, self.brake = throttle, steer, brake


class WorldSettings:
    def __init__(self, synchronous_mode: bool = False, fixed_delta_seconds: float | None = None) -> None:
        self.synchronous_mode = synchronous_mode
        self.fixed_delta_seconds = fixed_delta_seconds


class Waypoint:
    def __init__(self, info: dict) -> None:
        self.id = info["id"]
        self.road_id = info["road_id"]
        self.section_id = info["section_id"]
        self.lane_id = info["lane_id"]
        self.is_junction = bool(info["is_junction"])
        self.s = info["s"]
        self.lane_width = info["lane_width"]
        self.transform = Transform._of(info["transform"])


class Map:
    def __init__(self, handle) -> None:
        self._h = handle

    @property
    def name(self) -> str:
        return _native.map_name(self._h)

    def get_spawn_points(self) -> list[Transform]:
        return [Transform._of(t) for t in _native.map_spawn_points(self._h)]

    def get_waypoint(self, location: Location) -> Waypoint | None:
        info = _native.map_get_waypoint(self._h, (location.x, location.y, location.z))
        return None if info is None else Waypoint(info)


class ActorBlueprint:
    def __init__(self, handle, id: str) -> None:
        self._h, self.id = handle, id


class BlueprintLibrary:
    def __init__(self, world: "World") -> None:
        self._world = world

    def find(self, id: str) -> ActorBlueprint:
        return ActorBlueprint(_native.world_find_blueprint(self._world._h, id), id)


class Actor:
    def __init__(self, handle) -> None:
        self._h = handle

    @property
    def id(self) -> int:
        return _native.actor_id(self._h)

    def get_transform(self) -> Transform:
        return Transform._of(_native.actor_get_transform(self._h))

    def get_location(self) -> Location:
        return self.get_transform().location


class Vehicle(Actor):
    def apply_control(self, control: VehicleControl) -> None:
        _native.vehicle_apply_control(self._h, control.throttle, control.steer, control.brake)


class World:
    def __init__(self, handle) -> None:
        self._h = handle

    def get_blueprint_library(self) -> BlueprintLibrary:
        return BlueprintLibrary(self)

    def apply_settings(self, settings: WorldSettings) -> int:
        return _native.world_set_sync(self._h, int(settings.synchronous_mode), settings.fixed_delta_seconds or 0.0)

    def get_map(self) -> Map:
        return Map(_native.world_get_map(self._h))

    def spawn_actor(self, blueprint: ActorBlueprint, transform: Transform) -> Actor:
        h = _native.world_spawn(self._h, blueprint._h, transform._tuple())
        return Vehicle(h) if blueprint.id.startswith("vehicle.") else Actor(h)

    def tick(self) -> int:
        return _native.world_tick(self._h)


class Client:
    def __init__(self, host: str = "localhost", port: int = 2000) -> None:
        self._h = _native.client_create(host, port)

    def get_server_version(self) -> str:
        return _native.client_server_version(self._h)

    def get_world(self) -> World:
        return World(_native.client_get_world(self._h))
