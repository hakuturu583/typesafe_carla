# World and WorldSettings.


from __future__ import annotations

from collections.abc import Callable, Sequence
from ctypes import (
    c_uint32,
    c_uint64,
    c_void_p,
)
from typing import TYPE_CHECKING, Any, Optional, overload

from ._callbacks import _await_tick_callbacks, _dispatch_point
from ._carla_ref import carla_api_missing_in
from ._eq import _f32_eq
from ._ffi import (
    TSC_NOT_FOUND,
    CTransform,
    CWorldSettings,
    CWorldSettingsExt,
    Handle,
    array,
    tsc_actor_get_world,
    tsc_world_apply_settings_ext,
    tsc_world_get_actor,
    tsc_world_get_actors,
    tsc_world_get_actors_by_id,
    tsc_world_get_blueprint_library,
    tsc_world_get_id,
    tsc_world_get_map,
    tsc_world_get_settings_ext,
    tsc_world_get_snapshot,
    tsc_world_get_static_actors,
    tsc_world_spawn_actor,
    tsc_world_tick,
    tsc_world_try_spawn_actor,
    tsc_world_wait_for_tick,
)
from ._fmt import fmt_bool, fmt_g, fmt_g32
from ._rt import _cobj, _f32, _unwrap
from .actor import Actor, ActorList, _make_actor
from .blueprint import ActorBlueprint, BlueprintLibrary
from .constants import AttachmentType
from .errors import _actor_id, _check, _i32, _is_actor_id
from .geometry import Transform, Vector3D
from .labels import CityObjectLabel
from .map import Map
from .snapshot import WorldSnapshot

if TYPE_CHECKING:
    from .debug import DebugHelper
    from .geometry import BoundingBox, Location
    from .light_manager import LightManager
    from .map import Landmark, Waypoint
    from .texture import TextureColor, TextureFloatColor
    from .traffic_light import TrafficLight, TrafficSign
    from .weather import WeatherParameters
    from .world_queries import EnvironmentObject, LabelledPoint


def _fixed_step(fixed: Optional[float]) -> float:
    """fixed_delta_seconds as LibCarla keeps it: a positive value, else unset (0)."""
    if fixed is None:
        return 0.0
    f = _unwrap(fixed)
    return f if f > 0.0 else 0.0


class WorldSettings:
    synchronous_mode: bool
    no_rendering_mode: bool
    fixed_delta_seconds: Optional[float]  # None means variable time-step
    substepping: bool
    max_substep_delta_time: float
    max_substeps: int
    _max_culling_distance: float  # meters; 0 disables culling
    deterministic_ragdolls: bool
    _tile_stream_distance: float  # meters (large maps)
    _actor_active_distance: float  # meters (large maps)
    spectator_as_ego: bool  # the spectator drives large-map streaming without a hero
    # CARLA ue58-dev: the server moves traffic signs onto the ground. True needs
    # a LibCarla with it: applying it otherwise raises CarlaError.
    adjust_signs_height_to_ground: bool
    __slots__ = (
        "synchronous_mode",
        "no_rendering_mode",
        "fixed_delta_seconds",
        "substepping",
        "max_substep_delta_time",
        "max_substeps",
        "_max_culling_distance",
        "deterministic_ragdolls",
        "_tile_stream_distance",
        "_actor_active_distance",
        "spectator_as_ego",
        "adjust_signs_height_to_ground",
    )

    # Defaults as the Python API's WorldSettings() (deterministic_ragdolls is
    # False there, True in a fresh LibCarla EpisodeSettings).
    def __init__(
        self,
        synchronous_mode: bool = False,
        no_rendering_mode: bool = False,
        fixed_delta_seconds: Optional[float] = None,
        substepping: bool = True,
        max_substep_delta_time: float = 0.01,
        max_substeps: int = 10,
        max_culling_distance: float = 0.0,
        deterministic_ragdolls: bool = False,
        tile_stream_distance: float = 3000.0,
        actor_active_distance: float = 2000.0,
        spectator_as_ego: bool = True,
        adjust_signs_height_to_ground: bool = False,
    ) -> None:
        self.synchronous_mode = synchronous_mode
        self.no_rendering_mode = no_rendering_mode
        self.fixed_delta_seconds = fixed_delta_seconds
        self.substepping = substepping
        self.max_substep_delta_time = max_substep_delta_time
        self.max_substeps = max_substeps
        self.max_culling_distance = max_culling_distance
        self.deterministic_ragdolls = deterministic_ragdolls
        self.tile_stream_distance = tile_stream_distance
        self.actor_active_distance = actor_active_distance
        self.spectator_as_ego = spectator_as_ego
        self.adjust_signs_height_to_ground = adjust_signs_height_to_ground

    @property
    def max_culling_distance(self) -> float:
        return self._max_culling_distance

    @max_culling_distance.setter
    def max_culling_distance(self, v: float) -> None:
        self._max_culling_distance = _f32(v)

    @property
    def tile_stream_distance(self) -> float:
        return self._tile_stream_distance

    @tile_stream_distance.setter
    def tile_stream_distance(self, v: float) -> None:
        self._tile_stream_distance = _f32(v)

    @property
    def actor_active_distance(self) -> float:
        return self._actor_active_distance

    @actor_active_distance.setter
    def actor_active_distance(self, v: float) -> None:
        self._actor_active_distance = _f32(v)

    def __eq__(self, other: object) -> bool:
        """Every field, as LibCarla's EpisodeSettings: the time steps (doubles)
        exactly, the distances in float32. A fixed_delta_seconds that is None
        or not positive means a variable time-step, as there."""
        if not isinstance(other, WorldSettings):
            return NotImplemented
        return (
            self.synchronous_mode == other.synchronous_mode
            and self.no_rendering_mode == other.no_rendering_mode
            and self.substepping == other.substepping
            and _fixed_step(self.fixed_delta_seconds) == _fixed_step(other.fixed_delta_seconds)
            and self.max_substep_delta_time == other.max_substep_delta_time
            and self.max_substeps == other.max_substeps
            and _f32_eq(self.max_culling_distance, other.max_culling_distance)
            and self.deterministic_ragdolls == other.deterministic_ragdolls
            and _f32_eq(self.tile_stream_distance, other.tile_stream_distance)
            and _f32_eq(self.actor_active_distance, other.actor_active_distance)
            and self.spectator_as_ego == other.spectator_as_ego
            and self.adjust_signs_height_to_ground == other.adjust_signs_height_to_ground
        )

    def __ne__(self, other: object) -> bool:
        return not (self == other)

    __hash__ = object.__hash__  # identity, as the Python API's

    def __repr__(self) -> str:
        """As the Python API's str(): no spaces after commas, %g numbers. The
        official str() raises (bad_optional_access) when fixed_delta_seconds
        is unset; this prints "fixed_delta_seconds=None" instead."""
        fixed = self.fixed_delta_seconds
        return (
            "WorldSettings(synchronous_mode="
            + fmt_bool(self.synchronous_mode)
            + ",no_rendering_mode="
            + fmt_bool(self.no_rendering_mode)
            + ",fixed_delta_seconds="
            + (fmt_g(fixed) if fixed is not None else "None")
            + ",substepping="
            + fmt_bool(self.substepping)
            + ",max_substep_delta_time="
            + fmt_g(self.max_substep_delta_time)
            + ",max_substeps="
            + str(self.max_substeps)
            + ",max_culling_distance="
            + fmt_g32(self.max_culling_distance)
            + ",deterministic_ragdolls="
            + fmt_bool(self.deterministic_ragdolls)
            + ")"
        )

    def _to_c(self) -> CWorldSettings:
        fixed = self.fixed_delta_seconds
        return CWorldSettings(
            int(int(self.synchronous_mode)),
            int(int(self.no_rendering_mode)),
            int(int(fixed is not None)),
            int(int(self.substepping)),
            fixed if fixed is not None else 0.0,
            self.max_substep_delta_time,
            int(self.max_substeps),
            int(0),
        )

    def _ext_to_c(self) -> CWorldSettingsExt:
        return CWorldSettingsExt(
            self.max_culling_distance,
            self.tile_stream_distance,
            self.actor_active_distance,
            int(int(self.deterministic_ragdolls)),
            int(int(self.spectator_as_ego)),
            int(int(self.adjust_signs_height_to_ground)),
        )

    @staticmethod
    def _from_c(s: CWorldSettings, e: CWorldSettingsExt) -> WorldSettings:
        fixed: Optional[float] = None
        if int(s.has_fixed_delta_seconds) != 0:
            fixed = s.fixed_delta_seconds
        return WorldSettings(
            int(s.synchronous_mode) != 0,
            int(s.no_rendering_mode) != 0,
            fixed,
            int(s.substepping) != 0,
            s.max_substep_delta_time,
            int(s.max_substeps),
            e.max_culling_distance,
            int(e.deterministic_ragdolls) != 0,
            e.tile_stream_distance,
            e.actor_active_distance,
            int(e.spectator_as_ego) != 0,
            int(e.adjust_signs_height_to_ground) != 0,
        )


def _parent_ptr(attach_to: Optional[Actor]) -> _cobj:
    """Handle of `attach_to`: None or an Actor of any kind."""
    if attach_to is None:
        return None
    if isinstance(attach_to, Actor):
        return attach_to._h.ptr
    raise TypeError("attach_to must be an Actor or None")


class World:
    _h: Handle
    __slots__ = ("_h",)

    def __init__(self, h: Handle) -> None:
        self._h = h

    @property
    def id(self) -> int:
        out = (c_uint64 * (1))()
        _check(tsc_world_get_id(self._h.ptr, out))
        return int(out[0])

    def get_actors(self, actor_ids: Optional[Sequence[int]] = None) -> ActorList:
        """All actors; with actor_ids, the actors with these ids, in the order given. Ids that name no actor
        are left out, as in LibCarla; an id outside CARLA's 32-bit unsigned
        range raises CarlaError (TSC_INVALID_ARGUMENT). A destroyed actor may
        still be returned (with is_alive False): LibCarla's actor cache is only
        cleared when an episode starts."""
        out = (c_void_p * (1))()
        if actor_ids is None:
            _check(tsc_world_get_actors(self._h.ptr, out))
            return ActorList(Handle(out[0]))
        ids = array(c_uint32, [_actor_id(i) for i in actor_ids])
        out = (c_void_p * (1))()
        _check(tsc_world_get_actors_by_id(self._h.ptr, ids, len(actor_ids), out))
        return ActorList(Handle(out[0]))

    def get_static_actors(self) -> ActorList:
        """The actors CARLA ue58-dev keeps out of the per-tick world snapshot:
        those that cannot move (static props, traffic signs and lights) and the
        AI walker controllers that are where their walker is. get_actors()
        lists them as well; get_snapshot() and on_tick() do not.

        One RPC, which LibCarla repeats only after the server reports the set
        changed. NotImplementedError with a library built for a CARLA whose LibCarla
        has no World::GetStaticActors (0.10.0, ue5-dev, 1.0)."""
        carla_api_missing_in("World.get_static_actors", "0.10.0", "ue5-dev", "1.0")
        out = (c_void_p * (1))()
        rc = tsc_world_get_static_actors(self._h.ptr, out)
        _check(rc)
        return ActorList(Handle(out[0]))

    def get_actor(self, actor_id: int) -> Optional[Actor]:
        """Returns None if there is no actor with this id."""
        if not _is_actor_id(actor_id):
            return None
        out = (c_void_p * (1))()
        status = tsc_world_get_actor(self._h.ptr, int(actor_id), out)
        if int(status) == TSC_NOT_FOUND:
            return None
        _check(status)
        return _make_actor(out[0])

    def get_blueprint_library(self) -> BlueprintLibrary:
        out = (c_void_p * (1))()
        _check(tsc_world_get_blueprint_library(self._h.ptr, out))
        return BlueprintLibrary(Handle(out[0]))

    def spawn_actor(
        self,
        blueprint: ActorBlueprint,
        transform: Transform,
        attach_to: Optional[Actor] = None,
        attachment_type: AttachmentType = AttachmentType.Rigid,
    ) -> Actor:
        """Raises CarlaError if the actor cannot be spawned (e.g. collision).

        attachment_type only matters with attach_to (as in the Python API).
        """
        t = (CTransform * (1))()
        t[0] = transform._to_c()
        parent = _parent_ptr(attach_to)
        out = (c_void_p * (1))()
        _check(
            tsc_world_spawn_actor(
                self._h.ptr, blueprint._h.ptr, t, parent, _i32(int(attachment_type), "attachment_type"), out
            )
        )
        return _make_actor(out[0])

    def try_spawn_actor(
        self,
        blueprint: ActorBlueprint,
        transform: Transform,
        attach_to: Optional[Actor] = None,
        attachment_type: AttachmentType = AttachmentType.Rigid,
    ) -> Optional[Actor]:
        """Returns None if the actor cannot be spawned. An invalid attachment_type
        (e.g. AttachmentType(7)) still raises CarlaError."""
        t = (CTransform * (1))()
        t[0] = transform._to_c()
        parent = _parent_ptr(attach_to)
        out = (c_void_p * (1))()
        _check(
            tsc_world_try_spawn_actor(
                self._h.ptr, blueprint._h.ptr, t, parent, _i32(int(attachment_type), "attachment_type"), out
            )
        )
        if not out[0]:
            return None
        return _make_actor(out[0])

    def get_map(self) -> Map:
        out = (c_void_p * (1))()
        rc = tsc_world_get_map(self._h.ptr, out)
        _check(rc)
        return Map._from_handle(Handle(out[0]))

    def get_snapshot(self) -> WorldSnapshot:
        """The state of every actor at the current frame."""
        out = (c_void_p * (1))()
        _check(tsc_world_get_snapshot(self._h.ptr, out))
        return WorldSnapshot(Handle(out[0]))

    def wait_for_tick(self, seconds: float = 10.0) -> WorldSnapshot:
        """Blocks until the server's next frame (asynchronous mode). Raises TimeoutError.

        Then runs the queued sensor and on_tick callbacks (dispatch_callbacks()),
        first waiting (within `seconds`) until the on_tick callbacks have
        received this frame's snapshot; neither while the callback thread runs
        (start_callback_thread()) or after set_auto_dispatch(False).
        """
        import time

        start = time.time()
        out = (c_void_p * (1))()
        rc = tsc_world_wait_for_tick(self._h.ptr, seconds, out)
        _check(rc)
        snapshot = WorldSnapshot(Handle(out[0]))
        _await_tick_callbacks(self._h.ptr, snapshot.frame, seconds - (time.time() - start))
        _dispatch_point()
        return snapshot

    def tick(self, seconds: float = 10.0) -> int:
        """Advances the simulation (synchronous mode). Returns the new frame id.

        Then runs the queued sensor and on_tick callbacks (dispatch_callbacks()),
        first waiting (within `seconds`) until the on_tick callbacks have
        received this frame's snapshot; neither while the callback thread runs
        (start_callback_thread()) or after set_auto_dispatch(False).
        """
        import time

        start = time.time()
        out = (c_uint64 * (1))()
        rc = tsc_world_tick(self._h.ptr, seconds, out)
        _check(rc)
        frame = int(out[0])
        _await_tick_callbacks(self._h.ptr, frame, seconds - (time.time() - start))
        _dispatch_point()
        return frame

    def get_settings(self) -> WorldSettings:
        out = (CWorldSettings * (1))()
        ext = (CWorldSettingsExt * (1))()
        _check(tsc_world_get_settings_ext(self._h.ptr, out, ext))
        return WorldSettings._from_c(out[0], ext[0])

    def apply_settings(self, settings: WorldSettings, seconds: float = 10.0) -> int:
        """Applies settings. Returns the frame id at which they take effect."""
        s = (CWorldSettings * (1))()
        s[0] = settings._to_c()
        ext = (CWorldSettingsExt * (1))()
        ext[0] = settings._ext_to_c()
        out = (c_uint64 * (1))()
        rc = tsc_world_apply_settings_ext(self._h.ptr, s, ext, seconds, out)
        _check(rc)
        return int(out[0])

    def __repr__(self) -> str:
        return f"World(id={int(self.id)})"  # LibCarla's uint64 episode id

    @property
    def debug(self) -> DebugHelper:
        from .debug import _World__debug

        return _World__debug(self)

    def get_lightmanager(self) -> LightManager:
        from .light_manager import _World__get_lightmanager

        return _World__get_lightmanager(self)

    def get_random_location_from_navigation(self) -> Optional[Location]:
        """A random point on the pedestrian navigation mesh, or None."""
        from .walker import _World__get_random_location_from_navigation

        return _World__get_random_location_from_navigation(self)

    def get_weather(self) -> WeatherParameters:
        from .weather import _World__get_weather

        return _World__get_weather(self)

    def is_weather_enabled(self) -> bool:
        """False when the server does not simulate weather (set_weather is then ignored)."""
        from .weather import _World__is_weather_enabled

        return _World__is_weather_enabled(self)

    def set_weather(self, weather: WeatherParameters) -> None:
        from .weather import _World__set_weather

        return _World__set_weather(self, weather)

    def get_spectator(self) -> Actor:
        from .world_queries import _World__get_spectator

        return _World__get_spectator(self)

    def get_traffic_light_from_opendrive_id(self, traffic_light_id: str) -> Optional[TrafficLight]:
        """The traffic light with this OpenDRIVE signal id, or None."""
        from .world_queries import _World__get_traffic_light_from_opendrive_id

        return _World__get_traffic_light_from_opendrive_id(self, traffic_light_id)

    def get_traffic_sign(self, landmark: Landmark) -> Optional[TrafficSign]:
        """The traffic sign actor of an OpenDRIVE landmark (a traffic light is
        a sign too, as in LibCarla), or None."""
        from .world_queries import _World__get_traffic_sign

        return _World__get_traffic_sign(self, landmark)

    def get_traffic_light(self, landmark: Landmark) -> Optional[TrafficLight]:
        """The traffic light actor of an OpenDRIVE landmark, or None."""
        from .world_queries import _World__get_traffic_light

        return _World__get_traffic_light(self, landmark)

    def get_traffic_lights_from_waypoint(self, waypoint: Waypoint, distance: float) -> list[TrafficLight]:
        """The traffic lights affecting the lane ahead of the waypoint, within distance."""
        from .world_queries import _World__get_traffic_lights_from_waypoint

        return _World__get_traffic_lights_from_waypoint(self, waypoint, distance)

    def get_traffic_lights_in_junction(self, junction_id: int) -> list[TrafficLight]:
        """The traffic lights of a junction; empty if no junction has this id."""
        from .world_queries import _World__get_traffic_lights_in_junction

        return _World__get_traffic_lights_in_junction(self, junction_id)

    def freeze_all_traffic_lights(self, frozen: bool) -> None:
        from .world_queries import _World__freeze_all_traffic_lights

        return _World__freeze_all_traffic_lights(self, frozen)

    def reset_all_traffic_lights(self) -> None:
        from .world_queries import _World__reset_all_traffic_lights

        return _World__reset_all_traffic_lights(self)

    def get_vehicles_light_states(self) -> dict[int, int]:
        """Vehicle actor id -> VehicleLightState flags, for every vehicle."""
        from .world_queries import _World__get_vehicles_light_states

        return _World__get_vehicles_light_states(self)

    def get_level_bbs(self, bb_type: int = 255) -> list[BoundingBox]:
        """The bounding boxes of the level's objects with this CityObjectLabel."""
        from .world_queries import _World__get_level_bbs

        return _World__get_level_bbs(self, bb_type)

    def get_environment_objects(self, object_type: int = CityObjectLabel.Any) -> list[EnvironmentObject]:
        from .world_queries import _World__get_environment_objects

        return _World__get_environment_objects(self, object_type)

    def enable_environment_objects(self, env_objects_ids: list[int], enable: bool) -> None:
        """Shows or hides environment objects by id (EnvironmentObject.id)."""
        from .world_queries import _World__enable_environment_objects

        return _World__enable_environment_objects(self, env_objects_ids, enable)

    def get_names_of_all_objects(self) -> list[str]:
        from .world_queries import _World__get_names_of_all_objects

        return _World__get_names_of_all_objects(self)

    def cast_ray(self, initial_location: Vector3D, final_location: Vector3D) -> list[LabelledPoint]:
        """Every hit between the two locations, nearest first."""
        from .world_queries import _World__cast_ray

        return _World__cast_ray(self, initial_location, final_location)

    def project_point(
        self, location: Vector3D, direction: Vector3D, search_distance: float = 10000.0
    ) -> Optional[LabelledPoint]:
        """The first hit from location along direction (a Vector3D), or None."""
        from .world_queries import _World__project_point

        return _World__project_point(self, location, direction, search_distance)

    def ground_projection(
        self, location: Vector3D, search_distance: float = 10000.0
    ) -> Optional[LabelledPoint]:
        """The first hit straight down from location, or None."""
        from .world_queries import _World__ground_projection

        return _World__ground_projection(self, location, search_distance)

    def load_map_layer(self, map_layers: int) -> None:
        """Loads the MapLayer flags given (for the "_Opt" maps)."""
        from .world_queries import _World__load_map_layer

        return _World__load_map_layer(self, map_layers)

    def unload_map_layer(self, map_layers: int) -> None:
        from .world_queries import _World__unload_map_layer

        return _World__unload_map_layer(self, map_layers)

    def set_pedestrians_seed(self, seed: int) -> None:
        from .world_queries import _World__set_pedestrians_seed

        return _World__set_pedestrians_seed(self, seed)

    def set_pedestrians_cross_factor(self, percentage: float) -> None:
        """The fraction (0..1) of pedestrians that may cross roads."""
        from .world_queries import _World__set_pedestrians_cross_factor

        return _World__set_pedestrians_cross_factor(self, percentage)

    def get_imu_sensor_gravity(self) -> float:
        """Raises CarlaError with LibCarla 0.10.0, which lacks it (ue5-dev has it)."""
        from .world_queries import _World__get_imu_sensor_gravity

        return _World__get_imu_sensor_gravity(self)

    def set_imu_sensor_gravity(self, gravity: float) -> None:
        """Raises CarlaError with LibCarla 0.10.0, which lacks it (ue5-dev has it)."""
        from .world_queries import _World__set_imu_sensor_gravity

        return _World__set_imu_sensor_gravity(self, gravity)

    def get_ego_spawn_points(self) -> list[Transform]:
        """The map's spawn points meant for the ego vehicle (empty if it has none)."""
        from .world_queries import _World__get_ego_spawn_points

        return _World__get_ego_spawn_points(self)

    def get_publish_tf(self) -> bool:
        """Whether the server publishes the ROS 2 TF tree."""
        from .world_queries import _World__get_publish_tf

        return _World__get_publish_tf(self)

    def set_publish_tf(self, publish_tf: bool) -> None:
        from .world_queries import _World__set_publish_tf

        return _World__set_publish_tf(self, publish_tf)

    def spawn_custom_mesh(self, vertices: list[float], triangles: list[int], material: str = "grass") -> None:
        """Spawns a static mesh: vertices holds x, y, z per vertex (world
        frame, meters), triangles three vertex indices per triangle."""
        from .world_queries import _World__spawn_custom_mesh

        return _World__spawn_custom_mesh(self, vertices, triangles, material)

    @overload
    def set_sky_light_map(
        self, panorama: TextureFloatColor, intensity: float = 1.0, face_size: int = 512
    ) -> None: ...
    @overload
    def set_sky_light_map(
        self,
        panorama: int,
        height: int,
        pixels: Sequence[float],
        intensity: float = 1.0,
        face_size: int = 512,
    ) -> None: ...
    def set_sky_light_map(
        self,
        panorama: TextureFloatColor | int,
        *args: Any,
        **kwargs: Any,
    ) -> None:
        """Lights the scene from an equirectangular panorama (linear RGB), as
        a cube map with faces of face_size pixels. The panorama is a
        TextureFloatColor, or (width, height, pixels): width * height pixels,
        row-major from the top row, of 3 (RGB, alpha 1) or 4 (RGBA) float32
        values each."""
        from .world_queries import _World__set_sky_light_map

        if isinstance(panorama, int):
            return self._set_sky_light_map_pixels(panorama, *args, **kwargs)
        _World__set_sky_light_map(self, panorama, *args, **kwargs)

    def _set_sky_light_map_pixels(
        self, width: int, height: int, pixels: Sequence[float], intensity: float = 1.0, face_size: int = 512
    ) -> None:
        from .world_queries import _sky_panorama, _World__set_sky_light_map

        _World__set_sky_light_map(self, _sky_panorama(width, height, pixels), intensity, face_size)

    def clear_sky_light_map(self) -> None:
        from .world_queries import _World__clear_sky_light_map

        return _World__clear_sky_light_map(self)

    def has_sky_light_map(self) -> bool:
        from .world_queries import _World__has_sky_light_map

        return _World__has_sky_light_map(self)

    def apply_color_texture_to_object(
        self, object_name: str, material_parameter: int, texture: TextureColor
    ) -> None:
        from .world_queries import _World__apply_color_texture_to_object

        return _World__apply_color_texture_to_object(self, object_name, material_parameter, texture)

    def apply_color_texture_to_objects(
        self, objects_name_list: list[str], material_parameter: int, texture: TextureColor
    ) -> None:
        """material_parameter: a MaterialParameter. Names: get_names_of_all_objects()."""
        from .world_queries import _World__apply_color_texture_to_objects

        return _World__apply_color_texture_to_objects(self, objects_name_list, material_parameter, texture)

    def apply_float_color_texture_to_object(
        self, object_name: str, material_parameter: int, texture: TextureFloatColor
    ) -> None:
        from .world_queries import _World__apply_float_color_texture_to_object

        return _World__apply_float_color_texture_to_object(self, object_name, material_parameter, texture)

    def apply_float_color_texture_to_objects(
        self, objects_name_list: list[str], material_parameter: int, texture: TextureFloatColor
    ) -> None:
        from .world_queries import _World__apply_float_color_texture_to_objects

        return _World__apply_float_color_texture_to_objects(
            self, objects_name_list, material_parameter, texture
        )

    def apply_textures_to_object(
        self,
        object_name: str,
        diffuse_texture: TextureColor,
        emissive_texture: TextureFloatColor,
        normal_texture: TextureFloatColor,
        ao_roughness_metallic_emissive_texture: TextureFloatColor,
    ) -> None:
        from .world_queries import _World__apply_textures_to_object

        return _World__apply_textures_to_object(
            self,
            object_name,
            diffuse_texture,
            emissive_texture,
            normal_texture,
            ao_roughness_metallic_emissive_texture,
        )

    def apply_textures_to_objects(
        self,
        objects_name_list: list[str],
        diffuse_texture: TextureColor,
        emissive_texture: TextureFloatColor,
        normal_texture: TextureFloatColor,
        ao_roughness_metallic_emissive_texture: TextureFloatColor,
    ) -> None:
        from .world_queries import _World__apply_textures_to_objects

        return _World__apply_textures_to_objects(
            self,
            objects_name_list,
            diffuse_texture,
            emissive_texture,
            normal_texture,
            ao_roughness_metallic_emissive_texture,
        )

    def on_tick(self, callback: Callable[[WorldSnapshot], object], queue_size: Optional[int] = None) -> int:
        """Calls callback(snapshot: WorldSnapshot) for every world tick, and
        returns an id for remove_on_tick().

        As with sensor callbacks, LibCarla's thread only queues the snapshots:
        the callback runs on the program's thread, in World.tick() and
        World.wait_for_tick() (which first wait, within their timeout, until
        that frame's snapshot is queued), Client.apply_batch(_sync) with
        do_tick=True (no wait), and dispatch_callbacks(). The queue is
        unbounded by default; queue_size=n keeps the newest n (0 = unbounded).
        Callbacks belong to the client: they keep running after load_world,
        and any World of the same Client can remove them.
        """
        from .world_queries import _World__on_tick

        return _World__on_tick(self, callback, queue_size)

    def remove_on_tick(self, callback_id: int) -> None:
        """Removes an on_tick callback of this world's client (also one
        registered before load_world) and drops its undelivered snapshots.
        An unknown id is ignored, as in LibCarla."""
        from .world_queries import _World__remove_on_tick

        return _World__remove_on_tick(self, callback_id)

    def _client_token(self) -> int:
        from .world_queries import _World___client_token

        return _World___client_token(self)


def _Actor__get_world(self: Actor) -> World:
    """The world the actor belongs to (LibCarla's Actor::GetWorld)."""
    out = (c_void_p * (1))()
    _check(tsc_actor_get_world(self._h.ptr, out))
    return World(Handle(out[0]))
