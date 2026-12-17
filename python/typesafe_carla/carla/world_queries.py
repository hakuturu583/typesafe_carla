# World queries (issue #21), with the CARLA Python API's names: the
# spectator, traffic light queries, vehicle light states, environment
# objects, ray casts and projections, map layers, pedestrians, the IMU
# gravity, textures, and on_tick callbacks.


from __future__ import annotations

from collections.abc import Callable, Sequence
from ctypes import (
    Array,
    c_char_p,
    c_double,
    c_float,
    c_int32,
    c_uint32,
    c_uint64,
    c_void_p,
    cast,
)
from typing import Optional

from ._callbacks import _maybe_autostart, _register_tick_callback, _unregister_tick_callback
from ._carla_ref import carla_api_missing_in
from ._enum import _Enum, _finish
from ._ffi import (
    TSC_INVALID_ARGUMENT,
    CBoundingBoxList,
    CEnvironmentObjectList,
    CLabelledPoint,
    CLabelledPointList,
    CString,
    CStringList,
    CTransform,
    CVehicleLightStateList,
    Handle,
    array,
    copy_string,
    ref,
    take_list,
    tsc_bounding_box_list_free,
    tsc_environment_object_list_free,
    tsc_labelled_point_list_free,
    tsc_string_list_free,
    tsc_tick_listener_get_id,
    tsc_vehicle_light_state_list_free,
    tsc_world_apply_color_texture_to_objects,
    tsc_world_apply_float_color_texture_to_objects,
    tsc_world_apply_textures_to_objects,
    tsc_world_cast_ray,
    tsc_world_clear_sky_light_map,
    tsc_world_enable_environment_objects,
    tsc_world_freeze_all_traffic_lights,
    tsc_world_get_client_token,
    tsc_world_get_ego_spawn_points,
    tsc_world_get_environment_objects,
    tsc_world_get_imu_sensor_gravity,
    tsc_world_get_level_bbs,
    tsc_world_get_names_of_all_objects,
    tsc_world_get_publish_tf,
    tsc_world_get_spectator,
    tsc_world_get_traffic_light,
    tsc_world_get_traffic_light_from_opendrive_id,
    tsc_world_get_traffic_lights_from_waypoint,
    tsc_world_get_traffic_lights_in_junction,
    tsc_world_get_traffic_sign,
    tsc_world_get_vehicles_light_states,
    tsc_world_ground_projection,
    tsc_world_has_sky_light_map,
    tsc_world_load_map_layer,
    tsc_world_on_tick,
    tsc_world_project_point,
    tsc_world_reset_all_traffic_lights,
    tsc_world_set_imu_sensor_gravity,
    tsc_world_set_pedestrians_cross_factor,
    tsc_world_set_pedestrians_seed,
    tsc_world_set_publish_tf,
    tsc_world_set_sky_light_map,
    tsc_world_spawn_custom_mesh,
    tsc_world_unload_map_layer,
)
from ._rt import _cstr, _f32, _unwrap
from .actor import Actor
from .errors import CarlaError, _check, _i32, _u8
from .geometry import BoundingBox, Location, Transform, Vector3D, _loc, _vector_ref
from .labels import CityObjectLabel
from .map import Landmark, Waypoint, _read_buffer
from .snapshot import WorldSnapshot
from .texture import FloatColor, TextureColor, TextureFloatColor
from .traffic_light import TrafficLight, TrafficSign, _take_traffic_lights
from .world import World


@_finish
class MapLayer(_Enum):
    """Map layer bit flags (rpc::MapLayer); combine with |."""

    NONE = 0
    Buildings = 0x1
    Decals = 0x1 << 1
    Foliage = 0x1 << 2
    Ground = 0x1 << 3
    ParkedVehicles = 0x1 << 4
    Particles = 0x1 << 5
    Props = 0x1 << 6
    StreetLights = 0x1 << 7
    Walls = 0x1 << 8
    All = 0xFFFF


def _copy_transform(t: Transform) -> Transform:
    return t._copy()


def _copy_box(b: BoundingBox) -> BoundingBox:
    return b._copy()


class EnvironmentObject:
    """A static object of the level (a plain value)."""

    id: int  # LibCarla's uint64 id, bit-for-bit (large ids read as negative ints)
    name: str
    _transform: Transform
    _bounding_box: BoundingBox
    type: int  # CityObjectLabel
    __slots__ = ("id", "name", "_transform", "_bounding_box", "type")

    def __init__(
        self, id: int, name: str, transform: Transform, bounding_box: BoundingBox, type: int
    ) -> None:
        self.id = id
        self.name = name
        # Copies, as the official module stores C++ values (issue #84). Called
        # here directly, `transform._copy()` fails to compile in Codon 0.19
        # ("int takes 0 generics": the parameter `type` shadows the builtin
        # while _copy is realized), so module-level helpers make the copies.
        self._transform = _copy_transform(transform)
        self._bounding_box = _copy_box(bounding_box)
        self.type = type

    @staticmethod
    def _fresh(
        id: int, name: str, transform: Transform, bounding_box: BoundingBox, label: int
    ) -> EnvironmentObject:
        """Built directly from values fresh from LibCarla: no copies needed."""
        o = EnvironmentObject.__new__(EnvironmentObject)
        o.id = id
        o.name = name
        o._transform = transform
        o._bounding_box = bounding_box
        o.type = label
        return o

    @property
    def transform(self) -> Transform:
        return self._transform

    @transform.setter
    def transform(self, v: Transform) -> None:
        self._transform = v._copy()

    @property
    def bounding_box(self) -> BoundingBox:
        return self._bounding_box

    @bounding_box.setter
    def bounding_box(self, v: BoundingBox) -> None:
        self._bounding_box = v._copy()

    def __repr__(self) -> str:
        # As the Python API's str(), which prints "Mesh(...)"; id is LibCarla's uint64.
        return (
            f"Mesh(id={int(self.id)}, name={self.name}, transform={self.transform}, "
            f"bounding_box={self.bounding_box})"
        )


class LabelledPoint:
    """A point hit by a ray cast or projection, with its semantic label."""

    _location: Location
    label: int  # CityObjectLabel
    __slots__ = ("_location", "label")

    def __init__(self, location: Location, label: int) -> None:
        self._location = location
        self.label = label

    @property
    def location(self) -> Location:
        """Read-only, as in the Python API (def_readonly: the stored value)."""
        return self._location

    @staticmethod
    def _from_c(p: CLabelledPoint) -> LabelledPoint:
        return LabelledPoint(Location._from_c(p.location), int(p.label))

    def __repr__(self) -> str:
        return f"LabelledPoint(location={self.location}, label={self.label})"


def _map_layer(map_layers: int) -> int:
    if map_layers < 0 or map_layers > 0xFFFF:
        raise CarlaError(f"map layers {map_layers} are not MapLayer flags (0..0xFFFF)", TSC_INVALID_ARGUMENT)
    return int(map_layers)


def _optional_point(fn: Callable[..., int], *args: object) -> Optional[LabelledPoint]:
    out = (CLabelledPoint * (1))()
    found = (c_int32 * (1))()
    _check(fn(*args, found, out))
    if int(found[0]) == 0:
        return None
    return LabelledPoint._from_c(out[0])


def _names(names: list[str]) -> Array[CString]:
    """The names as (pointer, length) pairs; the array keeps their bytes alive."""
    encoded = [n.encode() for n in names]
    p = (CString * len(names))()
    for i, b in enumerate(encoded):
        p[i] = CString(cast(c_char_p(b), c_void_p), len(b))
    p._keep = encoded  # ty: ignore[missing-attribute]  # ctypes instances take attributes
    return p


def _tick_callback(callback: Callable[[WorldSnapshot], object]) -> Callable[[int], None]:
    """Adapts a callback taking a WorldSnapshot to the registry's raw handles."""

    def run(snapshot: int) -> None:
        callback(WorldSnapshot(Handle(snapshot)))

    return run


def _mesh_indices(triangles: Sequence[int]) -> Array[c_uint32]:
    """World.spawn_custom_mesh's triangle indices as uint32."""
    t = (c_uint32 * (len(triangles)))()
    for i in range(len(triangles)):
        index = triangles[i]
        if index < 0 or index > 0xFFFFFFFF:
            raise CarlaError(f"triangles: vertex index {index} is out of range", TSC_INVALID_ARGUMENT)
        t[i] = int(index)
    return t


def _sky_panorama(width: int, height: int, pixels: Sequence[float]) -> TextureFloatColor:
    """World.set_sky_light_map's pixels (3 or 4 values each, row-major from
    the top row) as a texture, as the Python API reads its buffer."""
    n = width * height
    channels = 3 if len(pixels) == 3 * n else (4 if len(pixels) == 4 * n else 0)
    if channels == 0 or n == 0:
        raise CarlaError(
            "set_sky_light_map: pixels must hold width*height*3 or width*height*4 values",
            TSC_INVALID_ARGUMENT,
        )
    panorama = TextureFloatColor(width, height)
    for y in range(height):
        for x in range(width):
            k = channels * (y * width + x)
            panorama.set(
                x,
                y,
                FloatColor(pixels[k], pixels[k + 1], pixels[k + 2], pixels[k + 3] if channels == 4 else 1.0),
            )
    return panorama


def _World__get_spectator(self: World) -> Actor:
    out = (c_void_p * (1))()
    _check(tsc_world_get_spectator(self._h.ptr, out))
    if not out[0]:
        raise CarlaError("the server has no spectator")
    return Actor(Handle(out[0]))


def _World__get_traffic_light_from_opendrive_id(self: World, traffic_light_id: str) -> Optional[TrafficLight]:
    """The traffic light with this OpenDRIVE signal id, or None."""
    out = (c_void_p * (1))()
    _check(tsc_world_get_traffic_light_from_opendrive_id(self._h.ptr, *_cstr(traffic_light_id), out))
    if not out[0]:
        return None
    return TrafficLight(Handle(out[0]))


def _World__get_traffic_sign(self: World, landmark: Landmark) -> Optional[TrafficSign]:
    """The traffic sign actor of an OpenDRIVE landmark (a traffic light is
    a sign too, as in LibCarla), or None."""
    out = (c_void_p * (1))()
    _check(tsc_world_get_traffic_sign(self._h.ptr, landmark._h.ptr, out))
    if not out[0]:
        return None
    return Actor(Handle(out[0])).as_traffic_sign()


def _World__get_traffic_light(self: World, landmark: Landmark) -> Optional[TrafficLight]:
    """The traffic light actor of an OpenDRIVE landmark, or None."""
    out = (c_void_p * (1))()
    _check(tsc_world_get_traffic_light(self._h.ptr, landmark._h.ptr, out))
    if not out[0]:
        return None
    return TrafficLight(Handle(out[0]))


def _World__get_traffic_lights_from_waypoint(
    self: World, waypoint: Waypoint, distance: float
) -> list[TrafficLight]:
    """The traffic lights affecting the lane ahead of the waypoint, within distance."""
    out = (c_void_p * (1))()
    _check(tsc_world_get_traffic_lights_from_waypoint(self._h.ptr, waypoint._h.ptr, distance, out))
    return _take_traffic_lights(out[0])


def _World__get_traffic_lights_in_junction(self: World, junction_id: int) -> list[TrafficLight]:
    """The traffic lights of a junction; empty if no junction has this id."""
    out = (c_void_p * (1))()
    _check(tsc_world_get_traffic_lights_in_junction(self._h.ptr, _i32(junction_id, "junction_id"), out))
    return _take_traffic_lights(out[0])


def _World__freeze_all_traffic_lights(self: World, frozen: bool) -> None:
    _check(tsc_world_freeze_all_traffic_lights(self._h.ptr, int(int(frozen))))


def _World__reset_all_traffic_lights(self: World) -> None:
    _check(tsc_world_reset_all_traffic_lights(self._h.ptr))


def _World__get_vehicles_light_states(self: World) -> dict[int, int]:
    """Vehicle actor id -> VehicleLightState flags, for every vehicle."""
    out = (CVehicleLightStateList * (1))()
    _check(tsc_world_get_vehicles_light_states(self._h.ptr, out))
    pairs = take_list(out, lambda e: (int(e.actor_id), int(e.light_state)), tsc_vehicle_light_state_list_free)
    return {k: v for k, v in pairs}


def _World__get_level_bbs(self: World, bb_type: int = 255) -> list[BoundingBox]:  # CityObjectLabel.Any
    """The bounding boxes of the level's objects with this CityObjectLabel."""
    out = (CBoundingBoxList * (1))()
    _check(tsc_world_get_level_bbs(self._h.ptr, _u8(bb_type, "bb_type"), out))
    return take_list(out, BoundingBox._from_c, tsc_bounding_box_list_free)


def _World__get_environment_objects(
    self: World, object_type: int = CityObjectLabel.Any
) -> list[EnvironmentObject]:
    out = (CEnvironmentObjectList * (1))()
    _check(tsc_world_get_environment_objects(self._h.ptr, _u8(object_type, "object_type"), out))
    return take_list(
        out,
        lambda o: EnvironmentObject._fresh(
            int(o.id),
            copy_string(o.name),
            Transform._from_c(o.transform),
            BoundingBox._from_c(o.bounding_box),
            int(o.type),
        ),
        tsc_environment_object_list_free,
    )


def _World__enable_environment_objects(self: World, env_objects_ids: list[int], enable: bool) -> None:
    """Shows or hides environment objects by id (EnvironmentObject.id)."""
    ids = array(c_uint64, [int(i) for i in env_objects_ids])
    _check(tsc_world_enable_environment_objects(self._h.ptr, ids, len(env_objects_ids), int(int(enable))))


def _World__get_names_of_all_objects(self: World) -> list[str]:
    out = (CStringList * (1))()
    _check(tsc_world_get_names_of_all_objects(self._h.ptr, out))
    return take_list(out, copy_string, tsc_string_list_free)


def _World__cast_ray(
    self: World, initial_location: Vector3D, final_location: Vector3D
) -> list[LabelledPoint]:
    """Every hit between the two locations, nearest first."""
    a = _loc(initial_location, "[tsc-compat] a Vector3D passed as a Location to cast_ray")
    b = _loc(final_location, "[tsc-compat] a Vector3D passed as a Location to cast_ray")
    out = (CLabelledPointList * (1))()
    _check(tsc_world_cast_ray(self._h.ptr, a, b, out))
    return take_list(out, LabelledPoint._from_c, tsc_labelled_point_list_free)


def _World__project_point(
    self: World, location: Vector3D, direction: Vector3D, search_distance: float = 10000.0
) -> Optional[LabelledPoint]:
    """The first hit from location along direction (a Vector3D), or None."""
    l = _loc(location, "[tsc-compat] a Vector3D passed as a Location to project_point")
    d = ref(
        _vector_ref(
            direction, "[tsc-compat] a Location passed as a Vector3D direction to project_point"
        )._to_c()
    )
    return _optional_point(tsc_world_project_point, self._h.ptr, l, d, search_distance)


def _World__ground_projection(
    self: World, location: Vector3D, search_distance: float = 10000.0
) -> Optional[LabelledPoint]:
    """The first hit straight down from location, or None."""
    l = _loc(location, "[tsc-compat] a Vector3D passed as a Location to ground_projection")
    return _optional_point(tsc_world_ground_projection, self._h.ptr, l, search_distance)


def _World__load_map_layer(self: World, map_layers: int) -> None:
    """Loads the MapLayer flags given (for the "_Opt" maps)."""
    _check(tsc_world_load_map_layer(self._h.ptr, _map_layer(map_layers)))


def _World__unload_map_layer(self: World, map_layers: int) -> None:
    _check(tsc_world_unload_map_layer(self._h.ptr, _map_layer(map_layers)))


def _World__set_pedestrians_seed(self: World, seed: int) -> None:
    if seed < 0 or seed > 0xFFFFFFFF:
        raise CarlaError(f"seed {seed} does not fit in uint32", TSC_INVALID_ARGUMENT)
    _check(tsc_world_set_pedestrians_seed(self._h.ptr, int(seed)))


def _World__set_pedestrians_cross_factor(self: World, percentage: float) -> None:
    """The fraction (0..1) of pedestrians that may cross roads."""
    _check(tsc_world_set_pedestrians_cross_factor(self._h.ptr, percentage))


def _World__get_imu_sensor_gravity(self: World) -> float:
    """Raises CarlaError with LibCarla 0.10.0, which lacks it (ue5-dev has it)."""
    out = (c_double * (1))()
    _check(tsc_world_get_imu_sensor_gravity(self._h.ptr, out))
    return out[0]


def _World__set_imu_sensor_gravity(self: World, gravity: float) -> None:
    """Raises CarlaError with LibCarla 0.10.0, which lacks it (ue5-dev has it)."""
    _check(tsc_world_set_imu_sensor_gravity(self._h.ptr, gravity))


def _World__get_ego_spawn_points(self: World) -> list[Transform]:
    """The map's spawn points meant for the ego vehicle (empty if it has none)."""
    carla_api_missing_in("World.get_ego_spawn_points", "0.10.0", "ue5-dev")
    buf, n = _read_buffer(tsc_world_get_ego_spawn_points, self._h.ptr, CTransform)
    return [Transform._from_c(buf[i]) for i in range(n)]


def _World__get_publish_tf(self: World) -> bool:
    """Whether the server publishes the ROS 2 TF tree."""
    carla_api_missing_in("World.get_publish_tf", "0.10.0", "ue5-dev")
    out = (c_int32 * (1))()
    _check(tsc_world_get_publish_tf(self._h.ptr, out))
    return out[0] != int(0)


def _World__set_publish_tf(self: World, publish_tf: bool) -> None:
    carla_api_missing_in("World.set_publish_tf", "0.10.0", "ue5-dev")
    _check(tsc_world_set_publish_tf(self._h.ptr, int(int(publish_tf))))


def _World__spawn_custom_mesh(
    self: World, vertices: list[float], triangles: list[int], material: str = "grass"
) -> None:
    """Spawns a static mesh: vertices holds x, y, z per vertex (world
    frame, meters), triangles three vertex indices per triangle."""
    carla_api_missing_in("World.spawn_custom_mesh", "0.10.0", "ue5-dev")
    v = (c_float * (len(vertices)))()
    for i in range(len(vertices)):
        v[i] = _f32(vertices[i])
    t = _mesh_indices(triangles)
    _check(tsc_world_spawn_custom_mesh(self._h.ptr, v, len(vertices), t, len(triangles), *_cstr(material)))


def _World__set_sky_light_map(
    self: World, panorama: TextureFloatColor, intensity: float = 1.0, face_size: int = 512
) -> None:
    """Lights the scene from an equirectangular panorama (linear RGB), as
    a cube map with faces of face_size pixels."""
    carla_api_missing_in("World.set_sky_light_map", "0.10.0", "ue5-dev")
    _check(
        tsc_world_set_sky_light_map(
            self._h.ptr, ref(panorama._to_c()), intensity, _i32(face_size, "face_size")
        )
    )


def _World__clear_sky_light_map(self: World) -> None:
    carla_api_missing_in("World.clear_sky_light_map", "0.10.0", "ue5-dev")
    _check(tsc_world_clear_sky_light_map(self._h.ptr))


def _World__has_sky_light_map(self: World) -> bool:
    carla_api_missing_in("World.has_sky_light_map", "0.10.0", "ue5-dev")
    out = (c_int32 * (1))()
    _check(tsc_world_has_sky_light_map(self._h.ptr, out))
    return out[0] != int(0)


def _World__apply_color_texture_to_object(
    self: World, object_name: str, material_parameter: int, texture: TextureColor
) -> None:
    self.apply_color_texture_to_objects([object_name], material_parameter, texture)


def _World__apply_color_texture_to_objects(
    self: World, objects_name_list: list[str], material_parameter: int, texture: TextureColor
) -> None:
    """material_parameter: a MaterialParameter. Names: get_names_of_all_objects()."""
    _check(
        tsc_world_apply_color_texture_to_objects(
            self._h.ptr,
            _names(objects_name_list),
            len(objects_name_list),
            _i32(material_parameter, "material_parameter"),
            ref(texture._to_c()),
        )
    )


def _World__apply_float_color_texture_to_object(
    self: World, object_name: str, material_parameter: int, texture: TextureFloatColor
) -> None:
    self.apply_float_color_texture_to_objects([object_name], material_parameter, texture)


def _World__apply_float_color_texture_to_objects(
    self: World, objects_name_list: list[str], material_parameter: int, texture: TextureFloatColor
) -> None:
    _check(
        tsc_world_apply_float_color_texture_to_objects(
            self._h.ptr,
            _names(objects_name_list),
            len(objects_name_list),
            _i32(material_parameter, "material_parameter"),
            ref(texture._to_c()),
        )
    )


def _World__apply_textures_to_object(
    self: World,
    object_name: str,
    diffuse_texture: TextureColor,
    emissive_texture: TextureFloatColor,
    normal_texture: TextureFloatColor,
    ao_roughness_metallic_emissive_texture: TextureFloatColor,
) -> None:
    self.apply_textures_to_objects(
        [object_name],
        diffuse_texture,
        emissive_texture,
        normal_texture,
        ao_roughness_metallic_emissive_texture,
    )


def _World__apply_textures_to_objects(
    self: World,
    objects_name_list: list[str],
    diffuse_texture: TextureColor,
    emissive_texture: TextureFloatColor,
    normal_texture: TextureFloatColor,
    ao_roughness_metallic_emissive_texture: TextureFloatColor,
) -> None:
    _check(
        tsc_world_apply_textures_to_objects(
            self._h.ptr,
            _names(objects_name_list),
            len(objects_name_list),
            ref(diffuse_texture._to_c()),
            ref(emissive_texture._to_c()),
            ref(normal_texture._to_c()),
            ref(ao_roughness_metallic_emissive_texture._to_c()),
        )
    )


def _World__on_tick(
    self: World, callback: Callable[[WorldSnapshot], object], queue_size: Optional[int] = None
) -> int:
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
    size: int = 0 if queue_size is None else _unwrap(queue_size)
    if size < 0:
        raise CarlaError("queue_size must be 0 (unbounded) or positive", TSC_INVALID_ARGUMENT)
    cb = _tick_callback(callback)
    _maybe_autostart()  # TYPESAFE_CARLA_CALLBACK_THREAD=1
    out = (c_void_p * (1))()
    _check(tsc_world_on_tick(self._h.ptr, size, out))
    listener = Handle(out[0])
    callback_id = (c_uint64 * (1))()
    _check(tsc_tick_listener_get_id(listener.ptr, callback_id))
    _register_tick_callback(self._client_token(), int(callback_id[0]), listener, cb)
    return int(callback_id[0])


def _World__remove_on_tick(self: World, callback_id: int) -> None:
    """Removes an on_tick callback of this world's client (also one
    registered before load_world) and drops its undelivered snapshots.
    An unknown id is ignored, as in LibCarla."""
    _unregister_tick_callback(self._client_token(), callback_id)


def _World___client_token(self: World) -> int:
    token = (c_uint64 * (1))()
    _check(tsc_world_get_client_token(self._h.ptr, token))
    return int(token[0])
