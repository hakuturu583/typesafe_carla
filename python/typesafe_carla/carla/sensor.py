# Sensors (design sections 15-16).
#
# LibCarla delivers measurements on its own threads into a per-sensor queue.
# Python code never runs on a LibCarla thread: the program either polls the
# queue, or registers a callback that runs on the program's own thread.
#
#     camera = world.spawn_actor(bp, transform, attach_to=vehicle).as_sensor()
#
#     camera.listen()                       # polling: bounded queue (64)
#     image = camera.wait_for_data(2.0).as_image()
#     raw = image.raw_data                  # read-only BGRA bytes (a memoryview)
#     pixels = image.raw_data_ptr()         # zero copy, BGRA (a ctypes c_uint8 array)
#
#     camera.listen(lambda data: frames.append(data.frame))   # callback
#     world.tick()                          # runs the queued callbacks
#
# Callbacks run only inside World.tick(), World.wait_for_tick(),
# Client.apply_batch_sync(do_tick=True) (after the server has answered),
# Client.apply_batch(do_tick=True) (after sending; it does not wait) and
# dispatch_sensor_callbacks(); or, after start_callback_thread() (issue #86),
# on one background thread as soon as the data arrives. The registry,
# dispatcher and callback thread live in _callbacks.py.
#
# Typed measurements keep their SensorData (and so the native buffer) alive.


from __future__ import annotations

from collections.abc import Callable, Iterable, Iterator
from ctypes import (
    Array,
    LittleEndianStructure,
    Structure,
    c_double,
    c_int32,
    c_int64,
    c_size_t,
    c_uint8,
    c_uint16,
    c_uint32,
    c_uint64,
    c_void_p,
    cast,
    sizeof,
)
from typing import TYPE_CHECKING, Any, ClassVar, Generic, Optional, TypeVar

from ._callbacks import (
    _find_callback,
    _Locked,
    _maybe_autostart,
    _pop,
    _register_callback,
    _unregister_stream,
)
from ._enum import _Enum, _finish
from ._eq import _fields_eq
from ._ffi import (
    TSC_DVS_EVENT_SIZE,
    TSC_ERROR,
    TSC_GBUFFER_TEXTURE_COUNT,
    TSC_INVALID_ARGUMENT,
    TSC_KIND_SENSOR,
    CCollision,
    CDvs,
    CGnss,
    CImage,
    CImu,
    CLaneMarking,
    CLidar,
    CLidarPoint,
    COpticalFlow,
    COpticalFlowPixel,
    CRadar,
    CRadarDetection,
    CSemanticLidar,
    CSemanticLidarDetection,
    CSensorDataInfo,
    CString,
    Handle,
    take_string,
    tsc_actor_as_sensor,
    tsc_collision_event_get_actor,
    tsc_collision_event_get_other_actor,
    tsc_handle_kind,
    tsc_image_convert,
    tsc_image_save_to_disk,
    tsc_lane_invasion_event_get_actor,
    tsc_lane_invasion_event_get_crossed_lane_markings,
    tsc_lidar_channel_point_count,
    tsc_obstacle_detection_get_actor,
    tsc_obstacle_detection_get_distance,
    tsc_obstacle_detection_get_other_actor,
    tsc_optical_flow_color_coded,
    tsc_point_cloud_save_to_disk,
    tsc_sensor_data_as_collision,
    tsc_sensor_data_as_dvs,
    tsc_sensor_data_as_gnss,
    tsc_sensor_data_as_image,
    tsc_sensor_data_as_imu,
    tsc_sensor_data_as_lidar,
    tsc_sensor_data_as_optical_flow,
    tsc_sensor_data_as_radar,
    tsc_sensor_data_as_semantic_lidar,
    tsc_sensor_data_get_info,
    tsc_sensor_disable_for_ros,
    tsc_sensor_dropped_count,
    tsc_sensor_enable_for_ros,
    tsc_sensor_is_enabled_for_ros,
    tsc_sensor_is_listening,
    tsc_sensor_is_listening_gbuffer,
    tsc_sensor_listen,
    tsc_sensor_listen_to_gbuffer,
    tsc_sensor_pending_count,
    tsc_sensor_stop,
    tsc_sensor_stop_gbuffer,
    tsc_sensor_wait_for_data,
)
from ._fmt import fmt_b01, fmt_f, fmt_f32, fmt_fields
from ._rt import _cobj, _cstr, _f32
from .actor import Actor, _make_actor
from .blueprint import Color
from .errors import CarlaError, _check, _normalize_index
from .geometry import Location, Transform, Vector3D, _location_arg, _raw_vector
from .lane_marking import LaneMarking
from .map import _read_buffer

_C = TypeVar("_C", bound=Structure)
_E = TypeVar("_E")

if TYPE_CHECKING:
    from .v2x import CAMEvent, CustomV2XBytes, CustomV2XEvent


class SensorDataType:
    Other: ClassVar[int] = 0
    Image: ClassVar[int] = 1
    Lidar: ClassVar[int] = 2
    Gnss: ClassVar[int] = 3
    Imu: ClassVar[int] = 4
    Collision: ClassVar[int] = 5
    Radar: ClassVar[int] = 6
    SemanticLidar: ClassVar[int] = 7
    LaneInvasion: ClassVar[int] = 8
    Obstacle: ClassVar[int] = 9
    DVS: ClassVar[int] = 10
    OpticalFlow: ClassVar[int] = 11
    CAM: ClassVar[int] = 12  # LibCarla ue5-dev only (issue #42)
    CustomV2X: ClassVar[int] = 13  # LibCarla ue5-dev only (issue #42)


@_finish
class ColorConverter(_Enum):
    """carla.ColorConverter, for Image.convert and Image.save_to_disk."""

    Raw = 0
    Depth = 1
    LogarithmicDepth = 2
    CityScapesPalette = 3


class SensorData:
    """One measurement. Convert with as_image(), as_lidar(), ... (checked)."""

    _h: Handle
    _info: CSensorDataInfo
    __slots__ = ("_h", "_info")

    def __init__(self, h: Handle) -> None:
        self._h = h
        out = (CSensorDataInfo * (1))()
        _check(tsc_sensor_data_get_info(h.ptr, out))
        self._info = out[0]

    @property
    def frame(self) -> int:
        return int(self._info.frame)

    @property
    def frame_number(self) -> int:
        """Same as frame (the Python API keeps it as a deprecated alias)."""
        return self.frame

    @property
    def timestamp(self) -> float:
        """Simulation time of the measurement, in seconds."""
        return self._info.timestamp

    @property
    def transform(self) -> Transform:
        """Sensor transform (world space) when the measurement was taken."""
        return Transform._from_c(self._info.sensor_transform)

    @property
    def type(self) -> int:
        """A SensorDataType value."""
        return int(self._info.type)

    def __repr__(self) -> str:
        return f"SensorData(frame={self.frame}, type={self.type})"

    def as_image(self) -> Image:
        out = (CImage * (1))()
        _check(tsc_sensor_data_as_image(self._h.ptr, out))
        return Image(self, out[0])

    def as_lidar(self) -> LidarMeasurement:
        out = (CLidar * (1))()
        _check(tsc_sensor_data_as_lidar(self._h.ptr, out))
        return LidarMeasurement(self, out[0])

    def as_gnss(self) -> GnssMeasurement:
        out = (CGnss * (1))()
        _check(tsc_sensor_data_as_gnss(self._h.ptr, out))
        return GnssMeasurement(self, out[0])

    def as_imu(self) -> IMUMeasurement:
        out = (CImu * (1))()
        _check(tsc_sensor_data_as_imu(self._h.ptr, out))
        return IMUMeasurement(self, out[0])

    def as_collision(self) -> CollisionEvent:
        out = (CCollision * (1))()
        _check(tsc_sensor_data_as_collision(self._h.ptr, out))
        return CollisionEvent(self, out[0])

    def as_radar(self) -> RadarMeasurement:
        out = (CRadar * (1))()
        _check(tsc_sensor_data_as_radar(self._h.ptr, out))
        return RadarMeasurement(self, out[0])

    def as_semantic_lidar(self) -> SemanticLidarMeasurement:
        out = (CSemanticLidar * (1))()
        _check(tsc_sensor_data_as_semantic_lidar(self._h.ptr, out))
        return SemanticLidarMeasurement(self, out[0])

    def as_dvs(self) -> DVSEventArray:
        out = (CDvs * (1))()
        _check(tsc_sensor_data_as_dvs(self._h.ptr, out))
        return DVSEventArray(self, out[0])

    def as_optical_flow(self) -> OpticalFlowImage:
        out = (COpticalFlow * (1))()
        _check(tsc_sensor_data_as_optical_flow(self._h.ptr, out))
        return OpticalFlowImage(self, out[0])

    def as_obstacle(self) -> ObstacleDetectionEvent:
        out = (c_double * (1))()
        _check(tsc_obstacle_detection_get_distance(self._h.ptr, out))
        return ObstacleDetectionEvent(self, out[0])

    def as_lane_invasion(self) -> LaneInvasionEvent:
        buf, n = _read_buffer(tsc_lane_invasion_event_get_crossed_lane_markings, self._h.ptr, CLaneMarking, 4)
        return LaneInvasionEvent(self, [LaneMarking._from_c(buf[i]) for i in range(n)])

    def as_cam_event(self) -> CAMEvent:
        """Checked conversion (ActorTypeError for another measurement). Raises
        CarlaError for any measurement with a LibCarla without V2X (CARLA
        0.10.0)."""
        from .v2x import _SensorData__as_cam_event

        return _SensorData__as_cam_event(self)

    def as_custom_v2x_event(self) -> CustomV2XEvent:
        """Checked conversion (ActorTypeError for another measurement). Raises
        CarlaError for any measurement with a LibCarla without V2X (CARLA
        0.10.0)."""
        from .v2x import _SensorData__as_custom_v2x_event

        return _SensorData__as_custom_v2x_event(self)


def _adopt(m: _Measurement | _ArrayMeasurement[Any, Any], data: SensorData) -> None:
    """Makes the typed measurement `m` a view of `data`: it shares its handle."""
    m.data = data
    m._h = data._h
    m._info = data._info


def _event_actor(fn: Callable[[_cobj, Any], int], data: SensorData) -> Optional[Actor]:
    """Calls a generated tsc_<event>_get_(other_)actor function."""
    out = (c_void_p * 1)()
    _check(fn(data._h.ptr, out))
    if not out[0]:
        return None
    return _make_actor(out[0])


def _saved_path(status: int, out: Array[CString]) -> str:
    _check(status)
    return take_string(out)


def _head(name: str, m: _Measurement | _ArrayMeasurement[Any, Any]) -> str:
    """`Name(frame=N, timestamp=T` as the Python API prints a measurement."""
    return f"{name}(frame={m.frame}, timestamp={fmt_f(m.timestamp)}"


def _other_actor_str(a: Optional[Actor]) -> str:
    # The Python API streams the SharedPtr itself (an address); print the actor.
    return str(a) if a is not None else "nullptr"


class _Measurement(SensorData):
    """A typed view of a SensorData, which it keeps alive. It is a SensorData
    itself, as in the Python API (carla.Image derives from carla.SensorData),
    sharing the measurement's handle."""

    data: SensorData
    __slots__ = ("data",)

    @property
    def frame(self) -> int:
        return self.data.frame

    @property
    def frame_number(self) -> int:
        """Same as frame (deprecated alias in the Python API)."""
        return self.data.frame

    @property
    def timestamp(self) -> float:
        return self.data.timestamp

    @property
    def transform(self) -> Transform:
        return self.data.transform


# The Python API's `raw_data` is a memoryview; so it is here (read-only).
RawData = memoryview


def _address(ptr: object) -> int:
    """The address a ctypes pointer field holds (0 for NULL)."""
    return cast(ptr, c_void_p).value or 0  # ty: ignore[invalid-argument-type]


def _view(ctype: type[_C], ptr: object, count: int, owner: object) -> Array[_C]:
    """A zero-copy ctypes array of `count` `ctype` at the address `ptr` holds,
    which keeps `owner` (the buffer's owner) alive."""
    address = _address(ptr)
    if count <= 0 or address == 0:
        return (ctype * 0)()
    items = (ctype * count).from_address(address)
    items._owner = owner  # ty: ignore[missing-attribute]  # ctypes instances take attributes
    return items


def _byte_view(items: Array[Any]) -> Array[c_uint8]:
    """The bytes of a zero-copy array, as a c_uint8 array sharing its memory."""
    n = sizeof(items)
    if n == 0:
        return (c_uint8 * 0)()
    view = (c_uint8 * n).from_buffer(items)
    view._owner = items  # ty: ignore[missing-attribute]
    return view


class _ArrayMeasurement(SensorData, Generic[_C, _E]):
    """A measurement that is an array of _C in LibCarla's buffer, viewed
    without copying (design section 16): valid while the measurement is
    alive. Subclasses define _item(_C) (the Python-API element, _E), _element
    (its inverse, for __setitem__) and _WHAT. A SensorData itself, as
    _Measurement."""

    _WHAT: ClassVar[str] = "item"
    data: SensorData
    _items: Array[_C]
    _count: int
    __slots__ = ("data", "_items", "_count")

    @property
    def frame(self) -> int:
        return self.data.frame

    @property
    def frame_number(self) -> int:
        """Same as frame (deprecated alias in the Python API)."""
        return self.data.frame

    @property
    def timestamp(self) -> float:
        return self.data.timestamp

    @property
    def transform(self) -> Transform:
        return self.data.transform

    def _item(self, p: _C, /) -> _E:
        raise NotImplementedError

    def _element(self, value: _E, /) -> _C:
        raise NotImplementedError

    def __len__(self) -> int:
        return self._count

    def __getitem__(self, index: int) -> _E:
        return self._item(self._items[_normalize_index(index, self._count, self._WHAT)])

    def __iter__(self) -> Iterator[_E]:
        for i in range(self._count):
            yield self._item(self._items[i])

    def __setitem__(self, index: int, value: _E) -> None:
        """Writes one element into LibCarla's buffer, as the Python API does
        (issue #33): raw_data views and other handles of this measurement
        see the change. The value is the element class (Color for an Image,
        LidarDetection for a LidarMeasurement, ...); fields that do not fit
        LibCarla's element type raise CarlaError."""
        self._items[_normalize_index(index, self._count, self._WHAT)] = self._element(value)

    @property
    def raw_data(self) -> memoryview:
        """The bytes as a read-only memoryview (the Python API's property)."""
        return memoryview(_byte_view(self._items)).cast("B").toreadonly()

    def raw_data_ptr(self) -> Array[c_uint8]:
        """Zero-copy view of the bytes, valid while this measurement is alive."""
        return _byte_view(self._items)

    def raw_size(self) -> int:
        """Size of raw_data in bytes."""
        return sizeof(self._items)


class _CBgra(Structure):
    b: int
    g: int
    r: int
    a: int
    _fields_ = [("b", c_uint8), ("g", c_uint8), ("r", c_uint8), ("a", c_uint8)]


def _bgra(c: Color) -> _CBgra:
    k = c._to_c()  # checks the components
    return _CBgra(k.b, k.g, k.r, k.a)


def _checked_uint(v: int, bits: int, what: str) -> int:
    if v < 0 or v >= (1 << bits):
        raise CarlaError(f"{what} {v} is out of range for uint{bits}", TSC_INVALID_ARGUMENT)
    return v


def _byte_of(v: int, k: int) -> int:
    """Byte k (0: least significant) of v."""
    return int((v >> (8 * k)) & 0xFF)


def _bgra_color(p: _CBgra) -> Color:
    return Color(int(p.r), int(p.g), int(p.b), int(p.a))


def _pixel_at(pixels: Array[_CBgra], width: int, height: int, x: int, y: int) -> Color:
    if x < 0 or x >= width or y < 0 or y >= height:
        raise IndexError(f"pixel ({x}, {y}) outside {width}x{height}")
    return _bgra_color(pixels[y * width + x])


class Image(_ArrayMeasurement[_CBgra, Color]):
    """Camera image: BGRA, 4 bytes per pixel, row-major. Indexing gives Colors."""

    _WHAT: ClassVar[str] = "pixel"
    _c: CImage
    __slots__ = ("_c",)

    def __init__(self, data: SensorData, c: CImage) -> None:
        _adopt(self, data)
        self._c = c
        self._count = int(c.width) * int(c.height)
        self._items = _view(_CBgra, c.data, self._count, data)

    @property
    def width(self) -> int:
        return int(self._c.width)

    @property
    def height(self) -> int:
        return int(self._c.height)

    @property
    def fov(self) -> float:
        return self._c.fov

    def _item(self, p: _CBgra) -> Color:
        return _bgra_color(p)

    def _element(self, c: Color) -> _CBgra:
        return _bgra(c)

    def pixel(self, x: int, y: int) -> Color:
        return _pixel_at(self._items, self.width, self.height, x, y)

    def convert(self, color_converter: int) -> None:
        """Converts the pixels in place (a ColorConverter value), like the
        Python API; raw_data views see the change."""
        _check(tsc_image_convert(self.data._h.ptr, int(color_converter)))

    def save_to_disk(self, path: str, color_converter: int = 0) -> str:  # ColorConverter.Raw
        """Writes a PNG (the image itself is not converted); returns the path
        written. As in LibCarla's PNG-only build, another extension is
        replaced by .png; missing directories are created."""
        out = (CString * (1))()
        return _saved_path(
            tsc_image_save_to_disk(self.data._h.ptr, *_cstr(path), int(color_converter), out), out
        )

    def __repr__(self) -> str:
        return _head("Image", self) + f", size={self.width}x{self.height})"


class LidarDetection:
    _point: Location
    _intensity: float
    __slots__ = ("_point", "_intensity")

    def __init__(self, point: Vector3D = Location(), intensity: float = 0.0) -> None:
        """point: Location (a Vector3D is accepted as in the Python API)."""
        self._point = _location_arg(
            point, "[tsc-compat] a Vector3D passed as a Location to LidarDetection(point)"
        )
        self.intensity = intensity

    @property
    def intensity(self) -> float:
        return self._intensity

    @intensity.setter
    def intensity(self, v: float) -> None:
        self._intensity = _f32(v)

    @property
    def point(self) -> Location:
        return self._point

    @point.setter
    def point(self, v: Vector3D) -> None:
        """v: Location (a Vector3D is accepted, as in the Python API); stored as a copy."""
        self._point = _location_arg(v, "[tsc-compat] a Vector3D passed as a Location to LidarDetection.point")

    def __repr__(self) -> str:
        return (
            f"LidarDetection(x={fmt_f32(self.point.x)}, y={fmt_f32(self.point.y)}, "
            f"z={fmt_f32(self.point.z)}, intensity={fmt_f32(self.intensity)})"
        )


def _channel_point_count(data: SensorData, channels: int, channel: int) -> int:
    if channel < 0 or channel >= channels:
        raise IndexError(f"channel {channel} out of range for {channels} channels")
    out = (c_uint32 * (1))()
    _check(tsc_lidar_channel_point_count(data._h.ptr, int(channel), out))
    return int(out[0])


def _save_point_cloud(data: SensorData, path: str) -> str:
    out = (CString * (1))()
    return _saved_path(tsc_point_cloud_save_to_disk(data._h.ptr, *_cstr(path), out), out)


class LidarMeasurement(_ArrayMeasurement[CLidarPoint, LidarDetection]):
    """A LiDAR sweep. Points are a zero-copy view of float32 {x, y, z, intensity}."""

    _WHAT: ClassVar[str] = "lidar point"
    _c: CLidar
    __slots__ = ("_c",)

    def __init__(self, data: SensorData, c: CLidar) -> None:
        _adopt(self, data)
        self._c = c
        self._count = int(c.point_count)
        self._items = _view(CLidarPoint, c.points, self._count, data)

    @property
    def channels(self) -> int:
        return int(self._c.channels)

    @property
    def horizontal_angle(self) -> float:
        return self._c.horizontal_angle

    def get_point_count(self, channel: int) -> int:
        return _channel_point_count(self.data, self.channels, channel)

    def raw_points(self) -> Array[CLidarPoint]:
        """Zero-copy view, valid while this measurement is alive."""
        return self._items

    def save_to_disk(self, path: str) -> str:
        """Writes the points as ASCII PLY (LibCarla's PointCloudIO); returns the path written."""
        return _save_point_cloud(self.data, path)

    def _item(self, p: CLidarPoint) -> LidarDetection:
        return LidarDetection(_raw_vector(Location, float(p.x), float(p.y), float(p.z)), float(p.intensity))

    def _element(self, d: LidarDetection) -> CLidarPoint:
        return CLidarPoint(_f32(d.point.x), _f32(d.point.y), _f32(d.point.z), _f32(d.intensity))

    def __repr__(self) -> str:
        return _head("LidarMeasurement", self) + f", number_of_points={len(self)})"


class SemanticLidarDetection:
    _point: Location
    _cos_inc_angle: float
    object_idx: int  # id of the actor hit (0 for the static scene)
    object_tag: int  # semantic tag of the object hit
    __slots__ = ("_point", "_cos_inc_angle", "object_idx", "object_tag")

    def __init__(
        self,
        point: Vector3D = Location(),
        cos_inc_angle: float = 0.0,
        object_idx: int = 0,
        object_tag: int = 0,
    ) -> None:
        """point: Location (a Vector3D is accepted as in the Python API)."""
        self._point = _location_arg(
            point, "[tsc-compat] a Vector3D passed as a Location to SemanticLidarDetection(point)"
        )
        self.cos_inc_angle = cos_inc_angle
        self.object_idx = object_idx
        self.object_tag = object_tag

    @property
    def cos_inc_angle(self) -> float:
        return self._cos_inc_angle

    @cos_inc_angle.setter
    def cos_inc_angle(self, v: float) -> None:
        self._cos_inc_angle = _f32(v)

    @property
    def point(self) -> Location:
        return self._point

    @point.setter
    def point(self, v: Vector3D) -> None:
        """v: Location (a Vector3D is accepted, as in the Python API); stored as a copy."""
        self._point = _location_arg(
            v, "[tsc-compat] a Vector3D passed as a Location to SemanticLidarDetection.point"
        )

    def __repr__(self) -> str:
        return (
            f"SemanticLidarDetection(x={fmt_f32(self.point.x)}, y={fmt_f32(self.point.y)}, "
            f"z={fmt_f32(self.point.z)}, cos_inc_angle={fmt_f32(self.cos_inc_angle)}, "
            f"object_idx={self.object_idx}, object_tag={self.object_tag})"
        )


class SemanticLidarMeasurement(_ArrayMeasurement[CSemanticLidarDetection, SemanticLidarDetection]):
    """A semantic LiDAR sweep: a zero-copy view of LibCarla's detections."""

    _WHAT: ClassVar[str] = "semantic lidar point"
    _c: CSemanticLidar
    __slots__ = ("_c",)

    def __init__(self, data: SensorData, c: CSemanticLidar) -> None:
        _adopt(self, data)
        self._c = c
        self._count = int(c.point_count)
        self._items = _view(CSemanticLidarDetection, c.points, self._count, data)

    @property
    def channels(self) -> int:
        return int(self._c.channels)

    @property
    def horizontal_angle(self) -> float:
        return self._c.horizontal_angle

    def get_point_count(self, channel: int) -> int:
        return _channel_point_count(self.data, self.channels, channel)

    def save_to_disk(self, path: str) -> str:
        """Writes the points as ASCII PLY (LibCarla's PointCloudIO); returns the path written."""
        return _save_point_cloud(self.data, path)

    def _item(self, p: CSemanticLidarDetection) -> SemanticLidarDetection:
        return SemanticLidarDetection(
            _raw_vector(Location, float(p.x), float(p.y), float(p.z)),
            float(p.cos_inc_angle),
            int(p.object_idx),
            int(p.object_tag),
        )

    def _element(self, d: SemanticLidarDetection) -> CSemanticLidarDetection:
        return CSemanticLidarDetection(
            _f32(d.point.x),
            _f32(d.point.y),
            _f32(d.point.z),
            _f32(d.cos_inc_angle),
            int(_checked_uint(d.object_idx, 32, "object_idx")),
            int(_checked_uint(d.object_tag, 32, "object_tag")),
        )

    def __repr__(self) -> str:
        return _head("SemanticLidarMeasurement", self) + f", number_of_points={len(self)})"


class RadarDetection:
    _velocity: float  # m/s
    _azimuth: float  # rad
    _altitude: float  # rad
    _depth: float  # m
    __slots__ = ("_velocity", "_azimuth", "_altitude", "_depth")

    def __init__(
        self, velocity: float = 0.0, azimuth: float = 0.0, altitude: float = 0.0, depth: float = 0.0
    ) -> None:
        self.velocity = velocity
        self.azimuth = azimuth
        self.altitude = altitude
        self.depth = depth

    @property
    def velocity(self) -> float:
        return self._velocity

    @velocity.setter
    def velocity(self, v: float) -> None:
        self._velocity = _f32(v)

    @property
    def azimuth(self) -> float:
        return self._azimuth

    @azimuth.setter
    def azimuth(self, v: float) -> None:
        self._azimuth = _f32(v)

    @property
    def altitude(self) -> float:
        return self._altitude

    @altitude.setter
    def altitude(self, v: float) -> None:
        self._altitude = _f32(v)

    @property
    def depth(self) -> float:
        return self._depth

    @depth.setter
    def depth(self, v: float) -> None:
        self._depth = _f32(v)

    def __repr__(self) -> str:
        return fmt_fields("RadarDetection", self)


class RadarMeasurement(_ArrayMeasurement[CRadarDetection, RadarDetection]):
    """Radar detections: a zero-copy view of LibCarla's array."""

    _WHAT: ClassVar[str] = "radar detection"
    __slots__ = ()

    def __init__(self, data: SensorData, c: CRadar) -> None:
        _adopt(self, data)
        self._count = int(c.detection_count)
        self._items = _view(CRadarDetection, c.detections, self._count, data)

    def get_detection_count(self) -> int:
        return self._count

    def _item(self, p: CRadarDetection) -> RadarDetection:
        return RadarDetection(float(p.velocity), float(p.azimuth), float(p.altitude), float(p.depth))

    def _element(self, d: RadarDetection) -> CRadarDetection:
        return CRadarDetection(_f32(d.velocity), _f32(d.azimuth), _f32(d.altitude), _f32(d.depth))

    def __repr__(self) -> str:
        return _head("RadarMeasurement", self) + f", point_count={len(self)})"


class DVSEvent:
    x: int
    y: int
    t: int  # ns
    pol: bool  # True: brightness increased
    __slots__ = ("x", "y", "t", "pol")

    def __init__(self, x: int = 0, y: int = 0, t: int = 0, pol: bool = False) -> None:
        self.x = x
        self.y = y
        self.t = t
        self.pol = pol

    def __repr__(self) -> str:
        # As the Python API: "Event(...)", pol through std::to_string (1 / 0).
        return f"Event(x={self.x}, y={self.y}, t={self.t}, pol={fmt_b01(self.pol)})"


class _CDvsEvent(LittleEndianStructure):
    """One packed LibCarla DVSEvent (TSC_DVS_EVENT_SIZE = 13 bytes, unaligned):
    little-endian u16 x, u16 y, i64 t, then the polarity byte."""

    _pack_ = 1
    x: int
    y: int
    t: int
    pol: int
    _fields_ = [("x", c_uint16), ("y", c_uint16), ("t", c_int64), ("pol", c_uint8)]


assert sizeof(_CDvsEvent) == TSC_DVS_EVENT_SIZE


class DVSEventArray(_ArrayMeasurement[_CDvsEvent, DVSEvent]):
    """DVS camera events: a zero-copy view of LibCarla's packed array."""

    _WHAT: ClassVar[str] = "DVS event"
    _c: CDvs
    __slots__ = ("_c",)

    def __init__(self, data: SensorData, c: CDvs) -> None:
        _adopt(self, data)
        self._c = c
        self._count = int(c.event_count)
        self._items = _view(_CDvsEvent, c.events, self._count, data)

    @property
    def width(self) -> int:
        return int(self._c.width)

    @property
    def height(self) -> int:
        return int(self._c.height)

    @property
    def fov(self) -> float:
        return self._c.fov

    def _x(self, i: int) -> int:
        return int(self._items[i].x)

    def _y(self, i: int) -> int:
        return int(self._items[i].y)

    def _t(self, i: int) -> int:
        return int(self._items[i].t)

    def _pol(self, i: int) -> int:
        """+1 / -1, as the Python API's to_array_pol."""
        return 1 if self._items[i].pol != 0 else -1

    def _column(self, field: Callable[[int], int]) -> list[int]:
        return [field(i) for i in range(self._count)]

    def _item(self, p: _CDvsEvent) -> DVSEvent:
        return DVSEvent(int(p.x), int(p.y), int(p.t), int(p.pol) != 0)

    def _element(self, value: DVSEvent) -> _CDvsEvent:
        x = _checked_uint(value.x, 16, "x")
        y = _checked_uint(value.y, 16, "y")
        if value.t < -(1 << 63) or value.t >= (1 << 63):
            raise CarlaError(f"t {value.t} is out of range for int64", TSC_INVALID_ARGUMENT)
        return _CDvsEvent(x, y, value.t, 1 if value.pol else 0)

    def to_image(self) -> list[Color]:
        """width * height Colors: blue where an event of positive polarity
        occurred, red for negative, (0, 0, 0, 0) elsewhere (as LibCarla)."""
        w = self.width
        img = [Color(0, 0, 0, 0) for _ in range(w * self.height)]
        for i in range(self._count):
            c = img[w * self._y(i) + self._x(i)]
            if self._pol(i) > 0:
                c.b = 255
            else:
                c.r = 255
        return img

    def to_array(self) -> list[list[int]]:
        """[x, y, t, pol] per event, pol as +1 / -1."""
        return [[self._x(i), self._y(i), self._t(i), self._pol(i)] for i in range(self._count)]

    def to_array_x(self) -> list[int]:
        return self._column(self._x)

    def to_array_y(self) -> list[int]:
        return self._column(self._y)

    def to_array_t(self) -> list[int]:
        return self._column(self._t)

    def to_array_pol(self) -> list[int]:
        """+1 / -1 per event."""
        return self._column(self._pol)

    def __repr__(self) -> str:
        return (
            _head("EventArray", self) + f", dimensions={self.width}x{self.height}, "
            f"number_of_events={len(self)})"
        )


class OpticalFlowPixel:
    _x: float
    _y: float
    __slots__ = ("_x", "_y")

    def __init__(self, x: float = 0.0, y: float = 0.0) -> None:
        self.x = x
        self.y = y

    @property
    def x(self) -> float:
        return self._x

    @x.setter
    def x(self, v: float) -> None:
        self._x = _f32(v)

    @property
    def y(self) -> float:
        return self._y

    @y.setter
    def y(self, v: float) -> None:
        self._y = _f32(v)

    def __eq__(self, other: object) -> bool:
        """Exact in float32, as LibCarla."""
        return _fields_eq(self, other)

    def __ne__(self, other: object) -> bool:
        return not (self == other)

    __hash__ = object.__hash__  # identity, as the Python API's

    def __repr__(self) -> str:
        return f"Color({fmt_f32(self.x)},{fmt_f32(self.y)})"  # sic, as the Python API


class FakeImage:
    """The image OpticalFlowImage.get_color_coded_flow() returns (named as in
    the Python API): BGRA, 4 bytes per pixel, owned by this object. As in the
    Python API it is a byte vector: indexing, iteration, `in`, assignment,
    del, append and extend work on single bytes (issue #33), and width,
    height and fov do not follow them."""

    width: int
    height: int
    fov: float
    _bytes: bytearray
    __slots__ = ("width", "height", "fov", "_bytes")

    def __init__(self, width: int, height: int, fov: float, data: Iterable[int]) -> None:
        """Copies data: the image owns its bytes."""
        self.width = width
        self.height = height
        self.fov = fov
        self._bytes = bytearray(_byte(v) for v in data)

    @property
    def raw_data(self) -> memoryview:
        """A read-only snapshot of the bytes: later changes to the image do
        not show in it (so append / extend stay possible while it is alive)."""
        return memoryview(bytes(self._bytes)).toreadonly()

    def raw_data_ptr(self) -> Array[c_uint8]:
        """A ctypes copy of the bytes."""
        n = len(self._bytes)
        return (c_uint8 * n).from_buffer_copy(self._bytes) if n else (c_uint8 * 0)()

    def raw_size(self) -> int:
        return len(self)

    def __len__(self) -> int:
        return len(self._bytes)

    def __getitem__(self, index: int) -> int:
        """One byte, as the Python API's FakeImage indexes its bytes."""
        return self._bytes[_normalize_index(index, len(self), "byte")]

    def __setitem__(self, index: int, value: int) -> None:
        self._bytes[_normalize_index(index, len(self), "byte")] = _byte(value)

    def __delitem__(self, index: int) -> None:
        del self._bytes[_normalize_index(index, len(self), "byte")]

    def __iter__(self) -> Iterator[int]:
        return iter(self._bytes)

    def __contains__(self, value: object) -> bool:
        return isinstance(value, int) and 0 <= value <= 255 and value in self._bytes

    def append(self, value: int) -> None:
        self._bytes.append(_byte(value))

    def extend(self, values: Iterable[int]) -> None:
        """Appends every byte of an iterable of ints (e.g. a list or another FakeImage)."""
        new = [_byte(v) for v in values]  # all checked before any is added
        self._bytes.extend(new)

    def pixel(self, x: int, y: int) -> Color:
        n = 4 * self.width * self.height
        if n > len(self._bytes):
            raise IndexError(f"{len(self._bytes)} bytes do not hold {self.width}x{self.height} pixels")
        pixels = (_CBgra * (self.width * self.height)).from_buffer_copy(bytes(self._bytes[:n]))
        return _pixel_at(pixels, self.width, self.height, x, y)


def _byte(v: int) -> int:
    return int(_checked_uint(v, 8, "byte value"))


class OpticalFlowImage(_ArrayMeasurement[COpticalFlowPixel, OpticalFlowPixel]):
    """Optical flow: a zero-copy view of float32 {x, y} per pixel, row-major."""

    _WHAT: ClassVar[str] = "pixel"
    _c: COpticalFlow
    __slots__ = ("_c",)

    def __init__(self, data: SensorData, c: COpticalFlow) -> None:
        _adopt(self, data)
        self._c = c
        self._count = int(c.pixel_count)
        self._items = _view(COpticalFlowPixel, c.pixels, self._count, data)

    @property
    def width(self) -> int:
        return int(self._c.width)

    @property
    def height(self) -> int:
        return int(self._c.height)

    @property
    def fov(self) -> float:
        return self._c.fov

    def _item(self, p: COpticalFlowPixel) -> OpticalFlowPixel:
        return OpticalFlowPixel(float(p.x), float(p.y))

    def _element(self, p: OpticalFlowPixel) -> COpticalFlowPixel:
        return COpticalFlowPixel(_f32(p.x), _f32(p.y))

    def get_color_coded_flow(self) -> FakeImage:
        """The flow as a BGRA image (hue: direction, value: magnitude), with
        the Python API's formula; alpha is 0, as there."""
        n = 4 * self._count
        buf = (c_uint8 * max(n, 1))()
        _check(tsc_optical_flow_color_coded(self.data._h.ptr, buf, n))
        return FakeImage(self.width, self.height, self.fov, bytes(buf)[:n])

    def __repr__(self) -> str:
        return _head("OpticalFlowImage", self) + f", size={self.width}x{self.height})"


class GnssMeasurement(_Measurement):
    latitude: float
    longitude: float
    altitude: float
    __slots__ = ("latitude", "longitude", "altitude")

    def __init__(self, data: SensorData, c: CGnss) -> None:
        _adopt(self, data)
        self.latitude = c.latitude
        self.longitude = c.longitude
        self.altitude = c.altitude

    def __repr__(self) -> str:
        return (
            _head("GnssMeasurement", self) + f", lat={fmt_f(self.latitude)}, "
            f"lon={fmt_f(self.longitude)}, alt={fmt_f(self.altitude)})"
        )


class IMUMeasurement(_Measurement):
    _accelerometer: Vector3D  # m/s^2
    _gyroscope: Vector3D  # rad/s
    compass: float  # radians from north
    __slots__ = ("_accelerometer", "_gyroscope", "compass")

    def __init__(self, data: SensorData, c: CImu) -> None:
        _adopt(self, data)
        self._accelerometer = Vector3D._from_c(c.accelerometer)
        self._gyroscope = Vector3D._from_c(c.gyroscope)
        self.compass = c.compass

    # Copies, as the Python API's getters return values.
    @property
    def accelerometer(self) -> Vector3D:
        return Vector3D(self._accelerometer)

    @property
    def gyroscope(self) -> Vector3D:
        return Vector3D(self._gyroscope)

    def __repr__(self) -> str:
        return (
            _head("IMUMeasurement", self) + f", accelerometer={self.accelerometer}, "
            f"gyroscope={self.gyroscope}, compass={fmt_f32(self.compass)})"
        )


class CollisionEvent(_Measurement):
    actor_id: int  # the actor the sensor is attached to
    other_actor_id: int  # 0 when the other side is not an actor (e.g. static geometry)
    _normal_impulse: Vector3D
    __slots__ = ("actor_id", "other_actor_id", "_normal_impulse")

    def __init__(self, data: SensorData, c: CCollision) -> None:
        _adopt(self, data)
        self.actor_id = int(c.actor_id)
        self.other_actor_id = int(c.other_actor_id)
        self._normal_impulse = Vector3D._from_c(c.normal_impulse)

    @property
    def normal_impulse(self) -> Vector3D:
        """A copy, as the Python API's getter returns a value."""
        return Vector3D(self._normal_impulse)

    @property
    def actor(self) -> Optional[Actor]:
        """The actor the sensor is attached to (None if LibCarla gives none)."""
        return _event_actor(tsc_collision_event_get_actor, self.data)

    @property
    def other_actor(self) -> Optional[Actor]:
        """The actor collided with; None when LibCarla gives none."""
        return _event_actor(tsc_collision_event_get_other_actor, self.data)

    def __repr__(self) -> str:
        return _head("CollisionEvent", self) + f", other_actor={_other_actor_str(self.other_actor)})"


class ObstacleDetectionEvent(_Measurement):
    distance: float  # m
    __slots__ = ("distance",)

    def __init__(self, data: SensorData, distance: float) -> None:
        _adopt(self, data)
        self.distance = distance

    @property
    def actor(self) -> Optional[Actor]:
        """The actor the sensor is attached to (None if LibCarla gives none)."""
        return _event_actor(tsc_obstacle_detection_get_actor, self.data)

    @property
    def other_actor(self) -> Optional[Actor]:
        """The obstacle; None when LibCarla gives none."""
        return _event_actor(tsc_obstacle_detection_get_other_actor, self.data)

    def __repr__(self) -> str:
        return _head("ObstacleDetectionEvent", self) + f", other_actor={_other_actor_str(self.other_actor)})"


class LaneInvasionEvent(_Measurement):
    crossed_lane_markings: list[LaneMarking]
    __slots__ = ("crossed_lane_markings",)

    def __init__(self, data: SensorData, markings: list[LaneMarking]) -> None:
        _adopt(self, data)
        self.crossed_lane_markings = markings

    @property
    def actor(self) -> Actor:
        """LibCarla's LaneInvasionEvent::GetActor(). Lane invasion is computed
        on the client, and LibCarla (0.10.0, ue5-dev) never gives these events
        an episode, so this raises CarlaError ("trying to operate on a
        destroyed actor ...") exactly like the Python API's RuntimeError. The
        parent is the lane-invasion sensor's parent actor."""
        a = _event_actor(tsc_lane_invasion_event_get_actor, self.data)
        if a is None:
            raise CarlaError("LaneInvasionEvent: no parent actor", TSC_ERROR)
        return a

    def __repr__(self) -> str:
        return _head("LaneInvasionEvent", self) + ")"


def _sensor_callback(callback: Callable[[SensorData], object]) -> Callable[[int], None]:
    """Adapts a callback taking a SensorData to the registry's raw handles."""

    def run(data: int) -> None:
        callback(_concrete(SensorData(Handle(data))))

    return run


def _concrete(data: SensorData) -> SensorData:
    """The measurement as its own class (Image, IMUMeasurement, ...), as the
    Python API hands it to a listen() callback; a kind without one stays a
    SensorData."""
    t = data.type
    if t == SensorDataType.Image:
        return data.as_image()
    if t == SensorDataType.Lidar:
        return data.as_lidar()
    if t == SensorDataType.Gnss:
        return data.as_gnss()
    if t == SensorDataType.Imu:
        return data.as_imu()
    if t == SensorDataType.Collision:
        return data.as_collision()
    if t == SensorDataType.Radar:
        return data.as_radar()
    if t == SensorDataType.SemanticLidar:
        return data.as_semantic_lidar()
    if t == SensorDataType.LaneInvasion:
        return data.as_lane_invasion()
    if t == SensorDataType.Obstacle:
        return data.as_obstacle()
    if t == SensorDataType.DVS:
        return data.as_dvs()
    if t == SensorDataType.OpticalFlow:
        return data.as_optical_flow()
    if t == SensorDataType.CAM:
        return data.as_cam_event()
    if t == SensorDataType.CustomV2X:
        return data.as_custom_v2x_event()
    return data


class Sensor(Actor):
    def __init__(self, h: Handle) -> None:
        super().__init__(h)

    def listen(
        self, callback: Callable[[SensorData], object] | int | None = None, queue_size: Optional[int] = None
    ) -> None:
        """Starts receiving measurements.

        listen() / listen(queue_size): polling mode. Measurements are queued
        for poll() / wait_for_data(); the queue keeps at most queue_size items
        (default 64) and drops the oldest when full.

        listen(callback) / listen(callback, queue_size): callback mode, like
        the Python API. callback takes one SensorData; any return value is
        ignored. It never runs on a LibCarla thread. By default it runs on
        the program's thread: in World.tick(), World.wait_for_tick(),
        Client.apply_batch(_sync) with do_tick=True, and
        dispatch_sensor_callbacks(). With start_callback_thread() (issue #86)
        it runs on that background thread as soon as data arrives, as in the
        Python API. The queue is unbounded
        by default; pass queue_size to drop the oldest beyond that. stop(),
        destroy() through any handle of the actor, or a batch DestroyActor
        unregisters the callback.

        queue_size 0 means unbounded in both modes. Listening again replaces
        the previous stream, callback and queue (pending measurements are
        discarded). One callback per sensor actor: listening through another
        handle of the same actor replaces it too.
        """
        if isinstance(callback, int):  # listen(queue_size), positionally
            if queue_size is not None:
                raise CarlaError("listen(): queue size given twice", TSC_INVALID_ARGUMENT)
        elif callback is not None:
            _maybe_autostart()  # TYPESAFE_CARLA_CALLBACK_THREAD=1
        with _Locked():  # the callback thread (issue #86): see stop()
            if isinstance(callback, int):
                self._start(callback)
            elif callback is None:
                self._start(queue_size if queue_size is not None else 64)
            else:
                cb = _sensor_callback(callback)
                self._start(queue_size if queue_size is not None else 0)
                _register_callback(self.id, self._h, cb)

    def _start(self, queue_size: int) -> None:
        """Drops any previous callback, then replaces the stream (the caller
        registers the new callback). If LibCarla fails, no callback is left."""
        if queue_size < 0:
            raise CarlaError("queue_size must be 0 (unbounded) or positive", TSC_INVALID_ARGUMENT)
        _unregister_stream(self.id)
        _check(tsc_sensor_listen(self._h.ptr, queue_size))

    def stop(self) -> None:
        """Stops the stream. In callback mode, also unregisters the callback
        and discards the measurements it has not received yet. While the
        callback thread runs (start_callback_thread()), waits for the callback
        in progress: no callback of this stream starts once stop() returns."""
        with _Locked():
            _check(tsc_sensor_stop(self._h.ptr))
            _unregister_stream(self.id)

    def _pop(self) -> Optional[SensorData]:
        p = _pop(self._h)
        if not p:
            return None
        return SensorData(Handle(p))

    @property
    def is_listening(self) -> bool:
        out = (c_int32 * (1))()
        with _Locked():  # issue #86: a callback may listen() or stop() meanwhile
            _check(tsc_sensor_is_listening(self._h.ptr, out))
        return int(out[0]) != 0

    @property
    def has_callback(self) -> bool:
        """True in callback mode (listen(callback), not stopped or destroyed since)."""
        return _find_callback(self.id) >= 0

    @property
    def dropped_count(self) -> int:
        """Measurements dropped because a bounded queue was full."""
        out = (c_uint64 * (1))()
        with _Locked():
            _check(tsc_sensor_dropped_count(self._h.ptr, out))
        return int(out[0])

    @property
    def pending_count(self) -> int:
        """Measurements queued and not yet polled or dispatched."""
        out = (c_size_t * (1))()
        with _Locked():
            _check(tsc_sensor_pending_count(self._h.ptr, out))
        return out[0]

    def _check_polling(self, what: str) -> None:
        if self.has_callback:
            raise CarlaError(
                f"{what}: this sensor delivers to a callback; call listen() without one to poll", TSC_ERROR
            )

    def poll(self) -> Optional[SensorData]:
        """The oldest queued measurement, or None. Never blocks. Polling mode only."""
        data: Optional[SensorData] = None
        with _Locked():  # the check and the pop, against a concurrent listen(callback)
            self._check_polling("poll()")
            data = self._pop()
        return data

    def wait_for_data(self, seconds: float = 10.0) -> SensorData:
        """Blocks until a measurement arrives. Raises TimeoutError. Polling mode only."""
        self._check_polling("wait_for_data()")
        out = (c_void_p * (1))()
        # Not under _Locked: it blocks. The shim waits on its own reference to
        # the queue, so a concurrent listen() or stop() is safe.
        rc = tsc_sensor_wait_for_data(self._h.ptr, seconds, out)
        _check(rc)
        data = SensorData(Handle(out[0]))
        return data

    # Issue #33: ServerSideSensor methods. On a sensor computed on the client
    # (lane invasion; carla.ClientSideSensor in the Python API, which lacks
    # them) they raise ActorTypeError.

    def enable_for_ros(self) -> None:
        """Publishes this sensor's data on the server's ROS2 bridge (the server
        must be built with ROS2; otherwise the request does nothing)."""
        _check(tsc_sensor_enable_for_ros(self._h.ptr))

    def disable_for_ros(self) -> None:
        _check(tsc_sensor_disable_for_ros(self._h.ptr))

    def is_enabled_for_ros(self) -> bool:
        out = (c_int32 * (1))()
        _check(tsc_sensor_is_enabled_for_ros(self._h.ptr, out))
        return int(out[0]) != 0

    def listen_to_gbuffer(self, gbuffer_id: int, callback: Callable[[SensorData], object]) -> None:
        """Delivers one G-buffer texture (a GBufferTextureID) of this camera to
        callback, like listen(callback): it takes a SensorData (as_image())
        and runs at the same dispatch points, on the program's thread. Only
        RGB cameras serve G-buffers: another sensor raises CarlaError (LibCarla
        logs a warning and delivers nothing). As in LibCarla, is_listening
        becomes True. Listening to the same texture again replaces the
        callback; stop_gbuffer(), destroy() or a batch DestroyActor
        unregisters it, stop() does not. A server that does not stream
        G-buffers (CARLA 0.10.0) rejects the subscription after the client
        timeout (CarlaError) and then crashes and restarts: call it only against
        a server known to stream G-buffers."""
        cb = _sensor_callback(callback)
        id = _gbuffer_id(gbuffer_id)
        _maybe_autostart()  # TYPESAFE_CARLA_CALLBACK_THREAD=1
        with _Locked():  # the callback thread (issue #86): see stop()
            # Before listening: _register_callback's own unregister would stop the new stream.
            _unregister_stream(self.id, id)
            _check(tsc_sensor_listen_to_gbuffer(self._h.ptr, int(id), 0))
            _register_callback(self.id, self._h, cb, id)

    def is_listening_gbuffer(self, gbuffer_id: int) -> bool:
        out = (c_int32 * (1))()
        id = _gbuffer_id(gbuffer_id)
        with _Locked():
            _check(tsc_sensor_is_listening_gbuffer(self._h.ptr, int(id), out))
        return int(out[0]) != 0

    def stop_gbuffer(self, gbuffer_id: int) -> None:
        """Stops the texture's stream and drops its callback and undelivered data."""
        id = _gbuffer_id(gbuffer_id)
        with _Locked():  # the callback thread (issue #86): see stop()
            if not _unregister_stream(self.id, id):  # which stops a callback's stream
                _check(tsc_sensor_stop_gbuffer(self._h.ptr, int(id)))

    def send(self, message: CustomV2XBytes | str) -> None:
        """ServerSideSensor::Send: sends message through this custom V2X sensor
        (sensor.other.v2x_custom); the other custom V2X sensors on the same
        channel_id and in range receive it at the next tick. On any other
        server-side sensor LibCarla only logs a warning, as in the Python API.
        Raises ActorTypeError on a client-side sensor (lane invasion), also
        with a LibCarla without V2X (CARLA 0.10.0); there, any other sensor
        raises CarlaError ("... is not available in LibCarla 0.10.0").
        A str sends its first 100 bytes (CustomV2XBytes.set_string)."""
        from .v2x import _Sensor__send

        _Sensor__send(self, message)


def _gbuffer_id(gbuffer_id: int) -> int:
    if gbuffer_id < 0 or gbuffer_id >= TSC_GBUFFER_TEXTURE_COUNT:
        raise CarlaError(f"G-buffer texture id {gbuffer_id} is not a GBufferTextureID", TSC_INVALID_ARGUMENT)
    return gbuffer_id


# The Python API's carla.ServerSideSensor (sensors the server simulates),
# carla.ClientSideSensor (sensors LibCarla computes on the client) and
# carla.LaneInvasionSensor (the only client-side one) are Sensor subclasses;
# here they are all the same type as Sensor. The ServerSideSensor methods
# (enable_for_ros, listen_to_gbuffer, ...) raise ActorTypeError on a
# client-side sensor.
ServerSideSensor = Sensor
ClientSideSensor = Sensor
LaneInvasionSensor = Sensor


def _Actor__is_sensor(self: Actor) -> bool:
    return int(tsc_handle_kind(self._h.ptr)) == TSC_KIND_SENSOR


def _Actor__as_sensor(self: Actor) -> Sensor:
    """Checked conversion. Raises ActorTypeError if this actor is not a sensor."""
    out = (c_void_p * (1))()
    _check(tsc_actor_as_sensor(self._h.ptr, out))
    return Sensor(Handle(out[0]))
