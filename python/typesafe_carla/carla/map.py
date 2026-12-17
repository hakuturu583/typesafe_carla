# Map and waypoints (OpenDRIVE road network queries).


from __future__ import annotations

from collections.abc import Callable
from ctypes import (
    Array,
    Structure,
    c_double,
    c_int32,
    c_size_t,
    c_void_p,
)
from typing import TYPE_CHECKING, ClassVar, Optional, TypeVar

from ._enum import _Enum, _finish
from ._ffi import (
    CBoundingBox,
    CGeoLocation,
    CGeoProjection,
    CLandmark,
    CLaneMarking,
    CLaneValidity,
    CString,
    CTransform,
    CVector3D,
    CWaypointInfo,
    Handle,
    copy_string,
    take_string,
    tsc_junction_get_bounding_box,
    tsc_junction_get_id,
    tsc_junction_get_waypoints,
    tsc_landmark_free,
    tsc_landmark_get_h_offset,
    tsc_landmark_get_lane_validities,
    tsc_landmark_get_pitch,
    tsc_landmark_get_roll,
    tsc_landmark_get_waypoint,
    tsc_landmark_is_dynamic,
    tsc_landmark_list_get,
    tsc_landmark_list_get_landmark,
    tsc_landmark_list_size,
    tsc_map_cook_in_memory_map,
    tsc_map_generate_waypoints,
    tsc_map_geolocation_to_transform,
    tsc_map_get_all_landmarks,
    tsc_map_get_crosswalks,
    tsc_map_get_geoprojection,
    tsc_map_get_georeference,
    tsc_map_get_landmark_group,
    tsc_map_get_landmarks_from_id,
    tsc_map_get_landmarks_of_type,
    tsc_map_get_name,
    tsc_map_get_spawn_points,
    tsc_map_get_topology,
    tsc_map_get_waypoint,
    tsc_map_get_waypoint_xodr,
    tsc_map_new_from_opendrive,
    tsc_map_save_to_disk,
    tsc_map_to_opendrive,
    tsc_map_transform_to_geolocation,
    tsc_waypoint_get_info,
    tsc_waypoint_get_junction,
    tsc_waypoint_get_landmarks,
    tsc_waypoint_get_landmarks_of_type,
    tsc_waypoint_get_lane_change,
    tsc_waypoint_get_left_lane,
    tsc_waypoint_get_left_lane_marking,
    tsc_waypoint_get_right_lane,
    tsc_waypoint_get_right_lane_marking,
    tsc_waypoint_is_rht,
    tsc_waypoint_list_get,
    tsc_waypoint_list_size,
    tsc_waypoint_next,
    tsc_waypoint_next_until_lane_end,
    tsc_waypoint_previous,
    tsc_waypoint_previous_until_lane_start,
)
from ._rt import _cobj, _cstr
from .errors import _check
from .geo import GeoLocation, GeoProjection, _projection_from_c, _projection_ptr
from .geometry import BoundingBox, Location, Transform, Vector3D, _location_ref
from .lane_marking import LaneMarking

if TYPE_CHECKING:
    from .road import Lane, LaneSection, Road


_C = TypeVar("_C", bound=Structure)


@_finish
class LaneType(_Enum):
    """OpenDRIVE lane types (bit flags, as carla.LaneType)."""

    NONE = 0x1
    Driving = 0x1 << 1
    Stop = 0x1 << 2
    Shoulder = 0x1 << 3
    Biking = 0x1 << 4
    Sidewalk = 0x1 << 5
    Border = 0x1 << 6
    Restricted = 0x1 << 7
    Parking = 0x1 << 8
    Bidirectional = 0x1 << 9
    Median = 0x1 << 10
    Special1 = 0x1 << 11
    Special2 = 0x1 << 12
    Special3 = 0x1 << 13
    RoadWorks = 0x1 << 14
    Tram = 0x1 << 15
    Rail = 0x1 << 16
    Entry = 0x1 << 17
    Exit = 0x1 << 18
    OffRamp = 0x1 << 19
    OnRamp = 0x1 << 20
    Any = -2


class Waypoint:
    """A point on a lane. The info fields are read once, when it is created."""

    _h: Handle
    _info: CWaypointInfo
    __slots__ = ("_h", "_info")

    def __init__(self, h: Handle) -> None:
        self._h = h
        out = (CWaypointInfo * (1))()
        _check(tsc_waypoint_get_info(h.ptr, out))
        self._info = out[0]

    @property
    def id(self) -> int:
        return int(self._info.id)

    @property
    def transform(self) -> Transform:
        return Transform._from_c(self._info.transform)

    @property
    def road_id(self) -> int:
        return int(self._info.road_id)

    @property
    def section_id(self) -> int:
        return int(self._info.section_id)

    @property
    def lane_id(self) -> int:
        return int(self._info.lane_id)

    @property
    def s(self) -> float:
        return self._info.s

    @property
    def is_junction(self) -> bool:
        return int(self._info.is_junction) != 0

    @property
    def junction_id(self) -> int:
        return int(self._info.junction_id)

    @property
    def lane_width(self) -> float:
        return self._info.lane_width

    @property
    def lane_type(self) -> int:
        """A LaneType value."""
        return int(self._info.lane_type)

    def next(self, distance: float) -> list[Waypoint]:
        return _waypoints(tsc_waypoint_next, self._h.ptr, distance)

    def previous(self, distance: float) -> list[Waypoint]:
        return _waypoints(tsc_waypoint_previous, self._h.ptr, distance)

    def next_until_lane_end(self, distance: float) -> list[Waypoint]:
        return _waypoints(tsc_waypoint_next_until_lane_end, self._h.ptr, distance)

    def previous_until_lane_start(self, distance: float) -> list[Waypoint]:
        return _waypoints(tsc_waypoint_previous_until_lane_start, self._h.ptr, distance)

    def get_left_lane(self) -> Optional[Waypoint]:
        out = (c_void_p * (1))()
        _check(tsc_waypoint_get_left_lane(self._h.ptr, out))
        return _waypoint_or_none(out[0])

    def get_right_lane(self) -> Optional[Waypoint]:
        out = (c_void_p * (1))()
        _check(tsc_waypoint_get_right_lane(self._h.ptr, out))
        return _waypoint_or_none(out[0])

    @property
    def is_intersection(self) -> bool:
        """Deprecated alias of is_junction (as in the Python API)."""
        return self.is_junction

    @property
    def is_rht(self) -> bool:
        """Right-hand traffic (always True with CARLA 0.10.0, which has no
        left-hand traffic)."""
        return _get_bool(tsc_waypoint_is_rht, self._h.ptr)

    @property
    def lane_change(self) -> int:
        """The lane changes allowed here: a LaneChange value."""
        return _get_int(tsc_waypoint_get_lane_change, self._h.ptr)

    @property
    def left_lane_marking(self) -> Optional[LaneMarking]:
        return _lane_marking(tsc_waypoint_get_left_lane_marking, self._h.ptr)

    @property
    def right_lane_marking(self) -> Optional[LaneMarking]:
        return _lane_marking(tsc_waypoint_get_right_lane_marking, self._h.ptr)

    def __repr__(self) -> str:
        return f"Waypoint({self.transform})"

    def get_landmarks(self, distance: float, stop_at_junction: bool = False) -> list[Landmark]:
        """Landmarks up to `distance` meters ahead on this lane."""
        out = (c_void_p * (1))()
        _check(tsc_waypoint_get_landmarks(self._h.ptr, distance, int(int(stop_at_junction)), out))
        return _take_landmarks(out[0])

    def get_landmarks_of_type(
        self, distance: float, landmark_type: str, stop_at_junction: bool = False
    ) -> list[Landmark]:
        """Landmarks of an OpenDRIVE type (see LandmarkType) up to `distance`
        meters ahead. (The Python API calls the second parameter `type`, a
        name Codon 0.19 cannot use for a parameter here; as in
        Map.get_all_landmarks_of_type, pass it by position.)"""
        out = (c_void_p * (1))()
        _check(
            tsc_waypoint_get_landmarks_of_type(
                self._h.ptr, distance, *_cstr(landmark_type), int(int(stop_at_junction)), out
            )
        )
        return _take_landmarks(out[0])

    def get_junction(self) -> Optional[Junction]:
        """The junction this waypoint is in, or None."""
        out = (c_void_p * (1))()
        _check(tsc_waypoint_get_junction(self._h.ptr, out))
        if not out[0]:
            return None
        return Junction(Handle(out[0]))

    def get_road(self) -> Optional[Road]:
        from .road import _Waypoint__get_road

        return _Waypoint__get_road(self)

    def get_lane(self) -> Optional[Lane]:
        from .road import _Waypoint__get_lane

        return _Waypoint__get_lane(self)


def _get_int(fn: Callable[..., int], h: _cobj) -> int:
    out = (c_int32 * (1))()
    _check(fn(h, out))
    return int(out[0])


def _get_bool(fn: Callable[..., int], h: _cobj) -> bool:
    return _get_int(fn, h) != 0


def _get_float(fn: Callable[..., int], h: _cobj) -> float:
    out = (c_double * (1))()
    _check(fn(h, out))
    return out[0]


def _lane_marking(fn: Callable[..., int], h: _cobj) -> Optional[LaneMarking]:
    """Calls a tsc_waypoint_get_*_lane_marking(handle, has_value, out) function."""
    has_value = (c_int32 * (1))()
    out = (CLaneMarking * (1))()
    _check(fn(h, has_value, out))
    if int(has_value[0]) == 0:
        return None
    return LaneMarking._from_c(out[0])


def _waypoint_or_none(ptr: _cobj) -> Optional[Waypoint]:
    if not ptr:
        return None
    return Waypoint(Handle(ptr))


def _waypoints(fn: Callable[..., int], h: _cobj, *args: object) -> list[Waypoint]:
    """Calls a tsc_*(handle, args..., out) waypoint-list function."""
    out = (c_void_p * (1))()
    _check(fn(h, *args, out))
    return _take_list(out[0])


def _read_buffer(fn: Callable[..., int], h: _cobj, T: type[_C], guess: int = 0) -> tuple[Array[_C], int]:
    """Calls a two-call tsc_*(handle, buf, capacity, out_count) function with a
    `guess`-sized buffer, and again only if that was too small: (buf, count)."""
    n = guess
    count = (c_size_t * (1))()
    buf = (T * (n if n > 0 else 1))()
    _check(fn(h, buf, n, count))
    if count[0] > n:
        n = int(count[0])
        buf = (T * n)()
        _check(fn(h, buf, n, count))
    return buf, min(n, int(count[0]))


def _take_list(ptr: _cobj) -> list[Waypoint]:
    """Copies a native waypoint list into a list and releases it."""
    h = Handle(ptr)
    n = tsc_waypoint_list_size(h.ptr)
    result: list[Waypoint] = []
    out = (c_void_p * (1))()
    for i in range(n):
        _check(tsc_waypoint_list_get(h.ptr, i, out))
        result.append(Waypoint(Handle(out[0])))
    h.release()
    return result


class Map:
    _h: Handle
    __slots__ = ("_h",)

    @classmethod
    def _from_handle(cls, h: Handle) -> Map:
        m = cls.__new__(cls)
        m._h = h
        return m

    def __init__(self, name: str, xodr_content: str) -> None:
        """carla.Map(name, xodr_content): a map built client-side from an
        OpenDRIVE document, without a server (no recommended spawn points).
        Raises CarlaError when the document does not parse."""
        out = (c_void_p * (1))()
        _check(tsc_map_new_from_opendrive(*_cstr(name), *_cstr(xodr_content), out))
        self._h = Handle(out[0])

    @property
    def name(self) -> str:
        out = (CString * (1))()
        _check(tsc_map_get_name(self._h.ptr, out))
        return take_string(out)

    def to_opendrive(self) -> str:
        out = (CString * (1))()
        _check(tsc_map_to_opendrive(self._h.ptr, out))
        return take_string(out)

    def get_spawn_points(self) -> list[Transform]:
        buf, n = _read_buffer(tsc_map_get_spawn_points, self._h.ptr, CTransform)
        return [Transform._from_c(buf[i]) for i in range(n)]

    def get_waypoint(
        self, location: Vector3D, project_to_road: bool = True, lane_type: int = 2
    ) -> Optional[Waypoint]:  # LaneType.Driving
        """None when no lane of `lane_type` matches.

        location: Location (a Vector3D is accepted as in the Python API)."""
        loc = (CVector3D * (1))()
        loc[0] = _location_ref(
            location, "[tsc-compat] a Vector3D passed as a Location to Map.get_waypoint"
        )._to_c()
        out = (c_void_p * (1))()
        _check(tsc_map_get_waypoint(self._h.ptr, loc, int(int(project_to_road)), int(lane_type), out))
        return _waypoint_or_none(out[0])

    def generate_waypoints(self, distance: float) -> list[Waypoint]:
        return _waypoints(tsc_map_generate_waypoints, self._h.ptr, distance)

    def __repr__(self) -> str:
        return f"Map(name={self.name})"

    def get_topology(self) -> list[tuple[Waypoint, Waypoint]]:
        """(begin, end) waypoint pairs of every lane segment of the road network."""
        out = (c_void_p * (1))()
        _check(tsc_map_get_topology(self._h.ptr, out))
        return _pairs(out[0])

    def get_crosswalks(self) -> list[Location]:
        """Crosswalk polygon corners (each polygon repeats its first point)."""
        # Computing the zones walks the whole road network, so guess a buffer
        # size and only call again when it was too small.
        buf, n = _read_buffer(tsc_map_get_crosswalks, self._h.ptr, CVector3D, 256)
        return [Location._from_c(buf[i]) for i in range(n)]

    def get_all_landmarks(self) -> list[Landmark]:
        out = (c_void_p * (1))()
        _check(tsc_map_get_all_landmarks(self._h.ptr, out))
        return _take_landmarks(out[0])

    def get_all_landmarks_of_type(self, landmark_type: str) -> list[Landmark]:
        """Landmarks of an OpenDRIVE signal type, e.g. "206" (stop sign)."""
        out = (c_void_p * (1))()
        _check(tsc_map_get_landmarks_of_type(self._h.ptr, *_cstr(landmark_type), out))
        return _take_landmarks(out[0])

    # Issue #22: geo-reference, XODR waypoints, landmark lookups, map files.

    def get_georeference(self) -> GeoLocation:
        out = (CGeoLocation * (1))()
        _check(tsc_map_get_georeference(self._h.ptr, out))
        return GeoLocation._from_c(out[0])

    def get_geoprojection(self) -> GeoProjection:
        """The map's projection: a GeoProjectionTM, GeoProjectionUTM,
        GeoProjectionWebMerc or GeoProjectionLCC2SP (tell them apart with
        isinstance). Raises CarlaError with a LibCarla without geo projections
        (CARLA 0.10.0)."""
        out = (CGeoProjection * (1))()
        _check(tsc_map_get_geoprojection(self._h.ptr, out))
        return _projection_from_c(out[0])

    def transform_to_geolocation(
        self, location: Vector3D, projection: Optional[GeoProjection] = None
    ) -> GeoLocation:
        """location: Location (a Vector3D is accepted as in the Python API).
        An explicit projection needs CARLA ue5-dev."""
        loc = (CVector3D * (1))()
        loc[0] = _location_ref(
            location, "[tsc-compat] a Vector3D passed as a Location to Map.transform_to_geolocation"
        )._to_c()
        out = (CGeoLocation * (1))()
        _check(tsc_map_transform_to_geolocation(self._h.ptr, loc, _projection_ptr(projection), out))
        return GeoLocation._from_c(out[0])

    def geolocation_to_transform(
        self, geo_location: GeoLocation, projection: Optional[GeoProjection] = None
    ) -> Location:
        """The inverse of transform_to_geolocation (needs CARLA ue5-dev)."""
        geo = (CGeoLocation * (1))()
        geo[0] = geo_location._to_c()
        out = (CVector3D * (1))()
        _check(tsc_map_geolocation_to_transform(self._h.ptr, geo, _projection_ptr(projection), out))
        return Location._from_c(out[0])

    def get_waypoint_xodr(self, road_id: int, lane_id: int, s: float) -> Optional[Waypoint]:
        """The waypoint at OpenDRIVE (road_id, lane_id, s), or None when there
        is no such lane."""
        if not (0 <= road_id <= 0xFFFFFFFF and -0x80000000 <= lane_id <= 0x7FFFFFFF):
            return None  # not an OpenDRIVE road / lane id
        out = (c_void_p * (1))()
        _check(tsc_map_get_waypoint_xodr(self._h.ptr, int(road_id), int(lane_id), s, out))
        return _waypoint_or_none(out[0])

    def get_all_landmarks_from_id(self, opendrive_id: str) -> list[Landmark]:
        out = (c_void_p * (1))()
        _check(tsc_map_get_landmarks_from_id(self._h.ptr, *_cstr(opendrive_id), out))
        return _take_landmarks(out[0])

    def get_landmark_group(self, landmark: Landmark) -> list[Landmark]:
        """The landmarks of the controllers of `landmark` (empty if it has none)."""
        out = (c_void_p * (1))()
        _check(tsc_map_get_landmark_group(self._h.ptr, landmark._h.ptr, out))
        return _take_landmarks(out[0])

    def cook_in_memory_map(self, path: str = "") -> None:
        """Writes the Traffic Manager's binary map to `path` (default: the map
        name + ".bin"). Like LibCarla, a file that cannot be opened is only logged."""
        _check(tsc_map_cook_in_memory_map(self._h.ptr, *_cstr(path)))

    def save_to_disk(self, path: str = "") -> None:
        """Writes the OpenDRIVE file to `path` (".xodr" replaces another
        extension; default: the map name). Raises CarlaError if it cannot be written."""
        _check(tsc_map_save_to_disk(self._h.ptr, *_cstr(path)))

    def get_roads(self) -> list[Road]:
        from .road import _Map__get_roads

        return _Map__get_roads(self)

    def get_road(self, road_id: int) -> Optional[Road]:
        """None when the map has no such road."""
        from .road import _Map__get_road

        return _Map__get_road(self, road_id)

    def get_lane_section(self, road_id: int, section_id: int) -> Optional[LaneSection]:
        from .road import _Map__get_lane_section

        return _Map__get_lane_section(self, road_id, section_id)

    def get_lane(self, road_id: int, section_id: int, lane_id: int) -> Optional[Lane]:
        from .road import _Map__get_lane

        return _Map__get_lane(self, road_id, section_id, lane_id)

    def get_junctions(self) -> list[Junction]:
        from .road import _Map__get_junctions

        return _Map__get_junctions(self)

    def get_junction_by_id(self, junction_id: int) -> Optional[Junction]:
        from .road import _Map__get_junction_by_id

        return _Map__get_junction_by_id(self, junction_id)


def _pairs(ptr: _cobj) -> list[tuple[Waypoint, Waypoint]]:
    flat = _take_list(ptr)
    return [(flat[i], flat[i + 1]) for i in range(0, len(flat) - 1, 2)]


class Junction:
    _h: Handle
    __slots__ = ("_h",)

    def __init__(self, h: Handle) -> None:
        self._h = h

    @property
    def id(self) -> int:
        out = (c_int32 * (1))()
        _check(tsc_junction_get_id(self._h.ptr, out))
        return int(out[0])

    @property
    def bounding_box(self) -> BoundingBox:
        out = (CBoundingBox * (1))()
        _check(tsc_junction_get_bounding_box(self._h.ptr, out))
        return BoundingBox._from_c(out[0])

    def get_waypoints(self, lane_type: int = 2) -> list[tuple[Waypoint, Waypoint]]:  # LaneType.Driving
        """(entry, exit) waypoint pairs of the lanes through the junction."""
        out = (c_void_p * (1))()
        _check(tsc_junction_get_waypoints(self._h.ptr, int(lane_type), out))
        return _pairs(out[0])

    def __repr__(self) -> str:
        return f"Junction(id={self.id})"

    def get_connecting_roads(self) -> list[Road]:
        """The roads inside the junction."""
        from .road import _Junction__get_connecting_roads

        return _Junction__get_connecting_roads(self)

    def get_adjacent_roads(self) -> list[Road]:
        """The roads leading into or out of the junction."""
        from .road import _Junction__get_adjacent_roads

        return _Junction__get_adjacent_roads(self)

    def get_entry_lanes(self, lane_type: int = 2) -> list[Lane]:
        from .road import _Junction__get_entry_lanes

        return _Junction__get_entry_lanes(self, lane_type)

    def get_exit_lanes(self, lane_type: int = 2) -> list[Lane]:
        from .road import _Junction__get_exit_lanes

        return _Junction__get_exit_lanes(self, lane_type)

    def get_entry_waypoints(self, lane_type: int = 2) -> list[Waypoint]:
        from .road import _Junction__get_entry_waypoints

        return _Junction__get_entry_waypoints(self, lane_type)

    def get_exit_waypoints(self, lane_type: int = 2) -> list[Waypoint]:
        from .road import _Junction__get_exit_waypoints

        return _Junction__get_exit_waypoints(self, lane_type)


@_finish
class LandmarkOrientation(_Enum):
    """carla.LandmarkOrientation: the road direction a landmark faces."""

    Positive = 0
    Negative = 1
    Both = 2


class LandmarkType:
    """carla.LandmarkType: OpenDRIVE signal types (the `type` strings of
    common German traffic signs, as LibCarla's road::SignalType)."""

    Danger: ClassVar[str] = "101"
    LanesMerging: ClassVar[str] = "121"
    CautionPedestrian: ClassVar[str] = "133"
    CautionBicycle: ClassVar[str] = "138"
    LevelCrossing: ClassVar[str] = "150"
    StopSign: ClassVar[str] = "206"
    YieldSign: ClassVar[str] = "205"
    MandatoryTurnDirection: ClassVar[str] = "209"
    MandatoryLeftRightDirection: ClassVar[str] = "211"
    TwoChoiceTurnDirection: ClassVar[str] = "214"
    Roundabout: ClassVar[str] = "215"
    PassRightLeft: ClassVar[str] = "222"
    AccessForbidden: ClassVar[str] = "250"
    AccessForbiddenMotorvehicles: ClassVar[str] = "251"
    AccessForbiddenTrucks: ClassVar[str] = "253"
    AccessForbiddenBicycle: ClassVar[str] = "254"
    AccessForbiddenWeight: ClassVar[str] = "263"
    AccessForbiddenWidth: ClassVar[str] = "264"
    AccessForbiddenHeight: ClassVar[str] = "265"
    AccessForbiddenWrongDirection: ClassVar[str] = "267"
    ForbiddenUTurn: ClassVar[str] = "272"
    MaximumSpeed: ClassVar[str] = "274"
    ForbiddenOvertakingMotorvehicles: ClassVar[str] = "276"
    ForbiddenOvertakingTrucks: ClassVar[str] = "277"
    AbsoluteNoStop: ClassVar[str] = "283"
    RestrictedStop: ClassVar[str] = "286"
    HasWayNextIntersection: ClassVar[str] = "301"
    PriorityWay: ClassVar[str] = "306"
    PriorityWayEnd: ClassVar[str] = "307"
    CityBegin: ClassVar[str] = "310"
    CityEnd: ClassVar[str] = "311"
    Highway: ClassVar[str] = "330"
    DeadEnd: ClassVar[str] = "357"
    RecomendedSpeed: ClassVar[str] = "380"
    RecomendedSpeedEnd: ClassVar[str] = "381"


class Landmark:
    """An OpenDRIVE signal or object. The fields are copied when it is
    created; the properties below ask LibCarla's landmark."""

    _h: Handle
    id: str
    name: str
    type: str
    sub_type: str
    country: str
    unit: str
    text: str
    road_id: int
    orientation: int
    s: float
    t: float
    distance: float
    z_offset: float
    value: float
    height: float
    width: float
    _transform: Transform
    __slots__ = (
        "_h",
        "id",
        "name",
        "type",
        "sub_type",
        "country",
        "unit",
        "text",
        "road_id",
        "orientation",
        "s",
        "t",
        "distance",
        "z_offset",
        "value",
        "height",
        "width",
        "_transform",
    )

    def __init__(self, c: CLandmark, h: Handle) -> None:
        self._h = h
        self.id = copy_string(c.id)
        self.name = copy_string(c.name)
        self.type = copy_string(c.type)
        self.sub_type = copy_string(c.sub_type)
        self.country = copy_string(c.country)
        self.unit = copy_string(c.unit)
        self.text = copy_string(c.text)
        self.road_id = int(c.road_id)
        self.orientation = int(c.orientation)
        self.s = c.s
        self.t = c.t
        self.distance = c.distance
        self.z_offset = c.z_offset
        self.value = c.value
        self.height = c.height
        self.width = c.width
        self._transform = Transform._from_c(c.transform)

    @property
    def transform(self) -> Transform:
        """A copy, as the Python API's getter returns a value."""
        return self._transform._copy()

    @property
    def h_offset(self) -> float:
        return _get_float(tsc_landmark_get_h_offset, self._h.ptr)

    @property
    def pitch(self) -> float:
        return _get_float(tsc_landmark_get_pitch, self._h.ptr)

    @property
    def roll(self) -> float:
        return _get_float(tsc_landmark_get_roll, self._h.ptr)

    @property
    def is_dynamic(self) -> bool:
        return _get_bool(tsc_landmark_is_dynamic, self._h.ptr)

    @property
    def waypoint(self) -> Optional[Waypoint]:
        """The waypoint the landmark applies at: set for landmarks from
        Waypoint.get_landmarks*, None for those from Map.get_all_landmarks*."""
        out = (c_void_p * (1))()
        _check(tsc_landmark_get_waypoint(self._h.ptr, out))
        return _waypoint_or_none(out[0])

    def get_lane_validities(self) -> list[tuple[int, int]]:
        """(from_lane, to_lane) lane id ranges the landmark applies to."""
        buf, n = _read_buffer(tsc_landmark_get_lane_validities, self._h.ptr, CLaneValidity)
        return [(int(buf[i].from_lane), int(buf[i].to_lane)) for i in range(n)]

    def __repr__(self) -> str:
        return (
            f"Landmark(id={self.id}, name={self.name}, type={self.type}, road_id={self.road_id}, s={self.s})"
        )


def _take_landmarks(ptr: _cobj) -> list[Landmark]:
    """Copies a native landmark list into a Codon list and releases it."""
    h = Handle(ptr)
    n = tsc_landmark_list_size(h.ptr)
    out = (CLandmark * (1))()
    one = (c_void_p * (1))()
    result = []
    for i in range(n):
        _check(tsc_landmark_list_get_landmark(h.ptr, i, one))
        lm = Handle(one[0])
        _check(tsc_landmark_list_get(h.ptr, i, out))
        result.append(Landmark(out[0], lm))
        tsc_landmark_free(out)
    h.release()
    return result
