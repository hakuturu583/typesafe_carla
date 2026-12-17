# V2X (issue #42): Sensor.send and the CAM / custom V2X measurements of
# LibCarla ue5-dev's sensor.other.v2x and sensor.other.v2x_custom.
#
#     cam = world.spawn_actor(lib.find("sensor.other.v2x"), t, attach_to=car).as_sensor()
#     event = cam.wait_for_data(1.0).as_cam_event()
#     for message in event:                 # CAMMessage
#         cam_t = message.get()             # typed CAM
#         print(message.power, cam_t.header.station_id, cam_t.reference_position.latitude)
#         print(cam_t["Message"]["Header"]["Station ID"])  # the Python API's dict keys
#
#     radio = world.spawn_actor(lib.find("sensor.other.v2x_custom"), t, attach_to=car).as_sensor()
#     payload = carla.CustomV2XBytes()
#     payload.set_string("hello")
#     radio.send(payload)                   # or radio.send("hello")
#
# Built against a LibCarla without V2X (CARLA 0.10.0), send() and the
# as_*_event() conversions raise CarlaError ("... is not available in LibCarla
# 0.10.0") after their argument checks (send() on the client-side
# lane-invasion sensor is still ActorTypeError); CustomV2XBytes is a plain
# value and works everywhere.
#
# The Python API's CAMMessage.get() returns a nested dict whose enumerations
# are display strings ("Passenger Car"). Here get() returns a typed CAM with
# the same content (plus the altitude, which the Python API leaves out): the
# ETSI ITS containers of LibCarla's LibITS.h, with snake_case field names,
# raw ETSI codes and units (latitude in 0.1 microdegrees, speed in cm/s, ...)
# and Optional for the optional fields and containers. It also takes the dict's
# literal keys (issue #85; see the end of this file).


from __future__ import annotations

import builtins
from collections.abc import Callable, Iterator, Sequence
from ctypes import Array, Structure, c_size_t, c_uint8, memmove, memset
from typing import TYPE_CHECKING, Any, ClassVar, Generic, Literal, Optional, TypeVar, overload

from ._carla_ref import carla_api_missing_in
from ._ffi import (
    TSC_CAM_HF_BASIC_VEHICLE,
    TSC_CAM_HF_RSU,
    TSC_CAM_MAX_PATH_POINTS,
    TSC_CAM_MAX_PROTECTED_ZONES,
    TSC_CUSTOM_V2X_MAX_DATA_SIZE,
    TSC_INVALID_ARGUMENT,
    CCamBasicVehicleHf,
    CCamMessage,
    CCustomV2XData,
    CItsHeader,
    CItsPathPoint,
    CItsProtectedZone,
    CItsReferencePosition,
    CItsValue,
    tsc_cam_event_get_message,
    tsc_cam_event_get_message_count,
    tsc_cam_event_get_path_history,
    tsc_cam_event_get_protected_zones,
    tsc_custom_v2x_event_get_message,
    tsc_custom_v2x_event_get_message_count,
    tsc_sensor_send,
)
from ._fmt import fmt_f32
from ._rt import _cobj
from .errors import CarlaError, _check, _normalize_index, _u8
from .map import _read_buffer
from .sensor import SensorData, _adopt, _Measurement

if TYPE_CHECKING:
    from .sensor import Sensor

_T = TypeVar("_T")
_S = TypeVar("_S", bound=Structure)
_M = TypeVar("_M")


class ItsPduHeader:
    """ITS PDU header (ItsPduHeader). The Python API's "Header" dict."""

    protocol_version: int
    message_id: int  # 0 custom, 2 CAM (the Python API gives "CUSTOM", "CAM", ...)
    station_id: int
    __slots__ = ("protocol_version", "message_id", "station_id")

    def __init__(self, protocol_version: int = 0, message_id: int = 0, station_id: int = 0) -> None:
        self.protocol_version = protocol_version
        self.message_id = message_id
        self.station_id = station_id

    @staticmethod
    def _from_c(c: CItsHeader) -> ItsPduHeader:
        return ItsPduHeader(c.protocol_version, c.message_id, c.station_id)

    def __repr__(self) -> str:
        return (
            f"ItsPduHeader(protocol_version={self.protocol_version}, "
            f"message_id={self.message_id}, station_id={self.station_id})"
        )

    @overload
    def __getitem__(self, key: Literal["Protocol Version"]) -> int: ...
    @overload
    def __getitem__(self, key: Literal["Message ID"]) -> str: ...
    @overload
    def __getitem__(self, key: Literal["Station ID"]) -> int: ...
    def __getitem__(self, key: str) -> object:
        if key == "Protocol Version":
            return self.protocol_version
        elif key == "Message ID":
            return _name(_MESSAGE_IDS(), self.message_id, "Not Found")
        elif key == "Station ID":
            return self.station_id
        raise _unknown_key('ItsPduHeader ("Header")', key, '"Protocol Version", "Message ID", "Station ID"')


class ValueConfidence:
    """A value with its ETSI confidence code (the Python API's {"Value",
    "Confidence"} dicts; its confidences are display strings)."""

    value: int
    confidence: int
    __slots__ = ("value", "confidence")

    def __init__(self, value: int = 0, confidence: int = 0) -> None:
        self.value = value
        self.confidence = confidence

    @staticmethod
    def _from_c(c: CItsValue) -> ValueConfidence:
        return ValueConfidence(c.value, c.confidence)

    def __repr__(self) -> str:
        return f"ValueConfidence(value={self.value}, confidence={self.confidence})"


class ReferencePosition:
    """ReferencePosition of the basic container."""

    latitude: int  # 0.1 microdegree
    longitude: int  # 0.1 microdegree
    semi_major_confidence: int
    semi_minor_confidence: int
    semi_major_orientation: int
    altitude: ValueConfidence  # cm, AltitudeConfidence
    __slots__ = (
        "latitude",
        "longitude",
        "semi_major_confidence",
        "semi_minor_confidence",
        "semi_major_orientation",
        "altitude",
    )

    def __init__(self, c: CItsReferencePosition) -> None:
        self.latitude = c.latitude
        self.longitude = c.longitude
        self.semi_major_confidence = c.semi_major_confidence
        self.semi_minor_confidence = c.semi_minor_confidence
        self.semi_major_orientation = c.semi_major_orientation
        self.altitude = ValueConfidence._from_c(c.altitude)

    def __repr__(self) -> str:
        return (
            f"ReferencePosition(latitude={self.latitude}, longitude={self.longitude}, "
            f"altitude={self.altitude.value})"
        )

    @overload
    def __getitem__(self, key: Literal["Latitude"]) -> int: ...
    @overload
    def __getitem__(self, key: Literal["Longitude"]) -> int: ...
    @overload
    def __getitem__(self, key: Literal["Position Confidence Eliipse"]) -> _PositionConfidenceEllipse: ...
    def __getitem__(self, key: str) -> object:
        if key == "Latitude":
            return self.latitude
        elif key == "Longitude":
            return self.longitude
        elif key == "Position Confidence Eliipse":
            return _PositionConfidenceEllipse(self)
        raise _unknown_key(
            'ReferencePosition ("Reference Position")',
            key,
            '"Latitude", "Longitude", "Position Confidence Eliipse"; the altitude is .altitude',
        )


def _opt(flag: int, value: _T) -> Optional[_T]:
    if int(flag) != 0:
        return value
    return None


def _opt_value(flag: int, c: CItsValue) -> Optional[ValueConfidence]:
    """_opt that converts only a present value."""
    if int(flag) != 0:
        return ValueConfidence._from_c(c)
    return None


class CenDsrcTollingZone:
    protected_zone_latitude: int
    protected_zone_longitude: int
    cen_dsrc_tolling_zone_id: Optional[int]
    __slots__ = ("protected_zone_latitude", "protected_zone_longitude", "cen_dsrc_tolling_zone_id")

    def __init__(self, latitude: int, longitude: int, zone_id: Optional[int]) -> None:
        self.protected_zone_latitude = latitude
        self.protected_zone_longitude = longitude
        self.cen_dsrc_tolling_zone_id = zone_id

    @overload
    def __getitem__(self, key: Literal["Protected Zone Latitude"]) -> int: ...
    @overload
    def __getitem__(self, key: Literal["Protected Zone Longitude"]) -> int: ...
    @overload
    def __getitem__(self, key: Literal["Cen DSRC Tolling Zone ID"]) -> int: ...
    def __getitem__(self, key: str) -> object:
        if key == "Protected Zone Latitude":
            return self.protected_zone_latitude
        elif key == "Protected Zone Longitude":
            return self.protected_zone_longitude
        elif key == "Cen DSRC Tolling Zone ID":
            return _required(self.cen_dsrc_tolling_zone_id, key)
        raise _unknown_key(
            'CenDsrcTollingZone ("Cen DSRC Tolling Zone")',
            key,
            '"Protected Zone Latitude", "Protected Zone Longitude", "Cen DSRC Tolling Zone ID"',
        )


class BasicVehicleContainerHighFrequency:
    """The high-frequency container of a vehicle's CAM."""

    heading: ValueConfidence  # 0.1 degree from north
    speed: ValueConfidence  # cm/s
    drive_direction: int  # 0 forward, 1 backward
    vehicle_length: ValueConfidence  # 0.1 m; confidence: VehicleLengthConfidenceIndication
    vehicle_width: int  # 0.1 m
    longitudinal_acceleration: ValueConfidence  # 0.1 m/s^2
    curvature: ValueConfidence
    curvature_calculation_mode: int
    yaw_rate: ValueConfidence  # 0.01 degree/s
    acceleration_control: Optional[int]  # bit string
    lane_position: Optional[int]
    steering_wheel_angle: Optional[ValueConfidence]
    lateral_acceleration: Optional[ValueConfidence]
    vertical_acceleration: Optional[ValueConfidence]
    performance_class: Optional[int]
    cen_dsrc_tolling_zone: Optional[CenDsrcTollingZone]
    __slots__ = (
        "heading",
        "speed",
        "drive_direction",
        "vehicle_length",
        "vehicle_width",
        "longitudinal_acceleration",
        "curvature",
        "curvature_calculation_mode",
        "yaw_rate",
        "acceleration_control",
        "lane_position",
        "steering_wheel_angle",
        "lateral_acceleration",
        "vertical_acceleration",
        "performance_class",
        "cen_dsrc_tolling_zone",
    )

    def __init__(self, c: CCamBasicVehicleHf) -> None:
        self.heading = ValueConfidence._from_c(c.heading)
        self.speed = ValueConfidence._from_c(c.speed)
        self.drive_direction = c.drive_direction
        self.vehicle_length = ValueConfidence._from_c(c.vehicle_length)
        self.vehicle_width = c.vehicle_width
        self.longitudinal_acceleration = ValueConfidence._from_c(c.longitudinal_acceleration)
        self.curvature = ValueConfidence._from_c(c.curvature)
        self.curvature_calculation_mode = c.curvature_calculation_mode
        self.yaw_rate = ValueConfidence._from_c(c.yaw_rate)
        self.acceleration_control = _opt(c.has_acceleration_control, c.acceleration_control)
        self.lane_position = _opt(c.has_lane_position, c.lane_position)
        self.steering_wheel_angle = _opt_value(c.has_steering_wheel_angle, c.steering_wheel_angle)
        self.lateral_acceleration = _opt_value(c.has_lateral_acceleration, c.lateral_acceleration)
        self.vertical_acceleration = _opt_value(c.has_vertical_acceleration, c.vertical_acceleration)
        self.performance_class = _opt(c.has_performance_class, c.performance_class)
        self.cen_dsrc_tolling_zone = None
        if int(c.has_cen_dsrc_tolling_zone) != 0:
            self.cen_dsrc_tolling_zone = CenDsrcTollingZone(
                c.cen_dsrc_tolling_zone_latitude,
                c.cen_dsrc_tolling_zone_longitude,
                _opt(c.has_cen_dsrc_tolling_zone_id, c.cen_dsrc_tolling_zone_id),
            )

    def __repr__(self) -> str:
        return f"BasicVehicleContainerHighFrequency(heading={self.heading.value}, speed={self.speed.value})"

    @overload
    def __getitem__(self, key: Literal["Heading"]) -> _ValueConfidenceDict: ...
    @overload
    def __getitem__(self, key: Literal["Speed"]) -> _ValueConfidenceDict: ...
    @overload
    def __getitem__(self, key: Literal["Drive Direction"]) -> int: ...
    @overload
    def __getitem__(self, key: Literal["Vehicle Length"]) -> _ValueConfidenceDict: ...
    @overload
    def __getitem__(self, key: Literal["Vehicle Width"]) -> int: ...
    @overload
    def __getitem__(self, key: Literal["Longitudinal Acceleration"]) -> _ValueConfidenceDict: ...
    @overload
    def __getitem__(self, key: Literal["Curvature"]) -> _ValueConfidenceDict: ...
    @overload
    def __getitem__(self, key: Literal["Curvature Calculation Mode"]) -> int: ...
    @overload
    def __getitem__(self, key: Literal["Yaw Rate"]) -> _ValueConfidenceDict: ...
    @overload
    def __getitem__(self, key: Literal["Acceleration Control"]) -> Optional[int]: ...
    @overload
    def __getitem__(self, key: Literal["Lane Position"]) -> Optional[int]: ...
    @overload
    def __getitem__(self, key: Literal["Steering Wheel Angle"]) -> Optional[_ValueConfidenceDict]: ...
    @overload
    def __getitem__(self, key: Literal["Lateral Acceleration"]) -> Optional[_ValueConfidenceDict]: ...
    @overload
    def __getitem__(self, key: Literal["Vertical Acceleration"]) -> Optional[_ValueConfidenceDict]: ...
    @overload
    def __getitem__(self, key: Literal["Performance class"]) -> Optional[int]: ...
    @overload
    def __getitem__(self, key: Literal["Cen DSRC Tolling Zone"]) -> Optional[CenDsrcTollingZone]: ...
    def __getitem__(self, key: str) -> object:
        if key == "Heading":
            return _confidence(self.heading, _HEADING_CONFIDENCE())
        elif key == "Speed":
            return _confidence(self.speed, _SPEED_CONFIDENCE())
        elif key == "Drive Direction":
            return self.drive_direction
        elif key == "Vehicle Length":
            return _confidence(self.vehicle_length, _VEHICLE_LENGTH_CONFIDENCE())
        elif key == "Vehicle Width":
            return self.vehicle_width
        elif key == "Longitudinal Acceleration":
            return _confidence(self.longitudinal_acceleration, _ACCELERATION_CONFIDENCE())
        elif key == "Curvature":
            return _confidence(self.curvature, _CURVATURE_CONFIDENCE())
        elif key == "Curvature Calculation Mode":
            return self.curvature_calculation_mode
        elif key == "Yaw Rate":
            return _confidence(self.yaw_rate, _YAW_RATE_CONFIDENCE())
        elif key == "Acceleration Control":
            return self.acceleration_control
        elif key == "Lane Position":
            return self.lane_position
        elif key == "Steering Wheel Angle":
            return _opt_confidence(self.steering_wheel_angle, _STEERING_WHEEL_CONFIDENCE())
        elif key == "Lateral Acceleration":
            return _opt_confidence(self.lateral_acceleration, _ACCELERATION_CONFIDENCE())
        elif key == "Vertical Acceleration":
            return _opt_confidence(self.vertical_acceleration, _ACCELERATION_CONFIDENCE())
        elif key == "Performance class":
            return self.performance_class
        elif key == "Cen DSRC Tolling Zone":
            return self.cen_dsrc_tolling_zone
        raise _unknown_key(
            "BasicVehicleContainerHighFrequency",
            key,
            '"Heading", "Speed", "Drive Direction", "Vehicle Length", '
            '"Vehicle Width", "Longitudinal Acceleration", "Curvature", '
            '"Curvature Calculation Mode", "Yaw Rate", "Acceleration Control", '
            '"Lane Position", "Steering Wheel Angle", "Lateral Acceleration", '
            '"Vertical Acceleration", "Performance class", '
            '"Cen DSRC Tolling Zone"',
        )


class ProtectedCommunicationZone:
    """One zone of a road-side unit's high-frequency container."""

    protected_zone_type: int
    expiry_time: Optional[int]
    protected_zone_latitude: int
    protected_zone_longitude: int
    protected_zone_radius: Optional[int]
    protected_zone_id: Optional[int]
    __slots__ = (
        "protected_zone_type",
        "expiry_time",
        "protected_zone_latitude",
        "protected_zone_longitude",
        "protected_zone_radius",
        "protected_zone_id",
    )

    def __init__(self, c: CItsProtectedZone) -> None:
        self.protected_zone_type = c.protected_zone_type
        self.expiry_time = _opt(c.has_expiry_time, c.expiry_time)
        self.protected_zone_latitude = c.protected_zone_latitude
        self.protected_zone_longitude = c.protected_zone_longitude
        self.protected_zone_radius = _opt(c.has_protected_zone_radius, c.protected_zone_radius)
        self.protected_zone_id = _opt(c.has_protected_zone_id, c.protected_zone_id)

    @overload
    def __getitem__(self, key: Literal["Protected Zone Type"]) -> int: ...
    @overload
    def __getitem__(self, key: Literal["Expiry Time"]) -> int: ...
    @overload
    def __getitem__(self, key: Literal["Protected Zone Latitude"]) -> int: ...
    @overload
    def __getitem__(self, key: Literal["Protected Zone Longitude"]) -> int: ...
    @overload
    def __getitem__(self, key: Literal["Protected Zone ID"]) -> int: ...
    @overload
    def __getitem__(self, key: Literal["Protected Zone Radius"]) -> int: ...
    def __getitem__(self, key: str) -> object:
        if key == "Protected Zone Type":
            return self.protected_zone_type
        elif key == "Expiry Time":
            return _required(self.expiry_time, key)
        elif key == "Protected Zone Latitude":
            return self.protected_zone_latitude
        elif key == "Protected Zone Longitude":
            return self.protected_zone_longitude
        elif key == "Protected Zone ID":
            return _required(self.protected_zone_id, key)
        elif key == "Protected Zone Radius":
            return _required(self.protected_zone_radius, key)
        raise _unknown_key(
            "ProtectedCommunicationZone",
            key,
            '"Protected Zone Type", "Expiry Time", "Protected Zone Latitude", '
            '"Protected Zone Longitude", "Protected Zone ID", '
            '"Protected Zone Radius"',
        )


class PathPoint:
    """One point of the low-frequency container's path history."""

    delta_latitude: int
    delta_longitude: int
    delta_altitude: int
    path_delta_time: Optional[int]
    __slots__ = ("delta_latitude", "delta_longitude", "delta_altitude", "path_delta_time")

    def __init__(self, c: CItsPathPoint) -> None:
        self.delta_latitude = c.delta_latitude
        self.delta_longitude = c.delta_longitude
        self.delta_altitude = c.delta_altitude
        self.path_delta_time = _opt(c.has_path_delta_time, c.path_delta_time)

    @overload
    def __getitem__(self, key: Literal["Delta Latitude"]) -> int: ...
    @overload
    def __getitem__(self, key: Literal["Delta Longitude"]) -> int: ...
    @overload
    def __getitem__(self, key: Literal["Delta Altitude"]) -> int: ...
    @overload
    def __getitem__(self, key: Literal["Delta Time"]) -> Optional[int]: ...
    def __getitem__(self, key: str) -> object:
        if key == "Delta Latitude":
            return self.delta_latitude
        elif key == "Delta Longitude":
            return self.delta_longitude
        elif key == "Delta Altitude":
            return self.delta_altitude
        elif key == "Delta Time":
            return self.path_delta_time
        raise _unknown_key(
            "PathPoint", key, '"Delta Latitude", "Delta Longitude", "Delta Altitude", "Delta Time"'
        )


class BasicVehicleContainerLowFrequency:
    vehicle_role: int
    exterior_lights: int  # ETSI bit string (bit 0, low beam, is the 0x80 bit)
    path_history: list[PathPoint]  # [] when empty (the Python API gives None)
    __slots__ = ("vehicle_role", "exterior_lights", "path_history")

    def __init__(self, vehicle_role: int, exterior_lights: int, path_history: list[PathPoint]) -> None:
        self.vehicle_role = vehicle_role
        self.exterior_lights = exterior_lights
        self.path_history = path_history

    @overload
    def __getitem__(self, key: Literal["Vehicle Role"]) -> str: ...
    @overload
    def __getitem__(self, key: Literal["Exterior Light"]) -> int: ...
    @overload
    def __getitem__(self, key: Literal["Path History"]) -> Optional[list[PathPoint]]: ...
    def __getitem__(self, key: str) -> object:
        if key == "Vehicle Role":
            return _name(_VEHICLE_ROLES(), self.vehicle_role, "Default")
        elif key == "Exterior Light":
            return self.exterior_lights
        elif key == "Path History":
            # None when empty, as the Python API (the attribute gives []).
            history: Optional[list[PathPoint]] = None
            if len(self.path_history) != 0:
                history = self.path_history
            return history
        raise _unknown_key(
            "BasicVehicleContainerLowFrequency", key, '"Vehicle Role", "Exterior Light", "Path History"'
        )


def _its_list(
    fn: Callable[[_cobj, int, Any, int, Any], int], data: SensorData, index: int, capacity: int, T: type[_S]
) -> list[_S]:
    """Reads a two-call ITS list of CAM `index` into a buffer of LibITS's
    fixed capacity (one call)."""
    buf, n = _read_buffer(
        lambda h, b, cap, out_count: fn(h, index, b, cap, out_count), data._h.ptr, T, capacity
    )
    return [buf[i] for i in range(n)]


class CAM:
    """A Cooperative Awareness Message (LibITS's CAM_t): CAMMessage.get().

    At most one of the two high-frequency containers is set: a vehicle's
    basic_vehicle_container_high_frequency, or a road-side unit's
    protected_communication_zones_rsu (a pedestrian's CAM has neither)."""

    header: ItsPduHeader
    generation_delta_time: int  # ms, modulo 65536
    station_type: int  # e.g. 5 passenger car, 15 road-side unit
    reference_position: ReferencePosition
    basic_vehicle_container_high_frequency: Optional[BasicVehicleContainerHighFrequency]
    protected_communication_zones_rsu: Optional[list[ProtectedCommunicationZone]]
    basic_vehicle_container_low_frequency: Optional[BasicVehicleContainerLowFrequency]
    _power: float  # the receive power: get()["Power"]
    __slots__ = (
        "header",
        "generation_delta_time",
        "station_type",
        "reference_position",
        "basic_vehicle_container_high_frequency",
        "protected_communication_zones_rsu",
        "basic_vehicle_container_low_frequency",
        "_power",
    )

    def __init__(
        self, c: CCamMessage, zones: list[CItsProtectedZone], points: list[CItsPathPoint], power: float
    ) -> None:
        """A new CAM from LibCarla's values (each CAMMessage.get() builds one)."""
        self._power = power
        self.header = ItsPduHeader._from_c(c.header)
        self.generation_delta_time = c.generation_delta_time
        self.station_type = c.station_type
        self.reference_position = ReferencePosition(c.reference_position)
        self.basic_vehicle_container_high_frequency = None
        self.protected_communication_zones_rsu = None
        self.basic_vehicle_container_low_frequency = None
        hf = int(c.high_frequency_present)
        if hf == TSC_CAM_HF_BASIC_VEHICLE:
            self.basic_vehicle_container_high_frequency = BasicVehicleContainerHighFrequency(c.basic_vehicle)
        elif hf == TSC_CAM_HF_RSU:
            self.protected_communication_zones_rsu = [ProtectedCommunicationZone(z) for z in zones]
        if int(c.has_low_frequency) != 0:
            self.basic_vehicle_container_low_frequency = BasicVehicleContainerLowFrequency(
                c.vehicle_role, c.exterior_lights, [PathPoint(p) for p in points]
            )

    def __repr__(self) -> str:
        return (
            f"CAM(station_id={self.header.station_id}, station_type={self.station_type}, "
            f"generation_delta_time={self.generation_delta_time})"
        )

    @overload
    def __getitem__(self, key: Literal["Power"]) -> float: ...
    @overload
    def __getitem__(self, key: Literal["Message"]) -> _Pdu[_CAMCoopAwareness]: ...
    def __getitem__(self, key: str) -> object:
        if key == "Power":
            return self._power
        elif key == "Message":
            return _Pdu[_CAMCoopAwareness](
                'CAMMessage.get()["Message"]', self.header, _CAMCoopAwareness(self)
            )
        raise _unknown_key("CAMMessage.get()", key, '"Power", "Message"')


class CAMMessage:
    """One received CAM (LibCarla's CAMData) and its receive power."""

    power: float  # dBm
    _c: CCamMessage  # LibCarla's values, copied out of the measurement
    _zones: list[CItsProtectedZone]
    _points: list[CItsPathPoint]
    __slots__ = ("power", "_c", "_zones", "_points")

    def __init__(
        self, power: float, c: CCamMessage, zones: list[CItsProtectedZone], points: list[CItsPathPoint]
    ) -> None:
        self.power = power
        self._c = c
        self._zones = zones
        self._points = points

    def get(self) -> CAM:
        """The message, with the current power: a new CAM on each call, as the
        Python API builds a new dict, so changing one does not affect the
        message or other get() results."""
        return CAM(self._c, self._zones, self._points, self.power)

    def __repr__(self) -> str:
        return (
            f"CAMData(power={fmt_f32(self.power)}, stationId={self._c.header.station_id}, "
            f"messageId={self._c.header.message_id})"
        )


class _V2XEvent(_Measurement, Generic[_M]):
    """The messages a V2X sensor received in one tick. Indexing reads
    LibCarla's buffer on access. Subclasses define _message(i) and _WHAT."""

    _WHAT: ClassVar[str] = "V2XEvent"
    _count: int
    __slots__ = ("_count",)

    def __init__(self, data: SensorData, count: int) -> None:
        _adopt(self, data)
        self._count = count

    def _message(self, i: int, /) -> _M:
        raise NotImplementedError

    def get_message_count(self) -> int:
        return self._count

    def __len__(self) -> int:
        return self._count

    def __getitem__(self, index: int) -> _M:
        return self._message(_normalize_index(index, self._count, self._WHAT))

    def __iter__(self) -> Iterator[_M]:
        for i in range(self._count):
            yield self._message(i)

    def __repr__(self) -> str:
        return f"{self._WHAT}(frame={self.frame}, timestamp={self.timestamp}, message_count={self._count})"


class CAMEvent(_V2XEvent[CAMMessage]):
    """The CAMs a sensor.other.v2x received in one tick."""

    _WHAT: ClassVar[str] = "CAMEvent"
    __slots__ = ()

    def _message(self, i: int) -> CAMMessage:
        out = (CCamMessage * (1))()
        _check(tsc_cam_event_get_message(self.data._h.ptr, i, out))
        c = out[0]
        zones: list[CItsProtectedZone] = []
        if int(c.high_frequency_present) == TSC_CAM_HF_RSU:
            zones = _its_list(
                tsc_cam_event_get_protected_zones,
                self.data,
                i,
                TSC_CAM_MAX_PROTECTED_ZONES,
                CItsProtectedZone,
            )
        points: list[CItsPathPoint] = []
        if int(c.has_low_frequency) != 0:
            points = _its_list(
                tsc_cam_event_get_path_history, self.data, i, TSC_CAM_MAX_PATH_POINTS, CItsPathPoint
            )
        return CAMMessage(float(c.power), c, zones, points)


class CustomV2XBytes:
    """LibCarla's rpc::CustomV2XBytes: up to max_data_size() (100) bytes, the
    payload of Sensor.send and of a CustomV2XEvent message.

    set_string / set_bytes copy at most 100 bytes (the rest is cut, as in the
    Python API; set_string copies the UTF-8 encoding of the string) and zero
    the remainder. data_size may be set directly, within [0, 100] (the
    Python API takes any uint8 and then reads past the buffer)."""

    _bytes: Array[c_uint8]  # always max_data_size() bytes
    _size: int
    __slots__ = ("_bytes", "_size")

    def __init__(self) -> None:
        self._bytes = (c_uint8 * TSC_CUSTOM_V2X_MAX_DATA_SIZE)()
        self._size = 0

    @property
    def data_size(self) -> int:
        return self._size

    @data_size.setter
    def data_size(self, size: int) -> None:
        if size < 0 or size > TSC_CUSTOM_V2X_MAX_DATA_SIZE:
            raise CarlaError(
                f"CustomV2XBytes.data_size must be in [0, {TSC_CUSTOM_V2X_MAX_DATA_SIZE}], got {size}",
                TSC_INVALID_ARGUMENT,
            )
        self._size = size

    def max_data_size(self) -> int:
        return TSC_CUSTOM_V2X_MAX_DATA_SIZE

    def _copy(self) -> CustomV2XBytes:
        other = CustomV2XBytes()
        memmove(other._bytes, self._bytes, TSC_CUSTOM_V2X_MAX_DATA_SIZE)
        other._size = self._size
        return other

    def _assign(self, data: bytes) -> None:
        n = min(len(data), TSC_CUSTOM_V2X_MAX_DATA_SIZE)
        memset(self._bytes, 0, TSC_CUSTOM_V2X_MAX_DATA_SIZE)
        memmove(self._bytes, data, n)
        self._size = n

    def set_string(self, string: str) -> None:
        self._assign(string.encode())

    def get_string(self) -> str:
        """The first data_size bytes, decoded as UTF-8 (undecodable bytes
        become U+FFFD)."""
        return self._raw().decode(errors="replace")

    def _raw(self) -> bytes:
        return bytes(self._bytes[: self._size])

    def set_bytes(self, bytes: Sequence[int] | bytes) -> None:
        """Each value must be in [0, 255] (CarlaError otherwise; nothing changes)."""
        n = min(len(bytes), TSC_CUSTOM_V2X_MAX_DATA_SIZE)
        self._assign(builtins.bytes(_u8(bytes[i], "CustomV2XBytes.set_bytes") for i in range(n)))

    def get_bytes(self) -> list[int]:
        """The first data_size bytes (the Python API returns `bytes`)."""
        return list(self._bytes[: self._size])

    def __eq__(self, other: object) -> bool:
        return isinstance(other, CustomV2XBytes) and self.get_bytes() == other.get_bytes()

    __hash__ = None  # type: ignore[assignment]  # mutable, as the Python API's

    def __ne__(self, other: object) -> bool:
        return not (self == other)

    def __repr__(self) -> str:
        # As the Python API, which names it "CustomV2XData" and prints the bytes in hex.
        hexes = [hex(b)[2:] for b in self.get_bytes()]
        return (
            f"CustomV2XData(max_data_size={TSC_CUSTOM_V2X_MAX_DATA_SIZE}, "
            f"data_size={self._size}, bytes=[{', '.join(hexes)}])"
        )

    def get(self) -> CustomV2XBytes:
        """The Python API's dict of DataSize, MaxDataSize and Bytes: this object
        itself, indexable with those keys."""
        return self

    @overload
    def __getitem__(self, key: Literal["DataSize"]) -> int: ...
    @overload
    def __getitem__(self, key: Literal["MaxDataSize"]) -> int: ...
    @overload
    def __getitem__(self, key: Literal["Bytes"]) -> bytes: ...
    def __getitem__(self, key: str) -> object:
        if key == "DataSize":
            return self.data_size
        elif key == "MaxDataSize":
            return self.max_data_size()
        elif key == "Bytes":
            return self._raw()  # the raw bytes (the Python API's bytes)
        raise _unknown_key("CustomV2XBytes", key, '"DataSize", "MaxDataSize", "Bytes"')


class CustomV2XMessage:
    """A custom V2X message (LibITS's CustomV2XM): CustomV2XData.get()."""

    header: ItsPduHeader
    data: CustomV2XBytes
    _power: float  # the receive power: get()["Power"] (set by CustomV2XData.get())
    __slots__ = ("header", "data", "_power")

    def __init__(self, header: ItsPduHeader, data: CustomV2XBytes) -> None:
        self.header = header
        self.data = data
        self._power = 0.0

    def __repr__(self) -> str:
        return f"CustomV2XMessage(header={self.header}, data={self.data})"

    @overload
    def __getitem__(self, key: Literal["Power"]) -> float: ...
    @overload
    def __getitem__(self, key: Literal["Message"]) -> _Pdu[CustomV2XBytes]: ...
    def __getitem__(self, key: str) -> object:
        if key == "Power":
            return self._power
        elif key == "Message":
            return _Pdu[CustomV2XBytes]('CustomV2XData.get()["Message"]', self.header, self.data)
        raise _unknown_key("CustomV2XData.get()", key, '"Power", "Message"')


class CustomV2XData:
    """One received custom V2X message (LibCarla's CustomV2XData) and its
    receive power."""

    power: float  # dBm
    _header: CItsHeader
    _payload: CustomV2XBytes  # never handed out: get() copies it
    __slots__ = ("power", "_header", "_payload")

    def __init__(self, power: float, header: CItsHeader, payload: CustomV2XBytes) -> None:
        self.power = power
        self._header = header
        self._payload = payload

    def get(self) -> CustomV2XMessage:
        """The message, with the current power: a new CustomV2XMessage (with
        its own copy of the payload) on each call, as the Python API builds a
        new dict, so changing one does not affect the message or other get()
        results."""
        message = CustomV2XMessage(ItsPduHeader._from_c(self._header), self._payload._copy())
        message._power = self.power
        return message

    def __repr__(self) -> str:
        return (
            f"CustomV2XData(power={fmt_f32(self.power)}, "
            f"stationId={self._header.station_id}, "
            f"messageId={self._header.message_id}, data={self._payload})"
        )


class CustomV2XEvent(_V2XEvent[CustomV2XData]):
    """The custom messages a sensor.other.v2x_custom received in one tick."""

    _WHAT: ClassVar[str] = "CustomV2XEvent"
    __slots__ = ()

    def _message(self, i: int) -> CustomV2XData:
        out = (CCustomV2XData * (1))()
        payload = CustomV2XBytes()
        _check(
            tsc_custom_v2x_event_get_message(
                self.data._h.ptr, i, out, payload._bytes, TSC_CUSTOM_V2X_MAX_DATA_SIZE
            )
        )
        payload._size = int(out[0].data_size)
        return CustomV2XData(float(out[0].power), out[0].header, payload)


def _SensorData__as_cam_event(self: SensorData) -> CAMEvent:
    """Checked conversion (ActorTypeError for another measurement). Raises
    CarlaError for any measurement with a LibCarla without V2X (CARLA
    0.10.0)."""
    out = (c_size_t * (1))()
    _check(tsc_cam_event_get_message_count(self._h.ptr, out))
    return CAMEvent(self, out[0])


def _SensorData__as_custom_v2x_event(self: SensorData) -> CustomV2XEvent:
    """Checked conversion (ActorTypeError for another measurement). Raises
    CarlaError for any measurement with a LibCarla without V2X (CARLA
    0.10.0)."""
    out = (c_size_t * (1))()
    _check(tsc_custom_v2x_event_get_message_count(self._h.ptr, out))
    return CustomV2XEvent(self, out[0])


def _Sensor__send(self: Sensor, message: CustomV2XBytes | str) -> None:
    """Sensor.send(): see there. A str sends its first 100 bytes (set_string)."""
    if isinstance(message, str):
        payload = CustomV2XBytes()
        payload.set_string(message)
        message = payload
    carla_api_missing_in("Sensor.send", "0.10.0")
    _check(tsc_sensor_send(self._h.ptr, message._bytes, message._size))


# --- The Python API's dict paths (issue #85) -----------------------------------
#
# The Python API's CAMMessage.get() / CustomV2XData.get() / CustomV2XBytes.get()
# return nested dicts (PythonAPI/carla/src/V2XData.cpp), so ported code reads
#
#     payload = event[0].get()["Message"]["Message"]
#     payload["DataSize"]; payload["MaxDataSize"]; payload["Bytes"]
#
# The typed results take the same literal keys. Each key is a typing overload
# with its own static type, mirroring the dict's value: the official
# display strings for enumerations ("CAM", "Passenger Car", "Unavailable"),
# None (an Optional) for a value the dict holds as None, and KeyError for a key
# the dict leaves out (a container that is not present). "Bytes" is the raw
# bytes. The levels without a
# typed counterpart are the views below; they share the typed objects (each
# get() returns a new snapshot, as the Python API's new dict). Keys the dict
# lacks (the altitude, for instance) and computed keys are type errors (and
# KeyError at run time): use the typed attributes for those.


def _unknown_key(where: str, key: str, keys: str) -> KeyError:
    """The KeyError for a key the Python API's dict does not have."""
    return KeyError(f'{where} has no key "{key}" (the Python API\'s dict has {keys})')


def _required(value: Optional[_T], key: str) -> _T:
    """An Optional field's value. The Python API's dict leaves the key out when
    the field is None, so that is a KeyError, as the dict."""
    if value is None:
        raise KeyError(key)
    return value


# The display strings of V2XData.cpp (LibITS.h codes), as (code, name) pairs.
def _name(table: tuple[tuple[int, str], ...], code: int, default: str) -> str:
    """The display string of `code` in `table`; `default` is the Python API's
    fallback."""
    for k, v in table:
        if k == code:
            return v
    return default


def _MESSAGE_IDS() -> tuple[tuple[int, str], ...]:
    return (
        (0, "CUSTOM"),
        (1, "DENM"),
        (2, "CAM"),
        (3, "POI"),
        (4, "SPAT"),
        (5, "MAP"),
        (6, "IVI"),
        (7, "EV_RSR"),
    )


def _STATION_TYPES() -> tuple[tuple[int, str], ...]:
    return (
        (0, "Unknown"),
        (1, "Pedestrian"),
        (2, "Cyclist"),
        (3, "Moped"),
        (4, "Motorcycle"),
        (5, "Passenger Car"),
        (6, "Bus"),
        (7, "Light Truck"),
        (8, "HeavyTruck"),
        (9, "Trailer"),
        (10, "Special Vehicle"),
        (11, "Tram"),
        (15, "Road Side Unit"),
    )


def _SEMI_AXIS() -> tuple[tuple[int, str], ...]:
    return ((1, "Semi Axis Length One Centimeter"), (4094, "Semi Axis Length Out Of Range"))


def _SEMI_ORIENTATION() -> tuple[tuple[int, str], ...]:
    return (
        (0, "Heading wgs84 North"),
        (900, "Heading wgs84 East"),
        (1800, "Heading wgs84 South"),
        (2700, "Heading wgs84 West"),
    )


def _HEADING_CONFIDENCE() -> tuple[tuple[int, str], ...]:
    return (
        (1, "Equal or With in Zero Point One Degree"),
        (10, "Equal or With in One Degree"),
        (126, "Out of Range"),
    )


def _SPEED_CONFIDENCE() -> tuple[tuple[int, str], ...]:
    return (
        (1, "Equal or With in One Centimeter per Sec"),
        (100, "Equal or With in One Meter per Sec"),
        (126, "Out of Range"),
    )


def _VEHICLE_LENGTH_CONFIDENCE() -> tuple[tuple[int, str], ...]:
    return (
        (0, "No Trailer Present"),
        (1, "Trailer Present With Known Length"),
        (2, "Trailer Present With Unknown Length"),
        (3, "Trailer Presence Is Unknown"),
    )


def _ACCELERATION_CONFIDENCE() -> tuple[tuple[int, str], ...]:
    return ((1, "Point One Meter Per Sec Squared"), (101, "Out Of Range"))


def _CURVATURE_CONFIDENCE() -> tuple[tuple[int, str], ...]:
    return (
        (0, "One Per Meter 0_00002"),
        (1, "One Per Meter 0_0001"),
        (2, "One Per Meter 0_0005"),
        (3, "One Per Meter 0_002"),
        (4, "One Per Meter 0_01"),
        (5, "One Per Meter 0_1"),
        (6, "Out Of Range"),
    )


def _YAW_RATE_CONFIDENCE() -> tuple[tuple[int, str], ...]:
    return (
        (0, "degSec 000_01"),
        (1, "degSec 000_05"),
        (2, "degSec 000_10"),
        (3, "degSec 001_00"),
        (4, "degSec 005_00"),
        (5, "degSec 010_00"),
        (6, "degSec 100_00"),
        (7, "Out Of Range"),
    )


def _STEERING_WHEEL_CONFIDENCE() -> tuple[tuple[int, str], ...]:
    return ((1, "Equal or With in 1.5 degree"), (126, "Out of Range"))


def _VEHICLE_ROLES() -> tuple[tuple[int, str], ...]:
    return (
        (1, "Public Transport"),
        (2, "Special Transport"),
        (3, "Dangerous Goods"),
        (4, "Road Work"),
        (5, "Rescue"),
        (6, "Emergency"),
        (7, "Safety Car"),
        (8, "Agriculture"),
        (9, "Commercial"),
        (10, "Military"),
        (11, "Road Operator"),
        (12, "Taxi"),
        (13, "Reserved 1"),
        (14, "Reserved 2"),
        (15, "Reserved 3"),
    )


class _ValueConfidenceDict:
    """A "Value"/"Confidence" dict: the confidence as its display string."""

    value: int
    confidence: str
    __slots__ = ("value", "confidence")

    def __init__(self, value: int, confidence: str) -> None:
        self.value = value
        self.confidence = confidence

    @overload
    def __getitem__(self, key: Literal["Value"]) -> int: ...
    @overload
    def __getitem__(self, key: Literal["Confidence"]) -> str: ...
    def __getitem__(self, key: str) -> object:
        if key == "Value":
            return self.value
        elif key == "Confidence":
            return self.confidence
        raise _unknown_key('the "Value"/"Confidence" dict', key, '"Value", "Confidence"')


def _confidence(v: ValueConfidence, names: tuple[tuple[int, str], ...]) -> _ValueConfidenceDict:
    return _ValueConfidenceDict(v.value, _name(names, v.confidence, "Unavailable"))


def _opt_confidence(
    v: Optional[ValueConfidence], names: tuple[tuple[int, str], ...]
) -> Optional[_ValueConfidenceDict]:
    if v is None:
        return None
    return _confidence(v, names)


class _Pdu(Generic[_M]):
    """get()["Message"] of both messages: {"Header", "Message"}."""

    header: ItsPduHeader
    message: _M
    _where: str
    __slots__ = ("header", "message", "_where")

    def __init__(self, where: str, header: ItsPduHeader, message: _M) -> None:
        self._where = where
        self.header = header
        self.message = message

    @overload
    def __getitem__(self, key: Literal["Header"]) -> ItsPduHeader: ...
    @overload
    def __getitem__(self, key: Literal["Message"]) -> _M: ...
    def __getitem__(self, key: str) -> object:
        if key == "Header":
            return self.header
        elif key == "Message":
            return self.message
        raise _unknown_key(self._where, key, '"Header", "Message"')


class _PositionConfidenceEllipse:
    """["Reference Position"]["Position Confidence Eliipse"] (the Python API's spelling)."""

    position: ReferencePosition
    __slots__ = ("position",)

    def __init__(self, position: ReferencePosition) -> None:
        self.position = position

    @overload
    def __getitem__(self, key: Literal["Semi Major Confidence"]) -> str: ...
    @overload
    def __getitem__(self, key: Literal["Semi Minor Confidence"]) -> str: ...
    @overload
    def __getitem__(self, key: Literal["Semi Major Orientation"]) -> str: ...
    def __getitem__(self, key: str) -> object:
        p = self.position
        if key == "Semi Major Confidence":
            return _name(_SEMI_AXIS(), p.semi_major_confidence, "Semi Axis Length Unavailable")
        elif key == "Semi Minor Confidence":
            return _name(_SEMI_AXIS(), p.semi_minor_confidence, "Semi Axis Length Unavailable")
        elif key == "Semi Major Orientation":
            return _name(_SEMI_ORIENTATION(), p.semi_major_orientation, "Heading Unavailable")
        raise _unknown_key(
            '"Position Confidence Eliipse"',
            key,
            '"Semi Major Confidence", "Semi Minor Confidence", "Semi Major Orientation"',
        )


class _RSUContainerHighFrequency:
    """["High Frequency Container"]["RSU Container High Frequency"]."""

    zones: list[ProtectedCommunicationZone]
    __slots__ = ("zones",)

    def __init__(self, zones: list[ProtectedCommunicationZone]) -> None:
        self.zones = zones

    def __getitem__(self, key: Literal["Protected Communication Zone"]) -> list[ProtectedCommunicationZone]:
        if key == "Protected Communication Zone":
            return self.zones
        raise _unknown_key('"RSU Container High Frequency"', key, '"Protected Communication Zone"')


class _CAMHighFrequencyContainer:
    """["CAM Parameters"]["High Frequency Container"]."""

    cam: CAM
    __slots__ = ("cam",)

    def __init__(self, cam: CAM) -> None:
        self.cam = cam

    @overload
    def __getitem__(self, key: Literal["High Frequency Container Present"]) -> str: ...
    @overload
    def __getitem__(
        self, key: Literal["Basic Vehicle Container High Frequency"]
    ) -> BasicVehicleContainerHighFrequency: ...
    @overload
    def __getitem__(self, key: Literal["RSU Container High Frequency"]) -> _RSUContainerHighFrequency: ...
    def __getitem__(self, key: str) -> object:
        if key == "High Frequency Container Present":
            if self.cam.basic_vehicle_container_high_frequency is not None:
                return "Basic Vehicle Container High Frequency"
            if self.cam.protected_communication_zones_rsu is not None:
                return "RSU Container High Frequency"
            return "No container present"
        elif key == "Basic Vehicle Container High Frequency":
            return _required(self.cam.basic_vehicle_container_high_frequency, key)
        elif key == "RSU Container High Frequency":
            zones = _required(self.cam.protected_communication_zones_rsu, key)
            return _RSUContainerHighFrequency(zones)
        raise _unknown_key(
            '"High Frequency Container"',
            key,
            '"High Frequency Container Present", '
            '"Basic Vehicle Container High Frequency", '
            '"RSU Container High Frequency"',
        )


class _CAMLowFrequencyContainer:
    """["CAM Parameters"]["Low Frequency Container"]."""

    cam: CAM
    __slots__ = ("cam",)

    def __init__(self, cam: CAM) -> None:
        self.cam = cam

    @overload
    def __getitem__(self, key: Literal["Low Frequency Container Present"]) -> str: ...
    @overload
    def __getitem__(
        self, key: Literal["Basic Vehicle Low Frequency"]
    ) -> BasicVehicleContainerLowFrequency: ...
    def __getitem__(self, key: str) -> object:
        if key == "Low Frequency Container Present":
            if self.cam.basic_vehicle_container_low_frequency is not None:
                return "Basic Vehicle Container Low Frequency"
            return "No Container Present"
        elif key == "Basic Vehicle Low Frequency":
            return _required(self.cam.basic_vehicle_container_low_frequency, key)
        raise _unknown_key(
            '"Low Frequency Container"',
            key,
            '"Low Frequency Container Present", "Basic Vehicle Low Frequency"',
        )


class _CAMBasicContainer:
    """["CAM Parameters"]["Basic Container"]."""

    cam: CAM
    __slots__ = ("cam",)

    def __init__(self, cam: CAM) -> None:
        self.cam = cam

    @overload
    def __getitem__(self, key: Literal["Station Type"]) -> str: ...
    @overload
    def __getitem__(self, key: Literal["Reference Position"]) -> ReferencePosition: ...
    def __getitem__(self, key: str) -> object:
        if key == "Station Type":
            return _name(_STATION_TYPES(), self.cam.station_type, "Unknown")
        elif key == "Reference Position":
            return self.cam.reference_position
        raise _unknown_key('"Basic Container"', key, '"Station Type", "Reference Position"')


class _CAMParameters:
    """CAMMessage.get()["Message"]["Message"]["CAM Parameters"]."""

    cam: CAM
    __slots__ = ("cam",)

    def __init__(self, cam: CAM) -> None:
        self.cam = cam

    @overload
    def __getitem__(self, key: Literal["Basic Container"]) -> _CAMBasicContainer: ...
    @overload
    def __getitem__(self, key: Literal["High Frequency Container"]) -> _CAMHighFrequencyContainer: ...
    @overload
    def __getitem__(self, key: Literal["Low Frequency Container"]) -> _CAMLowFrequencyContainer: ...
    def __getitem__(self, key: str) -> object:
        if key == "Basic Container":
            return _CAMBasicContainer(self.cam)
        elif key == "High Frequency Container":
            return _CAMHighFrequencyContainer(self.cam)
        elif key == "Low Frequency Container":
            return _CAMLowFrequencyContainer(self.cam)
        raise _unknown_key(
            '"CAM Parameters"',
            key,
            '"Basic Container", "High Frequency Container", "Low Frequency Container"',
        )


class _CAMCoopAwareness:
    """CAMMessage.get()["Message"]["Message"]."""

    cam: CAM
    __slots__ = ("cam",)

    def __init__(self, cam: CAM) -> None:
        self.cam = cam

    @overload
    def __getitem__(self, key: Literal["Generation Delta Time"]) -> int: ...
    @overload
    def __getitem__(self, key: Literal["CAM Parameters"]) -> _CAMParameters: ...
    def __getitem__(self, key: str) -> object:
        if key == "Generation Delta Time":
            return self.cam.generation_delta_time
        elif key == "CAM Parameters":
            return _CAMParameters(self.cam)
        raise _unknown_key(
            'CAMMessage.get()["Message"]["Message"]', key, '"Generation Delta Time", "CAM Parameters"'
        )
