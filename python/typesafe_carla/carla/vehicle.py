# Vehicle API beyond basic control (issue #20): Ackermann control, doors,
# failure state, telemetry, wheel steering, bone transforms and the
# server-side physics plugins (CarSim, Chrono).
#
#     vehicle.apply_ackermann_control(carla.VehicleAckermannControl(speed=5.0))
#     vehicle.open_door(carla.VehicleDoor.All)
#     if vehicle.get_failure_state() == carla.VehicleFailureState.Rollover: ...
#
# VehicleDoor, VehicleWheelLocation and VehicleFailureState are distinct types
# (as the Python API's enums), so passing a wheel location as a door, or an
# int as either, is a compile error.


from __future__ import annotations

from ctypes import (
    c_double,
    c_int32,
)
from typing import Optional

from ._carla_ref import carla_api_missing_in
from ._enum import _Enum, _finish
from ._eq import _copies, _fields_eq
from ._ffi import (
    TSC_INVALID_ARGUMENT,
    CAckermannControllerSettings,
    CTransform,
    CVehicleAckermannControl,
    CVehicleTelemetryData,
    CWheelTelemetryData,
    tsc_vehicle_apply_ackermann_control,
    tsc_vehicle_apply_ackermann_controller_settings,
    tsc_vehicle_close_door,
    tsc_vehicle_enable_carsim,
    tsc_vehicle_enable_chrono_physics,
    tsc_vehicle_get_ackermann_controller_settings,
    tsc_vehicle_get_failure_state,
    tsc_vehicle_get_telemetry_data,
    tsc_vehicle_get_vehicle_bone_world_transforms,
    tsc_vehicle_get_wheel_pitch_angle,
    tsc_vehicle_get_wheel_steer_angle,
    tsc_vehicle_get_wheel_suspension_offset,
    tsc_vehicle_open_door,
    tsc_vehicle_set_wheel_animation_override,
    tsc_vehicle_set_wheel_pitch_angle,
    tsc_vehicle_set_wheel_steer_direction,
    tsc_vehicle_set_wheel_suspension_offset,
    tsc_vehicle_show_debug_telemetry,
    tsc_vehicle_use_carsim_road,
)
from ._fmt import fmt_fields
from ._rt import _cstr, _f32
from .actor import Vehicle
from .errors import CarlaError, _check, _i32
from .geometry import Transform
from .map import _read_buffer


@_finish
class VehicleDoor(_Enum):
    """A vehicle door, as carla.VehicleDoor (FL, FR, RL, RR, All)."""

    FL = 0
    FR = 1
    RL = 2
    RR = 3
    All = 6


@_finish
class VehicleWheelLocation(_Enum):
    """A wheel, as carla.VehicleWheelLocation. Front_Wheel and Back_Wheel (for
    two-wheeled vehicles) are FL_Wheel and FR_Wheel, as in CARLA."""

    FL_Wheel = 0
    FR_Wheel = 1
    BL_Wheel = 2
    BR_Wheel = 3
    Front_Wheel = 0
    Back_Wheel = 1


@_finish
class VehicleFailureState(_Enum):
    """Why a vehicle stopped working, as carla.VehicleFailureState."""

    NONE = 0
    Rollover = 1
    Engine = 2
    TirePuncture = 3


class VehicleAckermannControl:
    """Target steering and speed for the server's Ackermann controller, as
    carla.VehicleAckermannControl. Values must be finite."""

    _steer: float  # rad
    _steer_speed: float  # rad/s
    _speed: float  # m/s
    _acceleration: float  # m/s^2
    _jerk: float  # m/s^3
    __slots__ = ("_steer", "_steer_speed", "_speed", "_acceleration", "_jerk")

    def __init__(
        self,
        steer: float = 0.0,
        steer_speed: float = 0.0,
        speed: float = 0.0,
        acceleration: float = 0.0,
        jerk: float = 0.0,
    ) -> None:
        self.steer = steer
        self.steer_speed = steer_speed
        self.speed = speed
        self.acceleration = acceleration
        self.jerk = jerk

    @property
    def steer(self) -> float:
        return self._steer

    @steer.setter
    def steer(self, v: float) -> None:
        self._steer = _f32(v)

    @property
    def steer_speed(self) -> float:
        return self._steer_speed

    @steer_speed.setter
    def steer_speed(self, v: float) -> None:
        self._steer_speed = _f32(v)

    @property
    def speed(self) -> float:
        return self._speed

    @speed.setter
    def speed(self, v: float) -> None:
        self._speed = _f32(v)

    @property
    def acceleration(self) -> float:
        return self._acceleration

    @acceleration.setter
    def acceleration(self, v: float) -> None:
        self._acceleration = _f32(v)

    @property
    def jerk(self) -> float:
        return self._jerk

    @jerk.setter
    def jerk(self, v: float) -> None:
        self._jerk = _f32(v)

    def __eq__(self, other: object) -> bool:
        return _fields_eq(self, other)

    def __ne__(self, other: object) -> bool:
        return not (self == other)

    __hash__ = object.__hash__  # identity, as the Python API's

    def __repr__(self) -> str:
        return fmt_fields("VehicleAckermannControl", self)

    def _to_c(self) -> CVehicleAckermannControl:
        return CVehicleAckermannControl(
            self.steer, self.steer_speed, self.speed, self.acceleration, self.jerk
        )


class AckermannControllerSettings:
    """PID gains of the server's Ackermann controller, as
    carla.AckermannControllerSettings. Values must be finite."""

    _speed_kp: float
    _speed_ki: float
    _speed_kd: float
    _accel_kp: float
    _accel_ki: float
    _accel_kd: float
    __slots__ = ("_speed_kp", "_speed_ki", "_speed_kd", "_accel_kp", "_accel_ki", "_accel_kd")

    def __init__(
        self,
        speed_kp: float = 0.0,
        speed_ki: float = 0.0,
        speed_kd: float = 0.0,
        accel_kp: float = 0.0,
        accel_ki: float = 0.0,
        accel_kd: float = 0.0,
    ) -> None:
        self.speed_kp = speed_kp
        self.speed_ki = speed_ki
        self.speed_kd = speed_kd
        self.accel_kp = accel_kp
        self.accel_ki = accel_ki
        self.accel_kd = accel_kd

    @property
    def speed_kp(self) -> float:
        return self._speed_kp

    @speed_kp.setter
    def speed_kp(self, v: float) -> None:
        self._speed_kp = _f32(v)

    @property
    def speed_ki(self) -> float:
        return self._speed_ki

    @speed_ki.setter
    def speed_ki(self, v: float) -> None:
        self._speed_ki = _f32(v)

    @property
    def speed_kd(self) -> float:
        return self._speed_kd

    @speed_kd.setter
    def speed_kd(self, v: float) -> None:
        self._speed_kd = _f32(v)

    @property
    def accel_kp(self) -> float:
        return self._accel_kp

    @accel_kp.setter
    def accel_kp(self, v: float) -> None:
        self._accel_kp = _f32(v)

    @property
    def accel_ki(self) -> float:
        return self._accel_ki

    @accel_ki.setter
    def accel_ki(self, v: float) -> None:
        self._accel_ki = _f32(v)

    @property
    def accel_kd(self) -> float:
        return self._accel_kd

    @accel_kd.setter
    def accel_kd(self, v: float) -> None:
        self._accel_kd = _f32(v)

    def __eq__(self, other: object) -> bool:
        return _fields_eq(self, other)

    def __ne__(self, other: object) -> bool:
        return not (self == other)

    __hash__ = object.__hash__  # identity, as the Python API's

    def __repr__(self) -> str:
        return fmt_fields("AckermannControllerSettings", self)

    def _to_c(self) -> CAckermannControllerSettings:
        return CAckermannControllerSettings(
            self.speed_kp, self.speed_ki, self.speed_kd, self.accel_kp, self.accel_ki, self.accel_kd
        )

    @staticmethod
    def _from_c(c: CAckermannControllerSettings) -> AckermannControllerSettings:
        return AckermannControllerSettings(
            c.speed_kp, c.speed_ki, c.speed_kd, c.accel_kp, c.accel_ki, c.accel_kd
        )


class WheelTelemetryData:
    """One wheel of VehicleTelemetryData, as carla.WheelTelemetryData. The
    fields are float32, as LibCarla's (issue #90)."""

    _lat_slip: float
    _long_slip: float
    _omega: float  # angular velocity
    __slots__ = ("_lat_slip", "_long_slip", "_omega")

    def __init__(self, lat_slip: float = 0.0, long_slip: float = 0.0, omega: float = 0.0) -> None:
        self.lat_slip = lat_slip
        self.long_slip = long_slip
        self.omega = omega

    def _copy(self) -> WheelTelemetryData:
        return WheelTelemetryData(self._lat_slip, self._long_slip, self._omega)

    @property
    def lat_slip(self) -> float:
        return self._lat_slip

    @lat_slip.setter
    def lat_slip(self, v: float) -> None:
        self._lat_slip = _f32(v)

    @property
    def long_slip(self) -> float:
        return self._long_slip

    @long_slip.setter
    def long_slip(self, v: float) -> None:
        self._long_slip = _f32(v)

    @property
    def omega(self) -> float:
        return self._omega

    @omega.setter
    def omega(self, v: float) -> None:
        self._omega = _f32(v)

    def __eq__(self, other: object) -> bool:
        return _fields_eq(self, other)

    def __ne__(self, other: object) -> bool:
        return not (self == other)

    __hash__ = object.__hash__  # identity, as the Python API's

    def __repr__(self) -> str:
        return fmt_fields("WheelTelemetryData", self)


class VehicleTelemetryData:
    """Vehicle.get_telemetry_data(), as carla.VehicleTelemetryData. wheels is a
    value, as in the Python API (issue #84): the constructor and the setter
    store copies, and each read gives a new list of copies. The float fields
    are float32, as LibCarla's (issue #90)."""

    _speed: float  # forward speed, m/s
    _steer: float
    _throttle: float
    _brake: float
    _engine_rpm: float
    gear: int
    _wheels: list[WheelTelemetryData]
    __slots__ = ("_speed", "_steer", "_throttle", "_brake", "_engine_rpm", "gear", "_wheels")

    def __init__(
        self,
        speed: float = 0.0,
        steer: float = 0.0,
        throttle: float = 0.0,
        brake: float = 0.0,
        engine_rpm: float = 0.0,
        gear: int = 0,
        wheels: Optional[list[WheelTelemetryData]] = None,
    ) -> None:
        self.speed = speed
        self.steer = steer
        self.throttle = throttle
        self.brake = brake
        self.engine_rpm = engine_rpm
        self.gear = gear
        self._wheels = _copies(wheels) if wheels is not None else []

    @property
    def speed(self) -> float:
        return self._speed

    @speed.setter
    def speed(self, v: float) -> None:
        self._speed = _f32(v)

    @property
    def steer(self) -> float:
        return self._steer

    @steer.setter
    def steer(self, v: float) -> None:
        self._steer = _f32(v)

    @property
    def throttle(self) -> float:
        return self._throttle

    @throttle.setter
    def throttle(self, v: float) -> None:
        self._throttle = _f32(v)

    @property
    def brake(self) -> float:
        return self._brake

    @brake.setter
    def brake(self, v: float) -> None:
        self._brake = _f32(v)

    @property
    def engine_rpm(self) -> float:
        return self._engine_rpm

    @engine_rpm.setter
    def engine_rpm(self, v: float) -> None:
        self._engine_rpm = _f32(v)

    @property
    def wheels(self) -> list[WheelTelemetryData]:
        """A new list of copies, as the official getter (by value)."""
        return _copies(self._wheels)

    @wheels.setter
    def wheels(self, v: list[WheelTelemetryData]) -> None:
        self._wheels = _copies(v)

    def __eq__(self, other: object) -> bool:
        return _fields_eq(self, other)

    def __ne__(self, other: object) -> bool:
        return not (self == other)

    __hash__ = object.__hash__  # identity, as the Python API's

    def __repr__(self) -> str:
        return fmt_fields("VehicleTelemetryData", self)


def _Vehicle__apply_ackermann_control(self: Vehicle, control: VehicleAckermannControl) -> None:
    """Drives with the server's Ackermann controller until the next apply_control."""
    c = (CVehicleAckermannControl * (1))()
    c[0] = control._to_c()
    _check(tsc_vehicle_apply_ackermann_control(self._h.ptr, c))


def _Vehicle__get_ackermann_controller_settings(self: Vehicle) -> AckermannControllerSettings:
    out = (CAckermannControllerSettings * (1))()
    _check(tsc_vehicle_get_ackermann_controller_settings(self._h.ptr, out))
    return AckermannControllerSettings._from_c(out[0])


def _Vehicle__apply_ackermann_controller_settings(
    self: Vehicle, settings: AckermannControllerSettings
) -> None:
    c = (CAckermannControllerSettings * (1))()
    c[0] = settings._to_c()
    _check(tsc_vehicle_apply_ackermann_controller_settings(self._h.ptr, c))


def _Vehicle__open_door(self: Vehicle, door_idx: VehicleDoor) -> None:
    _check(tsc_vehicle_open_door(self._h.ptr, _i32(door_idx.value, "door_idx")))


def _Vehicle__close_door(self: Vehicle, door_idx: VehicleDoor) -> None:
    _check(tsc_vehicle_close_door(self._h.ptr, _i32(door_idx.value, "door_idx")))


def _Vehicle__get_failure_state(self: Vehicle) -> VehicleFailureState:
    """From the last tick's snapshot (no RPC).

    A compile error in a program built for CARLA ue58-dev: it dropped the
    failure state from the per-tick actor records, and Vehicle's
    GetFailureState with it."""
    carla_api_missing_in("Vehicle.get_failure_state", "ue58-dev")
    out = (c_int32 * (1))()
    _check(tsc_vehicle_get_failure_state(self._h.ptr, out))
    return VehicleFailureState(int(out[0]))


def _Vehicle__show_debug_telemetry(self: Vehicle, enabled: bool = True) -> None:
    """Shows the vehicle's telemetry on the server's screen."""
    _check(tsc_vehicle_show_debug_telemetry(self._h.ptr, int(int(enabled))))


def _Vehicle__get_telemetry_data(self: Vehicle) -> VehicleTelemetryData:
    """One RPC. Needs a LibCarla with Vehicle::GetTelemetryData (CARLA
    ue5-dev); with LibCarla 0.10.0 it raises CarlaError."""
    out = (CVehicleTelemetryData * (1))()
    wheels, n = _read_buffer(
        lambda h, buf, cap, count: tsc_vehicle_get_telemetry_data(h, out, buf, cap, count),
        self._h.ptr,
        CWheelTelemetryData,
        8,
    )
    c = out[0]
    result = VehicleTelemetryData(c.speed, c.steer, c.throttle, c.brake, c.engine_rpm, int(c.gear))
    # Fresh wheels: stored as they are, not copied again.
    result._wheels = [
        WheelTelemetryData(wheels[i].lat_slip, wheels[i].long_slip, wheels[i].omega) for i in range(n)
    ]
    return result


def _Vehicle__get_wheel_steer_angle(self: Vehicle, wheel_location: VehicleWheelLocation) -> float:
    """The wheel's physics steering angle, degrees."""
    out = (c_double * (1))()
    _check(tsc_vehicle_get_wheel_steer_angle(self._h.ptr, _i32(wheel_location.value, "wheel_location"), out))
    return out[0]


def _Vehicle__set_wheel_steer_direction(
    self: Vehicle, wheel: VehicleWheelLocation, wheel_location: float
) -> None:
    """Turns the wheel's bone to `wheel_location` degrees (visual only; the
    physics is unaffected). The names mirror the official binding: it
    leaves the wheel positional-only and calls the angle `wheel_location`."""
    _check(tsc_vehicle_set_wheel_steer_direction(self._h.ptr, _i32(wheel.value, "wheel"), wheel_location))


def _Vehicle__set_wheel_animation_override(self: Vehicle, enabled: bool) -> None:
    """While enabled, the wheels show only the values set with
    set_wheel_steer_direction, set_wheel_pitch_angle and
    set_wheel_suspension_offset, from the pose they had. Visual only. The
    server raises CarlaError for a vehicle whose animation blueprint does
    not derive from CarlaVehicleAnimationInstance."""
    carla_api_missing_in("Vehicle.set_wheel_animation_override", "0.10.0", "ue5-dev")
    _check(tsc_vehicle_set_wheel_animation_override(self._h.ptr, int(int(enabled))))


def _Vehicle__set_wheel_pitch_angle(
    self: Vehicle, wheel_location: VehicleWheelLocation, angle_in_deg: float
) -> None:
    """The wheel's spin angle, degrees (visual). CarlaError unless the wheel
    animation override is enabled."""
    carla_api_missing_in("Vehicle.set_wheel_pitch_angle", "0.10.0", "ue5-dev")
    _check(
        tsc_vehicle_set_wheel_pitch_angle(
            self._h.ptr, _i32(wheel_location.value, "wheel_location"), angle_in_deg
        )
    )


def _Vehicle__get_wheel_pitch_angle(self: Vehicle, wheel_location: VehicleWheelLocation) -> float:
    """The wheel's spin angle, degrees: the one set under the override,
    else the physics' (or, without physics, the visual one)."""
    carla_api_missing_in("Vehicle.get_wheel_pitch_angle", "0.10.0", "ue5-dev")
    out = (c_double * (1))()
    _check(tsc_vehicle_get_wheel_pitch_angle(self._h.ptr, _i32(wheel_location.value, "wheel_location"), out))
    return out[0]


def _Vehicle__set_wheel_suspension_offset(
    self: Vehicle, wheel_location: VehicleWheelLocation, offset: float
) -> None:
    """The wheel's suspension offset, m along the suspension axis, positive
    when compressed (visual). CarlaError unless the override is enabled."""
    carla_api_missing_in("Vehicle.set_wheel_suspension_offset", "0.10.0", "ue5-dev")
    _check(
        tsc_vehicle_set_wheel_suspension_offset(
            self._h.ptr, _i32(wheel_location.value, "wheel_location"), offset
        )
    )


def _Vehicle__get_wheel_suspension_offset(self: Vehicle, wheel_location: VehicleWheelLocation) -> float:
    """The wheel's suspension offset, m (as get_wheel_pitch_angle)."""
    carla_api_missing_in("Vehicle.get_wheel_suspension_offset", "0.10.0", "ue5-dev")
    out = (c_double * (1))()
    _check(
        tsc_vehicle_get_wheel_suspension_offset(
            self._h.ptr, _i32(wheel_location.value, "wheel_location"), out
        )
    )
    return out[0]


def _Vehicle__get_vehicle_bone_world_transforms(self: Vehicle) -> list[Transform]:
    """One RPC. Needs a LibCarla with Vehicle::GetVehicleBoneWorldTransforms
    (CARLA ue5-dev); with LibCarla 0.10.0 it raises CarlaError."""
    buf, n = _read_buffer(tsc_vehicle_get_vehicle_bone_world_transforms, self._h.ptr, CTransform, 128)
    return [Transform._from_c(buf[i]) for i in range(n)]


def _Vehicle__enable_carsim(self: Vehicle, simfile_path: str = "") -> None:
    """Needs the server's CarSim plugin; otherwise the server ignores it."""
    _check(tsc_vehicle_enable_carsim(self._h.ptr, *_cstr(simfile_path)))


def _Vehicle__use_carsim_road(self: Vehicle, enabled: bool) -> None:
    """Needs the server's CarSim plugin; otherwise the server ignores it."""
    _check(tsc_vehicle_use_carsim_road(self._h.ptr, int(int(enabled))))


def _Vehicle__enable_chrono_physics(
    self: Vehicle,
    max_substeps: int = 30,
    max_substep_delta_time: float = 0.002,
    vehicle_json: str = "",
    powetrain_json: str = "",
    tire_json: str = "",
    base_json_path: str = "",
) -> None:
    """Needs the server's Chrono plugin; otherwise the server ignores it.

    `powetrain_json` is spelled as in the official Python API."""
    if max_substeps < 0:
        raise CarlaError(f"max_substeps must be non-negative, got {max_substeps}", TSC_INVALID_ARGUMENT)
    _check(
        tsc_vehicle_enable_chrono_physics(
            self._h.ptr,
            int(max_substeps),
            max_substep_delta_time,
            *_cstr(vehicle_json),
            *_cstr(powetrain_json),
            *_cstr(tire_json),
            *_cstr(base_json_path),
        )
    )
