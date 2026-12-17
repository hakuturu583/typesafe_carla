# Control value types.


from __future__ import annotations

from ctypes import (
    Array,
    _Pointer,
    c_double,
    c_void_p,
)
from typing import Optional

from ._enum import _Enum, _finish
from ._eq import _copies, _fields_eq
from ._ffi import (
    CVector2D,
    CVehicleControl,
    CVehiclePhysicsControl,
    CWalkerControl,
    CWheelPhysicsControl,
    Handle,
    tsc_physics_control_view,
    tsc_vehicle_apply_physics_control,
    tsc_vehicle_get_physics_control,
)
from ._fmt import fmt_b01, fmt_f32, fmt_fields, fmt_g32, fmt_list
from ._rt import _cobj, _f32
from .errors import _check, _i32, _u8
from .geometry import Location, Vector2D, Vector3D, _location_arg, _location_or, _vector_arg, _vector_or


class VehicleControl:
    _throttle: float  # [0, 1]
    _steer: float  # [-1, 1]
    _brake: float  # [0, 1]
    hand_brake: bool
    reverse: bool
    manual_gear_shift: bool
    gear: int
    __slots__ = ("_throttle", "_steer", "_brake", "hand_brake", "reverse", "manual_gear_shift", "gear")

    def __init__(
        self,
        throttle: float = 0.0,
        steer: float = 0.0,
        brake: float = 0.0,
        hand_brake: bool = False,
        reverse: bool = False,
        manual_gear_shift: bool = False,
        gear: int = 0,
    ) -> None:
        self.throttle = throttle
        self.steer = steer
        self.brake = brake
        self.hand_brake = hand_brake
        self.reverse = reverse
        self.manual_gear_shift = manual_gear_shift
        self.gear = gear

    @property
    def throttle(self) -> float:
        return self._throttle

    @throttle.setter
    def throttle(self, v: float) -> None:
        self._throttle = _f32(v)

    @property
    def steer(self) -> float:
        return self._steer

    @steer.setter
    def steer(self, v: float) -> None:
        self._steer = _f32(v)

    @property
    def brake(self) -> float:
        return self._brake

    @brake.setter
    def brake(self, v: float) -> None:
        self._brake = _f32(v)

    def __eq__(self, other: object) -> bool:
        return _fields_eq(self, other)

    def __ne__(self, other: object) -> bool:
        return not (self == other)

    __hash__ = object.__hash__  # identity, as the Python API's

    def __repr__(self) -> str:
        return fmt_fields("VehicleControl", self)

    def _copy(self) -> VehicleControl:
        return VehicleControl(
            self.throttle,
            self.steer,
            self.brake,
            self.hand_brake,
            self.reverse,
            self.manual_gear_shift,
            self.gear,
        )

    def _to_c(self) -> CVehicleControl:
        return CVehicleControl(
            self.throttle,
            self.steer,
            self.brake,
            int(int(self.hand_brake)),
            int(int(self.reverse)),
            int(int(self.manual_gear_shift)),
            int(self.gear),
        )

    @staticmethod
    def _from_c(c: CVehicleControl) -> VehicleControl:
        return VehicleControl(
            c.throttle,
            c.steer,
            c.brake,
            int(c.hand_brake) != 0,
            int(c.reverse) != 0,
            int(c.manual_gear_shift) != 0,
            int(c.gear),
        )


def _curve_to_c(curve: list[Vector2D]) -> Array[CVector2D]:
    out = (CVector2D * (len(curve)))()
    for i in range(len(curve)):
        out[i] = curve[i]._to_c()
    return out


def _curve_from_c(data: _Pointer[CVector2D], size: int) -> list[Vector2D]:
    return [Vector2D._from_c(data[i]) for i in range(size)]


def _ratios_from_c(data: _Pointer[c_double], size: int) -> list[float]:
    return [data[i] for i in range(size)]


def _ratios_f32(ratios: list[float]) -> list[float]:
    """A new list of the ratios in float32, as LibCarla's std::vector<float>."""
    return [_f32(r) for r in ratios]


def _ratios_to_c(ratios: list[float]) -> Array[c_double]:
    out = (c_double * (len(ratios)))()
    for i in range(len(ratios)):
        out[i] = ratios[i]
    return out


class WheelPhysicsControl:
    """Per-wheel physics: every field of CARLA's WheelPhysicsControl, with the
    Python API's names and LibCarla's defaults. The uint8_t codes (axle_type,
    external_torque_combine_method, sweep_shape, sweep_type) must be in [0, 255].
    """

    axle_type: int
    _offset: Vector3D
    _wheel_radius: float  # cm
    _wheel_width: float  # cm
    _wheel_mass: float  # kg
    _cornering_stiffness: float
    _friction_force_multiplier: float
    _side_slip_modifier: float
    _slip_threshold: float
    _skid_threshold: float
    _max_steer_angle: float  # degrees
    affected_by_steering: bool
    affected_by_brake: bool
    affected_by_handbrake: bool
    affected_by_engine: bool
    abs_enabled: bool
    traction_control_enabled: bool
    _max_wheelspin_rotation: float
    external_torque_combine_method: int
    _lateral_slip_graph: list[Vector2D]
    _suspension_axis: Vector3D
    _suspension_force_offset: Vector3D
    _suspension_max_raise: float
    _suspension_max_drop: float
    _suspension_damping_ratio: float
    _wheel_load_ratio: float
    _spring_rate: float
    _spring_preload: float
    suspension_smoothing: int
    _rollbar_scaling: float
    sweep_shape: int
    sweep_type: int
    _max_brake_torque: float  # Nm
    _max_hand_brake_torque: float  # Nm
    wheel_index: int
    _location: Location
    _old_location: Location
    _velocity: Vector3D
    __slots__ = (
        "axle_type",
        "_offset",
        "_wheel_radius",
        "_wheel_width",
        "_wheel_mass",
        "_cornering_stiffness",
        "_friction_force_multiplier",
        "_side_slip_modifier",
        "_slip_threshold",
        "_skid_threshold",
        "_max_steer_angle",
        "affected_by_steering",
        "affected_by_brake",
        "affected_by_handbrake",
        "affected_by_engine",
        "abs_enabled",
        "traction_control_enabled",
        "_max_wheelspin_rotation",
        "external_torque_combine_method",
        "_lateral_slip_graph",
        "_suspension_axis",
        "_suspension_force_offset",
        "_suspension_max_raise",
        "_suspension_max_drop",
        "_suspension_damping_ratio",
        "_wheel_load_ratio",
        "_spring_rate",
        "_spring_preload",
        "suspension_smoothing",
        "_rollbar_scaling",
        "sweep_shape",
        "sweep_type",
        "_max_brake_torque",
        "_max_hand_brake_torque",
        "wheel_index",
        "_location",
        "_old_location",
        "_velocity",
    )

    def __init__(
        self,
        axle_type: int = 0,
        offset: Optional[Vector3D] = None,
        wheel_radius: float = 30.0,
        wheel_width: float = 30.0,
        wheel_mass: float = 30.0,
        cornering_stiffness: float = 1000.0,
        friction_force_multiplier: float = 3.0,
        side_slip_modifier: float = 1.0,
        slip_threshold: float = 20.0,
        skid_threshold: float = 20.0,
        max_steer_angle: float = 70.0,
        affected_by_steering: bool = True,
        affected_by_brake: bool = True,
        affected_by_handbrake: bool = True,
        affected_by_engine: bool = True,
        abs_enabled: bool = False,
        traction_control_enabled: bool = False,
        max_wheelspin_rotation: float = 30.0,
        external_torque_combine_method: int = 0,
        lateral_slip_graph: Optional[list[Vector2D]] = None,
        suspension_axis: Optional[Vector3D] = None,
        suspension_force_offset: Optional[Vector3D] = None,
        suspension_max_raise: float = 10.0,
        suspension_max_drop: float = 10.0,
        suspension_damping_ratio: float = 0.5,
        wheel_load_ratio: float = 0.5,
        spring_rate: float = 250.0,
        spring_preload: float = 50.0,
        suspension_smoothing: int = 0,
        rollbar_scaling: float = 0.15,
        sweep_shape: int = 0,
        sweep_type: int = 0,
        max_brake_torque: float = 1500.0,
        max_hand_brake_torque: float = 3000.0,
        wheel_index: int = -1,
        location: Optional[Vector3D] = None,
        old_location: Optional[Vector3D] = None,
        velocity: Optional[Vector3D] = None,
    ) -> None:
        self.axle_type = axle_type
        # Vector and position parameters accept the other type, as in the Python API
        # (geometry._vector_or / _location_or): a compat warning, or a strict error.
        self._offset = _vector_or(
            offset,
            Vector3D(),
            "[tsc-compat] a Location passed as a Vector3D to WheelPhysicsControl(offset=...)",
        )
        self.wheel_radius = wheel_radius
        self.wheel_width = wheel_width
        self.wheel_mass = wheel_mass
        self.cornering_stiffness = cornering_stiffness
        self.friction_force_multiplier = friction_force_multiplier
        self.side_slip_modifier = side_slip_modifier
        self.slip_threshold = slip_threshold
        self.skid_threshold = skid_threshold
        self.max_steer_angle = max_steer_angle
        self.affected_by_steering = affected_by_steering
        self.affected_by_brake = affected_by_brake
        self.affected_by_handbrake = affected_by_handbrake
        self.affected_by_engine = affected_by_engine
        self.abs_enabled = abs_enabled
        self.traction_control_enabled = traction_control_enabled
        self.max_wheelspin_rotation = max_wheelspin_rotation
        self.external_torque_combine_method = external_torque_combine_method
        # A copy, as the official module converts the list to a std::vector.
        self._lateral_slip_graph = _copies(lateral_slip_graph) if lateral_slip_graph is not None else []
        self._suspension_axis = _vector_or(
            suspension_axis,
            Vector3D(0.0, 0.0, -1.0),
            "[tsc-compat] a Location passed as a Vector3D to WheelPhysicsControl(suspension_axis=...)",
        )
        self._suspension_force_offset = _vector_or(
            suspension_force_offset,
            Vector3D(),
            "[tsc-compat] a Location passed as a Vector3D to WheelPhysicsControl(suspension_force_offset=...)",
        )
        self.suspension_max_raise = suspension_max_raise
        self.suspension_max_drop = suspension_max_drop
        self.suspension_damping_ratio = suspension_damping_ratio
        self.wheel_load_ratio = wheel_load_ratio
        self.spring_rate = spring_rate
        self.spring_preload = spring_preload
        self.suspension_smoothing = suspension_smoothing
        self.rollbar_scaling = rollbar_scaling
        self.sweep_shape = sweep_shape
        self.sweep_type = sweep_type
        self.max_brake_torque = max_brake_torque
        self.max_hand_brake_torque = max_hand_brake_torque
        self.wheel_index = wheel_index
        self._location = _location_or(
            location, "[tsc-compat] a Vector3D passed as a Location to WheelPhysicsControl(location=...)"
        )
        self._old_location = _location_or(
            old_location,
            "[tsc-compat] a Vector3D passed as a Location to WheelPhysicsControl(old_location=...)",
        )
        self._velocity = _vector_or(
            velocity,
            Vector3D(),
            "[tsc-compat] a Location passed as a Vector3D to WheelPhysicsControl(velocity=...)",
        )

    @property
    def wheel_radius(self) -> float:
        return self._wheel_radius

    @wheel_radius.setter
    def wheel_radius(self, v: float) -> None:
        self._wheel_radius = _f32(v)

    @property
    def wheel_width(self) -> float:
        return self._wheel_width

    @wheel_width.setter
    def wheel_width(self, v: float) -> None:
        self._wheel_width = _f32(v)

    @property
    def wheel_mass(self) -> float:
        return self._wheel_mass

    @wheel_mass.setter
    def wheel_mass(self, v: float) -> None:
        self._wheel_mass = _f32(v)

    @property
    def cornering_stiffness(self) -> float:
        return self._cornering_stiffness

    @cornering_stiffness.setter
    def cornering_stiffness(self, v: float) -> None:
        self._cornering_stiffness = _f32(v)

    @property
    def friction_force_multiplier(self) -> float:
        return self._friction_force_multiplier

    @friction_force_multiplier.setter
    def friction_force_multiplier(self, v: float) -> None:
        self._friction_force_multiplier = _f32(v)

    @property
    def side_slip_modifier(self) -> float:
        return self._side_slip_modifier

    @side_slip_modifier.setter
    def side_slip_modifier(self, v: float) -> None:
        self._side_slip_modifier = _f32(v)

    @property
    def slip_threshold(self) -> float:
        return self._slip_threshold

    @slip_threshold.setter
    def slip_threshold(self, v: float) -> None:
        self._slip_threshold = _f32(v)

    @property
    def skid_threshold(self) -> float:
        return self._skid_threshold

    @skid_threshold.setter
    def skid_threshold(self, v: float) -> None:
        self._skid_threshold = _f32(v)

    @property
    def max_steer_angle(self) -> float:
        return self._max_steer_angle

    @max_steer_angle.setter
    def max_steer_angle(self, v: float) -> None:
        self._max_steer_angle = _f32(v)

    @property
    def max_wheelspin_rotation(self) -> float:
        return self._max_wheelspin_rotation

    @max_wheelspin_rotation.setter
    def max_wheelspin_rotation(self, v: float) -> None:
        self._max_wheelspin_rotation = _f32(v)

    @property
    def suspension_max_raise(self) -> float:
        return self._suspension_max_raise

    @suspension_max_raise.setter
    def suspension_max_raise(self, v: float) -> None:
        self._suspension_max_raise = _f32(v)

    @property
    def suspension_max_drop(self) -> float:
        return self._suspension_max_drop

    @suspension_max_drop.setter
    def suspension_max_drop(self, v: float) -> None:
        self._suspension_max_drop = _f32(v)

    @property
    def suspension_damping_ratio(self) -> float:
        return self._suspension_damping_ratio

    @suspension_damping_ratio.setter
    def suspension_damping_ratio(self, v: float) -> None:
        self._suspension_damping_ratio = _f32(v)

    @property
    def wheel_load_ratio(self) -> float:
        return self._wheel_load_ratio

    @wheel_load_ratio.setter
    def wheel_load_ratio(self, v: float) -> None:
        self._wheel_load_ratio = _f32(v)

    @property
    def spring_rate(self) -> float:
        return self._spring_rate

    @spring_rate.setter
    def spring_rate(self, v: float) -> None:
        self._spring_rate = _f32(v)

    @property
    def spring_preload(self) -> float:
        return self._spring_preload

    @spring_preload.setter
    def spring_preload(self, v: float) -> None:
        self._spring_preload = _f32(v)

    @property
    def rollbar_scaling(self) -> float:
        return self._rollbar_scaling

    @rollbar_scaling.setter
    def rollbar_scaling(self, v: float) -> None:
        self._rollbar_scaling = _f32(v)

    @property
    def max_brake_torque(self) -> float:
        return self._max_brake_torque

    @max_brake_torque.setter
    def max_brake_torque(self, v: float) -> None:
        self._max_brake_torque = _f32(v)

    @property
    def max_hand_brake_torque(self) -> float:
        return self._max_hand_brake_torque

    @max_hand_brake_torque.setter
    def max_hand_brake_torque(self, v: float) -> None:
        self._max_hand_brake_torque = _f32(v)

    @property
    def offset(self) -> Vector3D:
        return self._offset

    @offset.setter
    def offset(self, v: Vector3D) -> None:
        """v: Vector3D (a Location is accepted, as in the Python API); stored as a copy."""
        self._offset = _vector_arg(
            v, "[tsc-compat] a Location passed as a Vector3D to WheelPhysicsControl.offset"
        )

    @property
    def lateral_slip_graph(self) -> list[Vector2D]:
        """The stored list, as the official def_readwrite (a vector_of_vector2D
        bound to the wheel): changes made in place change the wheel."""
        return self._lateral_slip_graph

    @lateral_slip_graph.setter
    def lateral_slip_graph(self, v: list[Vector2D]) -> None:
        """Stored as a copy (new list, new points), as the official module."""
        self._lateral_slip_graph = _copies(v)

    @property
    def suspension_axis(self) -> Vector3D:
        return self._suspension_axis

    @suspension_axis.setter
    def suspension_axis(self, v: Vector3D) -> None:
        """v: Vector3D (a Location is accepted, as in the Python API); stored as a copy."""
        self._suspension_axis = _vector_arg(
            v, "[tsc-compat] a Location passed as a Vector3D to WheelPhysicsControl.suspension_axis"
        )

    @property
    def suspension_force_offset(self) -> Vector3D:
        return self._suspension_force_offset

    @suspension_force_offset.setter
    def suspension_force_offset(self, v: Vector3D) -> None:
        """v: Vector3D (a Location is accepted, as in the Python API); stored as a copy."""
        self._suspension_force_offset = _vector_arg(
            v, "[tsc-compat] a Location passed as a Vector3D to WheelPhysicsControl.suspension_force_offset"
        )

    @property
    def location(self) -> Location:
        return self._location

    @location.setter
    def location(self, v: Vector3D) -> None:
        """v: Location (a Vector3D is accepted, as in the Python API); stored as a copy."""
        self._location = _location_arg(
            v, "[tsc-compat] a Vector3D passed as a Location to WheelPhysicsControl.location"
        )

    @property
    def old_location(self) -> Location:
        return self._old_location

    @old_location.setter
    def old_location(self, v: Vector3D) -> None:
        """v: Location (a Vector3D is accepted, as in the Python API); stored as a copy."""
        self._old_location = _location_arg(
            v, "[tsc-compat] a Vector3D passed as a Location to WheelPhysicsControl.old_location"
        )

    @property
    def velocity(self) -> Vector3D:
        return self._velocity

    @velocity.setter
    def velocity(self, v: Vector3D) -> None:
        """v: Vector3D (a Location is accepted, as in the Python API); stored as a copy."""
        self._velocity = _vector_arg(
            v, "[tsc-compat] a Location passed as a Vector3D to WheelPhysicsControl.velocity"
        )

    def __eq__(self, other: object) -> bool:
        return _fields_eq(self, other)

    def __ne__(self, other: object) -> bool:
        return not (self == other)

    __hash__ = object.__hash__  # identity, as the Python API's

    def __repr__(self) -> str:
        # As the Python API's str(), quirks included: "offset" has no "=",
        # bools print as 1/0 and velocity as a Location.
        return (
            "WheelPhysicsControl(axle_type="
            + str(self.axle_type & 0xFF)
            + ", offset"
            + str(self.offset)
            + ", wheel_radius="
            + fmt_f32(self.wheel_radius)
            + ", wheel_width="
            + fmt_f32(self.wheel_width)
            + ", wheel_mass="
            + fmt_f32(self.wheel_mass)
            + ", cornering_stiffness="
            + fmt_f32(self.cornering_stiffness)
            + ", friction_force_multiplier="
            + fmt_f32(self.friction_force_multiplier)
            + ", side_slip_modifier="
            + fmt_f32(self.side_slip_modifier)
            + ", slip_threshold="
            + fmt_f32(self.slip_threshold)
            + ", skid_threshold="
            + fmt_f32(self.skid_threshold)
            + ", max_steer_angle="
            + fmt_f32(self.max_steer_angle)
            + ", affected_by_steering="
            + fmt_b01(self.affected_by_steering)
            + ", affected_by_brake="
            + fmt_b01(self.affected_by_brake)
            + ", affected_by_handbrake="
            + fmt_b01(self.affected_by_handbrake)
            + ", affected_by_engine="
            + fmt_b01(self.affected_by_engine)
            + ", abs_enabled="
            + fmt_b01(self.abs_enabled)
            + ", traction_control_enabled="
            + fmt_b01(self.traction_control_enabled)
            + ", max_wheelspin_rotation="
            + fmt_f32(self.max_wheelspin_rotation)
            + ", external_torque_combine_method="
            + str(self.external_torque_combine_method & 0xFF)
            + ", lateral_slip_graph="
            + fmt_list(self._lateral_slip_graph)
            + ", suspension_axis="
            + str(self.suspension_axis)
            + ", suspension_force_offset="
            + str(self.suspension_force_offset)
            + ", suspension_max_raise="
            + fmt_f32(self.suspension_max_raise)
            + ", suspension_max_drop="
            + fmt_f32(self.suspension_max_drop)
            + ", suspension_damping_ratio="
            + fmt_f32(self.suspension_damping_ratio)
            + ", wheel_load_ratio="
            + fmt_f32(self.wheel_load_ratio)
            + ", spring_rate="
            + fmt_f32(self.spring_rate)
            + ", spring_preload="
            + fmt_f32(self.spring_preload)
            + ", suspension_smoothing="
            + str(self.suspension_smoothing)
            + ", rollbar_scaling="
            + fmt_f32(self.rollbar_scaling)
            + ", sweep_shape="
            + str(self.sweep_shape & 0xFF)
            + ", sweep_type="
            + str(self.sweep_type & 0xFF)
            + ", max_brake_torque="
            + fmt_f32(self.max_brake_torque)
            + ", max_hand_brake_torque="
            + fmt_f32(self.max_hand_brake_torque)
            + ", wheel_index="
            + str(self.wheel_index)
            + ", location="
            + str(self.location)
            + ", old_location="
            + str(self.old_location)
            + ", velocity="
            + fmt_fields("Location", self.velocity)
            + ")"
        )

    def _to_c(self, slip: Array[CVector2D]) -> CWheelPhysicsControl:
        """slip: lateral_slip_graph in C layout; it must outlive the C call."""
        return CWheelPhysicsControl(
            slip,
            len(self._lateral_slip_graph),
            self.offset._to_c(),
            self.suspension_axis._to_c(),
            self.suspension_force_offset._to_c(),
            self.location._to_c(),
            self.old_location._to_c(),
            self.velocity._to_c(),
            self.wheel_radius,
            self.wheel_width,
            self.wheel_mass,
            self.cornering_stiffness,
            self.friction_force_multiplier,
            self.side_slip_modifier,
            self.slip_threshold,
            self.skid_threshold,
            self.max_steer_angle,
            self.max_wheelspin_rotation,
            self.suspension_max_raise,
            self.suspension_max_drop,
            self.suspension_damping_ratio,
            self.wheel_load_ratio,
            self.spring_rate,
            self.spring_preload,
            self.rollbar_scaling,
            self.max_brake_torque,
            self.max_hand_brake_torque,
            _u8(self.axle_type, "axle_type"),
            _u8(self.external_torque_combine_method, "external_torque_combine_method"),
            _u8(self.sweep_shape, "sweep_shape"),
            _u8(self.sweep_type, "sweep_type"),
            _i32(self.suspension_smoothing, "suspension_smoothing"),
            _i32(self.wheel_index, "wheel_index"),
            int(int(self.affected_by_steering)),
            int(int(self.affected_by_brake)),
            int(int(self.affected_by_handbrake)),
            int(int(self.affected_by_engine)),
            int(int(self.abs_enabled)),
            int(int(self.traction_control_enabled)),
        )

    def _copy(self) -> WheelPhysicsControl:
        """A deep copy: new vectors and a new lateral_slip_graph (issue #84)."""
        return WheelPhysicsControl(
            axle_type=self.axle_type,
            offset=self._offset,
            wheel_radius=self.wheel_radius,
            wheel_width=self.wheel_width,
            wheel_mass=self.wheel_mass,
            cornering_stiffness=self.cornering_stiffness,
            friction_force_multiplier=self.friction_force_multiplier,
            side_slip_modifier=self.side_slip_modifier,
            slip_threshold=self.slip_threshold,
            skid_threshold=self.skid_threshold,
            max_steer_angle=self.max_steer_angle,
            affected_by_steering=self.affected_by_steering,
            affected_by_brake=self.affected_by_brake,
            affected_by_handbrake=self.affected_by_handbrake,
            affected_by_engine=self.affected_by_engine,
            abs_enabled=self.abs_enabled,
            traction_control_enabled=self.traction_control_enabled,
            max_wheelspin_rotation=self.max_wheelspin_rotation,
            external_torque_combine_method=self.external_torque_combine_method,
            lateral_slip_graph=self._lateral_slip_graph,
            suspension_axis=self._suspension_axis,
            suspension_force_offset=self._suspension_force_offset,
            suspension_max_raise=self.suspension_max_raise,
            suspension_max_drop=self.suspension_max_drop,
            suspension_damping_ratio=self.suspension_damping_ratio,
            wheel_load_ratio=self.wheel_load_ratio,
            spring_rate=self.spring_rate,
            spring_preload=self.spring_preload,
            suspension_smoothing=self.suspension_smoothing,
            rollbar_scaling=self.rollbar_scaling,
            sweep_shape=self.sweep_shape,
            sweep_type=self.sweep_type,
            max_brake_torque=self.max_brake_torque,
            max_hand_brake_torque=self.max_hand_brake_torque,
            wheel_index=self.wheel_index,
            location=self._location,
            old_location=self._old_location,
            velocity=self._velocity,
        )

    @staticmethod
    def _from_c(w: CWheelPhysicsControl) -> WheelPhysicsControl:
        r = WheelPhysicsControl(
            axle_type=int(w.axle_type),
            offset=Vector3D._from_c(w.offset),
            wheel_radius=w.wheel_radius,
            wheel_width=w.wheel_width,
            wheel_mass=w.wheel_mass,
            cornering_stiffness=w.cornering_stiffness,
            friction_force_multiplier=w.friction_force_multiplier,
            side_slip_modifier=w.side_slip_modifier,
            slip_threshold=w.slip_threshold,
            skid_threshold=w.skid_threshold,
            max_steer_angle=w.max_steer_angle,
            affected_by_steering=int(w.affected_by_steering) != 0,
            affected_by_brake=int(w.affected_by_brake) != 0,
            affected_by_handbrake=int(w.affected_by_handbrake) != 0,
            affected_by_engine=int(w.affected_by_engine) != 0,
            abs_enabled=int(w.abs_enabled) != 0,
            traction_control_enabled=int(w.traction_control_enabled) != 0,
            max_wheelspin_rotation=w.max_wheelspin_rotation,
            external_torque_combine_method=int(w.external_torque_combine_method),
            suspension_axis=Vector3D._from_c(w.suspension_axis),
            suspension_force_offset=Vector3D._from_c(w.suspension_force_offset),
            suspension_max_raise=w.suspension_max_raise,
            suspension_max_drop=w.suspension_max_drop,
            suspension_damping_ratio=w.suspension_damping_ratio,
            wheel_load_ratio=w.wheel_load_ratio,
            spring_rate=w.spring_rate,
            spring_preload=w.spring_preload,
            suspension_smoothing=int(w.suspension_smoothing),
            rollbar_scaling=w.rollbar_scaling,
            sweep_shape=int(w.sweep_shape),
            sweep_type=int(w.sweep_type),
            max_brake_torque=w.max_brake_torque,
            max_hand_brake_torque=w.max_hand_brake_torque,
            wheel_index=int(w.wheel_index),
            location=Location._from_c(w.location),
            old_location=Location._from_c(w.old_location),
            velocity=Vector3D._from_c(w.velocity),
        )
        # Fresh from LibCarla: stored as is, not copied again.
        r._lateral_slip_graph = _curve_from_c(w.lateral_slip_graph, w.lateral_slip_graph_size)
        return r


class VehiclePhysicsControl:
    """Every field of CARLA's VehiclePhysicsControl, with the Python API's names
    and LibCarla's defaults.

    The list fields (torque_curve, steering_curve, forward_gear_ratios,
    reverse_gear_ratios, wheels) are values, as in the Python API (issue #84):
    the constructor and the setters store copies, and the getters return a new
    list of copies, so change a list and assign it back
    (w = pc.wheels; w[0].wheel_radius = 40.0; pc.wheels = w). The number of
    wheels must match the vehicle's. Values cross into LibCarla as float32.
    """

    _torque_curve: list[Vector2D]  # (rpm, torque)
    _max_torque: float  # Nm
    _max_rpm: float
    _idle_rpm: float
    _brake_effect: float
    _rev_up_moi: float
    _rev_down_rate: float
    differential_type: int
    _front_rear_split: float
    use_automatic_gears: bool
    _gear_change_time: float
    _final_ratio: float
    _forward_gear_ratios: list[float]
    _reverse_gear_ratios: list[float]
    _change_up_rpm: float
    _change_down_rpm: float
    _transmission_efficiency: float
    _mass: float  # kg
    _drag_coefficient: float
    _center_of_mass: Location  # m, vehicle frame
    _chassis_width: float
    _chassis_height: float
    _downforce_coefficient: float
    _drag_area: float
    _inertia_tensor_scale: Vector3D
    _sleep_threshold: float
    _sleep_slope_limit: float
    _steering_curve: list[Vector2D]  # (speed, steer factor)
    _wheels: list[WheelPhysicsControl]
    use_sweep_wheel_collision: bool
    __slots__ = (
        "_torque_curve",
        "_max_torque",
        "_max_rpm",
        "_idle_rpm",
        "_brake_effect",
        "_rev_up_moi",
        "_rev_down_rate",
        "differential_type",
        "_front_rear_split",
        "use_automatic_gears",
        "_gear_change_time",
        "_final_ratio",
        "_forward_gear_ratios",
        "_reverse_gear_ratios",
        "_change_up_rpm",
        "_change_down_rpm",
        "_transmission_efficiency",
        "_mass",
        "_drag_coefficient",
        "_center_of_mass",
        "_chassis_width",
        "_chassis_height",
        "_downforce_coefficient",
        "_drag_area",
        "_inertia_tensor_scale",
        "_sleep_threshold",
        "_sleep_slope_limit",
        "_steering_curve",
        "_wheels",
        "use_sweep_wheel_collision",
    )

    def __init__(
        self,
        torque_curve: Optional[list[Vector2D]] = None,
        max_torque: float = 300.0,
        max_rpm: float = 5000.0,
        idle_rpm: float = 1.0,
        brake_effect: float = 1.0,
        rev_up_moi: float = 1.0,
        rev_down_rate: float = 600.0,
        differential_type: int = 0,
        front_rear_split: float = 0.5,
        use_automatic_gears: bool = True,
        gear_change_time: float = 0.5,
        final_ratio: float = 4.0,
        forward_gear_ratios: Optional[list[float]] = None,
        reverse_gear_ratios: Optional[list[float]] = None,
        change_up_rpm: float = 4500.0,
        change_down_rpm: float = 2000.0,
        transmission_efficiency: float = 0.9,
        mass: float = 1000.0,
        drag_coefficient: float = 0.3,
        center_of_mass: Optional[Vector3D] = None,
        chassis_width: float = 180.0,
        chassis_height: float = 140.0,
        downforce_coefficient: float = 0.3,
        drag_area: float = 0.0,
        inertia_tensor_scale: Optional[Vector3D] = None,
        sleep_threshold: float = 10.0,
        sleep_slope_limit: float = 0.866,
        steering_curve: Optional[list[Vector2D]] = None,
        wheels: Optional[list[WheelPhysicsControl]] = None,
        use_sweep_wheel_collision: bool = False,
    ) -> None:
        # The lists are stored as copies, as the official module converts them
        # to std::vectors (issue #84).
        self._torque_curve = (
            _copies(torque_curve)
            if torque_curve is not None
            else [Vector2D(0.0, 500.0), Vector2D(5000.0, 500.0)]
        )
        self.max_torque = max_torque
        self.max_rpm = max_rpm
        self.idle_rpm = idle_rpm
        self.brake_effect = brake_effect
        self.rev_up_moi = rev_up_moi
        self.rev_down_rate = rev_down_rate
        self.differential_type = differential_type
        self.front_rear_split = front_rear_split
        self.use_automatic_gears = use_automatic_gears
        self.gear_change_time = gear_change_time
        self.final_ratio = final_ratio
        self._forward_gear_ratios = (
            _ratios_f32(forward_gear_ratios)
            if forward_gear_ratios is not None
            else [2.85, 2.02, 1.35, 1.0, 2.85, 2.02, 1.35, 1.0]
        )
        self._reverse_gear_ratios = (
            _ratios_f32(reverse_gear_ratios) if reverse_gear_ratios is not None else [2.86, 2.86]
        )
        self.change_up_rpm = change_up_rpm
        self.change_down_rpm = change_down_rpm
        self.transmission_efficiency = transmission_efficiency
        self.mass = mass
        self.drag_coefficient = drag_coefficient
        # Vector and position parameters accept the other type, as in the Python API.
        self._center_of_mass = _location_or(
            center_of_mass,
            "[tsc-compat] a Vector3D passed as a Location to VehiclePhysicsControl(center_of_mass=...)",
        )
        self.chassis_width = chassis_width
        self.chassis_height = chassis_height
        self.downforce_coefficient = downforce_coefficient
        self.drag_area = drag_area
        self._inertia_tensor_scale = _vector_or(
            inertia_tensor_scale,
            Vector3D(1.0, 1.0, 1.0),
            "[tsc-compat] a Location passed as a Vector3D to VehiclePhysicsControl(inertia_tensor_scale=...)",
        )
        self.sleep_threshold = sleep_threshold
        self.sleep_slope_limit = sleep_slope_limit
        self._steering_curve = (
            _copies(steering_curve)
            if steering_curve is not None
            else [Vector2D(0.0, 1.0), Vector2D(10.0, 0.5)]
        )
        self._wheels = _copies(wheels) if wheels is not None else []
        self.use_sweep_wheel_collision = use_sweep_wheel_collision

    @property
    def torque_curve(self) -> list[Vector2D]:
        return _copies(self._torque_curve)

    @torque_curve.setter
    def torque_curve(self, v: list[Vector2D]) -> None:
        self._torque_curve = _copies(v)

    @property
    def forward_gear_ratios(self) -> list[float]:
        return self._forward_gear_ratios.copy()

    @forward_gear_ratios.setter
    def forward_gear_ratios(self, v: list[float]) -> None:
        self._forward_gear_ratios = _ratios_f32(v)

    @property
    def reverse_gear_ratios(self) -> list[float]:
        return self._reverse_gear_ratios.copy()

    @reverse_gear_ratios.setter
    def reverse_gear_ratios(self, v: list[float]) -> None:
        self._reverse_gear_ratios = _ratios_f32(v)

    @property
    def steering_curve(self) -> list[Vector2D]:
        return _copies(self._steering_curve)

    @steering_curve.setter
    def steering_curve(self, v: list[Vector2D]) -> None:
        self._steering_curve = _copies(v)

    @property
    def wheels(self) -> list[WheelPhysicsControl]:
        return _copies(self._wheels)

    @wheels.setter
    def wheels(self, v: list[WheelPhysicsControl]) -> None:
        self._wheels = _copies(v)

    @property
    def max_torque(self) -> float:
        return self._max_torque

    @max_torque.setter
    def max_torque(self, v: float) -> None:
        self._max_torque = _f32(v)

    @property
    def max_rpm(self) -> float:
        return self._max_rpm

    @max_rpm.setter
    def max_rpm(self, v: float) -> None:
        self._max_rpm = _f32(v)

    @property
    def idle_rpm(self) -> float:
        return self._idle_rpm

    @idle_rpm.setter
    def idle_rpm(self, v: float) -> None:
        self._idle_rpm = _f32(v)

    @property
    def brake_effect(self) -> float:
        return self._brake_effect

    @brake_effect.setter
    def brake_effect(self, v: float) -> None:
        self._brake_effect = _f32(v)

    @property
    def rev_up_moi(self) -> float:
        return self._rev_up_moi

    @rev_up_moi.setter
    def rev_up_moi(self, v: float) -> None:
        self._rev_up_moi = _f32(v)

    @property
    def rev_down_rate(self) -> float:
        return self._rev_down_rate

    @rev_down_rate.setter
    def rev_down_rate(self, v: float) -> None:
        self._rev_down_rate = _f32(v)

    @property
    def front_rear_split(self) -> float:
        return self._front_rear_split

    @front_rear_split.setter
    def front_rear_split(self, v: float) -> None:
        self._front_rear_split = _f32(v)

    @property
    def gear_change_time(self) -> float:
        return self._gear_change_time

    @gear_change_time.setter
    def gear_change_time(self, v: float) -> None:
        self._gear_change_time = _f32(v)

    @property
    def final_ratio(self) -> float:
        return self._final_ratio

    @final_ratio.setter
    def final_ratio(self, v: float) -> None:
        self._final_ratio = _f32(v)

    @property
    def change_up_rpm(self) -> float:
        return self._change_up_rpm

    @change_up_rpm.setter
    def change_up_rpm(self, v: float) -> None:
        self._change_up_rpm = _f32(v)

    @property
    def change_down_rpm(self) -> float:
        return self._change_down_rpm

    @change_down_rpm.setter
    def change_down_rpm(self, v: float) -> None:
        self._change_down_rpm = _f32(v)

    @property
    def transmission_efficiency(self) -> float:
        return self._transmission_efficiency

    @transmission_efficiency.setter
    def transmission_efficiency(self, v: float) -> None:
        self._transmission_efficiency = _f32(v)

    @property
    def mass(self) -> float:
        return self._mass

    @mass.setter
    def mass(self, v: float) -> None:
        self._mass = _f32(v)

    @property
    def drag_coefficient(self) -> float:
        return self._drag_coefficient

    @drag_coefficient.setter
    def drag_coefficient(self, v: float) -> None:
        self._drag_coefficient = _f32(v)

    @property
    def chassis_width(self) -> float:
        return self._chassis_width

    @chassis_width.setter
    def chassis_width(self, v: float) -> None:
        self._chassis_width = _f32(v)

    @property
    def chassis_height(self) -> float:
        return self._chassis_height

    @chassis_height.setter
    def chassis_height(self, v: float) -> None:
        self._chassis_height = _f32(v)

    @property
    def downforce_coefficient(self) -> float:
        return self._downforce_coefficient

    @downforce_coefficient.setter
    def downforce_coefficient(self, v: float) -> None:
        self._downforce_coefficient = _f32(v)

    @property
    def drag_area(self) -> float:
        return self._drag_area

    @drag_area.setter
    def drag_area(self, v: float) -> None:
        self._drag_area = _f32(v)

    @property
    def sleep_threshold(self) -> float:
        return self._sleep_threshold

    @sleep_threshold.setter
    def sleep_threshold(self, v: float) -> None:
        self._sleep_threshold = _f32(v)

    @property
    def sleep_slope_limit(self) -> float:
        return self._sleep_slope_limit

    @sleep_slope_limit.setter
    def sleep_slope_limit(self, v: float) -> None:
        self._sleep_slope_limit = _f32(v)

    @property
    def center_of_mass(self) -> Location:
        return self._center_of_mass

    @center_of_mass.setter
    def center_of_mass(self, v: Vector3D) -> None:
        """v: Location (a Vector3D is accepted, as in the Python API); stored as a copy."""
        self._center_of_mass = _location_arg(
            v, "[tsc-compat] a Vector3D passed as a Location to VehiclePhysicsControl.center_of_mass"
        )

    @property
    def inertia_tensor_scale(self) -> Vector3D:
        return self._inertia_tensor_scale

    @inertia_tensor_scale.setter
    def inertia_tensor_scale(self, v: Vector3D) -> None:
        """v: Vector3D (a Location is accepted, as in the Python API); stored as a copy."""
        self._inertia_tensor_scale = _vector_arg(
            v, "[tsc-compat] a Location passed as a Vector3D to VehiclePhysicsControl.inertia_tensor_scale"
        )

    def __eq__(self, other: object) -> bool:
        return _fields_eq(self, other)

    def __ne__(self, other: object) -> bool:
        return not (self == other)

    __hash__ = object.__hash__  # identity, as the Python API's

    def __repr__(self) -> str:
        # As the Python API's str(): scalars through `ostream <<` (%g, bools as
        # 1/0, differential_type as a raw uint8_t char).
        return (
            "VehiclePhysicsControl(torque_curve="
            + fmt_list(self._torque_curve)
            + ", max_torque="
            + fmt_g32(self.max_torque)
            + ", max_rpm="
            + fmt_g32(self.max_rpm)
            + ", idle_rpm="
            + fmt_g32(self.idle_rpm)
            + ", brake_effect="
            + fmt_g32(self.brake_effect)
            + ", rev_up_moi="
            + fmt_g32(self.rev_up_moi)
            + ", rev_down_rate="
            + fmt_g32(self.rev_down_rate)
            + ", differential_type="
            + chr(self.differential_type & 0xFF)
            + ", front_rear_split="
            + fmt_g32(self.front_rear_split)
            + ", use_automatic_gears="
            + fmt_b01(self.use_automatic_gears)
            + ", gear_change_time="
            + fmt_g32(self.gear_change_time)
            + ", final_ratio="
            + fmt_g32(self.final_ratio)
            + ", forward_gear_ratios="
            + fmt_list([fmt_g32(x) for x in self._forward_gear_ratios])
            + ", reverse_gear_ratios="
            + fmt_list([fmt_g32(x) for x in self._reverse_gear_ratios])
            + ", change_up_rpm="
            + fmt_g32(self.change_up_rpm)
            + ", change_down_rpm="
            + fmt_g32(self.change_down_rpm)
            + ", transmission_efficiency="
            + fmt_g32(self.transmission_efficiency)
            + ", mass="
            + fmt_g32(self.mass)
            + ", drag_coefficient="
            + fmt_g32(self.drag_coefficient)
            + ", center_of_mass="
            + str(self.center_of_mass)
            + ", chassis_width="
            + fmt_g32(self.chassis_width)
            + ", chassis_height="
            + fmt_g32(self.chassis_height)
            + ", downforce_coefficient="
            + fmt_g32(self.downforce_coefficient)
            + ", drag_area="
            + fmt_g32(self.drag_area)
            + ", inertia_tensor_scale="
            + str(self.inertia_tensor_scale)
            + ", sleep_threshold="
            + fmt_g32(self.sleep_threshold)
            + ", sleep_slope_limit="
            + fmt_g32(self.sleep_slope_limit)
            + ", steering_curve="
            + fmt_list(self._steering_curve)
            + ", wheels="
            + fmt_list(self._wheels)
            + ", use_sweep_wheel_collision="
            + fmt_b01(self.use_sweep_wheel_collision)
            + ")"
        )

    @staticmethod
    def _get(vehicle: _cobj) -> VehiclePhysicsControl:
        out = (c_void_p * (1))()
        _check(tsc_vehicle_get_physics_control(vehicle, out))
        snapshot = Handle(out[0])  # owns the arrays the view points into
        view = (CVehiclePhysicsControl * (1))()
        _check(tsc_physics_control_view(snapshot.ptr, view))
        result = VehiclePhysicsControl._from_c(view[0])
        snapshot.release()
        return result

    def _c_buffer(self) -> Array[CVehiclePhysicsControl]:
        """The control in C layout. Every array it points to is a GC allocation
        referenced from it, so they stay alive as long as the result does."""
        slips = [_curve_to_c(w._lateral_slip_graph) for w in self._wheels]
        wheels = (CWheelPhysicsControl * (len(self._wheels)))()
        for i in range(len(self._wheels)):
            wheels[i] = self._wheels[i]._to_c(slips[i])
        c = (CVehiclePhysicsControl * (1))()
        c[0] = self._to_c(
            _curve_to_c(self._torque_curve),
            _curve_to_c(self._steering_curve),
            _ratios_to_c(self._forward_gear_ratios),
            _ratios_to_c(self._reverse_gear_ratios),
            wheels,
        )
        return c

    def _apply(self, vehicle: _cobj) -> None:
        _check(tsc_vehicle_apply_physics_control(vehicle, self._c_buffer()))

    def _to_c(
        self,
        torque: Array[CVector2D],
        steering: Array[CVector2D],
        forward: Array[c_double],
        reverse: Array[c_double],
        wheels: Array[CWheelPhysicsControl],
    ) -> CVehiclePhysicsControl:
        return CVehiclePhysicsControl(
            torque,
            len(self._torque_curve),
            steering,
            len(self._steering_curve),
            forward,
            len(self._forward_gear_ratios),
            reverse,
            len(self._reverse_gear_ratios),
            wheels,
            len(self._wheels),
            self.max_torque,
            self.max_rpm,
            self.idle_rpm,
            self.brake_effect,
            self.rev_up_moi,
            self.rev_down_rate,
            self.front_rear_split,
            self.gear_change_time,
            self.final_ratio,
            self.change_up_rpm,
            self.change_down_rpm,
            self.transmission_efficiency,
            self.mass,
            self.drag_coefficient,
            self.chassis_width,
            self.chassis_height,
            self.downforce_coefficient,
            self.drag_area,
            self.sleep_threshold,
            self.sleep_slope_limit,
            self.center_of_mass._to_c(),
            self.inertia_tensor_scale._to_c(),
            _u8(self.differential_type, "differential_type"),
            int(int(self.use_automatic_gears)),
            int(int(self.use_sweep_wheel_collision)),
            int(0),
        )

    @staticmethod
    def _from_c(c: CVehiclePhysicsControl) -> VehiclePhysicsControl:
        r = VehiclePhysicsControl(
            max_torque=c.max_torque,
            max_rpm=c.max_rpm,
            idle_rpm=c.idle_rpm,
            brake_effect=c.brake_effect,
            rev_up_moi=c.rev_up_moi,
            rev_down_rate=c.rev_down_rate,
            differential_type=int(c.differential_type),
            front_rear_split=c.front_rear_split,
            use_automatic_gears=int(c.use_automatic_gears) != 0,
            gear_change_time=c.gear_change_time,
            final_ratio=c.final_ratio,
            change_up_rpm=c.change_up_rpm,
            change_down_rpm=c.change_down_rpm,
            transmission_efficiency=c.transmission_efficiency,
            mass=c.mass,
            drag_coefficient=c.drag_coefficient,
            center_of_mass=Location._from_c(c.center_of_mass),
            chassis_width=c.chassis_width,
            chassis_height=c.chassis_height,
            downforce_coefficient=c.downforce_coefficient,
            drag_area=c.drag_area,
            inertia_tensor_scale=Vector3D._from_c(c.inertia_tensor_scale),
            sleep_threshold=c.sleep_threshold,
            sleep_slope_limit=c.sleep_slope_limit,
            use_sweep_wheel_collision=int(c.use_sweep_wheel_collision) != 0,
        )
        # The lists are fresh from LibCarla: stored as they are, not copied again.
        r._torque_curve = _curve_from_c(c.torque_curve, c.torque_curve_size)
        r._forward_gear_ratios = _ratios_from_c(c.forward_gear_ratios, c.forward_gear_ratios_size)
        r._reverse_gear_ratios = _ratios_from_c(c.reverse_gear_ratios, c.reverse_gear_ratios_size)
        r._steering_curve = _curve_from_c(c.steering_curve, c.steering_curve_size)
        r._wheels = [WheelPhysicsControl._from_c(c.wheels[i]) for i in range(c.wheel_count)]
        return r


class WalkerControl:
    _direction: Vector3D  # world-space direction (normalized by CARLA)
    _speed: float  # m/s
    jump: bool
    __slots__ = ("_direction", "_speed", "jump")

    def __init__(self, direction: Optional[Vector3D] = None, speed: float = 0.0, jump: bool = False) -> None:
        """direction: Optional[Vector3D] (a Location is accepted as in the Python API)."""
        self._direction = _vector_or(
            direction,
            Vector3D(1.0, 0.0, 0.0),
            "[tsc-compat] a Location passed as a Vector3D to WalkerControl(direction=...)",
        )
        self.speed = speed
        self.jump = jump

    @property
    def speed(self) -> float:
        return self._speed

    @speed.setter
    def speed(self, v: float) -> None:
        self._speed = _f32(v)

    @property
    def direction(self) -> Vector3D:
        return self._direction

    @direction.setter
    def direction(self, v: Vector3D) -> None:
        """v: Vector3D (a Location is accepted, as in the Python API); stored as a copy."""
        self._direction = _vector_arg(
            v, "[tsc-compat] a Location passed as a Vector3D to WalkerControl.direction"
        )

    def __eq__(self, other: object) -> bool:
        return _fields_eq(self, other)

    def __ne__(self, other: object) -> bool:
        return not (self == other)

    __hash__ = object.__hash__  # identity, as the Python API's

    def __repr__(self) -> str:
        return fmt_fields("WalkerControl", self)

    def _to_c(self) -> CWalkerControl:
        return CWalkerControl(self.direction._to_c(), self.speed, int(int(self.jump)), int(0))

    @staticmethod
    def _from_c(c: CWalkerControl) -> WalkerControl:
        return WalkerControl(Vector3D._from_c(c.direction), c.speed, int(c.jump) != 0)


@_finish
class VehicleLightState(_Enum):
    """Vehicle light bit flags (combine with |), as carla.VehicleLightState."""

    NONE = 0
    Position = 0x1
    LowBeam = 0x1 << 1
    HighBeam = 0x1 << 2
    Brake = 0x1 << 3
    RightBlinker = 0x1 << 4
    LeftBlinker = 0x1 << 5
    Reverse = 0x1 << 6
    Fog = 0x1 << 7
    Interior = 0x1 << 8
    Special1 = 0x1 << 9
    Special2 = 0x1 << 10
    All = 0xFFFFFFFF


@_finish
class TrafficLightState(_Enum):
    Red = 0
    Yellow = 1
    Green = 2
    Off = 3
    Unknown = 4
