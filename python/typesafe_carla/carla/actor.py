# Actor hierarchy: Actor, Vehicle, and ActorList.
#
#   Actor
#   └── Vehicle
#
# Conversions are explicit and checked: Actor.as_vehicle() raises
# ActorTypeError when the actor is not a vehicle. For Python API
# compatibility, Actor also has the subclass methods (converting at run time),
# declared @deprecated so that a type checker reports them (see the end of
# class Actor).


from __future__ import annotations

from collections.abc import Callable, Iterator
from ctypes import (
    Array,
    c_double,
    c_int32,
    c_size_t,
    c_uint8,
    c_uint32,
    c_void_p,
)
from typing import TYPE_CHECKING, Any, Optional, overload

from typing_extensions import deprecated

from ._callbacks import _stop_gbuffers, _unregister_callback
from ._carla_ref import carla_api_missing_in
from ._enum import _Enum, _finish
from ._ffi import (
    TSC_KIND_VEHICLE,
    TSC_KIND_WALKER_AI_CONTROLLER,
    CBoundingBox,
    CString,
    CStringList,
    CTransform,
    CTransformList,
    CVector3D,
    CVehicleControl,
    Handle,
    ref,
    take_string,
    take_string_list,
    tsc_actor_add_angular_impulse,
    tsc_actor_add_force,
    tsc_actor_add_force_at_location,
    tsc_actor_add_impulse,
    tsc_actor_add_impulse_at_location,
    tsc_actor_add_torque,
    tsc_actor_apply_texture_color,
    tsc_actor_apply_texture_float_color,
    tsc_actor_as_vehicle,
    tsc_actor_destroy,
    tsc_actor_disable_constant_acceleration,
    tsc_actor_disable_constant_velocity,
    tsc_actor_enable_constant_acceleration,
    tsc_actor_enable_constant_velocity,
    tsc_actor_get_acceleration,
    tsc_actor_get_actor_class_name,
    tsc_actor_get_actor_name,
    tsc_actor_get_actor_state,
    tsc_actor_get_angular_velocity,
    tsc_actor_get_attributes,
    tsc_actor_get_bone_names,
    tsc_actor_get_bone_relative_transforms,
    tsc_actor_get_bone_world_transforms,
    tsc_actor_get_bounding_box,
    tsc_actor_get_component_names,
    tsc_actor_get_component_relative_transform,
    tsc_actor_get_component_world_transform,
    tsc_actor_get_id,
    tsc_actor_get_location,
    tsc_actor_get_parent,
    tsc_actor_get_semantic_tags,
    tsc_actor_get_socket_names,
    tsc_actor_get_socket_relative_transforms,
    tsc_actor_get_socket_world_transforms,
    tsc_actor_get_transform,
    tsc_actor_get_type_id,
    tsc_actor_get_velocity,
    tsc_actor_is_active,
    tsc_actor_is_alive,
    tsc_actor_is_dormant,
    tsc_actor_list_filter,
    tsc_actor_list_get,
    tsc_actor_list_size,
    tsc_actor_set_collisions,
    tsc_actor_set_enable_gravity,
    tsc_actor_set_location,
    tsc_actor_set_simulate_physics,
    tsc_actor_set_target_angular_velocity,
    tsc_actor_set_target_velocity,
    tsc_actor_set_transform,
    tsc_handle_kind,
    tsc_transform_list_free,
    tsc_vehicle_apply_control,
    tsc_vehicle_get_control,
    tsc_vehicle_get_light_state,
    tsc_vehicle_get_speed_limit,
    tsc_vehicle_get_traffic_light_state,
    tsc_vehicle_is_at_traffic_light,
    tsc_vehicle_set_autopilot,
    tsc_vehicle_set_light_state,
)
from ._ffi_c import TSC_KIND_SENSOR, TSC_KIND_TRAFFIC_LIGHT, TSC_KIND_TRAFFIC_SIGN, TSC_KIND_WALKER
from ._fmt import fmt_list
from ._rt import _cobj, _cstr
from ._strict import compat_shortcut
from .control import VehicleControl, VehiclePhysicsControl
from .errors import ActorTypeError, _check, _check_light_state, _check_port, _i32, _normalize_index
from .geometry import BoundingBox, Location, Transform, Vector3D, _location_ref, _vector_ref
from .texture import TextureColor, TextureFloatColor

if TYPE_CHECKING:
    from .control import WalkerControl
    from .map import Waypoint
    from .sensor import Sensor, SensorData
    from .v2x import CustomV2XBytes
    from .traffic_light import TrafficLight, TrafficSign
    from .vehicle import (
        AckermannControllerSettings,
        VehicleAckermannControl,
        VehicleDoor,
        VehicleFailureState,
        VehicleTelemetryData,
        VehicleWheelLocation,
    )
    from .walker import Walker, WalkerAIController, WalkerBoneControlIn, WalkerBoneControlOut
    from .world import World

TM_DEFAULT_PORT = 8000


@_finish
class ActorState(_Enum):
    """Actor.actor_state values (rpc::ActorState). LibCarla also has 3
    (PendingKill), which the Python API has no name for. A destroyed actor's
    state cannot be read (CarlaError); is_active is then False."""

    Invalid = 0
    Active = 1
    Dormant = 2


def _take_transforms(out: Array[CTransformList]) -> list[Transform]:
    """Copies an owned tsc_transform_list_t and frees it."""
    result = [Transform._from_c(out[0].items[i]) for i in range(out[0].size)]
    tsc_transform_list_free(out)
    return result


class Actor:
    _h: Handle
    __slots__ = ("_h",)

    def __init__(self, h: Handle) -> None:
        self._h = h

    @property
    def id(self) -> int:
        out = (c_uint32 * (1))()
        _check(tsc_actor_get_id(self._h.ptr, out))
        return int(out[0])

    @property
    def type_id(self) -> str:
        out = (CString * (1))()
        _check(tsc_actor_get_type_id(self._h.ptr, out))
        return take_string(out)

    @property
    def is_alive(self) -> bool:
        out = (c_int32 * (1))()
        _check(tsc_actor_is_alive(self._h.ptr, out))
        return int(out[0]) != 0

    def get_transform(self) -> Transform:
        out = (CTransform * (1))()
        _check(tsc_actor_get_transform(self._h.ptr, out))
        return Transform._from_c(out[0])

    def set_transform(self, transform: Transform) -> None:
        t = (CTransform * (1))()
        t[0] = transform._to_c()
        _check(tsc_actor_set_transform(self._h.ptr, t))

    def get_location(self) -> Location:
        out = (CVector3D * (1))()
        _check(tsc_actor_get_location(self._h.ptr, out))
        return Location._from_c(out[0])

    def set_location(self, location: Vector3D) -> None:
        """location: Location (a Vector3D is accepted as in the Python API)."""
        self._vector_call(
            tsc_actor_set_location,
            _location_ref(location, "[tsc-compat] a Vector3D passed as a Location to Actor.set_location"),
        )

    def get_velocity(self) -> Vector3D:
        out = (CVector3D * (1))()
        _check(tsc_actor_get_velocity(self._h.ptr, out))
        return Vector3D._from_c(out[0])

    def set_target_velocity(self, velocity: Vector3D) -> None:
        """velocity: Vector3D, m/s (a Location is accepted as in the Python API)."""
        self._vector_call(
            tsc_actor_set_target_velocity,
            _vector_ref(
                velocity, "[tsc-compat] a Location passed as a Vector3D to Actor.set_target_velocity"
            ),
        )

    def get_acceleration(self) -> Vector3D:
        out = (CVector3D * (1))()
        _check(tsc_actor_get_acceleration(self._h.ptr, out))
        return Vector3D._from_c(out[0])

    @property
    def bounding_box(self) -> BoundingBox:
        """The actor's bounding box in its local space."""
        out = (CBoundingBox * (1))()
        _check(tsc_actor_get_bounding_box(self._h.ptr, out))
        return BoundingBox._from_c(out[0])

    def _vector_call(self, fn: Callable[..., int], v: Vector3D) -> None:
        p = (CVector3D * (1))()
        p[0] = v._to_c()
        _check(fn(self._h.ptr, p))

    def set_target_angular_velocity(self, angular_velocity: Vector3D) -> None:
        """angular_velocity: Vector3D, degrees per second (a Location is accepted as in the Python API)."""
        self._vector_call(
            tsc_actor_set_target_angular_velocity,
            _vector_ref(
                angular_velocity,
                "[tsc-compat] a Location passed as a Vector3D to Actor.set_target_angular_velocity",
            ),
        )

    def add_impulse(self, impulse: Vector3D) -> None:
        """impulse: Vector3D (a Location is accepted as in the Python API)."""
        self._vector_call(
            tsc_actor_add_impulse,
            _vector_ref(impulse, "[tsc-compat] a Location passed as a Vector3D to Actor.add_impulse"),
        )

    def add_force(self, force: Vector3D) -> None:
        """force: Vector3D (a Location is accepted as in the Python API)."""
        self._vector_call(
            tsc_actor_add_force,
            _vector_ref(force, "[tsc-compat] a Location passed as a Vector3D to Actor.add_force"),
        )

    def add_angular_impulse(self, angular_impulse: Vector3D) -> None:
        """angular_impulse: Vector3D (a Location is accepted as in the Python API)."""
        self._vector_call(
            tsc_actor_add_angular_impulse,
            _vector_ref(
                angular_impulse, "[tsc-compat] a Location passed as a Vector3D to Actor.add_angular_impulse"
            ),
        )

    def add_torque(self, torque: Vector3D) -> None:
        """torque: Vector3D (a Location is accepted as in the Python API)."""
        self._vector_call(
            tsc_actor_add_torque,
            _vector_ref(torque, "[tsc-compat] a Location passed as a Vector3D to Actor.add_torque"),
        )

    def set_simulate_physics(self, enabled: bool = True) -> None:
        _check(tsc_actor_set_simulate_physics(self._h.ptr, int(int(enabled))))

    def set_enable_gravity(self, enabled: bool = True) -> None:
        _check(tsc_actor_set_enable_gravity(self._h.ptr, int(int(enabled))))

    def get_angular_velocity(self) -> Vector3D:
        out = (CVector3D * (1))()
        _check(tsc_actor_get_angular_velocity(self._h.ptr, out))
        return Vector3D._from_c(out[0])

    # --- State and identity (issue #19) ---------------------------------------

    @property
    def actor_state(self) -> int:
        """An ActorState value."""
        out = (c_int32 * (1))()
        _check(tsc_actor_get_actor_state(self._h.ptr, out))
        return int(out[0])

    def _flag(self, fn: Callable[..., int]) -> bool:
        out = (c_int32 * (1))()
        _check(fn(self._h.ptr, out))
        return int(out[0]) != 0

    def _string(self, fn: Callable[..., int]) -> str:
        out = (CString * (1))()
        _check(fn(self._h.ptr, out))
        return take_string(out)

    @property
    def is_active(self) -> bool:
        return self._flag(tsc_actor_is_active)

    @property
    def is_dormant(self) -> bool:
        return self._flag(tsc_actor_is_dormant)

    @property
    def parent(self) -> Optional[Actor]:
        """The actor this one is attached to, or None."""
        out = (c_void_p * (1))()
        _check(tsc_actor_get_parent(self._h.ptr, out))
        if not out[0]:
            return None
        return _make_actor(out[0])

    @property
    def semantic_tags(self) -> list[int]:
        """CityObjectLabel values of the actor's components."""
        count = (c_size_t * (1))()
        _check(tsc_actor_get_semantic_tags(self._h.ptr, None, 0, count))
        n = count[0]
        tags = (c_uint8 * (n if n > 0 else 1))()
        _check(tsc_actor_get_semantic_tags(self._h.ptr, tags, n, count))
        return [int(tags[i]) for i in range(min(n, count[0]))]

    @property
    def attributes(self) -> dict[str, str]:
        """The blueprint attributes the actor was spawned with: id -> value."""
        ids = (CStringList * (1))()
        values = (CStringList * (1))()
        _check(tsc_actor_get_attributes(self._h.ptr, ids, values))
        keys = take_string_list(ids)
        vals = take_string_list(values)
        return {keys[i]: vals[i] for i in range(len(keys))}

    def get_actor_name(self) -> str:
        """The name of the Unreal actor (one RPC)."""
        return self._string(tsc_actor_get_actor_name)

    def get_actor_class_name(self) -> str:
        """The name of the Unreal actor's class (one RPC)."""
        return self._string(tsc_actor_get_actor_class_name)

    # --- Physics (issue #19) -------------------------------------------------

    def set_collisions(self, enabled: bool = True) -> None:
        _check(tsc_actor_set_collisions(self._h.ptr, int(int(enabled))))

    def enable_constant_velocity(self, velocity: Vector3D) -> None:
        """velocity: Vector3D, m/s, in the actor's local space (a Location is
        accepted as in the Python API)."""
        self._vector_call(
            tsc_actor_enable_constant_velocity,
            _vector_ref(
                velocity, "[tsc-compat] a Location passed as a Vector3D to Actor.enable_constant_velocity"
            ),
        )

    def disable_constant_velocity(self) -> None:
        _check(tsc_actor_disable_constant_velocity(self._h.ptr))

    def enable_constant_acceleration(self, acceleration: Vector3D) -> None:
        """acceleration: Vector3D, m/s^2 (a Location is accepted as in the
        Python API). CARLA ue58-dev only."""
        carla_api_missing_in("Actor.enable_constant_acceleration", "0.10.0", "ue5-dev")
        self._vector_call(
            tsc_actor_enable_constant_acceleration,
            _vector_ref(
                acceleration,
                "[tsc-compat] a Location passed as a Vector3D to Actor.enable_constant_acceleration",
            ),
        )

    def disable_constant_acceleration(self) -> None:
        carla_api_missing_in("Actor.disable_constant_acceleration", "0.10.0", "ue5-dev")
        _check(tsc_actor_disable_constant_acceleration(self._h.ptr))

    def _vector_at_call(self, fn: Callable[[_cobj, Any, Any], int], v: Vector3D, location: Location) -> None:
        _check(fn(self._h.ptr, ref(v._to_c()), ref(location._to_c())))

    def add_force_at_location(self, force: Vector3D, location: Vector3D) -> None:
        """force: Vector3D (N); location: Location, world space, where it acts.
        (A Location as the force, or a Vector3D as the location, is accepted as
        in the Python API.)"""
        self._vector_at_call(
            tsc_actor_add_force_at_location,
            _vector_ref(force, "[tsc-compat] a Location passed as a Vector3D to Actor.add_force_at_location"),
            _location_ref(
                location, "[tsc-compat] a Vector3D passed as a Location to Actor.add_force_at_location"
            ),
        )

    def add_impulse_at_location(self, impulse: Vector3D, location: Vector3D) -> None:
        """impulse: Vector3D (N*s); location: Location, world space, where it
        acts. (A Location as the impulse, or a Vector3D as the location, is
        accepted as in the Python API.)"""
        self._vector_at_call(
            tsc_actor_add_impulse_at_location,
            _vector_ref(
                impulse, "[tsc-compat] a Location passed as a Vector3D to Actor.add_impulse_at_location"
            ),
            _location_ref(
                location, "[tsc-compat] a Vector3D passed as a Location to Actor.add_impulse_at_location"
            ),
        )

    # --- Skeleton: bones, components, sockets (issue #19) --------------------
    # One RPC each. They need LibCarla and a server newer than CARLA 0.10.0
    # (ue5-dev); otherwise they raise CarlaError.

    def _names(self, fn: Callable[..., int]) -> list[str]:
        out = (CStringList * (1))()
        _check(fn(self._h.ptr, out))
        return take_string_list(out)

    def _transforms(self, fn: Callable[..., int]) -> list[Transform]:
        out = (CTransformList * (1))()
        _check(fn(self._h.ptr, out))
        return _take_transforms(out)

    def _component_transform(self, fn: Callable[..., int], component_name: str) -> Transform:
        out = (CTransform * (1))()
        _check(fn(self._h.ptr, *_cstr(component_name), out))
        return Transform._from_c(out[0])

    def get_bone_names(self) -> list[str]:
        """Bones of the actor's first skinned mesh (CarlaError when it has none)."""
        return self._names(tsc_actor_get_bone_names)

    def get_bone_world_transforms(self) -> list[Transform]:
        return self._transforms(tsc_actor_get_bone_world_transforms)

    def get_bone_relative_transforms(self) -> list[Transform]:
        """In the space of the owning skinned mesh component."""
        return self._transforms(tsc_actor_get_bone_relative_transforms)

    def get_component_names(self) -> list[str]:
        return self._names(tsc_actor_get_component_names)

    def get_component_world_transform(self, component_name: str) -> Transform:
        """CarlaError for an unknown component."""
        return self._component_transform(tsc_actor_get_component_world_transform, component_name)

    def get_component_relative_transform(self, component_name: str) -> Transform:
        """Relative to the component's parent. CarlaError for an unknown component."""
        return self._component_transform(tsc_actor_get_component_relative_transform, component_name)

    def get_socket_names(self) -> list[str]:
        return self._names(tsc_actor_get_socket_names)

    def get_socket_world_transforms(self) -> list[Transform]:
        return self._transforms(tsc_actor_get_socket_world_transforms)

    def get_socket_relative_transforms(self) -> list[Transform]:
        return self._transforms(tsc_actor_get_socket_relative_transforms)

    # --- Textures (issue #19) --------------------------------------------------

    @overload
    def apply_texture(self, material_parameter: int, texture: TextureColor) -> None: ...
    @overload
    def apply_texture(self, material_parameter: int, texture: TextureFloatColor) -> None: ...
    def apply_texture(self, material_parameter: int, texture: TextureColor | TextureFloatColor) -> None:
        """material_parameter: a MaterialParameter value."""
        index = _i32(material_parameter, "material_parameter")
        if isinstance(texture, TextureColor):
            _check(tsc_actor_apply_texture_color(self._h.ptr, index, ref(texture._to_c())))
        else:
            _check(tsc_actor_apply_texture_float_color(self._h.ptr, index, ref(texture._to_c())))

    def destroy(self) -> bool:
        """Destroys the actor in the simulation. Returns False if it was already gone.

        For a sensor in callback mode, through any handle of it, this also
        unregisters the callback and discards what it has not received.
        """
        actor_id = self.id
        out = (c_int32 * (1))()
        # Both registry steps take _Locked (the callback thread, issue #86), but
        # not the RPC: once this returns, no callback of the sensor starts.
        _stop_gbuffers(actor_id)  # while the server still knows the actor
        _check(tsc_actor_destroy(self._h.ptr, out))
        _unregister_callback(actor_id)
        return int(out[0]) != 0

    def is_vehicle(self) -> bool:
        return int(tsc_handle_kind(self._h.ptr)) == TSC_KIND_VEHICLE

    def __eq__(self, other: object) -> bool:
        return isinstance(other, Actor) and self.id == other.id

    def __ne__(self, other: object) -> bool:
        return not (self == other)

    def __hash__(self) -> int:
        return hash(self.id)

    def __repr__(self) -> str:
        """`Actor(id=.., type=..)`, as the Python API's str(); its subclasses
        (Vehicle, Walker, Sensor, TrafficLight, ...) print the same."""
        return f"Actor(id={self.id}, type={self.type_id})"

    def as_vehicle(self) -> Vehicle:
        """Checked conversion. Raises ActorTypeError if this actor is not a vehicle."""
        out = (c_void_p * (1))()
        _check(tsc_actor_as_vehicle(self._h.ptr, out))
        return Vehicle(Handle(out[0]))

    def is_sensor(self) -> bool:
        from .sensor import _Actor__is_sensor

        return _Actor__is_sensor(self)

    def as_sensor(self) -> Sensor:
        """Checked conversion. Raises ActorTypeError if this actor is not a sensor."""
        from .sensor import _Actor__as_sensor

        return _Actor__as_sensor(self)

    def is_traffic_sign(self) -> bool:
        """True for traffic signs and traffic lights."""
        from .traffic_light import _Actor__is_traffic_sign

        return _Actor__is_traffic_sign(self)

    def as_traffic_sign(self) -> TrafficSign:
        """Checked conversion (traffic signs and traffic lights). Raises
        ActorTypeError for any other actor."""
        from .traffic_light import _Actor__as_traffic_sign

        return _Actor__as_traffic_sign(self)

    def is_traffic_light(self) -> bool:
        from .traffic_light import _Actor__is_traffic_light

        return _Actor__is_traffic_light(self)

    def as_traffic_light(self) -> TrafficLight:
        """Checked conversion. Raises ActorTypeError if this actor is not a traffic light."""
        from .traffic_light import _Actor__as_traffic_light

        return _Actor__as_traffic_light(self)

    def is_walker(self) -> bool:
        from .walker import _Actor__is_walker

        return _Actor__is_walker(self)

    def as_walker(self) -> Walker:
        """Checked conversion. Raises ActorTypeError if this actor is not a walker."""
        from .walker import _Actor__as_walker

        return _Actor__as_walker(self)

    def as_walker_ai_controller(self) -> WalkerAIController:
        """Checked conversion. Raises ActorTypeError otherwise."""
        from .walker import _Actor__as_walker_ai_controller

        return _Actor__as_walker_ai_controller(self)

    def get_world(self) -> World:
        """The world the actor belongs to (LibCarla's Actor::GetWorld)."""
        from .world import _Actor__get_world

        return _Actor__get_world(self)

    # --- Python-API compatibility shortcuts (README: "Writing new scenarios") ---------------
    #
    # The CARLA Python API returns the concrete subclass from world.get_actor(),
    # so `world.get_actor(i).apply_control(...)` works there; so it does here
    # (get_actor() returns a Vehicle at run time). Typed as an Actor, though,
    # the call is not checked for the actor kind: each subclass method is
    # declared here too, @deprecated, so a type checker reports it (ty's
    # `deprecated` rule), with the subclass's signature. At run time it does
    # the checked as_*() conversion (ActorTypeError for another kind), with a
    # one-time warning (an error with TYPESAFE_CARLA_STRICT=1): compat_shortcut's,
    # so the decorators pass category=None (no DeprecationWarning besides it).

    @deprecated(
        "Actor.apply_control is a compatibility shortcut: call as_vehicle() or as_walker() first",
        category=None,
    )
    def apply_control(self, control: VehicleControl | WalkerControl) -> None:
        from .control import WalkerControl

        if isinstance(control, WalkerControl):
            compat_shortcut(
                "Actor.apply_control",
                "[tsc-compat] Actor.apply_control(WalkerControl) without as_walker()",
                "call as_walker() first",
            )
            self.as_walker().apply_control(control)
        else:
            compat_shortcut(
                "Actor.apply_control",
                "[tsc-compat] Actor.apply_control(VehicleControl) without as_vehicle()",
                "call as_vehicle() first",
            )
            self.as_vehicle().apply_control(control)

    @deprecated("Actor.get_control is a compatibility shortcut: call as_vehicle() first", category=None)
    def get_control(self) -> VehicleControl:
        """Vehicles only: the return type cannot depend on the actor kind.

        Use as_walker().get_control() for a walker's WalkerControl."""
        compat_shortcut(
            "Actor.get_control",
            "[tsc-compat] Actor.get_control() without as_vehicle()",
            "call as_vehicle() first",
        )
        if self.is_walker():
            raise ActorTypeError(
                f"actor {self.id} is a walker; Actor.get_control() returns a "
                "VehicleControl, use as_walker().get_control()"
            )
        return self.as_vehicle().get_control()

    @deprecated(
        "Actor.get_physics_control is a compatibility shortcut: call as_vehicle() first", category=None
    )
    def get_physics_control(self) -> VehiclePhysicsControl:
        compat_shortcut(
            "Actor.get_physics_control",
            "[tsc-compat] Actor.get_physics_control() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().get_physics_control()

    @deprecated(
        "Actor.apply_physics_control is a compatibility shortcut: call as_vehicle() first", category=None
    )
    def apply_physics_control(self, physics_control: VehiclePhysicsControl) -> None:
        compat_shortcut(
            "Actor.apply_physics_control",
            "[tsc-compat] Actor.apply_physics_control() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().apply_physics_control(physics_control)

    @deprecated("Actor.set_light_state is a compatibility shortcut: call as_vehicle() first", category=None)
    def set_light_state(self, light_state: int) -> None:
        compat_shortcut(
            "Actor.set_light_state",
            "[tsc-compat] Actor.set_light_state() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().set_light_state(light_state)

    @deprecated("Actor.get_light_state is a compatibility shortcut: call as_vehicle() first", category=None)
    def get_light_state(self) -> int:
        compat_shortcut(
            "Actor.get_light_state",
            "[tsc-compat] Actor.get_light_state() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().get_light_state()

    @deprecated("Actor.get_speed_limit is a compatibility shortcut: call as_vehicle() first", category=None)
    def get_speed_limit(self) -> float:
        compat_shortcut(
            "Actor.get_speed_limit",
            "[tsc-compat] Actor.get_speed_limit() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().get_speed_limit()

    @deprecated(
        "Actor.get_traffic_light_state is a compatibility shortcut: call as_vehicle() first", category=None
    )
    def get_traffic_light_state(self) -> int:
        compat_shortcut(
            "Actor.get_traffic_light_state",
            "[tsc-compat] Actor.get_traffic_light_state() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().get_traffic_light_state()

    @deprecated(
        "Actor.is_at_traffic_light is a compatibility shortcut: call as_vehicle() first", category=None
    )
    def is_at_traffic_light(self) -> bool:
        compat_shortcut(
            "Actor.is_at_traffic_light",
            "[tsc-compat] Actor.is_at_traffic_light() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().is_at_traffic_light()

    @deprecated("Actor.get_traffic_light is a compatibility shortcut: call as_vehicle() first", category=None)
    def get_traffic_light(self) -> Optional[TrafficLight]:
        compat_shortcut(
            "Actor.get_traffic_light",
            "[tsc-compat] Actor.get_traffic_light() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().get_traffic_light()

    @deprecated("Actor.set_autopilot is a compatibility shortcut: call as_vehicle() first", category=None)
    def set_autopilot(self, enabled: bool = True, tm_port: int = TM_DEFAULT_PORT) -> None:
        compat_shortcut(
            "Actor.set_autopilot",
            "[tsc-compat] Actor.set_autopilot() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().set_autopilot(enabled, tm_port)

    @deprecated(
        "Actor.apply_ackermann_control is a compatibility shortcut: call as_vehicle() first", category=None
    )
    def apply_ackermann_control(self, control: VehicleAckermannControl) -> None:
        compat_shortcut(
            "Actor.apply_ackermann_control",
            "[tsc-compat] Actor.apply_ackermann_control() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().apply_ackermann_control(control)

    @deprecated(
        "Actor.get_ackermann_controller_settings is a compatibility shortcut: call as_vehicle() first",
        category=None,
    )
    def get_ackermann_controller_settings(self) -> AckermannControllerSettings:
        compat_shortcut(
            "Actor.get_ackermann_controller_settings",
            "[tsc-compat] Actor.get_ackermann_controller_settings() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().get_ackermann_controller_settings()

    @deprecated(
        "Actor.apply_ackermann_controller_settings is a compatibility shortcut: call as_vehicle() first",
        category=None,
    )
    def apply_ackermann_controller_settings(self, settings: AckermannControllerSettings) -> None:
        compat_shortcut(
            "Actor.apply_ackermann_controller_settings",
            "[tsc-compat] Actor.apply_ackermann_controller_settings() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().apply_ackermann_controller_settings(settings)

    @deprecated("Actor.open_door is a compatibility shortcut: call as_vehicle() first", category=None)
    def open_door(self, door_idx: VehicleDoor) -> None:
        compat_shortcut(
            "Actor.open_door",
            "[tsc-compat] Actor.open_door() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().open_door(door_idx)

    @deprecated("Actor.close_door is a compatibility shortcut: call as_vehicle() first", category=None)
    def close_door(self, door_idx: VehicleDoor) -> None:
        compat_shortcut(
            "Actor.close_door",
            "[tsc-compat] Actor.close_door() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().close_door(door_idx)

    @deprecated("Actor.get_failure_state is a compatibility shortcut: call as_vehicle() first", category=None)
    def get_failure_state(self) -> VehicleFailureState:
        compat_shortcut(
            "Actor.get_failure_state",
            "[tsc-compat] Actor.get_failure_state() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().get_failure_state()

    @deprecated(
        "Actor.get_telemetry_data is a compatibility shortcut: call as_vehicle() first", category=None
    )
    def get_telemetry_data(self) -> VehicleTelemetryData:
        compat_shortcut(
            "Actor.get_telemetry_data",
            "[tsc-compat] Actor.get_telemetry_data() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().get_telemetry_data()

    @deprecated(
        "Actor.show_debug_telemetry is a compatibility shortcut: call as_vehicle() first", category=None
    )
    def show_debug_telemetry(self, enabled: bool = True) -> None:
        compat_shortcut(
            "Actor.show_debug_telemetry",
            "[tsc-compat] Actor.show_debug_telemetry() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().show_debug_telemetry(enabled)

    @deprecated(
        "Actor.get_wheel_steer_angle is a compatibility shortcut: call as_vehicle() first", category=None
    )
    def get_wheel_steer_angle(self, wheel_location: VehicleWheelLocation) -> float:
        compat_shortcut(
            "Actor.get_wheel_steer_angle",
            "[tsc-compat] Actor.get_wheel_steer_angle() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().get_wheel_steer_angle(wheel_location)

    @deprecated(
        "Actor.set_wheel_steer_direction is a compatibility shortcut: call as_vehicle() first", category=None
    )
    def set_wheel_steer_direction(self, wheel: VehicleWheelLocation, wheel_location: float) -> None:
        compat_shortcut(
            "Actor.set_wheel_steer_direction",
            "[tsc-compat] Actor.set_wheel_steer_direction() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().set_wheel_steer_direction(wheel, wheel_location)

    @deprecated(
        "Actor.set_wheel_animation_override is a compatibility shortcut: call as_vehicle() first",
        category=None,
    )
    def set_wheel_animation_override(self, enabled: bool) -> None:
        compat_shortcut(
            "Actor.set_wheel_animation_override",
            "[tsc-compat] Actor.set_wheel_animation_override() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().set_wheel_animation_override(enabled)

    @deprecated(
        "Actor.set_wheel_pitch_angle is a compatibility shortcut: call as_vehicle() first", category=None
    )
    def set_wheel_pitch_angle(self, wheel_location: VehicleWheelLocation, angle_in_deg: float) -> None:
        compat_shortcut(
            "Actor.set_wheel_pitch_angle",
            "[tsc-compat] Actor.set_wheel_pitch_angle() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().set_wheel_pitch_angle(wheel_location, angle_in_deg)

    @deprecated(
        "Actor.get_wheel_pitch_angle is a compatibility shortcut: call as_vehicle() first", category=None
    )
    def get_wheel_pitch_angle(self, wheel_location: VehicleWheelLocation) -> float:
        compat_shortcut(
            "Actor.get_wheel_pitch_angle",
            "[tsc-compat] Actor.get_wheel_pitch_angle() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().get_wheel_pitch_angle(wheel_location)

    @deprecated(
        "Actor.set_wheel_suspension_offset is a compatibility shortcut: call as_vehicle() first",
        category=None,
    )
    def set_wheel_suspension_offset(self, wheel_location: VehicleWheelLocation, offset: float) -> None:
        compat_shortcut(
            "Actor.set_wheel_suspension_offset",
            "[tsc-compat] Actor.set_wheel_suspension_offset() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().set_wheel_suspension_offset(wheel_location, offset)

    @deprecated(
        "Actor.get_wheel_suspension_offset is a compatibility shortcut: call as_vehicle() first",
        category=None,
    )
    def get_wheel_suspension_offset(self, wheel_location: VehicleWheelLocation) -> float:
        compat_shortcut(
            "Actor.get_wheel_suspension_offset",
            "[tsc-compat] Actor.get_wheel_suspension_offset() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().get_wheel_suspension_offset(wheel_location)

    @deprecated(
        "Actor.get_vehicle_bone_world_transforms is a compatibility shortcut: call as_vehicle() first",
        category=None,
    )
    def get_vehicle_bone_world_transforms(self) -> list[Transform]:
        compat_shortcut(
            "Actor.get_vehicle_bone_world_transforms",
            "[tsc-compat] Actor.get_vehicle_bone_world_transforms() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().get_vehicle_bone_world_transforms()

    @deprecated("Actor.enable_carsim is a compatibility shortcut: call as_vehicle() first", category=None)
    def enable_carsim(self, simfile_path: str = "") -> None:
        compat_shortcut(
            "Actor.enable_carsim",
            "[tsc-compat] Actor.enable_carsim() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().enable_carsim(simfile_path)

    @deprecated("Actor.use_carsim_road is a compatibility shortcut: call as_vehicle() first", category=None)
    def use_carsim_road(self, enabled: bool) -> None:
        compat_shortcut(
            "Actor.use_carsim_road",
            "[tsc-compat] Actor.use_carsim_road() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().use_carsim_road(enabled)

    @deprecated(
        "Actor.enable_chrono_physics is a compatibility shortcut: call as_vehicle() first", category=None
    )
    def enable_chrono_physics(
        self,
        max_substeps: int = 30,
        max_substep_delta_time: float = 0.002,
        vehicle_json: str = "",
        powetrain_json: str = "",
        tire_json: str = "",
        base_json_path: str = "",
    ) -> None:
        compat_shortcut(
            "Actor.enable_chrono_physics",
            "[tsc-compat] Actor.enable_chrono_physics() without as_vehicle()",
            "call as_vehicle() first",
        )
        return self.as_vehicle().enable_chrono_physics(
            max_substeps, max_substep_delta_time, vehicle_json, powetrain_json, tire_json, base_json_path
        )

    @deprecated("Actor.get_bones is a compatibility shortcut: call as_walker() first", category=None)
    def get_bones(self) -> WalkerBoneControlOut:
        compat_shortcut(
            "Actor.get_bones", "[tsc-compat] Actor.get_bones() without as_walker()", "call as_walker() first"
        )
        return self.as_walker().get_bones()

    @deprecated("Actor.set_bones is a compatibility shortcut: call as_walker() first", category=None)
    def set_bones(self, bones: WalkerBoneControlIn) -> None:
        compat_shortcut(
            "Actor.set_bones", "[tsc-compat] Actor.set_bones() without as_walker()", "call as_walker() first"
        )
        return self.as_walker().set_bones(bones)

    @deprecated("Actor.blend_pose is a compatibility shortcut: call as_walker() first", category=None)
    def blend_pose(self, blend: float) -> None:
        compat_shortcut(
            "Actor.blend_pose",
            "[tsc-compat] Actor.blend_pose() without as_walker()",
            "call as_walker() first",
        )
        return self.as_walker().blend_pose(blend)

    @deprecated("Actor.show_pose is a compatibility shortcut: call as_walker() first", category=None)
    def show_pose(self) -> None:
        compat_shortcut(
            "Actor.show_pose", "[tsc-compat] Actor.show_pose() without as_walker()", "call as_walker() first"
        )
        return self.as_walker().show_pose()

    @deprecated("Actor.hide_pose is a compatibility shortcut: call as_walker() first", category=None)
    def hide_pose(self) -> None:
        compat_shortcut(
            "Actor.hide_pose", "[tsc-compat] Actor.hide_pose() without as_walker()", "call as_walker() first"
        )
        return self.as_walker().hide_pose()

    @deprecated(
        "Actor.get_pose_from_animation is a compatibility shortcut: call as_walker() first", category=None
    )
    def get_pose_from_animation(self) -> None:
        compat_shortcut(
            "Actor.get_pose_from_animation",
            "[tsc-compat] Actor.get_pose_from_animation() without as_walker()",
            "call as_walker() first",
        )
        return self.as_walker().get_pose_from_animation()

    @deprecated(
        "Actor.start is a compatibility shortcut: call as_walker_ai_controller() first", category=None
    )
    def start(self) -> None:
        compat_shortcut(
            "Actor.start",
            "[tsc-compat] Actor.start() without as_walker_ai_controller()",
            "call as_walker_ai_controller() first",
        )
        return self.as_walker_ai_controller().start()

    @deprecated(
        "Actor.go_to_location is a compatibility shortcut: call as_walker_ai_controller() first",
        category=None,
    )
    def go_to_location(self, destination: Vector3D) -> None:
        compat_shortcut(
            "Actor.go_to_location",
            "[tsc-compat] Actor.go_to_location() without as_walker_ai_controller()",
            "call as_walker_ai_controller() first",
        )
        return self.as_walker_ai_controller().go_to_location(destination)

    @deprecated(
        "Actor.set_max_speed is a compatibility shortcut: call as_walker_ai_controller() first", category=None
    )
    def set_max_speed(self, speed: float) -> None:
        compat_shortcut(
            "Actor.set_max_speed",
            "[tsc-compat] Actor.set_max_speed() without as_walker_ai_controller()",
            "call as_walker_ai_controller() first",
        )
        return self.as_walker_ai_controller().set_max_speed(speed)

    @deprecated("Actor.get_state is a compatibility shortcut: call as_traffic_light() first", category=None)
    def get_state(self) -> int:
        compat_shortcut(
            "Actor.get_state",
            "[tsc-compat] Actor.get_state() without as_traffic_light()",
            "call as_traffic_light() first",
        )
        return self.as_traffic_light().get_state()

    @property
    @deprecated("Actor.state is a compatibility shortcut: call as_traffic_light() first", category=None)
    def state(self) -> int:
        compat_shortcut(
            "Actor.state",
            "[tsc-compat] Actor.state() without as_traffic_light()",
            "call as_traffic_light() first",
        )
        return self.as_traffic_light().state

    @deprecated("Actor.set_state is a compatibility shortcut: call as_traffic_light() first", category=None)
    def set_state(self, state: int) -> None:
        compat_shortcut(
            "Actor.set_state",
            "[tsc-compat] Actor.set_state() without as_traffic_light()",
            "call as_traffic_light() first",
        )
        return self.as_traffic_light().set_state(state)

    @deprecated(
        "Actor.get_green_time is a compatibility shortcut: call as_traffic_light() first", category=None
    )
    def get_green_time(self) -> float:
        compat_shortcut(
            "Actor.get_green_time",
            "[tsc-compat] Actor.get_green_time() without as_traffic_light()",
            "call as_traffic_light() first",
        )
        return self.as_traffic_light().get_green_time()

    @deprecated(
        "Actor.set_green_time is a compatibility shortcut: call as_traffic_light() first", category=None
    )
    def set_green_time(self, green_time: float) -> None:
        compat_shortcut(
            "Actor.set_green_time",
            "[tsc-compat] Actor.set_green_time() without as_traffic_light()",
            "call as_traffic_light() first",
        )
        return self.as_traffic_light().set_green_time(green_time)

    @deprecated(
        "Actor.get_yellow_time is a compatibility shortcut: call as_traffic_light() first", category=None
    )
    def get_yellow_time(self) -> float:
        compat_shortcut(
            "Actor.get_yellow_time",
            "[tsc-compat] Actor.get_yellow_time() without as_traffic_light()",
            "call as_traffic_light() first",
        )
        return self.as_traffic_light().get_yellow_time()

    @deprecated(
        "Actor.set_yellow_time is a compatibility shortcut: call as_traffic_light() first", category=None
    )
    def set_yellow_time(self, yellow_time: float) -> None:
        compat_shortcut(
            "Actor.set_yellow_time",
            "[tsc-compat] Actor.set_yellow_time() without as_traffic_light()",
            "call as_traffic_light() first",
        )
        return self.as_traffic_light().set_yellow_time(yellow_time)

    @deprecated(
        "Actor.get_red_time is a compatibility shortcut: call as_traffic_light() first", category=None
    )
    def get_red_time(self) -> float:
        compat_shortcut(
            "Actor.get_red_time",
            "[tsc-compat] Actor.get_red_time() without as_traffic_light()",
            "call as_traffic_light() first",
        )
        return self.as_traffic_light().get_red_time()

    @deprecated(
        "Actor.set_red_time is a compatibility shortcut: call as_traffic_light() first", category=None
    )
    def set_red_time(self, red_time: float) -> None:
        compat_shortcut(
            "Actor.set_red_time",
            "[tsc-compat] Actor.set_red_time() without as_traffic_light()",
            "call as_traffic_light() first",
        )
        return self.as_traffic_light().set_red_time(red_time)

    @deprecated(
        "Actor.get_elapsed_time is a compatibility shortcut: call as_traffic_light() first", category=None
    )
    def get_elapsed_time(self) -> float:
        compat_shortcut(
            "Actor.get_elapsed_time",
            "[tsc-compat] Actor.get_elapsed_time() without as_traffic_light()",
            "call as_traffic_light() first",
        )
        return self.as_traffic_light().get_elapsed_time()

    @deprecated("Actor.freeze is a compatibility shortcut: call as_traffic_light() first", category=None)
    def freeze(self, freeze: bool) -> None:
        compat_shortcut(
            "Actor.freeze",
            "[tsc-compat] Actor.freeze() without as_traffic_light()",
            "call as_traffic_light() first",
        )
        return self.as_traffic_light().freeze(freeze)

    @deprecated("Actor.is_frozen is a compatibility shortcut: call as_traffic_light() first", category=None)
    def is_frozen(self) -> bool:
        compat_shortcut(
            "Actor.is_frozen",
            "[tsc-compat] Actor.is_frozen() without as_traffic_light()",
            "call as_traffic_light() first",
        )
        return self.as_traffic_light().is_frozen()

    @deprecated(
        "Actor.get_pole_index is a compatibility shortcut: call as_traffic_light() first", category=None
    )
    def get_pole_index(self) -> int:
        compat_shortcut(
            "Actor.get_pole_index",
            "[tsc-compat] Actor.get_pole_index() without as_traffic_light()",
            "call as_traffic_light() first",
        )
        return self.as_traffic_light().get_pole_index()

    @deprecated("Actor.reset_group is a compatibility shortcut: call as_traffic_light() first", category=None)
    def reset_group(self) -> None:
        compat_shortcut(
            "Actor.reset_group",
            "[tsc-compat] Actor.reset_group() without as_traffic_light()",
            "call as_traffic_light() first",
        )
        return self.as_traffic_light().reset_group()

    @deprecated(
        "Actor.get_opendrive_id is a compatibility shortcut: call as_traffic_light() first", category=None
    )
    def get_opendrive_id(self) -> str:
        compat_shortcut(
            "Actor.get_opendrive_id",
            "[tsc-compat] Actor.get_opendrive_id() without as_traffic_light()",
            "call as_traffic_light() first",
        )
        return self.as_traffic_light().get_opendrive_id()

    @deprecated(
        "Actor.get_affected_lane_waypoints is a compatibility shortcut: call as_traffic_light() first",
        category=None,
    )
    def get_affected_lane_waypoints(self) -> list[Waypoint]:
        compat_shortcut(
            "Actor.get_affected_lane_waypoints",
            "[tsc-compat] Actor.get_affected_lane_waypoints() without as_traffic_light()",
            "call as_traffic_light() first",
        )
        return self.as_traffic_light().get_affected_lane_waypoints()

    @deprecated(
        "Actor.get_stop_waypoints is a compatibility shortcut: call as_traffic_light() first", category=None
    )
    def get_stop_waypoints(self) -> list[Waypoint]:
        compat_shortcut(
            "Actor.get_stop_waypoints",
            "[tsc-compat] Actor.get_stop_waypoints() without as_traffic_light()",
            "call as_traffic_light() first",
        )
        return self.as_traffic_light().get_stop_waypoints()

    @deprecated(
        "Actor.get_group_traffic_lights is a compatibility shortcut: call as_traffic_light() first",
        category=None,
    )
    def get_group_traffic_lights(self) -> list[TrafficLight]:
        compat_shortcut(
            "Actor.get_group_traffic_lights",
            "[tsc-compat] Actor.get_group_traffic_lights() without as_traffic_light()",
            "call as_traffic_light() first",
        )
        return self.as_traffic_light().get_group_traffic_lights()

    @deprecated(
        "Actor.get_light_boxes is a compatibility shortcut: call as_traffic_light() first", category=None
    )
    def get_light_boxes(self) -> list[BoundingBox]:
        compat_shortcut(
            "Actor.get_light_boxes",
            "[tsc-compat] Actor.get_light_boxes() without as_traffic_light()",
            "call as_traffic_light() first",
        )
        return self.as_traffic_light().get_light_boxes()

    @property
    @deprecated(
        "Actor.trigger_volume is a compatibility shortcut: call as_traffic_sign() first", category=None
    )
    def trigger_volume(self) -> BoundingBox:
        compat_shortcut(
            "Actor.trigger_volume",
            "[tsc-compat] Actor.trigger_volume() without as_traffic_sign()",
            "call as_traffic_sign() first",
        )
        return self.as_traffic_sign().trigger_volume

    @deprecated("Actor.listen is a compatibility shortcut: call as_sensor() first", category=None)
    def listen(
        self, callback: Optional[Callable[[SensorData], object]] = None, queue_size: Optional[int] = None
    ) -> None:
        compat_shortcut(
            "Actor.listen", "[tsc-compat] Actor.listen() without as_sensor()", "call as_sensor() first"
        )
        return self.as_sensor().listen(callback, queue_size)

    @property
    @deprecated("Actor.is_listening is a compatibility shortcut: call as_sensor() first", category=None)
    def is_listening(self) -> bool:
        compat_shortcut(
            "Actor.is_listening",
            "[tsc-compat] Actor.is_listening() without as_sensor()",
            "call as_sensor() first",
        )
        return self.as_sensor().is_listening

    @property
    @deprecated("Actor.dropped_count is a compatibility shortcut: call as_sensor() first", category=None)
    def dropped_count(self) -> int:
        compat_shortcut(
            "Actor.dropped_count",
            "[tsc-compat] Actor.dropped_count() without as_sensor()",
            "call as_sensor() first",
        )
        return self.as_sensor().dropped_count

    @deprecated("Actor.poll is a compatibility shortcut: call as_sensor() first", category=None)
    def poll(self) -> Optional[SensorData]:
        compat_shortcut(
            "Actor.poll", "[tsc-compat] Actor.poll() without as_sensor()", "call as_sensor() first"
        )
        return self.as_sensor().poll()

    @deprecated("Actor.wait_for_data is a compatibility shortcut: call as_sensor() first", category=None)
    def wait_for_data(self, seconds: float = 10.0) -> SensorData:
        compat_shortcut(
            "Actor.wait_for_data",
            "[tsc-compat] Actor.wait_for_data() without as_sensor()",
            "call as_sensor() first",
        )
        return self.as_sensor().wait_for_data(seconds)

    @deprecated("Actor.enable_for_ros is a compatibility shortcut: call as_sensor() first", category=None)
    def enable_for_ros(self) -> None:
        compat_shortcut(
            "Actor.enable_for_ros",
            "[tsc-compat] Actor.enable_for_ros() without as_sensor()",
            "call as_sensor() first",
        )
        return self.as_sensor().enable_for_ros()

    @deprecated("Actor.disable_for_ros is a compatibility shortcut: call as_sensor() first", category=None)
    def disable_for_ros(self) -> None:
        compat_shortcut(
            "Actor.disable_for_ros",
            "[tsc-compat] Actor.disable_for_ros() without as_sensor()",
            "call as_sensor() first",
        )
        return self.as_sensor().disable_for_ros()

    @deprecated("Actor.is_enabled_for_ros is a compatibility shortcut: call as_sensor() first", category=None)
    def is_enabled_for_ros(self) -> bool:
        compat_shortcut(
            "Actor.is_enabled_for_ros",
            "[tsc-compat] Actor.is_enabled_for_ros() without as_sensor()",
            "call as_sensor() first",
        )
        return self.as_sensor().is_enabled_for_ros()

    @deprecated("Actor.listen_to_gbuffer is a compatibility shortcut: call as_sensor() first", category=None)
    def listen_to_gbuffer(self, gbuffer_id: int, callback: Callable[[SensorData], object]) -> None:
        compat_shortcut(
            "Actor.listen_to_gbuffer",
            "[tsc-compat] Actor.listen_to_gbuffer() without as_sensor()",
            "call as_sensor() first",
        )
        return self.as_sensor().listen_to_gbuffer(gbuffer_id, callback)

    @deprecated(
        "Actor.is_listening_gbuffer is a compatibility shortcut: call as_sensor() first", category=None
    )
    def is_listening_gbuffer(self, gbuffer_id: int) -> bool:
        compat_shortcut(
            "Actor.is_listening_gbuffer",
            "[tsc-compat] Actor.is_listening_gbuffer() without as_sensor()",
            "call as_sensor() first",
        )
        return self.as_sensor().is_listening_gbuffer(gbuffer_id)

    @deprecated("Actor.stop_gbuffer is a compatibility shortcut: call as_sensor() first", category=None)
    def stop_gbuffer(self, gbuffer_id: int) -> None:
        compat_shortcut(
            "Actor.stop_gbuffer",
            "[tsc-compat] Actor.stop_gbuffer() without as_sensor()",
            "call as_sensor() first",
        )
        self.as_sensor().stop_gbuffer(gbuffer_id)

    # Sensor: V2X (issue #42)

    @deprecated("Actor.send is a compatibility shortcut: call as_sensor() first", category=None)
    def send(self, message: CustomV2XBytes | str) -> None:
        compat_shortcut(
            "Actor.send",
            "[tsc-compat] Actor.send() without as_sensor()",
            "call as_sensor() first",
        )
        self.as_sensor().send(message)

    @deprecated(
        "Actor.stop is a compatibility shortcut: call as_sensor() or as_walker_ai_controller() first",
        category=None,
    )
    def stop(self) -> None:
        """Sensor.stop() or WalkerAIController.stop(), whichever this actor is."""
        compat_shortcut(
            "Actor.stop",
            "[tsc-compat] Actor.stop() without as_sensor() / as_walker_ai_controller()",
            "call as_sensor() or as_walker_ai_controller() first",
        )
        if self.is_sensor():
            self.as_sensor().stop()
        elif int(tsc_handle_kind(self._h.ptr)) == TSC_KIND_WALKER_AI_CONTROLLER:
            self.as_walker_ai_controller().stop()
        else:
            raise ActorTypeError(
                f"actor {self.id} ({self.type_id}) is neither a sensor nor a walker AI controller"
            )


class Vehicle(Actor):
    def __init__(self, h: Handle) -> None:
        super().__init__(h)

    def apply_control(self, control: VehicleControl) -> None:  # ty: ignore[incompatible-method-override]  # narrower than Actor's compatibility shortcut
        c = (CVehicleControl * (1))()
        c[0] = control._to_c()
        _check(tsc_vehicle_apply_control(self._h.ptr, c))

    def get_control(self) -> VehicleControl:
        out = (CVehicleControl * (1))()
        _check(tsc_vehicle_get_control(self._h.ptr, out))
        return VehicleControl._from_c(out[0])

    def get_physics_control(self) -> VehiclePhysicsControl:
        """Every physics field of the vehicle, as the Python API returns it."""
        return VehiclePhysicsControl._get(self._h.ptr)

    def apply_physics_control(self, physics_control: VehiclePhysicsControl) -> None:
        """Applies every field; the wheel count must match the vehicle's."""
        physics_control._apply(self._h.ptr)

    def set_light_state(self, light_state: int) -> None:
        """light_state: VehicleLightState flags, e.g. LowBeam | Brake."""
        _check_light_state(light_state)
        _check(tsc_vehicle_set_light_state(self._h.ptr, int(light_state)))

    def get_light_state(self) -> int:
        out = (c_uint32 * (1))()
        _check(tsc_vehicle_get_light_state(self._h.ptr, out))
        return int(out[0])

    def get_speed_limit(self) -> float:
        """km/h of the road the vehicle is on."""
        out = (c_double * (1))()
        _check(tsc_vehicle_get_speed_limit(self._h.ptr, out))
        return out[0]

    def get_traffic_light_state(self) -> int:
        """TrafficLightState of the light affecting the vehicle (Green when none)."""
        out = (c_int32 * (1))()
        _check(tsc_vehicle_get_traffic_light_state(self._h.ptr, out))
        return int(out[0])

    def is_at_traffic_light(self) -> bool:
        out = (c_int32 * (1))()
        _check(tsc_vehicle_is_at_traffic_light(self._h.ptr, out))
        return int(out[0]) != 0

    def set_autopilot(self, enabled: bool = True, tm_port: int = TM_DEFAULT_PORT) -> None:
        _check_port("tm_port", tm_port)
        _check(tsc_vehicle_set_autopilot(self._h.ptr, int(int(enabled)), int(tm_port)))

    def get_traffic_light(self) -> Optional[TrafficLight]:
        """The traffic light affecting the vehicle, or None."""
        from .traffic_light import _Vehicle__get_traffic_light

        return _Vehicle__get_traffic_light(self)

    def apply_ackermann_control(self, control: VehicleAckermannControl) -> None:
        """Drives with the server's Ackermann controller until the next apply_control."""
        from .vehicle import _Vehicle__apply_ackermann_control

        return _Vehicle__apply_ackermann_control(self, control)

    def get_ackermann_controller_settings(self) -> AckermannControllerSettings:
        from .vehicle import _Vehicle__get_ackermann_controller_settings

        return _Vehicle__get_ackermann_controller_settings(self)

    def apply_ackermann_controller_settings(self, settings: AckermannControllerSettings) -> None:
        from .vehicle import _Vehicle__apply_ackermann_controller_settings

        return _Vehicle__apply_ackermann_controller_settings(self, settings)

    def open_door(self, door_idx: VehicleDoor) -> None:
        from .vehicle import _Vehicle__open_door

        return _Vehicle__open_door(self, door_idx)

    def close_door(self, door_idx: VehicleDoor) -> None:
        from .vehicle import _Vehicle__close_door

        return _Vehicle__close_door(self, door_idx)

    def get_failure_state(self) -> VehicleFailureState:
        """From the last tick's snapshot (no RPC).

        NotImplementedError with a library built for CARLA ue58-dev: it dropped the
        failure state from the per-tick actor records, and Vehicle's
        GetFailureState with it."""
        from .vehicle import _Vehicle__get_failure_state

        return _Vehicle__get_failure_state(self)

    def show_debug_telemetry(self, enabled: bool = True) -> None:
        """Shows the vehicle's telemetry on the server's screen."""
        from .vehicle import _Vehicle__show_debug_telemetry

        return _Vehicle__show_debug_telemetry(self, enabled)

    def get_telemetry_data(self) -> VehicleTelemetryData:
        """One RPC. Needs a LibCarla with Vehicle::GetTelemetryData (CARLA
        ue5-dev); with LibCarla 0.10.0 it raises CarlaError."""
        from .vehicle import _Vehicle__get_telemetry_data

        return _Vehicle__get_telemetry_data(self)

    def get_wheel_steer_angle(self, wheel_location: VehicleWheelLocation) -> float:
        """The wheel's physics steering angle, degrees."""
        from .vehicle import _Vehicle__get_wheel_steer_angle

        return _Vehicle__get_wheel_steer_angle(self, wheel_location)

    def set_wheel_steer_direction(self, wheel: VehicleWheelLocation, wheel_location: float) -> None:
        """Turns the wheel's bone to `wheel_location` degrees (visual only; the
        physics is unaffected). The names mirror the official binding: it
        leaves the wheel positional-only and calls the angle `wheel_location`."""
        from .vehicle import _Vehicle__set_wheel_steer_direction

        return _Vehicle__set_wheel_steer_direction(self, wheel, wheel_location)

    def set_wheel_animation_override(self, enabled: bool) -> None:
        """While enabled, the wheels show only the values set with
        set_wheel_steer_direction, set_wheel_pitch_angle and
        set_wheel_suspension_offset, from the pose they had. Visual only. The
        server raises CarlaError for a vehicle whose animation blueprint does
        not derive from CarlaVehicleAnimationInstance."""
        from .vehicle import _Vehicle__set_wheel_animation_override

        return _Vehicle__set_wheel_animation_override(self, enabled)

    def set_wheel_pitch_angle(self, wheel_location: VehicleWheelLocation, angle_in_deg: float) -> None:
        """The wheel's spin angle, degrees (visual). CarlaError unless the wheel
        animation override is enabled."""
        from .vehicle import _Vehicle__set_wheel_pitch_angle

        return _Vehicle__set_wheel_pitch_angle(self, wheel_location, angle_in_deg)

    def get_wheel_pitch_angle(self, wheel_location: VehicleWheelLocation) -> float:
        """The wheel's spin angle, degrees: the one set under the override,
        else the physics' (or, without physics, the visual one)."""
        from .vehicle import _Vehicle__get_wheel_pitch_angle

        return _Vehicle__get_wheel_pitch_angle(self, wheel_location)

    def set_wheel_suspension_offset(self, wheel_location: VehicleWheelLocation, offset: float) -> None:
        """The wheel's suspension offset, m along the suspension axis, positive
        when compressed (visual). CarlaError unless the override is enabled."""
        from .vehicle import _Vehicle__set_wheel_suspension_offset

        return _Vehicle__set_wheel_suspension_offset(self, wheel_location, offset)

    def get_wheel_suspension_offset(self, wheel_location: VehicleWheelLocation) -> float:
        """The wheel's suspension offset, m (as get_wheel_pitch_angle)."""
        from .vehicle import _Vehicle__get_wheel_suspension_offset

        return _Vehicle__get_wheel_suspension_offset(self, wheel_location)

    def get_vehicle_bone_world_transforms(self) -> list[Transform]:
        """One RPC. Needs a LibCarla with Vehicle::GetVehicleBoneWorldTransforms
        (CARLA ue5-dev); with LibCarla 0.10.0 it raises CarlaError."""
        from .vehicle import _Vehicle__get_vehicle_bone_world_transforms

        return _Vehicle__get_vehicle_bone_world_transforms(self)

    def enable_carsim(self, simfile_path: str = "") -> None:
        """Needs the server's CarSim plugin; otherwise the server ignores it."""
        from .vehicle import _Vehicle__enable_carsim

        return _Vehicle__enable_carsim(self, simfile_path)

    def use_carsim_road(self, enabled: bool) -> None:
        """Needs the server's CarSim plugin; otherwise the server ignores it."""
        from .vehicle import _Vehicle__use_carsim_road

        return _Vehicle__use_carsim_road(self, enabled)

    def enable_chrono_physics(
        self,
        max_substeps: int = 30,
        max_substep_delta_time: float = 0.002,
        vehicle_json: str = "",
        powetrain_json: str = "",
        tire_json: str = "",
        base_json_path: str = "",
    ) -> None:
        """Needs the server's Chrono plugin; otherwise the server ignores it.

        `powetrain_json` is spelled as in the official Python API."""
        from .vehicle import _Vehicle__enable_chrono_physics

        return _Vehicle__enable_chrono_physics(
            self,
            max_substeps,
            max_substep_delta_time,
            vehicle_json,
            powetrain_json,
            tire_json,
            base_json_path,
        )


# Defined after Vehicle because the return type refers to it.


def _make_actor(ptr: _cobj) -> Actor:
    """The actor as its concrete class (Vehicle, Walker, Sensor, ...), as the
    Python API's world.get_actor(); typed as an Actor."""
    from .sensor import Sensor
    from .traffic_light import TrafficLight, TrafficSign
    from .walker import Walker, WalkerAIController

    h = Handle(ptr)
    kind = int(tsc_handle_kind(h.ptr))
    cls: type[Actor] = {
        TSC_KIND_VEHICLE: Vehicle,
        TSC_KIND_SENSOR: Sensor,
        TSC_KIND_WALKER: Walker,
        TSC_KIND_WALKER_AI_CONTROLLER: WalkerAIController,
        TSC_KIND_TRAFFIC_LIGHT: TrafficLight,
        TSC_KIND_TRAFFIC_SIGN: TrafficSign,
    }.get(kind, Actor)
    return cls(h)


class ActorList:
    _h: Handle
    __slots__ = ("_h",)

    def __init__(self, h: Handle) -> None:
        self._h = h

    def __len__(self) -> int:
        return tsc_actor_list_size(self._h.ptr)

    def _get(self, i: int) -> Actor:
        out = (c_void_p * (1))()
        _check(tsc_actor_list_get(self._h.ptr, i, out))
        return _make_actor(out[0])

    def __getitem__(self, index: int) -> Actor:
        return self._get(_normalize_index(index, len(self), "actor list"))

    def __iter__(self) -> Iterator[Actor]:
        for i in range(len(self)):
            yield self._get(i)

    def find(self, id: int) -> Optional[Actor]:
        for actor in self:
            if actor.id == id:
                return actor
        return None

    def filter(self, wildcard_pattern: str) -> ActorList:
        out = (c_void_p * (1))()
        _check(tsc_actor_list_filter(self._h.ptr, *_cstr(wildcard_pattern), out))
        return ActorList(Handle(out[0]))

    def __repr__(self) -> str:
        return fmt_list(self)
