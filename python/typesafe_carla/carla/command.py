# Batch commands (carla.command): many actor operations in one RPC.
#
#     import typesafe_carla as carla
#     cmd = carla.command
#     batch = [cmd.SpawnActor(bp, transform).then(cmd.SetAutopilot(cmd.FutureActor, True)),
#              cmd.DestroyActor(old)]
#     for response in client.apply_batch_sync(batch, True):
#         if response.has_error(): print(response.error)
#
# Every constructor returns a Command, so one list can mix command kinds.
# As in the Python API, a command's actor (and SpawnActor's parent) is an
# Actor of any kind (Vehicle, Walker, Sensor, ...) or its id, positionally or
# as actor_id= / actor= (parent_id= / parent=); anything else is a type
# error (the overloads below; at run time, _target_id and _actor_arg).


from __future__ import annotations

from ctypes import POINTER, Array, cast
from typing import TYPE_CHECKING, Optional, TypeVar, Union, overload

from ._ffi import (
    TSC_INVALID_ARGUMENT,
    CCommand,
    CCommandResponse,
    CString,
    CVehiclePhysicsControl,
    take_string,
)
from .blueprint import ActorBlueprint
from .control import VehicleControl, VehiclePhysicsControl, WalkerControl
from .errors import CarlaError, _actor_id, _check_light_state, _check_port, _check_traffic_light_state
from .geometry import Location, Transform, Vector3D, _location_ref, _vector_arg
from .vehicle import VehicleAckermannControl

if TYPE_CHECKING:
    from .actor import Actor

# A command's actor: an Actor of any kind or its id.
ActorRef = Union[int, "Actor"]
_T = TypeVar("_T")

# In a command passed to SpawnActor(...).then(...), the actor being spawned.
FutureActor: int = 0

_SPAWN_ACTOR = 1
_DESTROY_ACTOR = 2
_APPLY_VEHICLE_CONTROL = 3
_APPLY_TRANSFORM = 4
_APPLY_TARGET_VELOCITY = 5
_SET_AUTOPILOT = 6
_SET_SIMULATE_PHYSICS = 7
_APPLY_WALKER_CONTROL = 8
_APPLY_TARGET_ANGULAR_VELOCITY = 9
_APPLY_IMPULSE = 10
_APPLY_FORCE = 11
_APPLY_ANGULAR_IMPULSE = 12
_APPLY_TORQUE = 13
_SET_ENABLE_GRAVITY = 14
_SET_VEHICLE_LIGHT_STATE = 15
_APPLY_LOCATION = 16
_SET_TRAFFIC_LIGHT_STATE = 17
_APPLY_VEHICLE_ACKERMANN_CONTROL = 18  # issue #20
_SHOW_DEBUG_TELEMETRY = 19  # issue #20
_APPLY_VEHICLE_PHYSICS_CONTROL = 20  # issue #79
_APPLY_WALKER_STATE = 21  # issue #79

_NAMES = [
    "",
    "SpawnActor",
    "DestroyActor",
    "ApplyVehicleControl",
    "ApplyTransform",
    "ApplyTargetVelocity",
    "SetAutopilot",
    "SetSimulatePhysics",
    "ApplyWalkerControl",
    "ApplyTargetAngularVelocity",
    "ApplyImpulse",
    "ApplyForce",
    "ApplyAngularImpulse",
    "ApplyTorque",
    "SetEnableGravity",
    "SetVehicleLightState",
    "ApplyLocation",
    "SetTrafficLightState",
    "ApplyVehicleAckermannControl",
    "ShowDebugTelemetry",
    "ApplyVehiclePhysicsControl",
    "ApplyWalkerState",
]


class _MissingArgument:
    """Default of a constructor argument that was not passed.

    The official constructors are overloads, `(int)actor_id, ...` and
    `(carla.Actor)actor, ...` (SpawnActor: `parent_id` / `parent`). Each
    constructor below declares both forms as typing overloads; its
    implementation takes both keywords with this default and _actor_arg
    requires exactly one.
    """

    __slots__ = ()

    def __repr__(self) -> str:
        return "<missing>"


_MISSING = _MissingArgument()


def _target_id(actor: object, what: str) -> int:
    """The id of a command's `what` ("actor" or "parent"): an int id or an
    Actor of any kind. CarlaError (TSC_INVALID_ARGUMENT) when the id is out of
    range or the actor is None; TypeError for anything else."""
    from .actor import Actor

    if isinstance(actor, bool):
        pass
    elif isinstance(actor, int):
        return int(_actor_id(actor))
    elif isinstance(actor, Actor):
        return actor.id
    elif actor is None:
        raise CarlaError("a command's " + what + " is None", TSC_INVALID_ARGUMENT)
    raise TypeError("a command's " + what + " must be an Actor (a Vehicle, Walker, ...) or an actor id (int)")


def _actor_arg(by_id: object, by_actor: object, what: str = "actor") -> int:
    """The id given by exactly one of a constructor's `<what>_id` and `<what>`
    keywords (positionally, the first). Both or neither is a TypeError."""
    if isinstance(by_actor, _MissingArgument):
        if isinstance(by_id, _MissingArgument):
            raise TypeError("missing the command's " + what + ": pass " + what + "_id or " + what)
        return _target_id(by_id, what)
    if isinstance(by_id, _MissingArgument):
        return _target_id(by_actor, what)
    raise TypeError("pass either " + what + "_id or " + what + " to a command, not both")


def _required(value: _T | _MissingArgument, name: str) -> _T:
    """`value`, or TypeError when the argument was not passed."""
    if isinstance(value, _MissingArgument):
        raise TypeError(f"missing the command's {name}")
    return value


class Command:
    _type: int
    _actor_id: int
    _parent_id: int
    _blueprint: Optional[ActorBlueprint]
    # ApplyVehiclePhysicsControl: the control in C layout, converted when the
    # command is made; it owns (references) every array it points to.
    _physics: Optional[Array[CVehiclePhysicsControl]]
    _transform: Transform
    _control: VehicleControl
    _vector: Vector3D
    _flag: int  # bool commands use 0/1; light states use their value
    _scalar: float
    _tm_port: int
    _then: list[Command]
    __slots__ = (
        "_type",
        "_actor_id",
        "_parent_id",
        "_blueprint",
        "_physics",
        "_transform",
        "_control",
        "_vector",
        "_flag",
        "_scalar",
        "_tm_port",
        "_then",
    )

    def __init__(self, kind: int, actor_id: int = 0) -> None:
        """actor_id: already resolved by _actor_arg."""
        self._type = kind
        self._actor_id = actor_id
        self._parent_id = 0
        self._blueprint = None
        self._physics = None
        self._transform = Transform()
        self._control = VehicleControl()
        self._vector = Vector3D()
        self._flag = 0
        self._scalar = 0.0
        self._tm_port = 0
        self._then = []

    def then(self, command: Command) -> Command:
        """Runs `command` after this SpawnActor succeeds.

        As on the CARLA server, `command` always acts on the spawned actor
        (pass FutureActor as its id) and its failure does not fail the spawn.
        """
        if self._type != _SPAWN_ACTOR:
            raise CarlaError("then() is only available on SpawnActor commands", TSC_INVALID_ARGUMENT)
        if command._type == _SPAWN_ACTOR:
            raise CarlaError("SpawnActor cannot run after another SpawnActor", TSC_INVALID_ARGUMENT)
        if command._actor_id != FutureActor:
            raise CarlaError(
                "a then() command acts on the spawned actor; use FutureActor as its id", TSC_INVALID_ARGUMENT
            )
        self._then.append(command)
        return self

    def _to_c(self, then_of: int) -> CCommand:
        c = CCommand(
            type=self._type,
            then_of=then_of,
            actor_id=self._actor_id,
            parent_id=self._parent_id,
            transform=self._transform._to_c(),
            control=self._control._to_c(),
            vector=self._vector._to_c(),
            flag=self._flag,
            tm_port=self._tm_port,
            reserved0=0,
            scalar=self._scalar,
        )
        # tsc_command_t's blueprint / physics_control union.
        bp = self._blueprint
        if bp is not None:
            c.blueprint = bp._h.ptr
        elif self._physics is not None:
            c.physics_control = cast(self._physics, POINTER(CVehiclePhysicsControl))
        return c

    def __repr__(self) -> str:
        return f"command.{_NAMES[self._type]}(actor_id={self._actor_id}, then={len(self._then)})"


class CommandResponse:
    actor_id: int  # the spawned actor, or the actor the command applied to
    error: str  # the server's message when has_error() (may be empty)
    _failed: bool
    __slots__ = ("actor_id", "error", "_failed")

    def __init__(self, actor_id: int, error: str, failed: bool) -> None:
        self.actor_id = actor_id
        self.error = error
        self._failed = failed

    def has_error(self) -> bool:
        return self._failed

    def __repr__(self) -> str:
        return (
            f"CommandResponse(error={self.error})"
            if self.has_error()
            else f"CommandResponse(actor_id={self.actor_id})"
        )


@overload
def SpawnActor(blueprint: ActorBlueprint, transform: Transform) -> Command: ...
@overload
def SpawnActor(blueprint: ActorBlueprint, transform: Transform, parent_id: ActorRef) -> Command: ...
@overload
def SpawnActor(blueprint: ActorBlueprint, transform: Transform, *, parent: ActorRef) -> Command: ...
def SpawnActor(
    blueprint: ActorBlueprint,
    transform: Transform,
    parent_id: ActorRef | _MissingArgument = _MISSING,
    parent: ActorRef | _MissingArgument = _MISSING,
) -> Command:
    """parent_id / parent: the parent's id or the parent Actor (any kind);
    neither for no parent."""
    c = Command(_SPAWN_ACTOR)
    c._blueprint = blueprint
    c._transform = transform._copy()  # a copy, as the Python API stores one
    if not (isinstance(parent_id, _MissingArgument) and isinstance(parent, _MissingArgument)):
        c._parent_id = _actor_arg(parent_id, parent, "parent")
    return c


def _flag_command(kind: int, actor_id: int, flag: int) -> Command:
    c = Command(kind, actor_id)
    c._flag = flag
    return c


def _vector_command(kind: int, actor_id: int, vector: Vector3D) -> Command:
    c = Command(kind, actor_id)
    c._vector = vector
    return c


@overload
def DestroyActor(actor_id: ActorRef) -> Command: ...


@overload
def DestroyActor(*, actor: ActorRef) -> Command: ...


def DestroyActor(
    actor_id: ActorRef | _MissingArgument = _MISSING,
    actor: ActorRef | _MissingArgument = _MISSING,
) -> Command:
    return Command(_DESTROY_ACTOR, _actor_arg(actor_id, actor))


@overload
def ApplyVehicleControl(actor_id: ActorRef, control: VehicleControl) -> Command: ...


@overload
def ApplyVehicleControl(*, control: VehicleControl, actor: ActorRef) -> Command: ...


def ApplyVehicleControl(
    actor_id: ActorRef | _MissingArgument = _MISSING,
    control: VehicleControl | _MissingArgument = _MISSING,
    actor: ActorRef | _MissingArgument = _MISSING,
) -> Command:
    c = Command(_APPLY_VEHICLE_CONTROL, _actor_arg(actor_id, actor))
    # A copy, as the Python API takes the control by value (issue #84):
    # later changes to `control` do not change the command.
    c._control = _required(control, "control")._copy()
    return c


@overload
def ApplyTransform(actor_id: ActorRef, transform: Transform) -> Command: ...


@overload
def ApplyTransform(*, transform: Transform, actor: ActorRef) -> Command: ...


def ApplyTransform(
    actor_id: ActorRef | _MissingArgument = _MISSING,
    transform: Transform | _MissingArgument = _MISSING,
    actor: ActorRef | _MissingArgument = _MISSING,
) -> Command:
    c = Command(_APPLY_TRANSFORM, _actor_arg(actor_id, actor))
    c._transform = _required(transform, "transform")._copy()
    return c


@overload
def ApplyTargetVelocity(actor_id: ActorRef, velocity: Vector3D) -> Command: ...


@overload
def ApplyTargetVelocity(*, velocity: Vector3D, actor: ActorRef) -> Command: ...


def ApplyTargetVelocity(
    actor_id: ActorRef | _MissingArgument = _MISSING,
    velocity: Vector3D | _MissingArgument = _MISSING,
    actor: ActorRef | _MissingArgument = _MISSING,
) -> Command:
    """velocity: Vector3D (a Location is accepted as in the Python API)."""
    return _vector_command(
        _APPLY_TARGET_VELOCITY,
        _actor_arg(actor_id, actor),
        _vector_arg(
            _required(velocity, "velocity"),
            "[tsc-compat] a Location passed as a Vector3D to command.ApplyTargetVelocity",
        ),
    )


@overload
def SetAutopilot(actor_id: ActorRef, enabled: bool, tm_port: int = 8000) -> Command: ...


@overload
def SetAutopilot(*, enabled: bool, tm_port: int = 8000, actor: ActorRef) -> Command: ...


def SetAutopilot(
    actor_id: ActorRef | _MissingArgument = _MISSING,
    enabled: bool | _MissingArgument = _MISSING,
    tm_port: int = 8000,
    actor: ActorRef | _MissingArgument = _MISSING,
) -> Command:
    _check_port("tm_port", tm_port)
    c = Command(_SET_AUTOPILOT, _actor_arg(actor_id, actor))
    c._flag = int(_required(enabled, "enabled"))
    c._tm_port = tm_port
    return c


@overload
def SetSimulatePhysics(actor_id: ActorRef, enabled: bool) -> Command: ...


@overload
def SetSimulatePhysics(*, enabled: bool, actor: ActorRef) -> Command: ...


def SetSimulatePhysics(
    actor_id: ActorRef | _MissingArgument = _MISSING,
    enabled: bool | _MissingArgument = _MISSING,
    actor: ActorRef | _MissingArgument = _MISSING,
) -> Command:
    return _flag_command(
        _SET_SIMULATE_PHYSICS, _actor_arg(actor_id, actor), int(_required(enabled, "enabled"))
    )


@overload
def ApplyWalkerControl(actor_id: ActorRef, control: WalkerControl) -> Command: ...


@overload
def ApplyWalkerControl(*, control: WalkerControl, actor: ActorRef) -> Command: ...


def ApplyWalkerControl(
    actor_id: ActorRef | _MissingArgument = _MISSING,
    control: WalkerControl | _MissingArgument = _MISSING,
    actor: ActorRef | _MissingArgument = _MISSING,
) -> Command:
    c = Command(_APPLY_WALKER_CONTROL, _actor_arg(actor_id, actor))
    wc = _required(control, "control")
    # Copied field by field (a new direction), as the Python API takes the
    # control by value (issue #84).
    c._vector = Vector3D(wc.direction)
    c._scalar = wc.speed
    c._flag = int(wc.jump)
    return c


@overload
def ApplyTargetAngularVelocity(actor_id: ActorRef, angular_velocity: Vector3D) -> Command: ...


@overload
def ApplyTargetAngularVelocity(*, angular_velocity: Vector3D, actor: ActorRef) -> Command: ...


def ApplyTargetAngularVelocity(
    actor_id: ActorRef | _MissingArgument = _MISSING,
    angular_velocity: Vector3D | _MissingArgument = _MISSING,
    actor: ActorRef | _MissingArgument = _MISSING,
) -> Command:
    """angular_velocity: Vector3D (a Location is accepted as in the Python API)."""
    return _vector_command(
        _APPLY_TARGET_ANGULAR_VELOCITY,
        _actor_arg(actor_id, actor),
        _vector_arg(
            _required(angular_velocity, "angular_velocity"),
            "[tsc-compat] a Location passed as a Vector3D to command.ApplyTargetAngularVelocity",
        ),
    )


@overload
def ApplyImpulse(actor_id: ActorRef, impulse: Vector3D) -> Command: ...


@overload
def ApplyImpulse(*, impulse: Vector3D, actor: ActorRef) -> Command: ...


def ApplyImpulse(
    actor_id: ActorRef | _MissingArgument = _MISSING,
    impulse: Vector3D | _MissingArgument = _MISSING,
    actor: ActorRef | _MissingArgument = _MISSING,
) -> Command:
    """impulse: Vector3D (a Location is accepted as in the Python API)."""
    return _vector_command(
        _APPLY_IMPULSE,
        _actor_arg(actor_id, actor),
        _vector_arg(
            _required(impulse, "impulse"),
            "[tsc-compat] a Location passed as a Vector3D to command.ApplyImpulse",
        ),
    )


@overload
def ApplyForce(actor_id: ActorRef, force: Vector3D) -> Command: ...


@overload
def ApplyForce(*, force: Vector3D, actor: ActorRef) -> Command: ...


def ApplyForce(
    actor_id: ActorRef | _MissingArgument = _MISSING,
    force: Vector3D | _MissingArgument = _MISSING,
    actor: ActorRef | _MissingArgument = _MISSING,
) -> Command:
    """force: Vector3D (a Location is accepted as in the Python API)."""
    return _vector_command(
        _APPLY_FORCE,
        _actor_arg(actor_id, actor),
        _vector_arg(
            _required(force, "force"), "[tsc-compat] a Location passed as a Vector3D to command.ApplyForce"
        ),
    )


@overload
def ApplyAngularImpulse(actor_id: ActorRef, impulse: Vector3D) -> Command: ...


@overload
def ApplyAngularImpulse(*, impulse: Vector3D, actor: ActorRef) -> Command: ...


def ApplyAngularImpulse(
    actor_id: ActorRef | _MissingArgument = _MISSING,
    impulse: Vector3D | _MissingArgument = _MISSING,
    actor: ActorRef | _MissingArgument = _MISSING,
) -> Command:
    """impulse: Vector3D (a Location is accepted as in the Python API)."""
    return _vector_command(
        _APPLY_ANGULAR_IMPULSE,
        _actor_arg(actor_id, actor),
        _vector_arg(
            _required(impulse, "impulse"),
            "[tsc-compat] a Location passed as a Vector3D to command.ApplyAngularImpulse",
        ),
    )


@overload
def ApplyTorque(actor_id: ActorRef, torque: Vector3D) -> Command: ...


@overload
def ApplyTorque(*, torque: Vector3D, actor: ActorRef) -> Command: ...


def ApplyTorque(
    actor_id: ActorRef | _MissingArgument = _MISSING,
    torque: Vector3D | _MissingArgument = _MISSING,
    actor: ActorRef | _MissingArgument = _MISSING,
) -> Command:
    """torque: Vector3D (a Location is accepted as in the Python API)."""
    return _vector_command(
        _APPLY_TORQUE,
        _actor_arg(actor_id, actor),
        _vector_arg(
            _required(torque, "torque"), "[tsc-compat] a Location passed as a Vector3D to command.ApplyTorque"
        ),
    )


@overload
def SetEnableGravity(actor_id: ActorRef, enabled: bool) -> Command: ...


@overload
def SetEnableGravity(*, enabled: bool, actor: ActorRef) -> Command: ...


def SetEnableGravity(
    actor_id: ActorRef | _MissingArgument = _MISSING,
    enabled: bool | _MissingArgument = _MISSING,
    actor: ActorRef | _MissingArgument = _MISSING,
) -> Command:
    return _flag_command(_SET_ENABLE_GRAVITY, _actor_arg(actor_id, actor), int(_required(enabled, "enabled")))


@overload
def SetVehicleLightState(actor_id: ActorRef, light_state: int) -> Command: ...


@overload
def SetVehicleLightState(*, light_state: int, actor: ActorRef) -> Command: ...


def SetVehicleLightState(
    actor_id: ActorRef | _MissingArgument = _MISSING,
    light_state: int | _MissingArgument = _MISSING,
    actor: ActorRef | _MissingArgument = _MISSING,
) -> Command:
    """light_state: VehicleLightState flags."""
    state = int(_required(light_state, "light_state"))
    _check_light_state(state)
    # The bit pattern travels as int32.
    return _flag_command(_SET_VEHICLE_LIGHT_STATE, _actor_arg(actor_id, actor), state)


@overload
def ApplyLocation(actor_id: ActorRef, location: Vector3D) -> Command: ...


@overload
def ApplyLocation(*, location: Vector3D, actor: ActorRef) -> Command: ...


def ApplyLocation(
    actor_id: ActorRef | _MissingArgument = _MISSING,
    location: Vector3D | _MissingArgument = _MISSING,
    actor: ActorRef | _MissingArgument = _MISSING,
) -> Command:
    """location: Location (a Vector3D is accepted as in the Python API)."""
    c = Command(_APPLY_LOCATION, _actor_arg(actor_id, actor))
    c._transform = Transform(
        _location_ref(
            _required(location, "location"),
            "[tsc-compat] a Vector3D passed as a Location to command.ApplyLocation",
        )
    )
    return c


@overload
def SetTrafficLightState(actor_id: ActorRef, state: int) -> Command: ...


@overload
def SetTrafficLightState(*, state: int, actor: ActorRef) -> Command: ...


def SetTrafficLightState(
    actor_id: ActorRef | _MissingArgument = _MISSING,
    state: int | _MissingArgument = _MISSING,
    actor: ActorRef | _MissingArgument = _MISSING,
) -> Command:
    """state: TrafficLightState."""
    s = int(_required(state, "state"))
    _check_traffic_light_state(s)
    return _flag_command(_SET_TRAFFIC_LIGHT_STATE, _actor_arg(actor_id, actor), s)


@overload
def ApplyVehicleAckermannControl(actor_id: ActorRef, control: VehicleAckermannControl) -> Command: ...


@overload
def ApplyVehicleAckermannControl(*, control: VehicleAckermannControl, actor: ActorRef) -> Command: ...


def ApplyVehicleAckermannControl(
    actor_id: ActorRef | _MissingArgument = _MISSING,
    control: VehicleAckermannControl | _MissingArgument = _MISSING,
    actor: ActorRef | _MissingArgument = _MISSING,
) -> Command:
    c = Command(_APPLY_VEHICLE_ACKERMANN_CONTROL, _actor_arg(actor_id, actor))
    ac = _required(control, "control")
    # tsc_command_t carries the five values in vector and transform.location
    # (ffi.h): copied now, as the Python API takes the control by value.
    c._vector = Vector3D(ac.steer, ac.steer_speed, ac.speed)
    c._transform = Transform(Location(ac.acceleration, ac.jerk, 0.0))
    return c


@overload
def ShowDebugTelemetry(actor_id: ActorRef, enabled: bool) -> Command: ...


@overload
def ShowDebugTelemetry(*, enabled: bool, actor: ActorRef) -> Command: ...


def ShowDebugTelemetry(
    actor_id: ActorRef | _MissingArgument = _MISSING,
    enabled: bool | _MissingArgument = _MISSING,
    actor: ActorRef | _MissingArgument = _MISSING,
) -> Command:
    return _flag_command(
        _SHOW_DEBUG_TELEMETRY, _actor_arg(actor_id, actor), int(_required(enabled, "enabled"))
    )


@overload
def ApplyVehiclePhysicsControl(actor_id: ActorRef, physics_control: VehiclePhysicsControl) -> Command: ...


@overload
def ApplyVehiclePhysicsControl(*, physics_control: VehiclePhysicsControl, actor: ActorRef) -> Command: ...


def ApplyVehiclePhysicsControl(
    actor_id: ActorRef | _MissingArgument = _MISSING,
    physics_control: VehiclePhysicsControl | _MissingArgument = _MISSING,
    actor: ActorRef | _MissingArgument = _MISSING,
) -> Command:
    """Applies the whole control, as Vehicle.apply_physics_control() but in a batch.

    The control is copied now: later changes to `physics_control` do not
    affect the command. Its wheels should match the vehicle's (unlike
    Vehicle.apply_physics_control(), this is not checked). An integer code out
    of range (uint8 fields, int32 wheel fields) raises CarlaError here; every
    other check (positive mass, finite values) happens at apply_batch(_sync).
    """
    c = Command(_APPLY_VEHICLE_PHYSICS_CONTROL, _actor_arg(actor_id, actor))
    c._physics = _required(physics_control, "physics_control")._c_buffer()
    return c


@overload
def ApplyWalkerState(actor_id: ActorRef, transform: Transform, speed: float) -> Command: ...


@overload
def ApplyWalkerState(*, transform: Transform, speed: float, actor: ActorRef) -> Command: ...


def ApplyWalkerState(
    actor_id: ActorRef | _MissingArgument = _MISSING,
    transform: Transform | _MissingArgument = _MISSING,
    speed: float | _MissingArgument = _MISSING,
    actor: ActorRef | _MissingArgument = _MISSING,
) -> Command:
    """Moves a walker to `transform` and makes it walk forward at `speed` (m/s)."""
    c = Command(_APPLY_WALKER_STATE, _actor_arg(actor_id, actor))
    c._transform = _required(transform, "transform")._copy()  # a copy, as ApplyTransform
    c._scalar = float(_required(speed, "speed"))
    return c


def _flatten(commands: list[Command]) -> tuple[Array[CCommand], int]:
    """C records for `commands` (then-commands follow their SpawnActor).

    Returns (records, record count). The Command objects
    (which hold the blueprints) must stay alive for the duration of the call.
    """
    n = 0
    for c in commands:
        n += 1 + len(c._then)
    records = (CCommand * (n if n > 0 else 1))()
    i = 0
    for c in commands:
        top = i
        records[i] = c._to_c(-1)
        i += 1
        for after in c._then:
            records[i] = after._to_c(top)
            i += 1
    return (records, n)


def _responses(buf: Array[CCommandResponse], n: int) -> list[CommandResponse]:
    """Converts the responses and frees their error strings."""
    result: list[CommandResponse] = []
    error = (CString * (1))()
    for i in range(n):
        r = buf[i]
        error[0] = r.error  # tsc_string_free only needs the data pointer
        result.append(CommandResponse(int(r.actor_id), take_string(error), int(r.has_error) != 0))
    return result
