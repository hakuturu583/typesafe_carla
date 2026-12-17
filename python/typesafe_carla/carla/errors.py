# Exceptions raised by typesafe_carla.
#
# Every class derives from CarlaError, a RuntimeError (the CARLA Python API
# raises RuntimeError), and carries the native status code in `.status`.


from __future__ import annotations

from ._ffi import (
    TSC_ERROR,
    TSC_INVALID_ARGUMENT,
    TSC_NOT_FOUND,
    TSC_OK,
    TSC_TIMEOUT,
    TSC_TYPE_ERROR,
    TSC_VERSION_ERROR,
    last_error,
)


class CarlaError(RuntimeError):
    """Generic failure reported by LibCarla or by argument validation."""

    status: int

    def __init__(self, message: str = "", status: int = TSC_ERROR) -> None:
        super().__init__(message)
        self.status = status


class TimeoutError(CarlaError):
    """The CARLA server did not answer within the client timeout."""

    def __init__(self, message: str = "") -> None:
        super().__init__(message, TSC_TIMEOUT)


class ActorTypeError(CarlaError):
    """A checked conversion (e.g. Actor.as_vehicle) did not match the runtime type."""

    def __init__(self, message: str = "") -> None:
        super().__init__(message, TSC_TYPE_ERROR)


class VersionError(CarlaError):
    """Mismatched typesafe_carla / native library / CARLA versions."""

    def __init__(self, message: str = "") -> None:
        super().__init__(message, TSC_VERSION_ERROR)


def _check(status: int) -> None:
    """Converts a native status into the matching exception."""
    s = int(status)
    if s == TSC_OK:
        return
    message = last_error()
    if s == TSC_TIMEOUT:
        raise TimeoutError(message)
    if s == TSC_TYPE_ERROR:
        raise ActorTypeError(message)
    if s == TSC_VERSION_ERROR:
        raise VersionError(message)
    if s == TSC_NOT_FOUND:
        # Lookups by key or index raise IndexError, as in the CARLA Python API.
        raise IndexError(message)
    raise CarlaError(message, s)


def _check_port(name: str, port: int) -> None:
    """Raises CarlaError (TSC_INVALID_ARGUMENT) unless port fits a TCP port."""
    if port < 0 or port > 65535:
        raise CarlaError(f"{name} {port} is not a valid TCP port", TSC_INVALID_ARGUMENT)


def _u8(value: int, name: str) -> int:
    """Narrows a uint8_t code for the C ABI; CarlaError (TSC_INVALID_ARGUMENT) outside [0, 255]."""
    if value < 0 or value > 255:
        raise CarlaError(f"{name} must be in [0, 255], got {value}", TSC_INVALID_ARGUMENT)
    return int(value)


def _i32(value: int, name: str) -> int:
    """Narrows to int32_t for the C ABI; CarlaError (TSC_INVALID_ARGUMENT) when it does not fit."""
    if value < -2147483648 or value > 2147483647:
        raise CarlaError(f"{name} {value} does not fit in int32", TSC_INVALID_ARGUMENT)
    return int(value)


def _check_light_state(light_state: int) -> None:
    """Raises CarlaError (TSC_INVALID_ARGUMENT) unless light_state fits VehicleLightState's u32."""
    if light_state < 0 or light_state > 0xFFFFFFFF:
        raise CarlaError(f"light state {light_state} is out of range", TSC_INVALID_ARGUMENT)


def _check_traffic_light_state(state: int) -> None:
    """Raises CarlaError (TSC_INVALID_ARGUMENT) unless state is a TrafficLightState (0..4)."""
    if state < 0 or state > 4:
        raise CarlaError(f"traffic light state {state} is not a TrafficLightState", TSC_INVALID_ARGUMENT)


def _is_actor_id(actor_id: int) -> bool:
    """Whether actor_id fits CARLA's 32-bit unsigned actor ids."""
    return 0 <= actor_id <= 0xFFFFFFFF


def _actor_id(actor_id: int) -> int:
    """actor_id as CARLA's u32 actor id; CarlaError (TSC_INVALID_ARGUMENT) when out of range."""
    if not _is_actor_id(actor_id):
        raise CarlaError(f"actor id {actor_id} is out of range", TSC_INVALID_ARGUMENT)
    return int(actor_id)


def _normalize_index(index: int, n: int, what: str) -> int:
    """Python-style indexing: maps a negative index from the end, checks bounds."""
    i = index + n if index < 0 else index
    if i < 0 or i >= n:
        raise IndexError(f"{what} index {index} out of range")
    return i
