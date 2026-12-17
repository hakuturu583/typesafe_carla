"""typesafe_carla.carla: a statically typed CARLA client, with the CARLA
Python API's names.

    import typesafe_carla.carla as carla

    client = carla.Client("localhost", 2000)
    world = client.get_world()

Typed Python on ctypes bindings of typesafe_carla's C ABI over LibCarla
(docs/design.md). Type-check programs with ty (or mypy): wrong argument
types, unchecked actor conversions and misspelled methods are reported
before the program runs.
"""

from __future__ import annotations

from ._callbacks import (
    attach_current_thread,
    auto_dispatch,
    callback_thread_running,
    detach_current_thread,
    dispatch_callbacks,
    dispatch_sensor_callbacks,
    queue_signal_count,
    set_auto_dispatch,
    start_callback_thread,
    stop_callback_thread,
    wait_queue_signal,
)
from ._ffi import (
    TSC_ABI_VERSION_MAJOR,
    TSC_ABI_VERSION_MINOR,
    c_str,
    tsc_abi_version,
    tsc_backend_name,
    tsc_build_commit,
    tsc_libcarla_git_commit,
    tsc_libcarla_git_ref,
    tsc_libcarla_version,
    tsc_live_handle_count,
)
from .actor import TM_DEFAULT_PORT, Actor, ActorList, ActorState, Vehicle
from .blueprint import ActorAttribute, ActorAttributeType, ActorBlueprint, BlueprintLibrary, Color
from .client import Client, ContentPackInfo, OpendriveGenerationParameters
from .command import Command, CommandResponse
from .constants import AttachmentType, GBufferTextureID
from .control import (
    TrafficLightState,
    VehicleControl,
    VehicleLightState,
    VehiclePhysicsControl,
    WalkerControl,
    WheelPhysicsControl,
)
from .debug import DebugHelper
from .errors import ActorTypeError, CarlaError, TimeoutError, VersionError
from .geo import (
    GeoEllipsoid,
    GeoLocation,
    GeoOffsetTransform,
    GeoProjection,
    GeoProjectionLCC2SP,
    GeoProjectionTM,
    GeoProjectionUTM,
    GeoProjectionWebMerc,
)
from .geometry import (
    Acceleration,
    AngularVelocity,
    BoundingBox,
    Location,
    Quaternion,
    Rotation,
    Transform,
    Vector2D,
    Vector3D,
    Velocity,
)
from .labels import CityObjectLabel
from .lane_marking import LaneChange, LaneMarking, LaneMarkingColor, LaneMarkingType
from .light_manager import Light, LightGroup, LightManager, LightState
from .map import Junction, Landmark, LandmarkOrientation, LandmarkType, LaneType, Map, Waypoint
from .road import Lane, LaneSection, Road
from .sensor import (
    ClientSideSensor,
    CollisionEvent,
    ColorConverter,
    DVSEvent,
    DVSEventArray,
    FakeImage,
    GnssMeasurement,
    Image,
    IMUMeasurement,
    LaneInvasionEvent,
    LaneInvasionSensor,
    LidarDetection,
    LidarMeasurement,
    ObstacleDetectionEvent,
    OpticalFlowImage,
    OpticalFlowPixel,
    RadarDetection,
    RadarMeasurement,
    RawData,
    SemanticLidarDetection,
    SemanticLidarMeasurement,
    Sensor,
    SensorData,
    SensorDataType,
    ServerSideSensor,
)
from .snapshot import ActorSnapshot, Timestamp, WorldSnapshot
from .texture import FloatColor, MaterialParameter, TextureColor, TextureFloatColor
from .traffic_light import TrafficLight, TrafficSign
from .traffic_manager import TrafficManager
from .v2x import (
    CAM,
    BasicVehicleContainerHighFrequency,
    BasicVehicleContainerLowFrequency,
    CAMEvent,
    CAMMessage,
    CenDsrcTollingZone,
    CustomV2XBytes,
    CustomV2XData,
    CustomV2XEvent,
    CustomV2XMessage,
    ItsPduHeader,
    PathPoint,
    ProtectedCommunicationZone,
    ReferencePosition,
    ValueConfidence,
)
from .vehicle import (
    AckermannControllerSettings,
    VehicleAckermannControl,
    VehicleDoor,
    VehicleFailureState,
    VehicleTelemetryData,
    VehicleWheelLocation,
    WheelTelemetryData,
)
from .walker import (
    Walker,
    WalkerAIController,
    WalkerBoneControlIn,
    WalkerBoneControlOut,
    bone_transform,
    bone_transform_out,
)
from .weather import WeatherParameters
from .world import World, WorldSettings
from .world_queries import EnvironmentObject, LabelledPoint, MapLayer

__version__ = "0.16.0"


def abi_version() -> tuple[int, int]:
    v = int(tsc_abi_version())
    return (v >> 16, v & 0xFFFF)


def libcarla_version() -> str:
    return c_str(tsc_libcarla_version())


def libcarla_git_ref() -> str:
    """CARLA branch, tag or SHA LibCarla was built from ("local" / "mock" otherwise)."""
    return c_str(tsc_libcarla_git_ref())


def libcarla_git_commit() -> str:
    """Resolved CARLA commit SHA LibCarla was built from."""
    return c_str(tsc_libcarla_git_commit())


def build_commit() -> str:
    return c_str(tsc_build_commit())


def backend() -> str:
    """'libcarla' for the real backend, 'mock' for the in-memory test backend."""
    return c_str(tsc_backend_name())


def _live_handle_count() -> int:
    return int(tsc_live_handle_count())


def _check_abi() -> None:
    major, minor = abi_version()
    if major != TSC_ABI_VERSION_MAJOR or minor < TSC_ABI_VERSION_MINOR:
        raise VersionError(
            f"native library ABI {major}.{minor} is incompatible with typesafe_carla "
            f"{__version__} (needs {TSC_ABI_VERSION_MAJOR}.>={TSC_ABI_VERSION_MINOR}); "
            "reinstall typesafe-carla so the Python package and the native library match"
        )


_check_abi()

from . import command  # noqa: E402  (carla.command, the batch commands)

__all__ = [
    "Acceleration",
    "AckermannControllerSettings",
    "Actor",
    "ActorAttribute",
    "ActorAttributeType",
    "ActorBlueprint",
    "ActorList",
    "ActorSnapshot",
    "ActorState",
    "ActorTypeError",
    "AngularVelocity",
    "AttachmentType",
    "BasicVehicleContainerHighFrequency",
    "BasicVehicleContainerLowFrequency",
    "BlueprintLibrary",
    "BoundingBox",
    "CAM",
    "CAMEvent",
    "CAMMessage",
    "CarlaError",
    "CenDsrcTollingZone",
    "CityObjectLabel",
    "Client",
    "ClientSideSensor",
    "CollisionEvent",
    "Color",
    "ColorConverter",
    "Command",
    "CommandResponse",
    "ContentPackInfo",
    "CustomV2XBytes",
    "CustomV2XData",
    "CustomV2XEvent",
    "CustomV2XMessage",
    "DVSEvent",
    "DVSEventArray",
    "DebugHelper",
    "EnvironmentObject",
    "FakeImage",
    "FloatColor",
    "GBufferTextureID",
    "GeoEllipsoid",
    "GeoLocation",
    "GeoOffsetTransform",
    "GeoProjection",
    "GeoProjectionLCC2SP",
    "GeoProjectionTM",
    "GeoProjectionUTM",
    "GeoProjectionWebMerc",
    "GnssMeasurement",
    "IMUMeasurement",
    "Image",
    "ItsPduHeader",
    "Junction",
    "LabelledPoint",
    "Landmark",
    "LandmarkOrientation",
    "LandmarkType",
    "Lane",
    "LaneChange",
    "LaneInvasionEvent",
    "LaneInvasionSensor",
    "LaneMarking",
    "LaneMarkingColor",
    "LaneMarkingType",
    "LaneSection",
    "LaneType",
    "LidarDetection",
    "LidarMeasurement",
    "Light",
    "LightGroup",
    "LightManager",
    "LightState",
    "Location",
    "Map",
    "MapLayer",
    "MaterialParameter",
    "ObstacleDetectionEvent",
    "OpendriveGenerationParameters",
    "OpticalFlowImage",
    "OpticalFlowPixel",
    "PathPoint",
    "ProtectedCommunicationZone",
    "Quaternion",
    "RadarDetection",
    "RadarMeasurement",
    "RawData",
    "ReferencePosition",
    "Road",
    "Rotation",
    "SemanticLidarDetection",
    "SemanticLidarMeasurement",
    "Sensor",
    "SensorData",
    "SensorDataType",
    "ServerSideSensor",
    "TM_DEFAULT_PORT",
    "TextureColor",
    "TextureFloatColor",
    "TimeoutError",
    "Timestamp",
    "TrafficLight",
    "TrafficLightState",
    "TrafficManager",
    "TrafficSign",
    "Transform",
    "ValueConfidence",
    "Vector2D",
    "Vector3D",
    "Vehicle",
    "VehicleAckermannControl",
    "VehicleControl",
    "VehicleDoor",
    "VehicleFailureState",
    "VehicleLightState",
    "VehiclePhysicsControl",
    "VehicleTelemetryData",
    "VehicleWheelLocation",
    "Velocity",
    "VersionError",
    "Walker",
    "WalkerAIController",
    "WalkerBoneControlIn",
    "WalkerBoneControlOut",
    "WalkerControl",
    "Waypoint",
    "WeatherParameters",
    "WheelPhysicsControl",
    "WheelTelemetryData",
    "World",
    "WorldSettings",
    "WorldSnapshot",
    "__version__",
    "abi_version",
    "attach_current_thread",
    "auto_dispatch",
    "backend",
    "bone_transform",
    "bone_transform_out",
    "build_commit",
    "callback_thread_running",
    "command",
    "detach_current_thread",
    "dispatch_callbacks",
    "dispatch_sensor_callbacks",
    "libcarla_git_commit",
    "libcarla_git_ref",
    "libcarla_version",
    "queue_signal_count",
    "set_auto_dispatch",
    "start_callback_thread",
    "stop_callback_thread",
    "wait_queue_signal",
]
