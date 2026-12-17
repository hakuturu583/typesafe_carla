"""The C ABI (native/include/typesafe_carla/ffi.h) as the library uses it.

Internal module: everything here is unchecked. Public modules wrap these
calls, convert statuses with ``_check()`` and own handles through
:class:`Handle`.

The declarations are generated from the header (``_ffi_c``, by
tools/ffi_ctypes.py); this module adds the library's names for the C structs
(``CVector3D`` is ``tsc_vector3d_t``) and the helpers that copy C strings and
lists into Python values.
"""

from __future__ import annotations

from collections.abc import Callable, Sequence
from ctypes import Array, Structure, _Pointer, byref, c_float, c_void_p, string_at
from typing import Any, TypeVar

from ._ffi_c import *  # noqa: F403
from ._ffi_c import (
    tsc_handle_release,
    tsc_last_error_message,
    tsc_string_free,
    tsc_string_list_free,
    tsc_string_list_t,
    tsc_string_t,
)
from ._rt import _cobj

# ABI version this source was written against (ffi.h).
TSC_ABI_VERSION_MAJOR = 5
TSC_ABI_VERSION_MINOR = 4

# --- The library's names for the C structs ----------------------------------------

CString = tsc_string_t  # noqa: F405
CStringList = tsc_string_list_t  # noqa: F405
CVector3D = tsc_vector3d_t  # noqa: F405
CRotation = tsc_rotation_t  # noqa: F405
CTransform = tsc_transform_t  # noqa: F405
CVehicleControl = tsc_vehicle_control_t  # noqa: F405
CWorldSettings = tsc_world_settings_t  # noqa: F405
CWorldSettingsExt = tsc_world_settings_ext_t  # noqa: F405
CActorAttribute = tsc_actor_attribute_t  # noqa: F405
CContentPackInfo = tsc_content_pack_info_t  # noqa: F405
CContentPackInfoList = tsc_content_pack_info_list_t  # noqa: F405
CBoundingBox = tsc_bounding_box_t  # noqa: F405
CTimestamp = tsc_timestamp_t  # noqa: F405
CActorSnapshot = tsc_actor_snapshot_t  # noqa: F405
CWaypointInfo = tsc_waypoint_info_t  # noqa: F405
CVector2D = tsc_vector2d_t  # noqa: F405
CWheelPhysicsControl = tsc_wheel_physics_control_t  # noqa: F405
CVehiclePhysicsControl = tsc_vehicle_physics_control_t  # noqa: F405
CCommandResponse = tsc_command_response_t  # noqa: F405
CSensorDataInfo = tsc_sensor_data_info_t  # noqa: F405
CImage = tsc_image_t  # noqa: F405
CLidar = tsc_lidar_t  # noqa: F405
CGnss = tsc_gnss_t  # noqa: F405
CImu = tsc_imu_t  # noqa: F405
CCollision = tsc_collision_t  # noqa: F405
CRadarDetection = tsc_radar_detection_t  # noqa: F405
CRadar = tsc_radar_t  # noqa: F405
CSemanticLidarDetection = tsc_semantic_lidar_detection_t  # noqa: F405
CSemanticLidar = tsc_semantic_lidar_t  # noqa: F405
CDvs = tsc_dvs_t  # noqa: F405
COpticalFlow = tsc_optical_flow_t  # noqa: F405
CItsHeader = tsc_its_header_t  # noqa: F405
CItsValue = tsc_its_value_t  # noqa: F405
CItsReferencePosition = tsc_its_reference_position_t  # noqa: F405
CCamBasicVehicleHf = tsc_cam_basic_vehicle_hf_t  # noqa: F405
CCamMessage = tsc_cam_message_t  # noqa: F405
CCustomV2XData = tsc_custom_v2x_data_t  # noqa: F405
CItsProtectedZone = tsc_its_protected_zone_t  # noqa: F405
CItsPathPoint = tsc_its_path_point_t  # noqa: F405
CWalkerControl = tsc_walker_control_t  # noqa: F405
CTrafficLightInfo = tsc_traffic_light_info_t  # noqa: F405
CWeather = tsc_weather_t  # noqa: F405
CColor = tsc_color_t  # noqa: F405
COpendriveParameters = tsc_opendrive_parameters_t  # noqa: F405
CLandmark = tsc_landmark_t  # noqa: F405
CLaneMarking = tsc_lane_marking_t  # noqa: F405
CGeoLocation = tsc_geo_location_t  # noqa: F405
CGeoProjection = tsc_geo_projection_t  # noqa: F405
CLaneValidity = tsc_lane_validity_t  # noqa: F405
CVehicleAckermannControl = tsc_vehicle_ackermann_control_t  # noqa: F405
CAckermannControllerSettings = tsc_ackermann_controller_settings_t  # noqa: F405
CWheelTelemetryData = tsc_wheel_telemetry_data_t  # noqa: F405
CVehicleTelemetryData = tsc_vehicle_telemetry_data_t  # noqa: F405
CBoneTransform = tsc_bone_transform_t  # noqa: F405
CBoneTransformOut = tsc_bone_transform_out_t  # noqa: F405
CTransformList = tsc_transform_list_t  # noqa: F405
CFloatColor = tsc_float_color_t  # noqa: F405
CTextureColor = tsc_texture_color_t  # noqa: F405
CTextureFloatColor = tsc_texture_float_color_t  # noqa: F405
CVehicleLightState = tsc_vehicle_light_state_t  # noqa: F405
CVehicleLightStateList = tsc_vehicle_light_state_list_t  # noqa: F405
CBoundingBoxList = tsc_bounding_box_list_t  # noqa: F405
CEnvironmentObject = tsc_environment_object_t  # noqa: F405
CEnvironmentObjectList = tsc_environment_object_list_t  # noqa: F405
CLabelledPoint = tsc_labelled_point_t  # noqa: F405
CLabelledPointList = tsc_labelled_point_list_t  # noqa: F405
CLight = tsc_light_t  # noqa: F405
CLightList = tsc_light_list_t  # noqa: F405
CLightState = tsc_light_state_t  # noqa: F405
CCommand = tsc_command_t  # noqa: F405


class CLidarPoint(Structure):
    """One LiDAR point: tsc_lidar_t.points holds {float x, y, z, intensity}."""

    x: float
    y: float
    z: float
    intensity: float
    _fields_ = [("x", c_float), ("y", c_float), ("z", c_float), ("intensity", c_float)]


class COpticalFlowPixel(Structure):
    """One optical flow pixel: tsc_optical_flow_t.pixels holds {float x, y}."""

    x: float
    y: float
    _fields_ = [("x", c_float), ("y", c_float)]


# --- Helpers --------------------------------------------------------------------

_S = TypeVar("_S")
_T = TypeVar("_T")


def c_str(p: _cobj) -> str:
    """Copies a NUL-terminated C string owned by the library."""
    if not p:
        return ""
    return string_at(p).decode(errors="replace")


def last_error() -> str:
    return c_str(tsc_last_error_message())


def copy_string(v: tsc_string_t) -> str:
    """Copies a tsc_string_t into a str without taking ownership."""
    if not v.data or v.size == 0:
        return ""
    return string_at(v.data, v.size).decode(errors="replace")


def copy_bytes(v: tsc_string_t) -> bytes:
    """The bytes of a tsc_string_t (which may hold NULs), without taking ownership."""
    if not v.data or v.size == 0:
        return b""
    return string_at(v.data, v.size)


def take_string(s: Array[tsc_string_t]) -> str:
    """Copies an owned tsc_string_t into a str and frees it."""
    result = copy_string(s[0])
    tsc_string_free(s)
    return result


def take_string_list(lst: Array[tsc_string_list_t]) -> list[str]:
    """Copies an owned tsc_string_list_t into a list of str and frees it."""
    v = lst[0]
    result = [copy_string(v.items[i]) for i in range(v.size)]
    tsc_string_list_free(lst)
    return result


def take_list(lst: Any, convert: Callable[[Any], _T], free: Callable[[Any], object]) -> list[_T]:
    """Converts the items of a caller-owned list struct (`lst`, an array of one
    list struct), then frees it."""
    entry = lst[0]
    try:
        return [convert(entry.items[i]) for i in range(entry.size)]
    finally:
        free(lst)


def ref(v: Structure) -> Any:
    """A pointer to (a copy of) the C struct v, for a `const T *` argument."""
    return byref(v)


def array(ctype: Any, values: Sequence[Any]) -> Any:
    """The values as a C array of `ctype`, for a `const T *, size_t` argument."""
    return (ctype * max(len(values), 1))(*values)


class Handle:
    """Owns one reference to a native handle.

    Every public wrapper that holds the same Handle shares one native
    reference. The reference is released when the Handle is garbage
    collected, or earlier by release().
    """

    __slots__ = ("ptr",)
    ptr: _cobj

    def __init__(self, ptr: _cobj) -> None:
        self.ptr = ptr

    def release(self) -> None:
        if self.ptr:
            tsc_handle_release(self.ptr)
            self.ptr = None

    def __del__(self) -> None:
        try:
            self.release()
        except Exception:  # noqa: BLE001 - interpreter shutdown
            pass

    def __bool__(self) -> bool:
        return bool(self.ptr)


_unused = (_Pointer, c_void_p)
