# Client: the connection to a CARLA server.


from __future__ import annotations

from ctypes import (
    c_double,
    c_int32,
    c_size_t,
    c_void_p,
)
from typing import TYPE_CHECKING, Optional

from ._callbacks import _dispatch_point, _stop_gbuffers, _unregister_callback
from ._carla_ref import carla_api_missing_in
from ._ffi import (
    TSC_INVALID_ARGUMENT,
    CCommandResponse,
    CContentPackInfo,
    CContentPackInfoList,
    COpendriveParameters,
    CString,
    CStringList,
    CTransform,
    Handle,
    copy_string,
    take_string,
    take_string_list,
    tsc_client_apply_batch,
    tsc_client_apply_batch_sync,
    tsc_client_create,
    tsc_client_generate_opendrive_world,
    tsc_client_get_available_maps,
    tsc_client_get_client_version,
    tsc_client_get_content_packs,
    tsc_client_get_required_files,
    tsc_client_get_server_version,
    tsc_client_get_timeout,
    tsc_client_get_world,
    tsc_client_load_world,
    tsc_client_load_world_if_different,
    tsc_client_mount_content_pack,
    tsc_client_reload_world,
    tsc_client_replay_file,
    tsc_client_replay_file_ex,
    tsc_client_request_file,
    tsc_client_set_files_base_folder,
    tsc_client_set_replayer_ignore_hero,
    tsc_client_set_replayer_ignore_spectator,
    tsc_client_set_replayer_time_factor,
    tsc_client_set_timeout,
    tsc_client_show_recorder_actors_blocked,
    tsc_client_show_recorder_collisions,
    tsc_client_show_recorder_file_info,
    tsc_client_start_recorder,
    tsc_client_start_recorder_ex,
    tsc_client_stop_recorder,
    tsc_client_stop_replayer,
    tsc_client_unmount_content_pack,
    tsc_content_pack_info_free,
    tsc_content_pack_info_list_free,
)
from ._rt import _cstr
from .actor import TM_DEFAULT_PORT
from .command import _DESTROY_ACTOR, Command, CommandResponse, _flatten, _responses
from .errors import CarlaError, _check, _check_port, _is_actor_id
from .geometry import Transform
from .world import World
from .world_queries import MapLayer, _map_layer

if TYPE_CHECKING:
    from .traffic_manager import TrafficManager


class ContentPackInfo:
    """A content pack known to the server (CARLA ue58-dev): a content-only
    Unreal plugin, mounted at "/<name>/", whose maps load with load_world."""

    name: str
    version: str
    base_release: str
    path: str
    mounted: bool
    maps: list[str]
    __slots__ = ("name", "version", "base_release", "path", "mounted", "maps")

    def __init__(
        self, name: str, version: str, base_release: str, path: str, mounted: bool, maps: list[str]
    ) -> None:
        self.name = name
        self.version = version
        self.base_release = base_release
        self.path = path
        self.mounted = mounted
        self.maps = maps

    def _from_c(c: CContentPackInfo) -> ContentPackInfo:
        v = c.maps
        maps = [copy_string(v.items[i]) for i in range(v.size)]
        return ContentPackInfo(
            copy_string(c.name),
            copy_string(c.version),
            copy_string(c.base_release),
            copy_string(c.path),
            c.mounted != int(0),
            maps,
        )

    def __repr__(self) -> str:
        return (
            f"ContentPackInfo(name={self.name}, version={self.version}, "
            f"base_release={self.base_release}, path={self.path}, "
            f"mounted={self.mounted}, maps=[{', '.join(self.maps)}])"
        )


class OpendriveGenerationParameters:
    """Mesh generation settings for Client.generate_opendrive_world()."""

    vertex_distance: float
    max_road_length: float
    wall_height: float
    additional_width: float
    smooth_junctions: bool
    enable_mesh_visibility: bool
    enable_pedestrian_navigation: bool
    __slots__ = (
        "vertex_distance",
        "max_road_length",
        "wall_height",
        "additional_width",
        "smooth_junctions",
        "enable_mesh_visibility",
        "enable_pedestrian_navigation",
    )

    def __init__(
        self,
        vertex_distance: float = 2.0,
        max_road_length: float = 50.0,
        wall_height: float = 1.0,
        additional_width: float = 0.6,
        smooth_junctions: bool = True,
        enable_mesh_visibility: bool = True,
        enable_pedestrian_navigation: bool = True,
    ) -> None:
        self.vertex_distance = vertex_distance
        self.max_road_length = max_road_length
        self.wall_height = wall_height
        self.additional_width = additional_width
        self.smooth_junctions = smooth_junctions
        self.enable_mesh_visibility = enable_mesh_visibility
        self.enable_pedestrian_navigation = enable_pedestrian_navigation

    def _to_c(self) -> COpendriveParameters:
        return COpendriveParameters(
            self.vertex_distance,
            self.max_road_length,
            self.wall_height,
            self.additional_width,
            int(int(self.smooth_junctions)),
            int(int(self.enable_mesh_visibility)),
            int(int(self.enable_pedestrian_navigation)),
            int(0),
        )


def _category(c: str) -> int:
    """Recorder actor categories: 'h' hero, 'v' vehicle, 'w' walker, 't' traffic light,
    'o' other, 'a' any."""
    if len(c) != 1 or c not in "hvwtoa":
        raise CarlaError(
            f"recorder category must be one of h, v, w, t, o, a (got '{c}')", TSC_INVALID_ARGUMENT
        )
    return ord(c)


def _stop_destroyed_gbuffers(commands: list[Command]) -> None:
    """G-buffer streams of sensors a DestroyActor will destroy stop before the
    batch is sent (see _callbacks._stop_gbuffers)."""
    for c in commands:
        if c._type == _DESTROY_ACTOR:
            _stop_gbuffers(c._actor_id)


class Client:
    _h: Handle
    __slots__ = ("_h",)

    def __init__(self, host: str = "127.0.0.1", port: int = 2000, worker_threads: int = 0) -> None:
        """Creates a client. Like LibCarla, no connection is made until the first call.
        `worker_threads` is the number of asynchronous threads LibCarla spawns at
        construction (0: one per hardware thread), as in LibCarla and Python;
        there is no upper limit."""
        _check_port("port", port)
        if worker_threads < 0:
            raise CarlaError(f"worker_threads must be >= 0 (got {worker_threads})", TSC_INVALID_ARGUMENT)
        out = (c_void_p * (1))()
        _check(tsc_client_create(*_cstr(host), int(port), worker_threads, out))
        self._h = Handle(out[0])

    def set_timeout(self, seconds: float) -> None:
        _check(tsc_client_set_timeout(self._h.ptr, seconds))

    def get_timeout(self) -> float:
        out = (c_double * (1))()
        _check(tsc_client_get_timeout(self._h.ptr, out))
        return out[0]

    def get_client_version(self) -> str:
        out = (CString * (1))()
        _check(tsc_client_get_client_version(self._h.ptr, out))
        return take_string(out)

    def get_server_version(self) -> str:
        out = (CString * (1))()
        _check(tsc_client_get_server_version(self._h.ptr, out))
        return take_string(out)

    def get_world(self) -> World:
        out = (c_void_p * (1))()
        rc = tsc_client_get_world(self._h.ptr, out)
        _check(rc)
        return World(Handle(out[0]))

    def load_world(self, map_name: str, reset_settings: bool = True, map_layers: int = MapLayer.All) -> World:
        """`map_layers`: the MapLayer flags to load (for the "_Opt" maps)."""
        out = (c_void_p * (1))()
        layers = _map_layer(map_layers)
        rc = tsc_client_load_world(self._h.ptr, *_cstr(map_name), int(int(reset_settings)), layers, out)
        _check(rc)
        return World(Handle(out[0]))

    def reload_world(self, reset_settings: bool = True) -> World:
        out = (c_void_p * (1))()
        rc = tsc_client_reload_world(self._h.ptr, int(int(reset_settings)), out)
        _check(rc)
        return World(Handle(out[0]))

    def load_world_if_different(
        self, map_name: str, reset_settings: bool = True, map_layers: int = MapLayer.All
    ) -> Optional[World]:
        """Loads `map_name` unless it is the current map (with or without the
        "Carla/Maps/" prefix). Returns the new World, or None when nothing was
        loaded (the Python API always returns None)."""
        out = (c_void_p * (1))()
        layers = _map_layer(map_layers)
        rc = tsc_client_load_world_if_different(
            self._h.ptr, *_cstr(map_name), int(int(reset_settings)), layers, out
        )
        _check(rc)
        if not out[0]:
            return None
        return World(Handle(out[0]))

    def get_available_maps(self) -> list[str]:
        out = (CStringList * (1))()
        _check(tsc_client_get_available_maps(self._h.ptr, out))
        return take_string_list(out)

    # --- File transfer (files the map needs, cached on this machine) -------------

    def get_required_files(self, folder: str = "", download: bool = True) -> list[str]:
        """The files the current map needs under `folder`; with `download`, the
        missing ones are fetched into the files base folder."""
        out = (CStringList * (1))()
        _check(tsc_client_get_required_files(self._h.ptr, *_cstr(folder), int(int(download)), out))
        return take_string_list(out)

    # --- Content packs (CARLA ue58-dev) ----------------------------------------

    def get_content_packs(self) -> list[ContentPackInfo]:
        """Every content pack the server knows, mounted or not."""
        carla_api_missing_in("Client.get_content_packs", "0.10.0", "ue5-dev")
        out = (CContentPackInfoList * (1))()
        _check(tsc_client_get_content_packs(self._h.ptr, out))
        v = out[0]
        result = [ContentPackInfo._from_c(v.items[i]) for i in range(v.size)]
        tsc_content_pack_info_list_free(out)
        return result

    def mount_content_pack(self, path: str) -> ContentPackInfo:
        """Mounts the pack in `path` (a directory on the server host)."""
        carla_api_missing_in("Client.mount_content_pack", "0.10.0", "ue5-dev")
        out = (CContentPackInfo * (1))()
        _check(tsc_client_mount_content_pack(self._h.ptr, *_cstr(path), out))
        result = ContentPackInfo._from_c(out[0])
        tsc_content_pack_info_free(out)
        return result

    def unmount_content_pack(self, name: str) -> bool:
        """False when no mounted pack has that name."""
        carla_api_missing_in("Client.unmount_content_pack", "0.10.0", "ue5-dev")
        out = (c_int32 * (1))()
        _check(tsc_client_unmount_content_pack(self._h.ptr, *_cstr(name), out))
        return out[0] != int(0)

    def request_file(self, name: str) -> None:
        """Downloads one file from the server into the files base folder."""
        _check(tsc_client_request_file(self._h.ptr, *_cstr(name)))

    def set_files_base_folder(self, path: str) -> bool:
        """Where downloaded files go (process-wide). False for an empty path."""
        out = (c_int32 * (1))()
        _check(tsc_client_set_files_base_folder(self._h.ptr, *_cstr(path), out))
        return int(out[0]) != 0

    def apply_batch(self, commands: list[Command], do_tick: bool = False) -> None:
        """Sends all commands in one RPC without waiting for their results."""
        records, n = _flatten(commands)
        _stop_destroyed_gbuffers(commands)  # registry steps lock themselves (#86)
        _check(tsc_client_apply_batch(self._h.ptr, records, n, int(int(do_tick))))
        # No responses: assume every DestroyActor succeeds.
        for c in commands:
            if c._type == _DESTROY_ACTOR:
                _unregister_callback(c._actor_id)
        if do_tick:
            _dispatch_point()  # after sending; this call does not wait for the server

    def apply_batch_sync(self, commands: list[Command], do_tick: bool = False) -> list[CommandResponse]:
        """Sends all commands in one RPC; one response per command, in order.

        A failing command does not raise: its response has_error(). Autopilot
        set here is registered with the Traffic Manager, like the Python API.
        """
        records, n = _flatten(commands)
        top = len(commands)
        buf = (CCommandResponse * (top if top > 0 else 1))()
        count = (c_size_t * (1))()
        _stop_destroyed_gbuffers(commands)  # registry steps lock themselves (#86)
        rc = tsc_client_apply_batch_sync(self._h.ptr, records, n, int(int(do_tick)), buf, top, count)
        _check(rc)
        responses = _responses(buf, count[0])
        for i in range(len(responses)):
            if commands[i]._type == _DESTROY_ACTOR and not responses[i].has_error():
                _unregister_callback(commands[i]._actor_id)
        if do_tick:
            _dispatch_point()
        return responses

    def generate_opendrive_world(
        self,
        opendrive: str,
        parameters: Optional[OpendriveGenerationParameters] = None,
        reset_settings: bool = True,
    ) -> World:
        """Loads a world built from an OpenDRIVE (.xodr) document."""
        p = (COpendriveParameters * (1))()
        p[0] = (parameters if parameters is not None else OpendriveGenerationParameters())._to_c()
        out = (c_void_p * (1))()
        rc = tsc_client_generate_opendrive_world(
            self._h.ptr, *_cstr(opendrive), p, int(int(reset_settings)), out
        )
        _check(rc)
        return World(Handle(out[0]))

    # --- Recorder (files are written on the server) -----------------------------

    def start_recorder(self, name: str, additional_data: bool = False, stop_replayer: bool = True) -> str:
        """stop_replayer=False (keep a running replay) needs LibCarla ue5-dev;
        elsewhere it raises CarlaError. The default works on every LibCarla."""
        out = (CString * (1))()
        if stop_replayer:
            _check(tsc_client_start_recorder(self._h.ptr, *_cstr(name), int(int(additional_data)), out))
        else:
            _check(
                tsc_client_start_recorder_ex(
                    self._h.ptr, *_cstr(name), int(int(additional_data)), int(0), out
                )
            )
        return take_string(out)

    def stop_recorder(self) -> None:
        _check(tsc_client_stop_recorder(self._h.ptr))

    def show_recorder_file_info(self, name: str, show_all: bool = False) -> str:
        out = (CString * (1))()
        _check(tsc_client_show_recorder_file_info(self._h.ptr, *_cstr(name), int(int(show_all)), out))
        return take_string(out)

    def show_recorder_collisions(self, name: str, type1: str, type2: str) -> str:
        out = (CString * (1))()
        _check(
            tsc_client_show_recorder_collisions(
                self._h.ptr, *_cstr(name), _category(type1), _category(type2), out
            )
        )
        return take_string(out)

    def show_recorder_actors_blocked(
        self, name: str, min_time: float = 60.0, min_distance: float = 100.0
    ) -> str:
        out = (CString * (1))()
        _check(
            tsc_client_show_recorder_actors_blocked(self._h.ptr, *_cstr(name), min_time, min_distance, out)
        )
        return take_string(out)

    def replay_file(
        self,
        name: str,
        time_start: float = 0.0,
        duration: float = 0.0,
        follow_id: int = 0,
        replay_sensors: bool = False,
        replay_weather: bool = False,
        offset: Optional[Transform] = None,
        map_override: str = "",
    ) -> str:
        """replay_weather, offset and map_override need LibCarla ue5-dev: a
        value other than the default raises CarlaError elsewhere. Any offset
        other than None or an exact Transform() takes the ue5-dev-only path."""
        if not _is_actor_id(follow_id):
            raise CarlaError(f"follow_id {follow_id} is out of range", TSC_INVALID_ARGUMENT)
        out = (CString * (1))()
        off = offset if offset is not None else Transform()
        # At the defaults, the call LibCarla 0.10.0 also has (same behaviour).
        if not replay_weather and off == Transform() and not map_override:
            rc = tsc_client_replay_file(
                self._h.ptr, *_cstr(name), time_start, duration, int(follow_id), int(int(replay_sensors)), out
            )
            _check(rc)
        else:
            t = (CTransform * (1))()
            t[0] = off._to_c()
            rc = tsc_client_replay_file_ex(
                self._h.ptr,
                *_cstr(name),
                time_start,
                duration,
                int(follow_id),
                int(int(replay_sensors)),
                int(int(replay_weather)),
                t,
                *_cstr(map_override),
                out,
            )
            _check(rc)
        return take_string(out)

    def stop_replayer(self, keep_actors: bool = False) -> None:
        _check(tsc_client_stop_replayer(self._h.ptr, int(int(keep_actors))))

    def set_replayer_time_factor(self, time_factor: float = 1.0) -> None:
        _check(tsc_client_set_replayer_time_factor(self._h.ptr, time_factor))

    def set_replayer_ignore_hero(self, ignore_hero: bool) -> None:
        _check(tsc_client_set_replayer_ignore_hero(self._h.ptr, int(int(ignore_hero))))

    def set_replayer_ignore_spectator(self, ignore_spectator: bool) -> None:
        _check(tsc_client_set_replayer_ignore_spectator(self._h.ptr, int(int(ignore_spectator))))

    def get_trafficmanager(self, port: int = TM_DEFAULT_PORT) -> TrafficManager:
        from .traffic_manager import _Client__get_trafficmanager

        return _Client__get_trafficmanager(self, port)
