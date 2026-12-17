"""A wide trace of typesafe_carla.carla against a mini-carla server.

Run unchanged by every client this repository builds: natively over TCP (any
build of the package) and in Pyodide (in-process). Prints one JSON document;
`tests/parity/compare.py` checks it against `fixtures/trace_<ref>.json`,
recorded from the last Codon-built package (0.15.2) before Codon was removed,
and against the Pyodide build.

Every section records what it reads; a section that raises records the
exception's type and message instead, so failures are compared too. Floats are
written with repr, so the comparison is bit for bit.

TSC_TRACE_HOST / TSC_TRACE_PORT name the server (a fresh one, started with
`--sync --fixed-delta 0.05`).
"""

from __future__ import annotations

import json
import os
import sys
import time
import traceback
from collections.abc import Callable
from typing import Any

import typesafe_carla.carla as carla

OUT: dict[str, Any] = {}


def plain(v: Any, depth: int = 0) -> Any:
    """A JSON-able image of a value: floats by repr, CARLA values by their fields."""
    if depth > 6:
        return "<deep>"
    if isinstance(v, bool) or v is None or isinstance(v, str):
        return v
    if isinstance(v, int):
        return int(v)
    if isinstance(v, float):
        return repr(v)
    if isinstance(v, (list, tuple)):
        return [plain(x, depth + 1) for x in v]
    if isinstance(v, dict):
        return {str(k): plain(x, depth + 1) for k, x in sorted(v.items(), key=lambda kv: str(kv[0]))}
    name = type(v).__name__
    if name in ("Location", "Vector3D", "Velocity", "AngularVelocity", "Acceleration"):
        return [name, repr(v.x), repr(v.y), repr(v.z)]
    if name == "Vector2D":
        return [name, repr(v.x), repr(v.y)]
    if name == "Rotation":
        return [name, repr(v.pitch), repr(v.yaw), repr(v.roll)]
    if name == "Transform":
        return [name, plain(v.location, depth + 1), plain(v.rotation, depth + 1)]
    if name == "BoundingBox":
        return [name, plain(v.location, depth + 1), plain(v.extent, depth + 1), plain(v.rotation, depth + 1)]
    if name == "Waypoint":
        return [name, v.road_id, v.section_id, v.lane_id, repr(v.s), plain(v.transform, depth + 1)]
    return [name, repr(v)]


def kind(e: BaseException) -> str:
    """The exception's first builtin class: the old package raised builtins only
    (RuntimeError for CarlaError), the typed package raises subclasses of them."""
    for cls in type(e).__mro__:
        if cls.__module__ == "builtins":
            return cls.__name__
    return type(e).__name__


def section(name: str) -> Callable[[Callable[[], Any]], None]:
    def run(fn: Callable[[], Any]) -> None:
        try:
            OUT[name] = plain(fn())
        except Exception as e:  # noqa: BLE001 - recorded, compared
            OUT[name] = {"raised": kind(e), "message": str(e).split(" [carla.")[0]}
            if os.environ.get("TSC_TRACE_VERBOSE"):
                traceback.print_exc()

    return run


def raises(fn: Callable[[], Any]) -> Any:
    try:
        return ["ok", plain(fn())]
    except Exception as e:  # noqa: BLE001 - recorded, compared
        return ["raised", kind(e), str(e).split(" [carla.")[0]]


client = carla.Client(os.environ.get("TSC_TRACE_HOST", "localhost"), int(os.environ.get("TSC_TRACE_PORT", "2000")))
client.set_timeout(10.0)
world = client.get_world()
world.apply_settings(carla.WorldSettings(synchronous_mode=True, fixed_delta_seconds=0.05))
world.tick()
carla_map = world.get_map()
library = world.get_blueprint_library()


@section("geometry")
def _geometry() -> Any:
    a = carla.Location(0.1, 0.2, 0.3)
    b = carla.Location(x=1.5, y=-2.25, z=1e-9)
    v = carla.Vector3D(3, 4, 0)
    r = carla.Rotation(pitch=10.1, yaw=-200.3, roll=33.3)
    t = carla.Transform(a, r)
    v2 = carla.Vector2D(1.25, -0.1)
    out: dict[str, Any] = {
        "a": raises(lambda: a),
        "b": raises(lambda: b),
        "sum": raises(lambda: a + b),
        "diff": raises(lambda: a - b),
        "scaled": raises(lambda: a * 3.3),
        "rscaled": raises(lambda: 0.7 * a),
        "div": raises(lambda: a / 3.0),
        "abs": raises(lambda: abs(carla.Vector3D(-1.1, 2.2, -3.3))),
        "dist": raises(lambda: a.distance(b)),
        "dist2d": raises(lambda: a.distance_2d(b)),
        "dist_sq": raises(lambda: a.distance_squared(b)),
        "dist_sq2d": raises(lambda: a.distance_squared_2d(b)),
        "dot": raises(lambda: v.dot(a)),
        "dot2d": raises(lambda: v.dot_2d(a)),
        "cross": raises(lambda: v.cross(a)),
        "length": raises(lambda: v.length()),
        "sq_length": raises(lambda: v.squared_length()),
        "unit": raises(lambda: v.make_unit_vector()),
        "angle": raises(lambda: v.get_vector_angle(carla.Vector3D(1, 1, 0))),
        "eq": raises(lambda: [a == carla.Location(0.1, 0.2, 0.3), a != b]),
        "repr": raises(lambda: [repr(a), repr(v), repr(r), repr(t), str(a), str(t)]),
        "rot_vectors": raises(lambda: [r.get_forward_vector(), r.get_right_vector(), r.get_up_vector()]),
        "t_vectors": raises(lambda: [t.get_forward_vector(), t.get_right_vector(), t.get_up_vector()]),
        "t_point": raises(lambda: t.transform(carla.Location(1, 2, 3))),
        "t_inverse_point": raises(lambda: t.inverse_transform(carla.Location(1, 2, 3))),
        "t_vector": raises(lambda: t.transform_vector(carla.Vector3D(1, 2, 3))),
        "matrix": raises(lambda: t.get_matrix()),
        "inverse_matrix": raises(lambda: t.get_inverse_matrix()),
        "v2": raises(lambda: [v2, v2.length(), v2.squared_length(), v2.make_unit_vector(), v2 + v2, v2 * 2.5, repr(v2)]),
        "bbox": raises(lambda: carla.BoundingBox(a, carla.Vector3D(1, 2, 3))),
        "bbox_vertices": raises(lambda: carla.BoundingBox(a, carla.Vector3D(1, 2, 3)).get_world_vertices(t)),
        "bbox_contains": raises(lambda: carla.BoundingBox(a, carla.Vector3D(1, 2, 3)).contains(b, t)),
        "f32": raises(lambda: [carla.Location(0.1).x, carla.Rotation(0.1).pitch, carla.Vector3D(1e40).x]),
    }
    c = carla.Location(1, 1, 1)
    c += carla.Location(0.1, 0.1, 0.1)
    c *= 1.1
    c -= carla.Location(0.3, 0.3, 0.3)
    out["inplace"] = [c, type(c).__name__]
    out["ctors"] = [carla.Vector3D(carla.Location(1, 2, 3)), carla.Location(carla.Vector3D(4, 5, 6))]
    out["errors"] = [raises(lambda: a.distance()), raises(lambda: carla.Location("x"))]  # type: ignore[call-arg, arg-type]
    return out


@section("values")
def _values() -> Any:
    c = carla.VehicleControl(throttle=0.33, steer=-0.1, brake=0.0, hand_brake=True, gear=2)
    w = carla.WeatherParameters(cloudiness=12.5, precipitation=3.3, sun_altitude_angle=45.1)
    s = carla.WorldSettings(synchronous_mode=True, fixed_delta_seconds=0.033)
    wc = carla.WalkerControl(carla.Vector3D(1, 0, 0), 1.4, True)
    col = carla.Color(10, 20, 30)
    return {
        "control": raises(lambda: [c.throttle, c.steer, c.brake, c.hand_brake, c.reverse, c.gear, repr(c), c == carla.VehicleControl(throttle=0.33, steer=-0.1, hand_brake=True, gear=2)]),
        "weather": raises(lambda: [w.cloudiness, w.precipitation, w.sun_altitude_angle, w.fog_density, repr(w)]),
        "presets": raises(lambda: [carla.WeatherParameters.ClearNoon.sun_altitude_angle, carla.WeatherParameters.HardRainSunset.precipitation]),
        "settings": raises(lambda: [s.synchronous_mode, s.fixed_delta_seconds, s.no_rendering_mode, repr(s)]),
        "walker_control": raises(lambda: [wc.direction, wc.speed, wc.jump, repr(wc)]),
        "color": raises(lambda: [col.r, col.g, col.b, col.a, repr(col)]),
        "enums": raises(lambda: [int(carla.TrafficLightState.Green), int(carla.LaneType.Driving), int(carla.VehicleLightState.HighBeam), int(carla.AttachmentType.SpringArm), str(carla.TrafficLightState.Red), int(carla.LaneChange.Both), int(carla.LaneMarkingType.Solid), int(carla.CityObjectLabel.Vehicles)]),
        "ackermann": raises(lambda: repr(carla.VehicleAckermannControl(steer=0.1, speed=3.0))),
    }


@section("client")
def _client() -> Any:
    return {
        "server_version": raises(lambda: client.get_server_version()),
        "maps": raises(lambda: sorted(client.get_available_maps())),
        "timeout": raises(lambda: client.get_timeout()),
    }


@section("world")
def _world() -> Any:
    s = world.get_settings()
    snap = world.get_snapshot()
    return {
        "settings": raises(lambda: [s.synchronous_mode, s.fixed_delta_seconds, s.no_rendering_mode, s.substepping]),
        "weather": raises(lambda: repr(world.get_weather())),
        "snapshot": raises(lambda: [snap.timestamp.frame, snap.timestamp.elapsed_seconds, snap.timestamp.delta_seconds, len(snap)]),
        "spectator": raises(lambda: [world.get_spectator().type_id, world.get_spectator().get_transform()]),
        "actor_types": raises(lambda: sorted(a.type_id for a in world.get_actors())),
        "missing_actor": raises(lambda: world.get_actor(99999) is None),
        "bad_bp": raises(lambda: library.find("vehicle.does.not.exist")),
    }


@section("blueprints")
def _blueprints() -> Any:
    out = []
    for bp in sorted(library, key=lambda b: b.id):
        out.append([bp.id, sorted(bp.tags), sorted((a.id, a.type.name if hasattr(a.type, "name") else int(a.type),
                                                     str(a), a.is_modifiable, list(a.recommended_values)) for a in bp)])
    filt = sorted(b.id for b in library.filter("vehicle.*"))
    return {"all": out, "vehicles": filt, "len": len(library)}


@section("map")
def _map() -> Any:
    sp = carla_map.get_spawn_points()
    topo = carla_map.get_topology()
    wps = carla_map.generate_waypoints(10.0)
    wp = carla_map.get_waypoint(sp[0].location)
    assert wp is not None
    nxt = wp.next(7.5)
    prv = wp.previous(3.0)
    geo = carla_map.transform_to_geolocation(carla.Location(10, 20, 1))
    return {
        "name": raises(lambda: carla_map.name),
        "spawn_points": raises(lambda: sp),
        "topology": raises(lambda: [[a, b] for a, b in topo]),
        "generate_waypoints": raises(lambda: wps),
        "waypoint": raises(lambda: [wp, wp.lane_width, int(wp.lane_type), int(wp.lane_change), wp.is_junction, wp.junction_id, wp.id, str(wp.left_lane_marking.type), str(wp.right_lane_marking.color)]),
        "next": raises(lambda: nxt),
        "previous": raises(lambda: prv),
        "left": raises(lambda: wp.get_left_lane()),
        "right": raises(lambda: wp.get_right_lane()),
        "until_end": raises(lambda: wp.next_until_lane_end(5.0)),
        "not_projected": raises(lambda: carla_map.get_waypoint(carla.Location(9999, 9999, 0), project_to_road=False)),
        "xodr": raises(lambda: carla_map.get_waypoint_xodr(wp.road_id, wp.lane_id, wp.s)),
        "geo": raises(lambda: [geo.latitude, geo.longitude, geo.altitude]),
        "crosswalks": raises(lambda: carla_map.get_crosswalks()),
        "landmarks": raises(lambda: [[l.id, l.name, l.type, repr(l.s)] for l in carla_map.get_all_landmarks()]),
        "junctions": raises(lambda: [[j.id, j.bounding_box] for j in (w.get_junction() for w in wps if w.is_junction) if j is not None][:10]),
        "opendrive_len": raises(lambda: len(carla_map.to_opendrive())),
    }


@section("traffic_lights")
def _traffic_lights() -> Any:
    lights = sorted(world.get_actors().filter("traffic.traffic_light*"), key=lambda a: a.id)
    out = []
    for a in lights[:6]:
        tl = a.as_traffic_light() if hasattr(a, "as_traffic_light") else a
        out.append([tl.id, str(tl.get_state()), tl.get_green_time(), tl.get_yellow_time(), tl.get_red_time(),
                    tl.get_pole_index(), sorted(g.id for g in tl.get_group_traffic_lights()), tl.is_frozen(),
                    tl.trigger_volume, tl.get_opendrive_id(), tl.get_affected_lane_waypoints(), tl.get_stop_waypoints()])
    if lights:
        tl = lights[0].as_traffic_light() if hasattr(lights[0], "as_traffic_light") else lights[0]
        tl.set_state(carla.TrafficLightState.Green)
        tl.set_green_time(4.5)
        world.tick()
        out.append([str(tl.get_state()), tl.get_green_time(), tl.state == carla.TrafficLightState.Green])
        tl.freeze(True)
        world.tick()
        out.append([tl.is_frozen(), tl.get_elapsed_time()])
        world.freeze_all_traffic_lights(False)
    return out


ego_holder: list[Any] = []


@section("spawn_drive")
def _spawn_drive() -> Any:
    sp = carla_map.get_spawn_points()
    bp = library.find("vehicle.mini.cooper")
    bp.set_attribute("role_name", "hero")
    ego = world.spawn_actor(bp, sp[0])
    ego_holder.append(ego)
    world.tick()
    trace = []
    ego.apply_control(carla.VehicleControl(throttle=0.6, steer=0.05))
    for _ in range(30):
        world.tick()
        trace.append([ego.get_transform(), ego.get_velocity(), ego.get_angular_velocity(), ego.get_acceleration()])
    got = world.get_actor(ego.id)
    assert got is not None
    return {
        "id": raises(lambda: ego.id),
        "type_id": raises(lambda: ego.type_id),
        "type": raises(lambda: type(ego).__name__),
        "got_type": raises(lambda: type(got).__name__),
        "attributes": raises(lambda: sorted(ego.attributes.items())),
        "bbox": raises(lambda: ego.bounding_box),
        "control": raises(lambda: repr(ego.get_control())),
        "trace": raises(lambda: trace),
        "speed_limit": raises(lambda: ego.get_speed_limit()),
        "light_state": raises(lambda: int(ego.get_light_state())),
        "physics": raises(lambda: repr(ego.get_physics_control().mass)),
        "is_alive": raises(lambda: ego.is_alive),
        "at_tl": raises(lambda: ego.is_at_traffic_light()),
        "tl_state": raises(lambda: str(ego.get_traffic_light_state())),
        "bad_spawn": raises(lambda: world.spawn_actor(bp, sp[0])),
        "try_spawn": raises(lambda: world.try_spawn_actor(bp, sp[0]) is None),
        "teleport": raises(lambda: [ego.set_transform(sp[1]), world.tick(), ego.get_location()][2]),
    }


@section("walker")
def _walker() -> Any:
    bp = sorted(library.filter("walker.pedestrian.*"), key=lambda b: b.id)[0]
    loc = carla_map.get_spawn_points()[3]
    loc.location.z += 1.0
    w = world.spawn_actor(bp, loc)
    world.tick()
    w.apply_control(carla.WalkerControl(carla.Vector3D(1, 0, 0), 1.2))
    trace = []
    for _ in range(10):
        world.tick()
        trace.append(w.get_transform())
    out = {"type": type(w).__name__, "trace": trace, "control": repr(w.get_control())}
    w.destroy()
    return out


def describe(data: Any) -> Any:
    name = type(data).__name__
    head = [name, data.frame, repr(data.timestamp), data.transform]
    if name == "GnssMeasurement":
        return head + [data.latitude, data.longitude, data.altitude]
    if name == "IMUMeasurement":
        return head + [data.accelerometer, data.gyroscope, data.compass]
    if name == "LidarMeasurement":
        pts = [[d.point, d.intensity] for d in data][:5]
        return head + [data.channels, len(data), data.horizontal_angle, pts, len(bytes(data.raw_data))]
    if name == "RadarMeasurement":
        return head + [len(data), [[d.altitude, d.azimuth, d.depth, d.velocity] for d in data][:5]]
    if name == "Image":
        raw = bytes(data.raw_data)
        return head + [data.width, data.height, data.fov, len(raw), sum(raw) % 65521, raw[:16].hex()]
    if name == "CollisionEvent":
        return head + [data.other_actor.type_id if data.other_actor else None, data.normal_impulse]
    if name == "LaneInvasionEvent":
        return head + [[str(m.type) for m in data.crossed_lane_markings]]
    if name == "ObstacleDetectionEvent":
        return head + [data.other_actor.type_id if data.other_actor else None, data.distance]
    return head


@section("sensors")
def _sensors() -> Any:
    ego = ego_holder[0]
    got: dict[str, list[Any]] = {}
    sensors = []
    for type_id, attrs in [
        ("sensor.other.collision", {}),
        ("sensor.other.gnss", {}),
        ("sensor.other.imu", {}),
        ("sensor.other.lane_invasion", {}),
        ("sensor.other.obstacle", {}),
    ]:
        bp = library.find(type_id)
        for k, v in attrs.items():
            bp.set_attribute(k, v)
        s = world.spawn_actor(bp, carla.Transform(carla.Location(0.5, 0, 1.8)), attach_to=ego)
        got[type_id] = []
        s.listen(lambda data, key=type_id: got[key].append(describe(data)))
        sensors.append(s)
    # Natively each stream connects over its own TCP connection, in the
    # background: give them time to, or a sensor may miss all 8 frames (no
    # effect on the simulation; in-process the streams are connected at once).
    time.sleep(0.5)
    ego.apply_control(carla.VehicleControl(throttle=1.0))
    for _ in range(8):
        world.tick()
    for s in sensors:
        s.stop()
    world.tick()
    # Every message: natively a stream is connected asynchronously, so which
    # frame reaches a listener first varies from run to run (compare.py
    # compares the frames both runs received).
    out: dict[str, Any] = dict(got)
    out["parents"] = [s.parent.id if s.parent is not None else None for s in sensors]
    out["listening"] = [s.is_listening for s in sensors]
    for s in sensors:
        s.destroy()
    return out


@section("batch")
def _batch() -> Any:
    sp = carla_map.get_spawn_points()
    bp = library.find("vehicle.tesla.model3")
    SpawnActor = carla.command.SpawnActor
    responses = client.apply_batch_sync([SpawnActor(bp, sp[i]) for i in (5, 6, 7)] + [SpawnActor(bp, sp[5])], True)
    ids = [r.actor_id for r in responses if not r.has_error()]
    errs = [r.error for r in responses if r.has_error()]
    cmds = [carla.command.ApplyVehicleControl(i, carla.VehicleControl(throttle=0.5)) for i in ids]
    cmds.append(carla.command.ApplyTransform(ids[0], sp[8]))
    cmds.append(carla.command.SetAutopilot(ids[1], False))
    r2 = client.apply_batch_sync(cmds, True)
    trace = [[world.get_actor(i).get_transform() for i in ids] for _ in range(3) if world.tick() is not None]  # type: ignore[union-attr]
    r3 = client.apply_batch_sync([carla.command.DestroyActor(i) for i in ids] + [carla.command.DestroyActor(424242)], True)
    world.tick()
    return {
        "n": raises(lambda: len(ids)),
        "errors": raises(lambda: errs),
        "applied": raises(lambda: [r.has_error() for r in r2]),
        "trace": raises(lambda: trace),
        "destroyed": raises(lambda: [[r.has_error(), r.error] for r in r3]),
        "alive": raises(lambda: [world.get_actor(i) is None for i in ids]),
    }


@section("debug_and_misc")
def _misc() -> Any:
    d = world.debug
    d.draw_point(carla.Location(0, 0, 1), 0.1, carla.Color(255, 0, 0), 1.0)
    d.draw_line(carla.Location(0, 0, 1), carla.Location(1, 1, 1))
    d.draw_string(carla.Location(0, 0, 2), "hello")
    world.set_weather(carla.WeatherParameters(cloudiness=40.0, wetness=10.0))
    world.tick()
    snap = world.get_snapshot()
    ego = ego_holder[0]
    a = snap.find(ego.id)
    return {
        "weather": raises(lambda: repr(world.get_weather())),
        "snapshot_find": raises(lambda: [a.id, a.get_transform(), a.get_velocity()] if a is not None else None),
        "has_actor": raises(lambda: snap.has_actor(ego.id)),
        "light_manager": raises(lambda: type(world.get_lightmanager()).__name__),
        "level_bbs": raises(lambda: len(world.get_level_bbs(carla.CityObjectLabel.Any))),
        "env_objects": raises(lambda: len(world.get_environment_objects())),
        "ground": raises(lambda: world.ground_projection(carla.Location(10, 10, 20), 100.0)),
        "cast_ray": raises(lambda: world.cast_ray(carla.Location(10, 10, 20), carla.Location(10, 10, -5))),
        "random_nav": raises(lambda: world.get_random_location_from_navigation() is None),
        "frame_order": raises(lambda: [world.tick() < world.tick()]),
    }


@section("teardown")
def _teardown() -> Any:
    ego = ego_holder[0]
    ok = ego.destroy()
    world.tick()
    return [ok, ego.is_alive, raises(lambda: ego.get_transform())]


print(json.dumps(OUT, sort_keys=True))
sys.stdout.flush()
