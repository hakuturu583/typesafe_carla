"""Checks that mini-carla and typesafe_carla of one release talk to each other.

    python tools/check_mini_carla_pair.py [--carla-ref REF] [--timeout SECONDS]
    python tools/check_mini_carla_pair.py --for-wheel [--timeout SECONDS]

Run with both packages installed (the release's wheels, or the ones an index
serves). mini-carla is started with its own defaults: no ``--carla-ref`` and
no ``TYPESAFE_CARLA_CARLA_REF`` in its environment, so it follows its default
ref (ue58-dev). The client then selects the library of ``--carla-ref``
(default ue58-dev, the ref mini-carla follows by default) and, in a process of
its own under a timeout (a client of another ref waits for a world it cannot
read), goes through what a run does: the versions, the world and its
settings, the map and its waypoints, the blueprints, spawning a vehicle and
driving it, the world snapshot (actors, traffic lights), a sensor's stream,
a prop (a static actor on ue58-dev: listed by ``get_actors``, though the
snapshot leaves it out) and destroying what it spawned.

``--for-wheel`` picks the ref from the installed typesafe-carla: ue58-dev,
mini-carla's default, when the wheel carries it; else the wheel's default
ref, which mini-carla is then told with ``--carla-ref`` (a release of other
refs only, e.g. a single-ref tag). A ref mini-carla does not know is reported
and skipped.

Exits non-zero, saying what failed. Used by the release workflow before the
packages are published and again once they are on the index.
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys

DEFAULT_REF = "ue58-dev"
REF_ENV = "TYPESAFE_CARLA_CARLA_REF"
#: The refs mini-carla's --carla-ref accepts (simulator/src/odr.rs).
KNOWN_REFS = ("ue58-dev", "1.0", "ue5-dev", "0.10.0")


def client(host: str, port: int) -> dict[str, object]:
    """The client side, run in a process whose ``REF_ENV`` is set."""
    import typesafe_carla
    import typesafe_carla.carla as carla
    from typesafe_carla.carla._carla_ref import CARLA_REF

    c = carla.Client(host, port)
    c.set_timeout(20.0)
    world = c.get_world()
    world.apply_settings(carla.WorldSettings(synchronous_mode=True, fixed_delta_seconds=0.05))
    world.tick()

    carla_map = world.get_map()
    spawn_points = carla_map.get_spawn_points()
    assert spawn_points, "the map has no spawn points"
    library = world.get_blueprint_library()
    vehicles = library.filter("vehicle.*")
    assert len(vehicles) > 0, "no vehicle blueprints"

    ego = world.spawn_actor(library.find("vehicle.mini.cooper"), spawn_points[0])
    vehicle = ego.as_vehicle()
    assert vehicle is not None, f"{ego.type_id} is not a vehicle"
    hits: list[int] = []
    gnss = world.spawn_actor(
        library.find("sensor.other.gnss"), carla.Transform(carla.Location(z=2.0)), attach_to=ego
    ).as_sensor()
    assert gnss is not None
    gnss.listen(lambda data: hits.append(data.frame))
    world.tick()
    before = vehicle.get_transform().location
    vehicle.apply_control(carla.VehicleControl(throttle=0.6))
    for _ in range(40):
        world.tick()
    after = vehicle.get_transform().location
    moved = before.distance(after)
    assert moved > 1.0, f"the vehicle moved {moved:.3f} m in 2 s at throttle 0.6"
    speed = vehicle.get_velocity().length()

    snapshot = world.get_snapshot()
    assert snapshot.find(ego.id) is not None, "the vehicle is not in the world snapshot"
    actors = world.get_actors()
    assert ego.id in [a.id for a in actors], "the vehicle is not among the world's actors"
    lights = actors.filter("traffic.traffic_light*")

    # A prop, which ue58-dev serves as a static actor.
    props = library.filter("static.prop.*")
    assert len(props) > 0, "no prop blueprints"
    cone = world.spawn_actor(library.find("static.prop.constructioncone"), spawn_points[-1])
    world.tick()
    assert cone.id in [a.id for a in world.get_actors()], "the prop is not among the world's actors"
    assert cone.bounding_box.extent.z > 0.0, "the prop has no box"

    waypoint = carla_map.get_waypoint(after)
    assert waypoint is not None, "no waypoint at the vehicle"
    geo = carla_map.transform_to_geolocation(after)

    gnss.stop()
    assert hits, "the GNSS sensor sent nothing in 40 ticks"
    for actor in (gnss, cone, ego):
        assert actor.destroy(), f"could not destroy {actor.type_id}"
    world.tick()
    assert ego.id not in [a.id for a in world.get_actors()], "the vehicle is still there after destroy"
    world.apply_settings(carla.WorldSettings(synchronous_mode=False))

    return {
        "client_version": typesafe_carla.__version__,
        "client_ref": CARLA_REF,
        "server_version": c.get_server_version(),
        "map": carla_map.name,
        "spawn_points": len(spawn_points),
        "vehicle_blueprints": len(vehicles),
        "prop_blueprints": len(props),
        "traffic_lights": len(lights),
        "moved_m": round(moved, 3),
        "speed_mps": round(speed, 3),
        "gnss_frames": len(hits),
        "waypoint": [waypoint.road_id, waypoint.lane_id],
        "geolocation": [round(geo.latitude, 7), round(geo.longitude, 7)],
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument(
        "--carla-ref", default=DEFAULT_REF, help=f"the client's CARLA ref (default {DEFAULT_REF})"
    )
    ap.add_argument(
        "--for-wheel", action="store_true", help="pick the ref from the refs the installed wheel carries"
    )
    ap.add_argument("--timeout", type=float, default=300.0, help="seconds the client may take")
    ap.add_argument("--client", nargs=2, metavar=("HOST", "PORT"), help=argparse.SUPPRESS)
    a = ap.parse_args()

    if a.client:
        print(json.dumps(client(a.client[0], int(a.client[1])), sort_keys=True))
        return 0

    import mini_carla
    import typesafe_carla

    if mini_carla.__version__ != typesafe_carla.__version__:
        print(
            f"mini-carla {mini_carla.__version__} is not typesafe-carla {typesafe_carla.__version__}: "
            "the two are released together under one version",
            file=sys.stderr,
        )
        return 1

    client_ref = a.carla_ref
    server_args: list[str] = []
    if a.for_wheel:
        from typesafe_carla import paths

        carried = list(paths.carla_refs())
        if DEFAULT_REF not in carried:
            client_ref = carried[0]
            if client_ref not in KNOWN_REFS:
                print(f"the wheel carries {', '.join(carried)}, none of which mini-carla follows: skipped")
                return 0
            server_args = ["--carla-ref", client_ref]

    # mini-carla's own default ref: nothing in its environment picks one.
    server_env = {k: v for k, v in os.environ.items() if k != REF_ENV}
    saved = os.environ.copy()
    os.environ.clear()
    os.environ.update(server_env)
    try:
        sim = mini_carla.Simulator(
            port=0, sync=True, fixed_delta=0.05, auto_build=False, extra_args=server_args
        ).start()
    finally:
        os.environ.clear()
        os.environ.update(saved)
    try:
        env = dict(os.environ, **{REF_ENV: client_ref})
        try:
            done = subprocess.run(
                [sys.executable, os.path.abspath(__file__), "--client", "127.0.0.1", str(sim.port)],
                env=env,
                capture_output=True,
                text=True,
                timeout=a.timeout,
            )
        except subprocess.TimeoutExpired:
            print(
                f"the {client_ref} client of typesafe-carla {typesafe_carla.__version__} did not finish in "
                f"{a.timeout:.0f} s against mini-carla {mini_carla.__version__} ({' '.join(server_args) or 'default ref'})",
                file=sys.stderr,
            )
            print(sim.read_log()[-4000:], file=sys.stderr)
            return 1
    finally:
        sim.stop()
    if done.returncode:
        print(done.stdout[-4000:], done.stderr[-4000:], sep="\n", file=sys.stderr)
        print(sim.read_log()[-4000:], file=sys.stderr)
        return 1
    print(done.stdout.strip())
    print(
        f"mini-carla {mini_carla.__version__} ({' '.join(server_args) or 'default ref'}) and typesafe-carla "
        f"{typesafe_carla.__version__} ({client_ref} client): OK"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
