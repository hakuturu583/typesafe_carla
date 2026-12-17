"""The end-to-end slice, run unchanged by the native client (against the
mini-carla executable over TCP) and by the Pyodide build (in-process):
tests/compare_native.py prints both results; they must be equal.

Prints one JSON line. HOST / PORT come from the environment (the native run).
"""

import json
import os

import typesafe_carla.carla as carla

client = carla.Client(os.environ.get("TSC_SLICE_HOST", "localhost"), int(os.environ.get("TSC_SLICE_PORT", "2000")))
world = client.get_world()
version = client.get_server_version()
world.apply_settings(carla.WorldSettings(synchronous_mode=True, fixed_delta_seconds=0.05))
carla_map = world.get_map()
spawn = carla_map.get_spawn_points()[0]
bp = world.get_blueprint_library().find("vehicle.mini.cooper")
ego = world.spawn_actor(bp, spawn)
world.tick()
before = ego.get_transform()
ego.apply_control(carla.VehicleControl(throttle=0.6))
frames = [world.tick() for _ in range(40)]
after = ego.get_transform()
wp = carla_map.get_waypoint(after.location)
print(
    json.dumps(
        {
            "server_version": version,
            "map": carla_map.name,
            "spawn_points": len(carla_map.get_spawn_points()),
            "ego_id": ego.id,
            "ticks": frames[-1] - frames[0],
            "before": [before.location.x, before.location.y, before.location.z, before.rotation.yaw],
            "after": [after.location.x, after.location.y, after.location.z, after.rotation.yaw],
            "waypoint": {
                "road_id": wp.road_id,
                "lane_id": wp.lane_id,
                "s": wp.s,
                "location": [wp.transform.location.x, wp.transform.location.y, wp.transform.location.z],
            },
        },
        sort_keys=True,
    )
)
