"""Micro-benchmarks of typesafe_carla.carla against a mini-carla server.

Prints one JSON object: microseconds per call, best of five runs. Run it
through run_trace.py's server (`run_trace.py --script bench.py`), so every
build is measured against the same server.
"""

from __future__ import annotations

import json
import os
import timeit
from collections.abc import Callable

import typesafe_carla.carla as carla

client = carla.Client(os.environ.get("TSC_TRACE_HOST", "localhost"), int(os.environ.get("TSC_TRACE_PORT", "2000")))
world = client.get_world()
world.apply_settings(carla.WorldSettings(synchronous_mode=True, fixed_delta_seconds=0.05))
carla_map = world.get_map()
sp = carla_map.get_spawn_points()
ego = world.spawn_actor(world.get_blueprint_library().find("vehicle.mini.cooper"), sp[0])
world.tick()
a = carla.Location(1.0, 2.0, 3.0)
b = carla.Location(3.0, 4.0, 5.0)
loc = sp[0].location
control = carla.VehicleControl(throttle=0.5)


def us(fn: Callable[[], object], n: int) -> float:
    return min(timeit.repeat(fn, number=n, repeat=5)) / n * 1e6


result = {
    "Location()": us(lambda: carla.Location(1.0, 2.0, 3.0), 50000),
    "(a+b).distance(b)": us(lambda: (a + b).distance(b), 50000),
    "Transform()": us(lambda: carla.Transform(a, carla.Rotation(1.0, 2.0, 3.0)), 20000),
    "get_transform": us(ego.get_transform, 20000),
    "get_location": us(ego.get_location, 20000),
    "get_velocity": us(ego.get_velocity, 20000),
    "get_actors": us(world.get_actors, 5000),
    "get_actor": us(lambda: world.get_actor(ego.id), 5000),
    "get_waypoint": us(lambda: carla_map.get_waypoint(loc), 5000),
    "waypoint.next": us(lambda: carla_map.get_waypoint(loc).next(2.0), 2000),  # type: ignore[union-attr]
    "apply_control": us(lambda: ego.apply_control(control), 5000),
    "get_snapshot": us(world.get_snapshot, 2000),
    "tick": us(world.tick, 500),
}
print(json.dumps({k: round(v, 3) for k, v in result.items()}, sort_keys=True))
