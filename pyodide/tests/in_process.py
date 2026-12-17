"""The in-process simulator seam, in Pyodide: found through its entry point,
as autoware_carla_scenario finds it, then driven only through the protocol
(serve_map, close) and a plain carla.Client.

    node pyodide/tests/smoke.mjs <wheel> --with <typing_extensions wheel> pyodide/tests/in_process.py

Prints one JSON line; raises (non-zero exit) on the first failed check.
"""

import json
import os
import tempfile
from importlib.metadata import entry_points

import typesafe_carla.carla as carla

GROUP = "autoware_carla_scenario.in_process_simulator"

found = [ep for ep in entry_points(group=GROUP)]
assert [ep.name for ep in found] == ["mini_carla"], found
factory = found[0].load()
sim = factory()

# An OpenDRIVE file to serve: the default world's map, written to the
# (virtual) file system.
xodr = carla.Client("localhost", 2000).get_world().get_map().to_opendrive()
work = tempfile.mkdtemp()
alpha = os.path.join(work, "alpha.xodr")
with open(alpha, "w") as f:
    f.write(xodr)

out = {}
sim.serve_map("Carla/Maps/Alpha", alpha)
client = carla.Client("localhost", 2000)
client.set_timeout(10.0)
world = client.get_world()
out["served"] = world.get_map().name
out["listed"] = "Carla/Maps/Alpha" in client.get_available_maps()
out["sync"] = world.get_settings().synchronous_mode
out["tick"] = world.tick() > 0
# Another port reaches the same server.
out["other_port"] = carla.Client("127.0.0.1", 3000).get_world().get_map().name
out["load_world"] = client.load_world("Alpha").get_map().name

# Serving again replaces the map.
beta = os.path.join(work, "beta.xodr")
with open(beta, "w") as f:
    f.write(xodr)
sim.serve_map("Beta", beta)
out["replaced"] = carla.Client("localhost", 2000).get_world().get_map().name

try:
    sim.serve_map("Gamma", os.path.join(work, "missing.xodr"))
    out["missing"] = "no error"
except FileNotFoundError:
    out["missing"] = "FileNotFoundError"
try:
    bad = os.path.join(work, "bad.xodr")
    with open(bad, "w") as f:
        f.write("not OpenDRIVE")
    sim.serve_map("Bad", bad)
    out["bad"] = "no error"
except carla.CarlaError:
    out["bad"] = "CarlaError"

# close() is idempotent; afterwards a new client gets a fresh default world.
sim.close()
sim.close()
out["after_close"] = carla.Client("localhost", 2000).get_world().get_map().name

expected = {
    "served": "Carla/Maps/Alpha",
    "listed": True,
    "sync": True,
    "tick": True,
    "other_port": "Carla/Maps/Alpha",
    "load_world": "Carla/Maps/Alpha",
    "replaced": "Carla/Maps/Beta",
    "missing": "FileNotFoundError",
    "bad": "CarlaError",
    "after_close": "Carla/Maps/GridTown",
}
print(json.dumps(out, sort_keys=True))
assert out == expected, {k: (out.get(k), v) for k, v in expected.items() if out.get(k) != v}
