# The CARLA ue58-dev world-snapshot change (upstream #10381, #10385, #10403)
# against a real server: the actors that cannot move left the per-tick
# snapshot, and World.get_static_actors() serves them instead. A LibCarla
# without that call raises CarlaError -- the suite runs with
# TYPESAFE_CARLA_CHECK_REF=none, so nothing is checked at compile time.
from _support import unwrap
import os
import typesafe_carla.carla as carla

host = os.getenv("TSC_CARLA_HOST", "localhost")
port = int(os.getenv("TSC_CARLA_PORT", "2000"))

assert carla.backend() == "libcarla"
client = carla.Client(host, port)
client.set_timeout(60.0)
world = client.get_world()

static_ids: list[int] = []
omits_static = True
try:
    for a in world.get_static_actors():
        static_ids.append(a.id)
except carla.CarlaError as e:
    # LibCarla 0.10.0, ue5-dev and 1.0 have no World::GetStaticActors.
    print("get_static_actors:", e)
    omits_static = False

if omits_static:
    print("static actors:", len(static_ids))
    assert len(static_ids) > 0, "a CARLA town has traffic signs and lights"

    # They are still part of get_actors() ...
    every = [a.id for a in world.get_actors()]
    for i in static_ids:
        assert i in every, "a static actor left get_actors()"

    # ... and no longer part of the state sent on every tick.
    snapshot = world.get_snapshot()
    still_sent = [i for i in static_ids if snapshot.has_actor(i)]
    print("static actors in the snapshot:", len(still_sent))
    assert len(still_sent) == 0, "the server still sends the static actors every tick"
    print("snapshot:", len(snapshot), "of", len(every), "actors")
    assert len(snapshot) < len(every)

    # A static actor keeps its transform: it comes with get_static_actors.
    first = world.get_actor(static_ids[0])
    assert first is not None
    at = unwrap(first).get_location()
    print("a static actor is at", str(at.x), str(at.y), str(at.z))
    assert unwrap(first).is_alive

    # A traffic light still reports its state and phase, which now travel as a
    # 10-byte record in front of the actor records (or as one bit of a bitmap).
    lights = world.get_actors().filter("traffic.traffic_light")
    print("traffic lights:", len(lights))
    if len(lights) > 0:
        light = lights[0].as_traffic_light()
        before = light.get_elapsed_time()
        state = light.get_state()
        for _ in range(5):
            world.wait_for_tick()
        print("light state:", str(state), "elapsed", str(before), "->",
              str(light.get_elapsed_time()))
        assert light.get_elapsed_time() >= 0.0

# The same change dropped the failure state from the actor records, and
# Vehicle::GetFailureState with it: the two go together.
points = world.get_map().get_spawn_points()
bp = world.get_blueprint_library().filter("vehicle.*")[0]
spawned = world.try_spawn_actor(bp, points[0])
if spawned is not None:
    vehicle = unwrap(spawned).as_vehicle()
    world.wait_for_tick()
    try:
        state = vehicle.get_failure_state()
        print("failure state:", str(state.value))
        assert not omits_static, "a LibCarla with get_static_actors has no GetFailureState"
    except carla.CarlaError as e:
        print("get_failure_state:", e)
        assert omits_static, e
    unwrap(spawned).destroy()

print("OK")
