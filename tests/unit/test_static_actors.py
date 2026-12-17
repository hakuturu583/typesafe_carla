# World.get_static_actors on the mock backend: the actors CARLA ue58-dev stops
# sending with every tick (upstream #10381, #10385) and serves with their own
# call instead. They stay part of get_actors().
from _support import unwrap
import typesafe_carla.carla as carla

client = carla.Client("localhost", 2000)
world = client.reload_world()
lib = world.get_blueprint_library()

def static_type_ids() -> list[str]:
    ids = [a.type_id for a in world.get_static_actors()]
    ids.sort()
    return ids

# The mock's episode starts with a traffic light and a stop sign, which cannot
# move; its vehicle and its spectator can.
assert static_type_ids() == ["traffic.stop", "traffic.traffic_light"], static_type_ids()

# A static prop joins them, a vehicle does not.
cone = world.spawn_actor(lib.find("static.prop.trafficcone01"),
                         carla.Transform(carla.Location(5.0, 0.0, 0.0), carla.Rotation()))
car = world.spawn_actor(lib.find("vehicle.lincoln.mkz_2020"),
                        carla.Transform(carla.Location(10.0, 0.0, 0.5), carla.Rotation()))
assert static_type_ids() == ["static.prop.trafficcone01", "traffic.stop",
                             "traffic.traffic_light"], static_type_ids()

# An AI walker controller is where its walker is, so the server sends it with
# the static actors rather than with every tick.
nav = world.get_random_location_from_navigation()
assert nav is not None
walker = world.spawn_actor(lib.find("walker.pedestrian.0001"), carla.Transform(unwrap(nav)))
ai = world.spawn_actor(lib.find("controller.ai.walker"), carla.Transform(), attach_to=walker)
assert "controller.ai.walker" in static_type_ids()

# Every static actor is in get_actors() too, and keeps its transform there.
every = [a.id for a in world.get_actors()]
for a in world.get_static_actors():
    assert a.id in every
    assert a.is_alive
assert world.get_actor(cone.id) is not None

ai.destroy()
walker.destroy()
cone.destroy()
car.destroy()
assert static_type_ids() == ["traffic.stop", "traffic.traffic_light"], static_type_ids()
print("OK")
