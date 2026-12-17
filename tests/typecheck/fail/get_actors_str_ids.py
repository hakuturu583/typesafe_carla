# World.get_actors takes actor ids as ints, not strings.
import typesafe_carla.carla as carla

def fetch(world: carla.World) -> carla.ActorList:
    return world.get_actors(["1", "2"])  # E: invalid-argument-type

print(fetch(carla.Client("localhost", 2000).get_world()))
