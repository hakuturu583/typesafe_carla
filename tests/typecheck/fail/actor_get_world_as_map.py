# Actor.get_world() returns a World, not a Map.
import typesafe_carla.carla as carla

def town(actor: carla.Actor) -> carla.Map:
    return actor.get_world()  # E: invalid-explicit-return

print(town(carla.Client("localhost", 2000).get_world().get_actors()[0]).name)
