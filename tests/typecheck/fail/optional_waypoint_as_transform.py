# An Optional result keeps its static type: an Optional[Waypoint] is not a
# Transform. (optional_checked_waypoint_as_transform.py: with a None check.)
from typing import Optional
import typesafe_carla.carla as carla

def teleport(world: carla.World, actor: carla.Actor):
    actor.set_transform(world.get_map().get_waypoint(actor.get_location()))  # E: invalid-argument-type

_world = carla.Client("localhost", 2000).get_world()
teleport(_world, _world.get_actors()[0])
