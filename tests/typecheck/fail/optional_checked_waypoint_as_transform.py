# An Optional result keeps its static type after a None check: the checked
# Waypoint is still not a Transform. (optional_waypoint_as_transform.py: without
# the check.)
import typesafe_carla.carla as carla

def teleport_checked(world: carla.World, actor: carla.Actor):
    wp = world.get_map().get_waypoint(actor.get_location())
    if wp is not None:
        actor.set_transform(wp)  # E: invalid-argument-type

_world = carla.Client("localhost", 2000).get_world()
teleport_checked(_world, _world.get_actors()[0])
