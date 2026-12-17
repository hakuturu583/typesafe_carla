# Accepting a Vector3D as a Location does not open the door to other types.
import typesafe_carla.carla as carla

def teleport(actor: carla.Actor):
    actor.set_location(actor.get_transform().rotation)  # E: invalid-argument-type

_world = carla.Client("localhost", 2000).get_world()
teleport(_world.get_actors()[0])
