# Accepting a Location as a Vector3D does not open the door to other types.
import typesafe_carla.carla as carla

def push(actor: carla.Actor):
    actor.set_target_velocity(actor.get_transform().rotation)  # E: invalid-argument-type

_world = carla.Client("localhost", 2000).get_world()
push(_world.get_actors()[0])
