# A Transform is not a Vector3D (batch commands check it too).
import typesafe_carla.carla as carla

def push(actor: carla.Actor):
    return carla.command.ApplyForce(actor.id, actor.get_transform())  # E: invalid-argument-type

_world = carla.Client("localhost", 2000).get_world()
push(_world.get_actors()[0])
