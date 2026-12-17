# In strict mode a batch command does not take a position as a force.
# expect-error: strict mode: convert with location.as_vector() (Location as Vector3D is a Python-API compatibility shortcut)
import typesafe_carla.carla as carla

def push(actor: carla.Actor):
    return carla.command.ApplyForce(actor.id, actor.get_location())

_world = carla.Client("localhost", 2000).get_world()
push(_world.get_actors()[0])
