# In strict mode a position is not a velocity.
# expect-error: strict mode: convert with location.as_vector() (Location as Vector3D is a Python-API compatibility shortcut)
import typesafe_carla.carla as carla

def push(actor: carla.Actor):
    actor.set_target_velocity(actor.get_location())

_world = carla.Client("localhost", 2000).get_world()
push(_world.get_actors()[0])
