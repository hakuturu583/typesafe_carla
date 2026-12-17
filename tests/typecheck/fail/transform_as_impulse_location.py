# The point of application is a Location: a Transform is a type error.
import typesafe_carla.carla as carla

def push(actor: carla.Actor):
    actor.add_impulse_at_location(carla.Vector3D(1.0, 0.0, 0.0), actor.get_transform())  # E: invalid-argument-type

push(carla.Client("localhost", 2000).get_world().get_actors()[0])
