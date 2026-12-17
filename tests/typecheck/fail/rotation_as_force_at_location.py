# A force is a Vector3D: a Rotation is a type error.
import typesafe_carla.carla as carla

def push(actor: carla.Actor):
    actor.add_force_at_location(carla.Rotation(0.0, 90.0, 0.0), actor.get_location())  # E: invalid-argument-type

push(carla.Client("localhost", 2000).get_world().get_actors()[0])
