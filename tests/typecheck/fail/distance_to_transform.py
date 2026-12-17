# Location.distance takes a Location or a Vector3D, not a Transform.
import typesafe_carla.carla as carla

def far(a: carla.Actor) -> float:
    return a.get_location().distance(a.get_transform())  # E: invalid-argument-type

far(carla.Client("localhost", 2000).get_world().get_actors()[0])
