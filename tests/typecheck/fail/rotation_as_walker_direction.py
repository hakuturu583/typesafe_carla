# WalkerControl's optional direction accepts a Vector3D or a Location only.
import typesafe_carla.carla as carla

def walk(r: carla.Rotation) -> carla.WalkerControl:
    return carla.WalkerControl(r, 1.4)  # E: invalid-argument-type

walk(carla.Rotation())
