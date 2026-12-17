# Vector3D's operators and methods take a Vector3D or a Location, nothing else.
import typesafe_carla.carla as carla

def shift(l: carla.Location, r: carla.Rotation) -> carla.Vector3D:
    return l + r  # E: unsupported-operator

shift(carla.Location(), carla.Rotation())
