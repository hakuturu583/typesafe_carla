# Issue #77: + takes a Vector3D-family operand; a Rotation is a TypeError in
# Python and a type error here.
import typesafe_carla.carla as carla

def shifted(loc: carla.Location, rot: carla.Rotation) -> carla.Vector3D:
    return loc + rot  # E: unsupported-operator

shifted(carla.Location(1.0, 2.0, 3.0), carla.Rotation())
