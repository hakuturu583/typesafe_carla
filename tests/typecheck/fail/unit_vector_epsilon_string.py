# make_unit_vector's epsilon is a float (issue #40).
import typesafe_carla.carla as carla

def unit(v: carla.Vector3D) -> carla.Vector3D:
    return v.make_unit_vector(epsilon="tiny")  # E: invalid-argument-type

unit(carla.Location(3.0, 4.0, 0.0))
