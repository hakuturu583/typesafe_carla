# Vector3D.distance takes `vector` (Location.distance's official name,
# `location`, is accepted too, issue #41), but not both at once.
# expect-error: distance() takes exactly one argument: vector or location
import typesafe_carla.carla as carla

def gap(a: carla.Location, b: carla.Location) -> float:
    return a.distance(vector=b, location=b)

print(gap(carla.Location(), carla.Location(1.0, 0.0, 0.0)))
