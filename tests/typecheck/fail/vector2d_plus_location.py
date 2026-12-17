# Issue #77: Vector2D and the Vector3D family do not mix (a TypeError in Python).
import typesafe_carla.carla as carla

def add(a: carla.Vector2D, b: carla.Location):
    return a + b  # E: unsupported-operator

add(carla.Vector2D(1.0, 2.0), carla.Location(1.0, 2.0, 3.0))
