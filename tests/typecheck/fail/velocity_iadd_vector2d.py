# Issue #77: Vector2D and the Vector3D family do not mix, in place either
# (Boost.Python.ArgumentError in Python).
import typesafe_carla.carla as carla

def accelerate(v: carla.Velocity, dv: carla.Vector2D) -> carla.Velocity:
    v += dv  # E: unsupported-operator
    return v

accelerate(carla.Velocity(1.0, 2.0, 3.0), carla.Vector2D(1.0, 2.0))
