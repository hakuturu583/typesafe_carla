# BoundingBox.contains takes a world point (a Location) and the box's transform.
import typesafe_carla.carla as carla

def inside(bb: carla.BoundingBox, t: carla.Transform) -> bool:
    return bb.contains(t.rotation, t)  # E: invalid-argument-type

inside(carla.BoundingBox(), carla.Transform())
