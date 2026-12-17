# Transform.transform takes a point (a Location or Vector3D).
import typesafe_carla.carla as carla

def apply(t: carla.Transform):
    t.transform(carla.Rotation(yaw=90.0))  # E: no-matching-overload

apply(carla.Transform())
