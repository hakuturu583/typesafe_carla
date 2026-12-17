# The library under `typesafe_carla.carla` is the same library: its types are
# checked statically.
import typesafe_carla.carla as carla

def drive(vehicle: carla.Vehicle):
    vehicle.apply_control(carla.Transform())  # E: invalid-argument-type

drive(carla.Client("localhost", 2000).get_world().get_actors()[0].as_vehicle())
