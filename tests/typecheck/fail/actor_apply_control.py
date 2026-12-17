# Strict mode: an Actor must be converted with as_vehicle() before it can be
# driven. (It runs, with a warning: a Python-API compatibility path.)
import typesafe_carla.carla as carla

def drive(world: carla.World):
    world.get_actors()[0].apply_control(carla.VehicleControl(throttle=0.5))  # E: deprecated

drive(carla.Client("localhost", 2000).get_world())
