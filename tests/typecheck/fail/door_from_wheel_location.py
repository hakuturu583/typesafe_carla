# Doors and wheel locations are distinct enumerations.
import typesafe_carla.carla as carla

def open_wheel(vehicle: carla.Vehicle):
    vehicle.open_door(carla.VehicleWheelLocation.FL_Wheel)  # E: invalid-argument-type

open_wheel(carla.Client("localhost", 2000).get_world().get_actors()[0].as_vehicle())
