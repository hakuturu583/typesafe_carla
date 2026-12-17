# A door is a VehicleDoor, not an int (as in the Python API, which rejects
# an int for a VehicleDoor argument).
import typesafe_carla.carla as carla

def open_first(vehicle: carla.Vehicle):
    vehicle.open_door(0)  # E: invalid-argument-type

open_first(carla.Client("localhost", 2000).get_world().get_actors()[0].as_vehicle())
