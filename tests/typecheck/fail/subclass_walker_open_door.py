# Vehicle methods are not Walker methods, in every mode.
import typesafe_carla.carla as carla

def open_walker(walker: carla.Walker):
    walker.open_door(carla.VehicleDoor.FL)  # E: deprecated

open_walker(carla.Client("localhost", 2000).get_world().get_actors()[0].as_walker())
