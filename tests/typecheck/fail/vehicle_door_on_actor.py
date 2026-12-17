# Actor.open_door is a Python-API compatibility shortcut (issue #20 methods
# are shortcuts too): it runs with a warning, and is a type error.
import typesafe_carla.carla as carla

def open_all(actor: carla.Actor):
    actor.open_door(carla.VehicleDoor.All)  # E: deprecated

open_all(carla.Client("localhost", 2000).get_world().get_actors()[0])
