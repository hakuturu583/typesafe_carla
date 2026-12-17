# Strict mode: listening needs a checked as_sensor() conversion.
# (It runs, with a warning: a Python-API compatibility path.)
from _support import unwrap
import typesafe_carla.carla as carla

def start(world: carla.World, camera_id: int):
    unwrap(world.get_actor(camera_id)).listen()  # E: deprecated

start(carla.Client("localhost", 2000).get_world(), 2)
