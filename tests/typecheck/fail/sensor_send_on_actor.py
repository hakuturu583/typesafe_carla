# Strict mode: an Actor must be converted with as_sensor() before it sends.
# (It runs, with a warning: a Python-API compatibility path.)
import typesafe_carla.carla as carla

def ping(world: carla.World):
    world.get_actors()[0].send("hello")  # E: deprecated

ping(carla.Client("localhost", 2000).get_world())
