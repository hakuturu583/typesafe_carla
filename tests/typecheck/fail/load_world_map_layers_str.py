# map_layers takes MapLayer flags (an int), not a layer name.
import typesafe_carla.carla as carla

def load(client: carla.Client):
    client.load_world("Town01", map_layers="Buildings")  # E: invalid-argument-type

load(carla.Client())
