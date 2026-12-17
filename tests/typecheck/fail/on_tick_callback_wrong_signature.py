# An on_tick callback receives a WorldSnapshot, not a SensorData.
import typesafe_carla.carla as carla

def on_data(data: carla.SensorData):
    print(data.frame)

def start(world: carla.World):
    world.on_tick(on_data)  # E: invalid-argument-type

start(carla.Client("localhost", 2000).get_world())
