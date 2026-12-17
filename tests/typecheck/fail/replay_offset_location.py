# replay_file's offset is a Transform, not a Location.
from typing import Optional
import typesafe_carla.carla as carla

def replay(client: carla.Client):
    client.replay_file("run.log", offset=carla.Location(1.0, 0.0, 0.0))  # E: invalid-argument-type

replay(carla.Client("localhost", 2000))
