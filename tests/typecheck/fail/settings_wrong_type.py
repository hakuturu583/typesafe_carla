from typing import Optional
import typesafe_carla.carla as carla

def configure(world: carla.World):
    settings = world.get_settings()
    settings.fixed_delta_seconds = "0.05"  # E: invalid-assignment

configure(carla.Client("localhost", 2000).get_world())
