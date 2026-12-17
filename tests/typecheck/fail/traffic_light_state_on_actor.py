# Strict mode: traffic-light operations need a checked as_traffic_light()
# conversion. (It runs, with a warning: a Python-API compatibility path.)
import typesafe_carla.carla as carla

def turn_green(world: carla.World):
    for actor in world.get_actors():
        actor.set_state(carla.TrafficLightState.Green)  # E: deprecated

turn_green(carla.Client("localhost", 2000).get_world())
