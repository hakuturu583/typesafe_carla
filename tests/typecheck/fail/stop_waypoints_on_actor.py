# Strict mode: traffic-light geometry needs a checked as_traffic_light()
# conversion. (It runs, with a warning: a Python-API compatibility path.)
import typesafe_carla.carla as carla

def stop_lines(world: carla.World) -> int:
    n = 0
    for actor in world.get_actors():
        n += len(actor.get_stop_waypoints())  # E: deprecated
    return n

stop_lines(carla.Client("localhost", 2000).get_world())
