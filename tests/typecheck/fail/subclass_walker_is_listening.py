# Only a plain Actor has the compatibility shortcuts, properties included.
import typesafe_carla.carla as carla

def check(walker: carla.Walker) -> bool:
    return walker.is_listening  # E: deprecated

check(carla.Client("localhost", 2000).get_world().get_actors()[0].as_walker())
