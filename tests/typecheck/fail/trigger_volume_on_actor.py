# Strict mode: a traffic sign's trigger volume needs a checked
# as_traffic_sign() conversion. (It runs, with a warning: a
# Python-API compatibility path.)
import typesafe_carla.carla as carla

def volumes(world: carla.World):
    for actor in world.get_actors():
        print(actor.trigger_volume)  # E: deprecated

volumes(carla.Client("localhost", 2000).get_world())
