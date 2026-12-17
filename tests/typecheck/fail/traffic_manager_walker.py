# The Traffic Manager only drives vehicles.
import typesafe_carla.carla as carla

def tune(client: carla.Client, walker: carla.Walker):
    client.get_trafficmanager().ignore_lights_percentage(walker, 100.0)  # E: invalid-argument-type

_c = carla.Client("localhost", 2000)
tune(_c, _c.get_world().get_actors()[0].as_walker())
