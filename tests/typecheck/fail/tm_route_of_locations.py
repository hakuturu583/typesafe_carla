# TrafficManager.set_route takes road option names, not locations (set_path does).
import typesafe_carla.carla as carla

def plan(client: carla.Client, vehicle: carla.Vehicle):
    client.get_trafficmanager().set_route(vehicle, [carla.Location(1.0, 2.0, 0.0)])  # E: invalid-argument-type

_world = carla.Client("localhost", 2000).get_world()
plan(carla.Client("localhost", 2000), _world.get_actors()[0].as_vehicle())
