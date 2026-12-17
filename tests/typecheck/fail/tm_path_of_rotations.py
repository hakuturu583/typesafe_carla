# TrafficManager.set_path takes locations.
import typesafe_carla.carla as carla

def plan(client: carla.Client, vehicle: carla.Vehicle):
    client.get_trafficmanager().set_path(vehicle, [carla.Rotation(yaw=90.0)])  # E: invalid-argument-type

_world = carla.Client("localhost", 2000).get_world()
plan(carla.Client("localhost", 2000), _world.get_actors()[0].as_vehicle())
