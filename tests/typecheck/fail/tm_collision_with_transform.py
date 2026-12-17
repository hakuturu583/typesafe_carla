# TrafficManager.collision_detection takes actors.
import typesafe_carla.carla as carla

def ignore(client: carla.Client, vehicle: carla.Vehicle):
    client.get_trafficmanager().collision_detection(vehicle, vehicle.get_transform(), False)  # E: invalid-argument-type

_world = carla.Client("localhost", 2000).get_world()
ignore(carla.Client("localhost", 2000), _world.get_actors()[0].as_vehicle())
