# TrafficManager.get_next_action gives a (road option, waypoint) pair, not a waypoint.
import typesafe_carla.carla as carla

def next_waypoint(client: carla.Client, vehicle: carla.Vehicle) -> carla.Waypoint:
    return client.get_trafficmanager().get_next_action(vehicle)  # E: invalid-explicit-return

_world = carla.Client("localhost", 2000).get_world()
next_waypoint(carla.Client("localhost", 2000), _world.get_actors()[0].as_vehicle())
