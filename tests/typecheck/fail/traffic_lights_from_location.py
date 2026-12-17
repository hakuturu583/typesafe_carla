# get_traffic_lights_from_waypoint takes a Waypoint, not a Location.
import typesafe_carla.carla as carla

def lights(world: carla.World):
    print(world.get_traffic_lights_from_waypoint(carla.Location(1.0, 2.0, 0.0), 30.0))  # E: invalid-argument-type

lights(carla.Client("localhost", 2000).get_world())
