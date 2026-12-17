# Map.get_waypoint takes a Location.
import typesafe_carla.carla as carla

def lookup(world: carla.World):
    m = world.get_map()
    m.get_waypoint(m.get_spawn_points()[0])  # E: invalid-argument-type

lookup(carla.Client("localhost", 2000).get_world())
