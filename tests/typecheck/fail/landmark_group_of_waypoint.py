# Map.get_landmark_group takes a Landmark.
import typesafe_carla.carla as carla

def group(m: carla.Map):
    wp = m.get_waypoint(carla.Location())
    if wp is not None:
        print(len(m.get_landmark_group(wp)))  # E: invalid-argument-type

group(carla.Client("localhost", 2000).get_world().get_map())
