# geolocation_to_transform takes a GeoLocation, not a Location.
import typesafe_carla.carla as carla

def back(m: carla.Map) -> carla.Location:
    return m.geolocation_to_transform(carla.Location(1.0, 2.0, 3.0))  # E: invalid-argument-type

back(carla.Client("localhost", 2000).get_world().get_map())
