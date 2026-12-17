# A geo projection argument must be one of the projection classes (a Union
# parameter would accept anything and fail at run time instead).
import typesafe_carla.carla as carla

def to_geo(m: carla.Map) -> carla.GeoLocation:
    return m.transform_to_geolocation(carla.Location(), carla.GeoEllipsoid())  # E: invalid-argument-type

to_geo(carla.Client("localhost", 2000).get_world().get_map())
