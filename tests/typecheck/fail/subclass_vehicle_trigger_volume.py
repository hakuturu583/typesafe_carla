# A typed Vehicle has no traffic-light geometry, in every mode.
import typesafe_carla.carla as carla

def trigger(vehicle: carla.Vehicle) -> carla.BoundingBox:
    return vehicle.trigger_volume  # E: deprecated

trigger(carla.Client("localhost", 2000).get_world().get_actors()[0].as_vehicle())
