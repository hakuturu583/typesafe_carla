# enable_for_ros is a sensor method: a Vehicle has none (as carla.Vehicle).
import typesafe_carla.carla as carla

def publish(vehicle: carla.Vehicle):
    vehicle.enable_for_ros()  # E: deprecated

publish(carla.Client("localhost", 2000).get_world().get_actors()[0].as_vehicle())
