# A typed Vehicle has no send() (only a V2X sensor sends), in every mode.
import typesafe_carla.carla as carla

def ping(vehicle: carla.Vehicle):
    vehicle.send("hello")  # E: deprecated

ping(carla.Client("localhost", 2000).get_world().get_actors()[0].as_vehicle())
