# Only a plain Actor has the compatibility shortcuts: a typed Vehicle has no
# listen(), in every mode (as carla.Vehicle has none in the Python API).
import typesafe_carla.carla as carla

def start(vehicle: carla.Vehicle):
    vehicle.listen()  # E: deprecated

start(carla.Client("localhost", 2000).get_world().get_actors()[0].as_vehicle())
