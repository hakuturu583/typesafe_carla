# Walker methods are not Vehicle methods, in every mode (carla.Vehicle has no
# get_bones in the Python API).
import typesafe_carla.carla as carla

def bones(vehicle: carla.Vehicle):
    print(vehicle.get_bones())  # E: deprecated

bones(carla.Client("localhost", 2000).get_world().get_actors()[0].as_vehicle())
