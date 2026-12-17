# A vehicle is driven with VehicleControl; walkers take WalkerControl.
import typesafe_carla.carla as carla

def walk(vehicle: carla.Vehicle):
    vehicle.apply_control(carla.WalkerControl(carla.Vector3D(1.0, 0.0, 0.0), 1.0))  # E: invalid-argument-type

walk(carla.Client("localhost", 2000).get_world().get_actors()[0].as_vehicle())
