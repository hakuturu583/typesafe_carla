# Ackermann control has its own value type.
import typesafe_carla.carla as carla

def drive(vehicle: carla.Vehicle):
    vehicle.apply_ackermann_control(carla.VehicleControl(throttle=0.5))  # E: invalid-argument-type

drive(carla.Client("localhost", 2000).get_world().get_actors()[0].as_vehicle())
