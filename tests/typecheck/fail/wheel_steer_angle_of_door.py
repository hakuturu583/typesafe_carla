# get_wheel_steer_angle takes a VehicleWheelLocation.
import typesafe_carla.carla as carla

def angle(vehicle: carla.Vehicle) -> float:
    return vehicle.get_wheel_steer_angle(carla.VehicleDoor.FL)  # E: invalid-argument-type

angle(carla.Client("localhost", 2000).get_world().get_actors()[0].as_vehicle())
