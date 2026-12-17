# command.ApplyVehicleAckermannControl takes a VehicleAckermannControl.
import typesafe_carla.carla as carla

def batch(vehicle: carla.Vehicle) -> carla.Command:
    return carla.command.ApplyVehicleAckermannControl(vehicle.id, carla.VehicleControl())  # E: invalid-argument-type

batch(carla.Client("localhost", 2000).get_world().get_actors()[0].as_vehicle())
