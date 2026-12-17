# apply_batch takes commands, not raw controls.
import typesafe_carla.carla as carla

def drive(client: carla.Client):
    client.apply_batch([carla.VehicleControl(throttle=1.0)])  # E: invalid-argument-type

drive(carla.Client("localhost", 2000))
