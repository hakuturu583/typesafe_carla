# The wheel is a VehicleWheelLocation, not an int (or a door).
import typesafe_carla.carla as carla

def spin(vehicle: carla.Vehicle):
    vehicle.set_wheel_pitch_angle(0, 45.0)  # E: invalid-argument-type

spin(carla.Client("localhost", 2000).get_world().get_actors()[0].as_vehicle())
