# Issue #85: a key the Python API's dict does not have is a type error.
import typesafe_carla.carla as carla

def size(sensor: carla.Sensor) -> int:
    return sensor.wait_for_data(1.0).as_custom_v2x_event()[0].get()["Message"]["Message"]["Size"]  # E: invalid-argument-type

print(size(carla.Client("localhost", 2000).get_world().get_actors()[0].as_sensor()))
