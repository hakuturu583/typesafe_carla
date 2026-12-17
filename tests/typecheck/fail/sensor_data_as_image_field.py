# A measurement must be converted (checked) before typed access.
import typesafe_carla.carla as carla

def width(camera: carla.Sensor) -> int:
    return camera.wait_for_data(1.0).width  # E: missing-attribute

print(width(carla.Client("localhost", 2000).get_world().get_actors()[0].as_sensor()))
