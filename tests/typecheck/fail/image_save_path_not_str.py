# save_to_disk takes the path first; a converter is not a path.
import typesafe_carla.carla as carla

def save(camera: carla.Sensor) -> str:
    return camera.wait_for_data(1.0).as_image().save_to_disk(carla.ColorConverter.Depth)  # E: invalid-argument-type

print(save(carla.Client("localhost", 2000).get_world().get_actors()[0].as_sensor()))
