# Point clouds have no color converter (as in the Python API).
import typesafe_carla.carla as carla

def save(lidar: carla.Sensor) -> str:
    return lidar.wait_for_data(1.0).as_lidar().save_to_disk("x.ply", carla.ColorConverter.Raw)  # E: too-many-positional-arguments

print(save(carla.Client("localhost", 2000).get_world().get_actors()[0].as_sensor()))
