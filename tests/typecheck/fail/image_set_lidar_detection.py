# Image elements are Colors: writing another measurement's element is a type error.
import typesafe_carla.carla as carla

def overwrite(data: carla.SensorData):
    image = data.as_image()
    image[0] = carla.LidarDetection()  # E: invalid-assignment

overwrite(carla.Client("localhost", 2000).get_world().get_actors()[0].as_sensor().wait_for_data())
