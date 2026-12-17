# Only camera images take a color converter; optical flow has get_color_coded_flow().
import typesafe_carla.carla as carla

def show(camera: carla.Sensor):
    camera.wait_for_data(1.0).as_optical_flow().convert(carla.ColorConverter.Raw)  # E: missing-attribute

show(carla.Client("localhost", 2000).get_world().get_actors()[0].as_sensor())
