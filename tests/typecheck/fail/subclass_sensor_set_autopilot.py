# Only a plain Actor has the compatibility shortcuts: a typed Sensor has no
# set_autopilot(), in every mode.
import typesafe_carla.carla as carla

def drive(sensor: carla.Sensor):
    sensor.set_autopilot(True)  # E: deprecated

drive(carla.Client("localhost", 2000).get_world().get_actors()[0].as_sensor())
