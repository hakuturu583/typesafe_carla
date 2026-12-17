# Issue #85: CAMMessage.get() takes the Python API's dict keys; "Header" is
# under get()["Message"], so it is an unknown key at the top level.
import typesafe_carla.carla as carla

def station(sensor: carla.Sensor) -> int:
    return sensor.wait_for_data(1.0).as_cam_event()[0].get()["Header"]["Station ID"]  # E: invalid-argument-type

print(station(carla.Client("localhost", 2000).get_world().get_actors()[0].as_sensor()))
