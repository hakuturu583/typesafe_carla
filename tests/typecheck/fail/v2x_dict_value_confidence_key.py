# Issue #85: an unknown key at a "Value"/"Confidence" level is a type error
# (keys are case-sensitive, as in the Python API's dict).
import typesafe_carla.carla as carla

def heading(sensor: carla.Sensor) -> int:
    params = sensor.wait_for_data(1.0).as_cam_event()[0].get()["Message"]["Message"]["CAM Parameters"]
    hf = params["High Frequency Container"]["Basic Vehicle Container High Frequency"]
    return hf["Heading"]["value"]  # E: invalid-argument-type

print(heading(carla.Client("localhost", 2000).get_world().get_actors()[0].as_sensor()))
