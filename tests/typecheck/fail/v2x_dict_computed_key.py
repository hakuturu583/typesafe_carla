# Issue #85: the dict keys are resolved statically, so a computed key is
# a type error that points to the typed attributes.
import typesafe_carla.carla as carla

def field(sensor: carla.Sensor, key: str) -> int:
    return sensor.wait_for_data(1.0).as_custom_v2x_event()[0].get()["Message"]["Message"][key]  # E: invalid-argument-type

print(field(carla.Client("localhost", 2000).get_world().get_actors()[0].as_sensor(), "DataSize"))
