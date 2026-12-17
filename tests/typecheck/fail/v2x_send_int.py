# Sensor.send takes a CustomV2XBytes (or a str), not an arbitrary value.
import typesafe_carla.carla as carla

def ping(radio: carla.Sensor):
    radio.send(42)  # E: invalid-argument-type

ping(carla.Client("localhost", 2000).get_world().get_actors()[0].as_sensor())
