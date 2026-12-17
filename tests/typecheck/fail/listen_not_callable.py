# listen() takes a queue size (int) or a callback, not e.g. a float.
import typesafe_carla.carla as carla

def start(camera: carla.Sensor):
    camera.listen(0.5)  # E: invalid-argument-type

start(carla.Client("localhost", 2000).get_world().get_actors()[0].as_sensor())
