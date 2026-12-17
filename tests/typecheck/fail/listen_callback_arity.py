# A listen() callback takes exactly one argument (the SensorData).
import typesafe_carla.carla as carla

def on_data(data: carla.SensorData, index: int):
    print(data, index)

def start(camera: carla.Sensor):
    camera.listen(on_data)  # E: invalid-argument-type

start(carla.Client("localhost", 2000).get_world().get_actors()[0].as_sensor())
