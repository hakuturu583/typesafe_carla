# A listen() callback receives a SensorData; convert it with as_image() etc.
import typesafe_carla.carla as carla

def on_image(image: carla.Image):
    print(image.width)

def start(camera: carla.Sensor):
    camera.listen(on_image)  # E: invalid-argument-type

start(carla.Client("localhost", 2000).get_world().get_actors()[0].as_sensor())
