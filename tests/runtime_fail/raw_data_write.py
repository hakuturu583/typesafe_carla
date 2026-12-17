# Issue #78: raw_data is a read-only view, as the Python API's memoryview.
# expect-error: cannot modify read-only memory
import typesafe_carla.carla as carla


def scribble(image: carla.Image) -> None:
    image.raw_data[0] = 255


world = carla.Client("localhost", 2000).get_world()
camera = world.spawn_actor(
    world.get_blueprint_library().find("sensor.camera.rgb"),
    carla.Transform(),
    attach_to=world.get_actors()[0],
).as_sensor()
camera.listen()
world.tick()
scribble(camera.wait_for_data(1.0).as_image())
