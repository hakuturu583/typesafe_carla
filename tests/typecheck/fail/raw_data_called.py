# Issue #78: raw_data is a property, as in the Python API; the zero-copy
# pointer is raw_data_ptr().
import typesafe_carla.carla as carla

def first_byte(image: carla.Image) -> int:
    return int(image.raw_data()[0])  # E: not-callable

print(first_byte(carla.Client("localhost", 2000).get_world().get_actors()[0].as_sensor()
                 .wait_for_data(1.0).as_image()))
