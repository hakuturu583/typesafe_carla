# Issue #86: the callback thread is process-wide; it takes no client or sensor.
import typesafe_carla.carla as carla

def use(client: carla.Client):
    carla.start_callback_thread(client)  # E: too-many-positional-arguments

use(carla.Client("localhost", 2000))
