# Strict mode: a walker AI controller needs as_walker_ai_controller(), and
# stop() (shared by sensors and AI controllers) a conversion too.
from _support import unwrap
import typesafe_carla.carla as carla

def halt(world: carla.World, controller_id: int):
    unwrap(world.get_actor(controller_id)).stop()  # E: deprecated

halt(carla.Client("localhost", 2000).get_world(), 3)
