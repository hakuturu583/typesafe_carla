# Calling Vehicle/Walker methods on a plain Actor still checks the arguments:
# apply_control takes a VehicleControl or a WalkerControl, not a Transform.
from _support import unwrap
import typesafe_carla.carla as carla

def drive(world: carla.World):
    unwrap(world.get_actor(1)).apply_control(carla.Transform())  # E: deprecated, invalid-argument-type

drive(carla.Client("localhost", 2000).get_world())
