# Subclass methods called on a plain Actor forward to the subclass, whose
# signature is still checked: TrafficLight.set_state takes an int state.
from _support import unwrap
import typesafe_carla.carla as carla

def turn(world: carla.World):
    unwrap(world.get_actor(3)).set_state(carla.Transform())  # E: deprecated, invalid-argument-type

turn(carla.Client("localhost", 2000).get_world())
