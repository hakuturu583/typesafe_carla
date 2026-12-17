# In strict mode an Optional[Location] is not a velocity either.
from typing import Optional
import typesafe_carla.carla as carla

def push(actor: carla.Actor, o: Optional[carla.Location]):
    actor.set_target_velocity(o)  # E: invalid-argument-type

_world = carla.Client("localhost", 2000).get_world()
push(_world.get_actors()[0], carla.Location())
