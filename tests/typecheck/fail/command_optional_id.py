# Only an Optional actor is unwrapped; an Optional[int] id is a type error.
from typing import Optional
import typesafe_carla.carla as carla

def destroy(client: carla.Client, actor_id: Optional[int]):
    client.apply_batch([carla.command.DestroyActor(actor_id)])  # E: invalid-argument-type

destroy(carla.Client("localhost", 2000), 3)
