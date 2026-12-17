# CollisionEvent.other_actor is an Optional[Actor], not an actor id.
from typing import Optional
import typesafe_carla.carla as carla

def other_id(collision: carla.Sensor) -> int:
    event = collision.wait_for_data(1.0).as_collision()
    actor_id: int = event.other_actor  # E: invalid-assignment
    return actor_id

print(other_id(carla.Client("localhost", 2000).get_world().get_actors()[0].as_sensor()))
