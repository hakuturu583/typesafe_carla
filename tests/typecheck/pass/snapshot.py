from typing import Optional
import typesafe_carla.carla as carla

def speeds(world: carla.World) -> dict[int, float]:
    snap: carla.WorldSnapshot = world.wait_for_tick(5.0)
    t: carla.Timestamp = snap.timestamp
    result = {}
    for a in snap:
        result[a.id] = a.get_velocity().length()
    found: Optional[carla.ActorSnapshot] = snap.find(1)
    if found is not None:
        result[-1] = found.get_transform().location.x + t.elapsed_seconds
    return result

_world = carla.Client("localhost", 2000).get_world()
print(speeds(_world))
