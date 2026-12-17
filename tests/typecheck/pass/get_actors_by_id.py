# World.get_actors(actor_ids) (issue #38), next to the no-argument overload.
import typesafe_carla.carla as carla

def fetch(world: carla.World) -> int:
    every: carla.ActorList = world.get_actors()
    ids: list[int] = [a.id for a in every]
    some: carla.ActorList = world.get_actors(ids[:2])
    none: carla.ActorList = world.get_actors([])
    vehicles: carla.ActorList = world.get_actors([ids[0], 123456]).filter("vehicle.*")
    return len(every) + len(some) + len(none) + len(vehicles)

print(fetch(carla.Client("localhost", 2000).get_world()))
