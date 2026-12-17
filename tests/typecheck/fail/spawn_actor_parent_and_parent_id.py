# SpawnActor takes its parent as parent_id or parent (the official overloads), not both.
import typesafe_carla.carla as carla

def spawn(client: carla.Client, bp: carla.ActorBlueprint, vehicle: carla.Vehicle):
    client.apply_batch([carla.command.SpawnActor(bp, carla.Transform(), vehicle.id,  # E: no-matching-overload
                                                 parent=vehicle)])

_client = carla.Client("localhost", 2000)
_world = _client.get_world()
spawn(_client, _world.get_blueprint_library().find("vehicle.audi.tt"),
      _world.get_actors()[0].as_vehicle())
