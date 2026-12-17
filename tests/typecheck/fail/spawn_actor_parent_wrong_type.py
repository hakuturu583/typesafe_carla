# SpawnActor's parent is an Actor or an actor id (int), not a Transform.
import typesafe_carla.carla as carla

def spawn(client: carla.Client, bp: carla.ActorBlueprint, t: carla.Transform):
    client.apply_batch([carla.command.SpawnActor(bp, t, t)])  # E: invalid-argument-type

_client = carla.Client("localhost", 2000)
spawn(_client, _client.get_world().get_blueprint_library().find("vehicle.audi.tt"), carla.Transform())
