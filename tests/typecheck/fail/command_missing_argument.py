# The arguments after the actor stay required.
import typesafe_carla.carla as carla

def autopilot(client: carla.Client, vehicle: carla.Vehicle):
    client.apply_batch([carla.command.SetAutopilot(actor=vehicle)])  # E: no-matching-overload

_client = carla.Client("localhost", 2000)
autopilot(_client, _client.get_world().get_actors()[0].as_vehicle())
