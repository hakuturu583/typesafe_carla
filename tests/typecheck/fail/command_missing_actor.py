# A command needs its actor, by actor_id or actor.
import typesafe_carla.carla as carla

def autopilot(client: carla.Client):
    client.apply_batch([carla.command.SetAutopilot(enabled=True)])  # E: no-matching-overload

autopilot(carla.Client("localhost", 2000))
