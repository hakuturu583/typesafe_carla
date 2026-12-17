# A batch command's actor is an Actor or an actor id (int); anything else,
# such as a str id, is a type error.
import typesafe_carla.carla as carla

def destroy(client: carla.Client, name: str):
    client.apply_batch([carla.command.DestroyActor(name)])  # E: invalid-argument-type

destroy(carla.Client("localhost", 2000), "42")
