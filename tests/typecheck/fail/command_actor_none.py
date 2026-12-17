# A literal None is not an actor (the official API crashes on DestroyActor(None)).
import typesafe_carla.carla as carla

def destroy(client: carla.Client):
    client.apply_batch([carla.command.DestroyActor(None)])  # E: invalid-argument-type

destroy(carla.Client("localhost", 2000))
