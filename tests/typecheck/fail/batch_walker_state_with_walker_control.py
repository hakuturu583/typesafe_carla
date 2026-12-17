# command.ApplyWalkerState takes a Transform and a speed, not a WalkerControl.
import typesafe_carla.carla as carla

def batch(walker: carla.Walker) -> carla.Command:
    return carla.command.ApplyWalkerState(walker.id, carla.WalkerControl(), 1.0)  # E: invalid-argument-type

batch(carla.Client("localhost", 2000).get_world().get_actors()[0].as_walker())
