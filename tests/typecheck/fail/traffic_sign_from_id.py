# get_traffic_sign takes a Landmark, not its id string.
import typesafe_carla.carla as carla

def sign(world: carla.World):
    print(world.get_traffic_sign("1000"))  # E: invalid-argument-type

sign(carla.Client("localhost", 2000).get_world())
