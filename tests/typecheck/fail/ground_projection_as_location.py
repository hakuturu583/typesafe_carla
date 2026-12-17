# ground_projection returns a LabelledPoint (or None), not a Location: use .location.
import typesafe_carla.carla as carla

def ground(world: carla.World) -> carla.Location:
    return world.ground_projection(carla.Location(0.0, 0.0, 10.0))  # E: invalid-explicit-return

print(ground(carla.Client("localhost", 2000).get_world()))
