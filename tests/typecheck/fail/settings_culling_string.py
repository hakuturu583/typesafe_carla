# The extended WorldSettings fields are typed.
import typesafe_carla.carla as carla

def far(world: carla.World):
    s = world.get_settings()
    s.tile_stream_distance = "far"  # E: invalid-assignment
    world.apply_settings(s)

far(carla.Client("localhost", 2000).get_world())
