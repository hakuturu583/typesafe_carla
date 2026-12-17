import typesafe_carla.carla as carla

def frame_label(world: carla.World) -> str:
    return world.tick()  # E: invalid-explicit-return

print(frame_label(carla.Client("localhost", 2000).get_world()))
