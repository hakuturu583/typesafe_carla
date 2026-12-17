# persistent_lines is a bool, not a string.
import typesafe_carla.carla as carla

def draw(world: carla.World, here: carla.Location):
    world.debug.draw_line(here, here, persistent_lines="no")  # E: invalid-argument-type

draw(carla.Client("localhost", 2000).get_world(), carla.Location())
