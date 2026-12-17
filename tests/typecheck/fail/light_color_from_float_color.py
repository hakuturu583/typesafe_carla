# Lights take an 8-bit Color, not a FloatColor.
import typesafe_carla.carla as carla

def tint(world: carla.World):
    lm = world.get_lightmanager()
    lm.set_color(lm.get_all_lights(), carla.FloatColor(1.0, 0.0, 0.0))  # E: invalid-argument-type

tint(carla.Client("localhost", 2000).get_world())
