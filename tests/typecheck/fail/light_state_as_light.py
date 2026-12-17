# LightManager bulk operations take a list of Light, not of LightState.
import typesafe_carla.carla as carla

def switch(world: carla.World):
    lm = world.get_lightmanager()
    lm.turn_on(lm.get_light_state(lm.get_all_lights()))  # E: invalid-argument-type

switch(carla.Client("localhost", 2000).get_world())
