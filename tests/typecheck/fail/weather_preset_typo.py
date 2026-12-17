# The weather presets are class attributes: a misspelt one is a type error
# (the Python API raises AttributeError at run time).
import typesafe_carla.carla as carla

def sunny(world: carla.World):
    world.set_weather(carla.WeatherParameters.ClearMidday)  # E: missing-attribute

sunny(carla.Client("localhost", 2000).get_world())
