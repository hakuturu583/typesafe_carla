# apply_texture takes a TextureColor or a TextureFloatColor, not a single Color.
import typesafe_carla.carla as carla

def paint(actor: carla.Actor):
    actor.apply_texture(carla.MaterialParameter.Diffuse, carla.Color(255, 0, 0))  # E: no-matching-overload

paint(carla.Client("localhost", 2000).get_world().get_actors()[0])
