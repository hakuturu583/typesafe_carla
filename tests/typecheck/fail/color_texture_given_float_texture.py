# apply_color_texture_to_object takes a TextureColor (8-bit pixels).
import typesafe_carla.carla as carla

def paint(world: carla.World):
    world.apply_color_texture_to_object("SM_Tree_1", carla.MaterialParameter.Diffuse,
                                        carla.TextureFloatColor(2, 2))  # E: invalid-argument-type

paint(carla.Client("localhost", 2000).get_world())
