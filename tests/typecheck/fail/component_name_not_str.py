# Components are looked up by name.
import typesafe_carla.carla as carla

def where(actor: carla.Actor):
    print(actor.get_component_world_transform(0))  # E: invalid-argument-type

where(carla.Client("localhost", 2000).get_world().get_actors()[0])
