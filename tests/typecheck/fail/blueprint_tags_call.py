# ActorBlueprint.tags is a property (a list), as in the Python API.
import typesafe_carla.carla as carla

def tags(world: carla.World):
    print(world.get_blueprint_library()[0].tags())  # E: not-callable

tags(carla.Client("localhost", 2000).get_world())
