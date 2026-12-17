# Actor.get_control() returns a VehicleControl: the return type cannot depend on
# the actor kind at run time. A walker's WalkerControl needs as_walker().
from _support import unwrap
import typesafe_carla.carla as carla

def heading(world: carla.World) -> carla.Vector3D:
    return unwrap(world.get_actor(4)).get_control().direction  # E: missing-attribute, deprecated

heading(carla.Client("localhost", 2000).get_world())
