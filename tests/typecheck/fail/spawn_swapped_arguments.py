import typesafe_carla.carla as carla

def spawn(world: carla.World, bp: carla.ActorBlueprint, t: carla.Transform):
    world.spawn_actor(t, bp)  # E: invalid-argument-type

_world = carla.Client("localhost", 2000).get_world()
_lib = _world.get_blueprint_library()
spawn(_world, _lib.find("vehicle.audi.tt"), carla.Transform())
