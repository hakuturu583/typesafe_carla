import typesafe_carla.carla as carla

def move(actor: carla.Actor):
    actor.set_transform("hello")  # E: invalid-argument-type

_world = carla.Client("localhost", 2000).get_world()
move(_world.get_actors()[0])
