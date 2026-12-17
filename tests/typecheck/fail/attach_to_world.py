# attach_to must be an actor.
import typesafe_carla.carla as carla

def spawn(world: carla.World):
    world.spawn_actor(world.get_blueprint_library().find("sensor.other.gnss"), carla.Transform(),
                      attach_to=world)  # E: invalid-argument-type

spawn(carla.Client("localhost", 2000).get_world())
