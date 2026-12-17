# World.get_static_actors, with its static types. CARLA ue58-dev only: it came
# after the 1.0 release was cut from that branch, with the change that leaves
# the actors which cannot move out of the per-tick world snapshot.
import typesafe_carla.carla as carla

def statics(world: carla.World):
    actors: carla.ActorList = world.get_static_actors()
    first: carla.Actor = actors[0]
    every: carla.ActorList = world.get_actors()  # lists them as well

statics(carla.Client("localhost", 2000).get_world())
