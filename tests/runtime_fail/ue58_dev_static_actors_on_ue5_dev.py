# World.get_static_actors is CARLA ue58-dev only: it fetches the actors that
# the server stopped sending with every tick (static props, traffic signs and
# lights, AI walker controllers). Built for ue5-dev, whose LibCarla has no
# World::GetStaticActors, the call raises.
# carla-ref: ue5-dev
# expect-error: World.get_static_actors is not in LibCarla ue5-dev
import typesafe_carla.carla as carla

def statics(world: carla.World):
    actors = world.get_static_actors()

statics(carla.Client("localhost", 2000).get_world())
