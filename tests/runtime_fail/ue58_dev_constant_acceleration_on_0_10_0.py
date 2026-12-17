# Actor.enable_constant_acceleration is CARLA ue58-dev only: built for 0.10.0
# the call raises.
# carla-ref: 0.10.0
# expect-error: Actor.enable_constant_acceleration is not in LibCarla 0.10.0
import typesafe_carla.carla as carla

def push(actor: carla.Actor):
    actor.enable_constant_acceleration(carla.Vector3D(1.0, 0.0, 0.0))

push(carla.Client("localhost", 2000).get_world().get_actors()[0])
