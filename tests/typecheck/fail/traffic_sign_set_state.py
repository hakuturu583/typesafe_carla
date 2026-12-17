# A TrafficSign has no traffic-light methods (as carla.TrafficSign in the
# Python API); convert with as_traffic_light().
import typesafe_carla.carla as carla

def turn_red(actor: carla.Actor):
    actor.as_traffic_sign().set_state(carla.TrafficLightState.Red)  # E: deprecated

turn_red(carla.Client("localhost", 2000).get_world().get_actors()[2])
