# TrafficSign.get_stop_waypoints is CARLA ue58-dev only (ue5-dev has it on
# TrafficLight alone): with a library built for ue5-dev it raises.
# carla-ref: ue5-dev
# expect-error: TrafficSign.get_stop_waypoints is not in LibCarla ue5-dev
import typesafe_carla.carla as carla

def stops(sign: carla.TrafficSign):
    waypoints = sign.get_stop_waypoints()

# The mock world has no traffic sign; the check comes before any use of it.
stops(object.__new__(carla.TrafficSign))
