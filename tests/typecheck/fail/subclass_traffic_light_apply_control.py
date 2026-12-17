# Only a plain Actor has the compatibility shortcuts: a typed TrafficLight
# cannot be driven, in every mode.
import typesafe_carla.carla as carla

def drive(light: carla.TrafficLight):
    light.apply_control(carla.VehicleControl())  # E: deprecated

drive(carla.Client("localhost", 2000).get_world().get_actors()[0].as_traffic_light())
