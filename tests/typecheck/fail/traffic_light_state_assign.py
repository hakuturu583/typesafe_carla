# TrafficLight.state is read-only, as in the Python API: use set_state().
import typesafe_carla.carla as carla

def turn_red(light: carla.TrafficLight):
    light.state = carla.TrafficLightState.Red  # E: invalid-assignment

turn_red(carla.Client("localhost", 2000).get_world().get_actors()[2].as_traffic_light())
