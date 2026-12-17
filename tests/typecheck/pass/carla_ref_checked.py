# The methods tests/runtime_fail/carla_ref_*.py reject for CARLA 0.10.0, with
# their static types (CARLA ue5-dev and later have them).
import typesafe_carla.carla as carla

def calls(client: carla.Client, vehicle: carla.Vehicle, radio: carla.Sensor):
    world = client.get_world()
    world.debug.clear_debug_shape()
    world.debug.clear_debug_string()
    tm = client.get_trafficmanager()
    tm.global_large_vehicle_wide_turn(True)
    tm.vehicle_large_vehicle_wide_turn(vehicle, True)
    radio.send("hello")

client = carla.Client("localhost", 2000)
actors = client.get_world().get_actors()
calls(client, actors[0].as_vehicle(), actors[1].as_sensor())
