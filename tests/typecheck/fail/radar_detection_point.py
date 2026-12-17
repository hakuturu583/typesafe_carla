# A radar detection is polar (velocity, azimuth, altitude, depth): it has no point.
import typesafe_carla.carla as carla

def nearest(radar: carla.Sensor) -> float:
    best = 1e9
    for d in radar.wait_for_data(1.0).as_radar():
        best = min(best, d.point.x)  # E: missing-attribute
    return best

print(nearest(carla.Client("localhost", 2000).get_world().get_actors()[0].as_sensor()))
