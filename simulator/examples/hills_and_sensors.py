# typesafe_carla against typesafe-carla-sim: a vehicle climbs GridTown's
# hills under the Traffic Manager while bounding-box sensors report, and a
# camera (which needs rendering) is refused.
#
#   python -m typesafe_carla_sim --port 2000 &
#   TYPESAFE_CARLA_CARLA_REF=ue58-dev uv run typesafe-codon run simulator/examples/hills_and_sensors.py
import typesafe_carla as carla

client = carla.Client("localhost", 2000)
client.set_timeout(10.0)
world = client.get_world()
lib = world.get_blueprint_library()
tm = client.get_trafficmanager(8000)

settings = world.get_settings()
settings.synchronous_mode = True
settings.fixed_delta_seconds = 0.05
world.apply_settings(settings)
tm.set_synchronous_mode(True)

spawned = List[int]()
try:
    ego = world.spawn_actor(lib.find("vehicle.tesla.model3"), world.get_map().get_spawn_points()[0]).as_vehicle()
    spawned.append(ego.id)
    ego.set_autopilot(True, tm.get_port())
    imu = world.spawn_actor(lib.find("sensor.other.imu"), carla.Transform(), attach_to=ego).as_sensor()
    gnss = world.spawn_actor(lib.find("sensor.other.gnss"), carla.Transform(), attach_to=ego).as_sensor()
    spawned.append(imu.id)
    spawned.append(gnss.id)
    imu.listen()
    gnss.listen()

    try:
        world.spawn_actor(lib.find("sensor.camera.rgb"), carla.Transform(), attach_to=ego)
        print("unexpected: a camera spawned")
    except carla.CarlaError as e:
        print("camera refused:", str(e)[:60], "...")

    min_z = 1e9
    max_z = -1e9
    max_pitch = 0.0
    for step in range(600):
        world.tick()
        t = ego.get_transform()
        min_z = min(min_z, t.location.z)
        max_z = max(max_z, t.location.z)
        max_pitch = max(max_pitch, abs(t.rotation.pitch))
        if step % 100 == 99:
            acc = imu.wait_for_data(2.0).as_imu()
            fix = gnss.wait_for_data(2.0).as_gnss()
            print("t", step * 0.05 + 0.05, "s  z", t.location.z, " speed", ego.get_velocity().length(),
                  " imu.az", acc.accelerometer.z, " lat", fix.latitude)
    print("height range", min_z, "..", max_z, "m, max pitch", max_pitch, "deg")
finally:
    tm.set_synchronous_mode(False)
    settings.synchronous_mode = False
    world.apply_settings(settings)
    client.apply_batch([carla.command.DestroyActor(i) for i in reversed(spawned)])
