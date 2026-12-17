# Issue #33 against a real CARLA server: Python API members found missing by
# the survey against CARLA 0.10.0.
from typing import Optional
from _support import unwrap
import os
import time
import typesafe_carla.carla as carla

host = os.getenv("TSC_CARLA_HOST", "localhost")
port = int(os.getenv("TSC_CARLA_PORT", "2000"))

assert carla.backend() == "libcarla"
client = carla.Client(host, port)
client.set_timeout(30.0)
world = client.get_world()
lib = world.get_blueprint_library()

spawned: list[carla.Actor] = []
# State this test changes, restored in `finally` even when an assertion fails.
original_weather = world.get_weather()
changed_light: Optional[carla.TrafficLight] = None
light_was_frozen = False
light_old_state = carla.TrafficLightState.Green
try:
    # Actor.get_world(): a World of the same episode.
    points = world.get_map().get_spawn_points()
    vehicle_bp = lib.filter("vehicle.*")[0]
    vehicle = None
    for p in points:
        vehicle = world.try_spawn_actor(vehicle_bp, p)
        if vehicle is not None:
            break
    assert vehicle is not None
    v = unwrap(vehicle)
    spawned.append(v)
    w = v.get_world()
    print("get_world", w.id, world.id)
    assert w.id == world.id
    assert w.get_map().name == world.get_map().name
    assert w.get_actor(v.id) is not None

    # TrafficLight.state.
    lights = [a.as_traffic_light() for a in world.get_actors().filter("traffic.traffic_light")]
    print("traffic lights", len(lights))
    if len(lights) > 0:
        light = lights[0]
        assert light.state == light.get_state()
        light_was_frozen = light.is_frozen()
        light_old_state = light.state
        changed_light = light
        light.freeze(True)
        light.set_state(carla.TrafficLightState.Red)
        # The state is read from the client snapshot, which can lag a frame.
        deadline = time.time() + 10.0
        while light.state != carla.TrafficLightState.Red and time.time() < deadline:
            world.wait_for_tick(10.0)
        print("state", light.state)
        assert light.state == carla.TrafficLightState.Red

    # ActorBlueprint len() / iteration, ActorAttribute.recommended_values.
    with_values = 0
    for bp in lib:
        attributes = [a for a in bp]
        assert len(attributes) == len(bp)
        for a in attributes:
            assert bp.has_attribute(a.id)
            assert bp.get_attribute(a.id).recommended_values == a.recommended_values
            assert str(bp.get_attribute(a.id)) == str(a)
            if len(a.recommended_values) > 0:
                with_values += 1
                if with_values <= 3:
                    print("recommended", bp.id, a.id, a.recommended_values)
                    matching = lib.filter_by_attribute(a.id, a.recommended_values[-1])
                    assert any(b.id == bp.id for b in matching)
    print("attributes with recommended values", with_values)
    assert with_values > 0

    # WeatherParameters presets applied with set_weather. CARLA 0.10.0 can
    # run without weather (is_weather_enabled() False): set_weather is then
    # ignored, as with the Python API.
    enabled = world.is_weather_enabled()
    print("weather enabled", enabled)
    for preset in [carla.WeatherParameters.HardRainNoon, carla.WeatherParameters.ClearSunset,
                   carla.WeatherParameters.WetCloudyNight]:
        world.set_weather(preset)
        world.wait_for_tick(10.0)
        got = world.get_weather()
        print("weather", got)
        if enabled:
            assert abs(got.precipitation - preset.precipitation) < 0.01
            assert abs(got.cloudiness - preset.cloudiness) < 0.01
            assert abs(got.sun_altitude_angle - preset.sun_altitude_angle) < 0.01

    # ServerSideSensor: ROS2 and G-buffer textures on an RGB camera.
    camera_bp = lib.find("sensor.camera.rgb")
    camera_bp.set_attribute("image_size_x", "64")
    camera_bp.set_attribute("image_size_y", "48")
    camera = world.spawn_actor(camera_bp, carla.Transform(carla.Location(0.0, 0.0, 2.0)),
                               attach_to=v).as_sensor()
    spawned.append(camera)
    # A server built without ROS2 accepts enable/disable and reports False.
    ros_before = camera.is_enabled_for_ros()
    camera.enable_for_ros()
    world.wait_for_tick(10.0)
    ros_enabled = camera.is_enabled_for_ros()
    camera.disable_for_ros()
    world.wait_for_tick(10.0)
    ros_after = camera.is_enabled_for_ros()
    print("ros", ros_before, ros_enabled, ros_after)
    assert not ros_after

    # G-buffer streaming is opt-in (TSC_TEST_GBUFFER=1). A server that cannot
    # stream G-buffers (CARLA 0.10.0) rejects the subscription only after the
    # client timeout and then crashes and restarts, breaking every test that
    # runs after this one. The server version cannot tell it apart: ue5-dev
    # servers also report "0.10.0".
    if os.getenv("TSC_TEST_GBUFFER", "") != "1":
        print("note: G-buffer checks skipped (set TSC_TEST_GBUFFER=1 against a "
              "server that streams G-buffers; a CARLA 0.10.0 server crashes)")
    else:
        depth = []
        camera.listen_to_gbuffer(carla.GBufferTextureID.SceneDepth,
                                 lambda d: depth.append(d.as_image().width))
        assert camera.is_listening_gbuffer(carla.GBufferTextureID.SceneDepth)
        assert not camera.is_listening_gbuffer(carla.GBufferTextureID.GBufferA)
        for _ in range(40):
            if len(depth) >= 2:
                break
            world.wait_for_tick(10.0)
            carla.dispatch_callbacks()
        print("gbuffer SceneDepth images", len(depth), depth[:2])
        assert len(depth) > 0, ("no G-buffer texture within 40 ticks: the server accepted "
                                "listen_to_gbuffer but sent nothing")
        assert all(w == 64 for w in depth)
        camera.stop_gbuffer(carla.GBufferTextureID.SceneDepth)
        assert not camera.is_listening_gbuffer(carla.GBufferTextureID.SceneDepth)
finally:
    for a in reversed(spawned):
        a.destroy()
    world.set_weather(original_weather)
    if changed_light is not None:
        restored = unwrap(changed_light)
        restored.set_state(light_old_state)
        restored.freeze(light_was_frozen)
print("OK")
