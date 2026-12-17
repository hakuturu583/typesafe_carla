# Sensor.listen(callback) on the mock backend (issue #11): callbacks run on the
# program's thread at tick / wait_for_tick / apply_batch_sync(do_tick) /
# dispatch_sensor_callbacks(), in arrival order, with an unbounded queue.
from ctypes import c_uint64
from typing import Optional
import typesafe_carla.carla as carla
import typesafe_carla.carla._ffi as ffi

client = carla.Client("localhost", 2000)
world = client.get_world()
vehicle = world.get_actors()[0].as_vehicle()
lib = world.get_blueprint_library()

cam_bp = lib.find("sensor.camera.rgb")
cam_bp.set_attribute("image_size_x", "8")
cam_bp.set_attribute("image_size_y", "4")

def raw_tick() -> int:
    """Ticks without dispatching callbacks (the C ABI directly)."""
    out = (c_uint64 * 1)()
    assert int(ffi.tsc_world_tick(world._h.ptr, 1.0, out)) == ffi.TSC_OK
    return int(out[0])

def spawn(bp: carla.ActorBlueprint) -> carla.Sensor:
    return world.spawn_actor(bp, carla.Transform(), attach_to=vehicle).as_sensor()

class Recorder:
    frames: list[int]

    def __init__(self):
        self.frames = []

    def on_data(self, data: carla.SensorData):
        self.frames.append(data.frame)

# Module-level function callback.
GNSS_ALTITUDES = []

def on_gnss(data: carla.SensorData):
    GNSS_ALTITUDES.append(data.as_gnss().altitude)

def test_callbacks_run_at_tick():
    camera = spawn(cam_bp)
    gnss = spawn(lib.find("sensor.other.gnss"))
    imu = spawn(lib.find("sensor.other.imu"))
    images = []
    order = []
    accel = []
    # A lambda capturing locals, a function, and a closure.
    camera.listen(lambda data: images.append(data.as_image().width))
    gnss.listen(on_gnss)

    def on_imu(data: carla.SensorData):
        accel.append(data.as_imu().accelerometer.z)
        order.append("imu")
    imu.listen(on_imu)
    assert camera.has_callback and gnss.has_callback and imu.has_callback
    assert camera.is_listening

    # Nothing runs until a dispatch point.
    assert carla.dispatch_sensor_callbacks() == 0
    world.tick()
    assert images == [8] and len(GNSS_ALTITUDES) == 1 and len(accel) == 1
    assert abs(accel[0] - 9.81) < 1e-4
    assert camera.pending_count == 0

    # Callback mode is exclusive: polling raises.
    raised = False
    try:
        camera.poll()
    except carla.CarlaError as e:
        raised = True
        assert "callback" in str(e)
    assert raised
    raised = False
    try:
        camera.wait_for_data(0.01)
    except carla.CarlaError:
        raised = True
    assert raised

    for s in (camera, gnss, imu):
        s.stop()
        assert not s.has_callback and not s.is_listening
    world.tick()
    assert len(images) == 1 and len(GNSS_ALTITUDES) == 1
    for s in (camera, gnss, imu):
        assert s.destroy()

def test_unbounded_queue_and_order():
    camera = spawn(cam_bp)
    rec = Recorder()
    camera.listen(rec.on_data)  # bound method; unbounded queue by default
    first = raw_tick()
    for _ in range(199):
        raw_tick()
    assert camera.pending_count == 200 and len(rec.frames) == 0
    assert carla.dispatch_sensor_callbacks() == 200
    assert rec.frames == list(range(first, first + 200))
    assert camera.dropped_count == 0 and camera.pending_count == 0

    # The other dispatch points.
    assert not world.get_settings().synchronous_mode
    world.wait_for_tick()
    assert len(rec.frames) == 201
    client.apply_batch_sync([], True)
    assert len(rec.frames) == 202
    client.apply_batch([], True)
    assert len(rec.frames) == 203
    client.apply_batch_sync([], False)
    assert len(rec.frames) == 203
    assert rec.frames[-1] == world.get_snapshot().frame
    assert camera.destroy()
    assert not camera.has_callback

def test_bounded_callback_queue():
    camera = spawn(cam_bp)
    rec = Recorder()
    nested = []

    def on_data(data: carla.SensorData):
        rec.on_data(data)
        # A dispatch inside a callback (also via tick) is a no-op.
        nested.append(carla.dispatch_sensor_callbacks())
    camera.listen(on_data, queue_size=2)
    for _ in range(5):
        last = raw_tick()
    assert camera.dropped_count == 3
    assert carla.dispatch_sensor_callbacks() == 2
    assert rec.frames == [last - 1, last] and nested == [0, 0]
    camera.stop()
    assert camera.destroy()

class Boom(Exception):
    def __init__(self, message: str = ""):
        super().__init__(message)

def test_exception_propagates():
    camera = spawn(cam_bp)
    calls = []

    def explode(data: carla.SensorData):
        calls.append(data.frame)
        if len(calls) == 1:
            raise Boom("first")
    camera.listen(explode)
    f1 = raw_tick()
    raised = False
    try:
        world.tick()  # the simulation advances, then the first callback raises
    except Boom:
        raised = True
    assert raised and calls == [f1]
    assert camera.pending_count == 1  # the tick's own frame stays queued
    # The dispatcher is usable again after the exception.
    assert carla.dispatch_sensor_callbacks() == 1
    assert calls == [f1, f1 + 1]

    # Measurements arriving after stop() are discarded.
    raw_tick()
    camera.stop()
    assert camera.pending_count == 0
    raw_tick()
    world.tick()
    assert len(calls) == 2
    assert camera.destroy()

def test_listen_modes():
    camera = spawn(cam_bp)
    count = []
    camera.listen(lambda data: count.append(1))
    # Listening again in polling mode unregisters the callback.
    camera.listen(4)
    assert not camera.has_callback
    world.tick()
    assert len(count) == 0
    assert camera.wait_for_data(1.0).frame == world.get_snapshot().frame
    # Polling mode with an unbounded queue.
    camera.listen(queue_size=0)
    for _ in range(100):
        world.tick()
    assert camera.pending_count == 100 and camera.dropped_count == 0
    # Invalid sizes.
    raised = False
    try:
        camera.listen(lambda data: count.append(1), -1)
    except carla.CarlaError:
        raised = True
    assert raised and not camera.has_callback
    raised = False
    try:
        camera.listen(4, queue_size=4)
    except carla.CarlaError:
        raised = True
    assert raised
    # A callback keeps the sensor alive without a user reference.
    def start():
        s = spawn(cam_bp)
        s.listen(lambda data: count.append(data.frame))
    start()
    world.tick()
    assert len(count) == 1
    camera.destroy()

def test_raising_callback_does_not_starve_others():
    a = spawn(lib.find("sensor.other.gnss"))
    b = spawn(lib.find("sensor.other.imu"))
    c = spawn(cam_bp)
    got_b = []
    got_c = []

    def bad(data: carla.SensorData):
        raise Boom(str(data.frame))

    def also_bad(data: carla.SensorData):
        got_c.append(data.frame)
        raise Boom("second")
    a.listen(bad)
    b.listen(lambda data: got_b.append(data.frame))
    c.listen(also_bad)
    errors = 0
    first: Optional[str] = None
    for i in range(10):
        try:
            f = world.tick()
        except Boom as e:
            errors += 1
            if i == 0:
                first = str(e)
    # Every tick raised the FIRST failing callback's exception; the other
    # sensors were still drained on every pass, and nothing piles up.
    assert errors == 10 and first is not None and first != "second"
    assert len(got_b) == 10 and len(got_c) == 10
    assert b.pending_count == 0 and c.pending_count == 0 and a.pending_count <= 1
    for s in (a, b, c):
        assert s.destroy()

def test_destroy_through_any_handle():
    # Through an Actor wrapper of the same handle.
    frames = []
    actor = world.spawn_actor(lib.find("sensor.other.gnss"), carla.Transform(), attach_to=vehicle)
    gnss = actor.as_sensor()
    gnss.listen(lambda data: frames.append(data.frame))
    raw_tick()
    cleanup = []
    cleanup.append(actor)
    for x in cleanup:
        assert x.destroy()
    assert not gnss.has_callback and gnss.pending_count == 0
    carla.dispatch_sensor_callbacks()
    assert len(frames) == 0

    # Through another handle (world.get_actor), and a Sensor typed as Actor.
    for how in range(2):
        s = spawn(cam_bp)
        s.listen(lambda data: frames.append(data.frame))
        raw_tick()
        if how == 0:
            other = world.get_actor(s.id)
            assert other is not None
            assert other.destroy()
        else:
            as_actor: carla.Actor = s
            assert as_actor.destroy()
        assert not s.has_callback
        world.tick()
        assert len(frames) == 0

    # Through batch DestroyActor, synchronous (on success) and asynchronous.
    s1 = spawn(cam_bp)
    s2 = spawn(cam_bp)
    s1.listen(lambda data: frames.append(data.frame))
    s2.listen(lambda data: frames.append(data.frame))
    raw_tick()
    responses = client.apply_batch_sync([carla.command.DestroyActor(s1.id)], True)
    assert not responses[0].has_error()
    assert not s1.has_callback and s2.has_callback
    assert len(frames) == 2  # s2 only: the tick's frame and the raw one
    client.apply_batch([carla.command.DestroyActor(s2.id)])
    assert not s2.has_callback
    world.tick()
    assert len(frames) == 2

    # A failing DestroyActor keeps the callback.
    s3 = spawn(cam_bp)
    s3.listen(lambda data: frames.append(data.frame))
    responses = client.apply_batch_sync([carla.command.DestroyActor(s1.id),
                                         carla.command.DestroyActor(s3.id)])
    assert responses[0].has_error() and not responses[1].has_error()
    assert not s3.has_callback

    # One callback per sensor actor: listening through another handle replaces it.
    s4 = spawn(cam_bp)
    s4.listen(lambda data: frames.append(-1))
    twin_actor = world.get_actor(s4.id)
    assert twin_actor is not None
    twin = twin_actor.as_sensor()
    twin.listen(lambda data: frames.append(data.frame))
    assert not s4.is_listening and twin.has_callback and s4.has_callback
    n = len(frames)
    world.tick()
    assert len(frames) == n + 1 and frames[-1] != -1
    s4.stop()  # stopping through any handle unregisters the callback
    assert not twin.has_callback and not twin.is_listening
    assert s4.destroy()

def test_callbacks_get_the_concrete_class():
    """As in the Python API, a callback gets an Image, a GnssMeasurement, ...:
    a SensorData subclass, so as_*() still works on it."""
    camera = spawn(cam_bp)
    gnss = spawn(lib.find("sensor.other.gnss"))
    imu = spawn(lib.find("sensor.other.imu"))
    got: dict[str, list[carla.SensorData]] = {"cam": [], "gnss": [], "imu": []}
    camera.listen(lambda data: got["cam"].append(data))
    gnss.listen(lambda data: got["gnss"].append(data))
    imu.listen(lambda data: got["imu"].append(data))
    world.tick()
    for s in (camera, gnss, imu):
        s.stop()
    image, fix, motion = got["cam"][0], got["gnss"][0], got["imu"][0]
    assert type(image) is carla.Image and type(fix) is carla.GnssMeasurement
    assert type(motion) is carla.IMUMeasurement
    assert isinstance(image, carla.SensorData) and image.type == carla.SensorDataType.Image
    assert image.width == 8 and image.as_image().width == 8 and len(image.raw_data) == 8 * 4 * 4
    assert fix.as_gnss().altitude == fix.altitude and fix.frame == motion.frame
    for s in (camera, gnss, imu):
        assert s.destroy()

test_callbacks_run_at_tick()
test_callbacks_get_the_concrete_class()
test_unbounded_queue_and_order()
test_bounded_callback_queue()
test_exception_propagates()
test_listen_modes()
test_raising_callback_does_not_starve_others()
test_destroy_through_any_handle()
print("OK")
