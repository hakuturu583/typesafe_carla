# Issue #36 against a real CARLA server: the recorder and replayer with the
# official keywords, and the ue5-dev arguments. LibCarla 0.10.0 has none of
# replay_weather / offset / map_override / stop_replayer: their defaults work
# (the 0.10.0 call), another value raises CarlaError. The recording stays in
# the server's folder (the API cannot delete it); its name is fixed, so a
# rerun overwrites it.
#
# Named test_zz_* so that it runs last (test_integration.py runs the programs
# in sorted order): replaying changes the server for good. Each replay runs
# the server's Helper.RemoveStaticProps(), which destroys the movable static
# mesh actors of the map and never restores them, and the replayer's finish
# (ProcessReplayerFinish) re-enables physics on, and zeroes the controls of,
# every vehicle. Reload the map afterwards for a pristine world.
import os
import sys
import typesafe_carla.carla as carla

host = os.getenv("TSC_CARLA_HOST", "localhost")
port = int(os.getenv("TSC_CARLA_PORT", "2000"))
NAME = "tsc_issue36_test.log"

assert carla.backend() == "libcarla"
client = carla.Client(host, port)
client.set_timeout(30.0)
world = client.get_world()
sync = world.get_settings().synchronous_mode
old_libcarla = carla.libcarla_git_ref() == "0.10.0"
print("libcarla", carla.libcarla_git_ref(), "server", client.get_server_version())

def advance(n: int):
    for _ in range(n):
        if sync:
            world.tick()
        else:
            world.wait_for_tick()

def expect_unsupported(raised: bool, message: str):
    """Built against 0.10.0, a non-default value raises; ue5-dev takes it."""
    if old_libcarla:
        assert raised and "is not available in LibCarla 0.10.0" in message, message
    else:
        assert not raised, message

# --- Recorder (stop_replayer at its default: the 0.10.0 call) -------------------
text = ""
try:
    text = client.start_recorder(name=NAME, additional_data=False)
except carla.CarlaError as e:
    # ue5-dev's LibCarla sends the 3- and 8-argument RPCs even at the
    # defaults, which a 0.10.0 server does not bind (rpclib: "rpc_error").
    # The server is told apart by its V2X blueprints, not its version string
    # (ue5-dev servers also report "0.10.0"); against a ue5-dev server the
    # error is a real failure.
    old_server = len(world.get_blueprint_library().filter("sensor.other.v2x*")) == 0
    if old_libcarla or not old_server or "rpc_error" not in str(e):
        raise e
    print("skipped: the server does not bind ue5-dev's recorder RPCs:", str(e))
    print("OK")
    sys.exit(0)
print("recorder:", text)
assert NAME in text, text
try:
    advance(20)
finally:
    client.stop_recorder()

info = client.show_recorder_file_info(name=NAME, show_all=False)
print("recorder file:", info.split("\n")[0], "...", len(info), "bytes of info")
assert len(info) > 0
assert len(client.show_recorder_collisions(name=NAME, type1="v", type2="a")) > 0
assert len(client.show_recorder_actors_blocked(name=NAME, min_time=1.0, min_distance=1.0)) > 0

# A non-default stop_replayer.
raised, message = False, ""
try:
    client.start_recorder(name=NAME + ".kept", stop_replayer=False)
    client.stop_recorder()
except carla.CarlaError as e:
    print("stop_replayer=False:", str(e))
    raised, message = True, str(e)
expect_unsupported(raised, message)

# --- Replayer (the new arguments at their defaults: the 0.10.0 call) -------------
try:
    text = client.replay_file(name=NAME, time_start=0.0, duration=1.0, follow_id=0,
                              replay_sensors=False, replay_weather=False,
                              offset=carla.Transform(), map_override="")
    print("replay:", text)
    assert len(text) > 0
    advance(5)
finally:
    client.stop_replayer(keep_actors=False)
advance(2)

# A non-default replay_weather.
raised, message = False, ""
try:
    text = client.replay_file(name=NAME, time_start=0.0, duration=1.0, follow_id=0,
                              replay_weather=True)
    print("replay with weather:", text)
    advance(5)
except carla.CarlaError as e:
    print("replay_weather=True:", str(e))
    raised, message = True, str(e)
finally:
    client.stop_replayer(keep_actors=False)
expect_unsupported(raised, message)
advance(2)
print("OK")
