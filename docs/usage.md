# Using typesafe_carla in your project

## Install

```toml
# pyproject.toml of your application
[project]
name = "my-carla-project"
version = "0.1.0"
requires-python = ">=3.10"
dependencies = ["typesafe-carla==1.*"]

[dependency-groups]
dev = ["ty"]
```

```sh
uv sync                                    # installs typesafe-carla (typed package + native libraries)
uv run python main.py                      # run
uv run ty check --error deprecated main.py # check before running (see "Checking programs")
```

You don't need:
- a compiler (the wheel carries the native libraries; nothing is built at
  install or import time);
- a LibCarla installation;
- the CARLA Python package (`typesafe_carla.carla` does not take the `carla`
  import name, so the two can be installed side by side).

`typesafe_carla.paths.native_info()` shows the native library in use, its
backend and its CARLA ref and commit.

Earlier releases (0.x) were a Codon library run with `typesafe-codon`; see
[migration.md](migration.md).

## Which CARLA

Use a client built from the same CARLA branch as your server: the RPC
messages differ between branches (for example, `EpisodeSettings` gained a
field in `ue58-dev`), so a mismatched client fails on such calls.

`ue58-dev` also shrank the world snapshot the server sends on every tick: it
leaves out the actors that cannot move (static props, traffic signs and
lights) and the AI walker controllers that are where their walker is, and
sends a traffic light's state as a compact record. LibCarla puts the pieces
back, so `get_actors()`, `get_actor()`, `is_alive`, `get_transform()` and the
semantic tags are unchanged -- but `world.get_snapshot()` and `on_tick()` list
the remaining actors alone, and the others come from
`world.get_static_actors()`, which that ref alone has. The same change dropped
the vehicle failure state from the records: `Vehicle.get_failure_state()`
raises `NotImplementedError` with `ue58-dev`, and works on every other ref.

The published wheel contains LibCarla built from each CARLA UE5 ref listed in
[`tools/release_carla_refs.txt`](../tools/release_carla_refs.txt): `ue5-dev`
(the default), `ue58-dev`, and `1.0`, the CARLA 1.0 release tag (cut from
`ue58-dev`, with its API: for a CARLA 1.0 release server). Select one with
`TYPESAFE_CARLA_CARLA_REF`:

```sh
TYPESAFE_CARLA_CARLA_REF=1.0 python main.py
TYPESAFE_CARLA_CARLA_REF=ue58-dev python main.py
```

`typesafe_carla.paths.carla_refs()` lists the refs the installation has, and
`carla.libcarla_git_ref()` / `carla.libcarla_git_commit()` the selected one.
The Python API is the same for every ref (the union of their APIs). Calling
a method that the loaded ref's LibCarla lacks raises `NotImplementedError`,
e.g. with `0.10.0`:

```
NotImplementedError: DebugHelper.clear_debug_shape is not in LibCarla 0.10.0: use a native library built for another CARLA ref (TYPESAFE_CARLA_CARLA_REF)
```

The docstrings of such methods name the refs that lack them. With a library
of a ref the package does not know (a commit SHA, a newer branch) and with
the mock backend, such a call reaches the C ABI, which raises `CarlaError`
where the method is missing.

To build a client for another ref (for example `0.10.0` for a CARLA 0.10.0
server), have uv build typesafe-carla from its source distribution:

```toml
[tool.uv]
no-binary-package = ["typesafe-carla"]
```

```sh
CARLA_GIT_REF=0.10.0 uv sync --reinstall-package typesafe-carla
```

`--reinstall-package` forces a rebuild: uv's build cache does not know about
`CARLA_GIT_REF`. The build fetches CARLA and compiles LibCarla and the C ABI
shim, so it needs git, a C++20 compiler, network access to GitHub and some
time. CMake is installed automatically if the system one is older than 3.27.2.

## Writing programs

Programs are plain Python with the CARLA Python API's names, and checked
conversions where the Python API relies on dynamic typing:

```python
import typesafe_carla.carla as carla

client = carla.Client("localhost", 2000)
world = client.get_world()
bp = world.get_blueprint_library().find("vehicle.lincoln.mkz")
vehicle = world.spawn_actor(bp, world.get_map().get_spawn_points()[0]).as_vehicle()
vehicle.apply_control(carla.VehicleControl(throttle=0.5))

camera = world.spawn_actor(world.get_blueprint_library().find("sensor.camera.rgb"),
                           carla.Transform(carla.Location(1.5, 0.0, 2.0)),
                           attach_to=vehicle).as_sensor()
camera.listen()
data = camera.wait_for_data(5.0)   # polling mode
assert data is not None
image = data.as_image()

# Or a callback, as in the Python API. It runs on the callback thread, which
# starts at the first registration, as soon as the data arrives
# (TYPESAFE_CARLA_CALLBACK_THREAD=0: inside world.tick() / wait_for_tick(), or
# when the program calls carla.dispatch_sensor_callbacks()).
frames: list[int] = []
camera.listen(lambda data: frames.append(data.as_image().frame))
```

Python-API code that calls subclass methods on whatever `get_actor` returns
also works: `world.get_actor(i).apply_control(...)` converts at run time and
raises `ActorTypeError` if the actor is not a vehicle. Such shortcuts are not
statically checked for the actor kind, so they are declared `@deprecated`:
a type checker reports each one, and the program warns the first time it
takes one (`TYPESAFE_CARLA_COMPAT_WARNINGS=0` silences that). With
`TYPESAFE_CARLA_STRICT=1` they raise `TypeError`.

## Checking programs

The package is fully annotated (`py.typed`), so any type checker reads it.
With [ty](https://github.com/astral-sh/ty), make the `deprecated` rule an
error so the compatibility shortcuts fail the check too:

```sh
uv run ty check --error deprecated main.py
```

or in `pyproject.toml`:

```toml
[tool.ty.rules]
deprecated = "error"
```

A mistake such as `vehicle.apply_control(carla.Transform())` is then reported
before the program runs:

```
error[invalid-argument-type]: Argument to bound method `Vehicle.apply_control` is incorrect
  Expected `VehicleControl`, found `Transform`
```

Lookups that can miss return `Optional[...]`, `None` in the same cases as the
Python API; narrow them before use, as a type checker asks:

```python
actor = world.get_actor(actor_id)
if actor is None:
    print("no such actor")
wp = world.get_map().get_waypoint(location)
left = wp.get_left_lane() if wp is not None else None
if left is not None:
    print(left.lane_id)
```

As in the Python API, `Location` derives from `Vector3D`: it has `length()`,
`dot()`, `cross()`, `make_unit_vector()`, `distance_2d()` and the rest, and
its arithmetic is Vector3D's: `Location - Location` is a `Vector3D`, as in the
CARLA 0.10.0 Python API. A `Location` is accepted where the API
takes a `Vector3D` (a velocity, force, impulse or direction), but the program
prints a one-time warning, because a position passed as a velocity is usually
a mistake. A type checker does not report it (a `Location` is a `Vector3D`).
A displacement is already a `Vector3D`; convert a `Location` explicitly to
keep the program warning-free:

```python
vehicle.set_target_velocity(target - vehicle.get_location())   # Vector3D: fine
vehicle.set_target_velocity(target)                             # Location: warns
vehicle.set_target_velocity(target.as_vector())                 # explicit: fine
```

The reverse also holds, as in the Python API: a `Vector3D` (for example
`loc + offset`) is accepted where the API takes a `Location` (`Transform`,
`set_location`, `get_waypoint`, the debug drawing functions, ...), with the
same kind of warning. Convert it with `carla.Location(v)` to keep the program
warning-free:

```python
carla.Transform(carla.Location(spawn.location + offset), spawn.rotation)
```

Field setters convert as the API parameters do, with the same warning:
`t.location = loc + offset` and `t.location /= k` store a `Location`, as in
the Python API. `loc += offset`, `loc -= offset` and `loc *= k` update `loc`
in place and keep it a `Location`; `loc = loc + offset` and `loc /= k` make
`loc` a `Vector3D`, as in the Python API. Keep a vector and convert at the
end:

```python
pos = actor.get_location().as_vector()
for step in range(10):
    pos += offset
actor.set_location(carla.Location(pos))
```

As with the other compatibility paths, `TYPESAFE_CARLA_COMPAT_WARNINGS=0`
silences the warnings and `TYPESAFE_CARLA_STRICT=1` turns them into
`TypeError`s.

The README lists the remaining differences from the CARLA Python API.
