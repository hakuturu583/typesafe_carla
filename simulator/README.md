# mini-carla

A CARLA-compatible traffic simulator without a renderer, written in Rust.
It speaks LibCarla's **ue58-dev** RPC and streaming protocols (and CARLA
1.0's and ue5-dev's world snapshot, `--carla-ref`), so
[typesafe_carla](../README.md) (built for `ue58-dev`, `TYPESAFE_CARLA_CARLA_REF=ue58-dev`)
connects to it exactly as to a CARLA server — and so does any other
LibCarla client of that branch.

In the spirit of Autoware's `simple_planning_simulator`: actors are
bounding boxes that move on the HD map's road surface. There is no physics
engine and no rendering; a vehicle's longitudinal dynamics are CARLA's Chaos
vehicle model reduced to one axis ([Vehicle dynamics](#vehicle-dynamics)).

| | |
|---|---|
| Map | OpenDRIVE, read with the [`xodr`](https://crates.io/crates/xodr) crate. Built-in `GridTown` (3x3 junctions, sidewalks, traffic lights, hills), CARLA's towns (`Town01_Opt` … `Town15`, downloaded once), content packs' maps, any `.xodr` file, a `--maps-dir`, or `client.generate_opendrive_world(xodr)` ([Maps](#maps)) |
| Height | Every vehicle and walker is draped on the road surface (elevation, superelevation, lane heights); vehicles pitch with the grade, and gravity acts along it |
| Vehicles | CARLA 1.0's powertrain and brakes per blueprint (torque curve, automatic gearbox, engine braking, brake torque, grip, drag) and a kinematic bicycle about the actor's origin ([Vehicle dynamics](#vehicle-dynamics)); `VehicleControl` and Ackermann control; lights, doors; `get_physics_control` returns CARLA 1.0's physics control of the blueprint (wheel `location`s in world metres, as CARLA 1.0 reports them). The blueprint library is CARLA 1.0's vehicles and pedestrians (`vehicle.mini.cooper`, `walker.pedestrian.0015` … `0052`), with the boxes CARLA reports; `--legacy-blueprints` adds the 0.9.x names |
| Props | CARLA ue58-dev's 83 `static.prop.*` blueprints (cones, barriers, warning signs, bins, …) with CARLA's attributes and each mesh's own bounding box, read from CARLA's content; a prop stays where it is put and stops a body that runs into it ([Props](#props)) |
| Crashes | Two bodies collide once their boxes overlap 0.08 m (a pedestrian 0.25 m), as CARLA 1.0 reports a collision once their meshes touch; they then go on as a perfectly inelastic crash leaves them (momentum kept) |
| Traffic Manager | Works unchanged (it runs in the client): lane following, traffic lights, collision avoidance |
| Walkers | `WalkerControl`, and server-side navigation for `controller.ai.walker` (start/go_to_location/set_max_speed/stop, random sidewalk destinations) |
| Traffic lights | From the map's signals (`1000001`), grouped per junction, cycling green → yellow → all-red; set state/times, freeze, reset, group queries; a vehicle reports the light whose trigger box its bounding box overlaps (`is_at_traffic_light`). The box is CARLA's (`UTrafficLightComponent::InitializeSign`): 3 m long, half the lane wide, centred 3 m of reference-line `s` before the signal (before the end of the lane into the junction for a signal in it), held within the lane. On a left-hand-traffic road, CARLA 1.0 and ue5-dev step by the lane's sign, which puts the box at the stop line, and ue58-dev steps against travel: `--carla-ref` (default `$TYPESAFE_CARLA_CARLA_REF`, else `ue58-dev`) picks which |
| Stop signs | From the map's signals (`206`), with CARLA's box (the traffic light's): a vehicle that enters it reads a red light (not at a traffic light) for 2 s, then green, so the Traffic Manager stops and goes on |
| Sensors | Bounding-box based: `sensor.other.collision`, `sensor.other.obstacle` (which does not see through a content pack's Autoware point cloud map: [The static background](#the-static-background-a-packs-point-cloud-map)), `sensor.other.gnss`, `sensor.other.imu`, `sensor.other.lane_invasion` (client-side). GNSS reads the map's `<geoReference>` and `<offset>` as LibCarla does (`GeoReferenceParser`, `geom::GeoProjection`): `tmerc` (with `+k`, `+x_0`, `+y_0`; not `+k_0`), `utm`, `merc` and `lcc` on the ellipsoid given, matching the client's `Map.transform_to_geolocation`. The refs differ, and `--carla-ref` picks which: ue58-dev and 1.0 negate CARLA's y into the northing, ue5-dev does not (its latitudes grow southwards), 1.0 negates it again before a UTM offset, and 0.10.0 adds metres to `+lat_0` / `+lon_0` on a scaled Mercator |
| Recorder | `start_recorder` writes CARLA 1.0's recorder files, and `show_recorder_file_info`, `show_recorder_collisions` and `show_recorder_actors_blocked` read them (and CARLA's) back as CARLA's text ([Recorder](#recorder)) |
| Not supported | Anything that needs rendering — cameras, LiDAR, radar, G-buffers, textures. Spawning a camera, LiDAR or radar fails, or, with `--rendering-sensors warn` (`MINI_CARLA_RENDERING_SENSORS=warn`), gives a warning and a sensor that never sends data ([Rendering sensors](#rendering-sensors)). Also the replayer (`replay_file`) |

## Vehicle dynamics

For each blueprint CARLA 1.0 has, mini-carla carries its physics control
(`data/carla-1.0-blueprints.json`, written by `tools/carla_blueprints.py`
from a running CARLA 1.0) and drives it with Chaos's equations
(`src/powertrain.rs`): engine torque = throttle² × the torque curve at the
engine speed, which follows the wheels' through the gear; an automatic
gearbox that shifts at the change-up/down speeds through neutral for the
gear change time (none above a two-wheeler's first gear, whose change-up
speed is its maximum); engine braking (engine speed × brake effect on every
driven wheel) with the throttle released; each wheel's brake torque, up to
the tyres' grip; the body's linear damping and aerodynamic drag. A vehicle
at rest pulls away only past 0.3 m/s² of drive (CARLA's cars do not creep
off at throttle 0.2). Measured against CARLA 1.0's step responses of
`vehicle.mini.cooper`, `vehicle.kia.niro`, `vehicle.kawasaki.ninja` and
`vehicle.gazelle.omafiets` (throttle, coasting and braking, on
EuroNcapTrack): within 1-3 km/h RMS.

The pedals and the steering act through Chaos's input rates, as CARLA's
vehicles do: the throttle and brake rise at 6/s and fall at 10/s, the
steering at 2.5/s and 5/s, the handbrake at 12/s, so a control takes two to
four ticks to take full effect (a step to full throttle or full brake from a
steady 40 km/h matches CARLA tick by tick to 0.02 m/s). A vehicle's reported
control carries its gearbox's gear (0 while it changes).

Steering is a kinematic bicycle about the actor's origin, with the
blueprint's wheelbase and rear axle (its wheels' positions), maximum
steering angle and steering curve; the wheels follow the rate-limited input
at once, linearly (CARLA 1.0's steering curve). A blueprint CARLA 1.0 lacks
(the 0.9.x names) keeps the generic model.

## Props

The library has every prop CARLA ue58-dev has: the 82 of its content's
`Config/PropParameters.json` (`static.prop.<name>`, as
`APropActorFactory` makes them, with `mesh_path`, `size`, `base_type`,
`subtype`, `role_name` = `prop` and the ROS 2 names) and
`static.prop.mesh`. Each prop's box is the one CARLA reports: its mesh's
bounds (`UStaticMesh` `ExtendedBounds`), which
`tools/carla_props_from_content.py` reads from the meshes in CARLA's
content repository (carla-content, branch `ue58-dev-carla`; the commit is
recorded in `data/carla-1.0-blueprints.json`'s `props_source`) and writes
into the data file's `props` section, in metres. Neither the meshes nor the
content are needed at run time. `tools/carla_blueprints.py --props` checks
the boxes against a running CARLA instead.

As CARLA spawns them, a prop:

- is spawned at the transform given, whatever it overlaps, and stays there:
  no gravity, no snapping to the road (a mesh's pivot is where its author
  put it, mostly at its base, so `z` on the road surface stands it on it);
- is an actor of the episode (`get_actors()`, `filter("static.prop.*")`,
  `bounding_box`, `get_transform`, `set_transform`, `destroy`), with the
  semantic tag of its mesh's folder (`ATagger::GetLabelByPath`: `Dynamic`
  for the cones and barriers);
- blocks vehicles and pedestrians: a body that runs into it stops against it
  (the prop does not move) and its collision sensor reports the prop. A
  prop whose top is no more than 0.15 m above a body's bottom (broken tiles,
  cans, garbage) is driven or stepped over, without a collision. A vehicle
  or pedestrian cannot be spawned into a prop;
- is seen by `sensor.other.obstacle` (not with `only_dynamics`);
- is in the per-tick world snapshot: its root is Movable. A
  `static.prop.mesh` without a `mass` has a Static root, so ue58-dev leaves
  it out of the snapshot and lists it in `get_static_actors` (CARLA 1.0's
  snapshot keeps it, `--carla-ref`).

`static.prop.mesh` needs a `mesh_path` (CARLA refuses an empty one); a mesh
that is one of the props' gets that prop's box, any other a 1 m cube (with a
warning), both times `scale`. `set_simulate_physics` and a `mass` do not
make a prop fall or roll.

## Running

```sh
cargo run --release -- --port 2000                   # asynchronous, real time
cargo run --release -- --sync --fixed-delta 0.05     # the client ticks
cargo run --release -- --map path/to/Town01.xodr
cargo run --release -- --maps-dir ~/maps             # load_world("Town01") finds ~/maps/Town01.xodr
cargo run --release -- --dump-map GridTown.xodr      # write the built-in map
cargo run --release -- --map Town10HD_Opt            # a CARLA town (its OpenDRIVE is downloaded once)
cargo run --release -- --packs-dir ~/carla-packs     # mount every content pack in ~/carla-packs
```

RPC listens on `--port`, the sensor/world streams on `--port + 1`.

## Maps

mini-carla runs a map's OpenDRIVE; nothing else of a CARLA map (meshes,
cooked content) is read. `client.load_world(name)` and `--map` find, in this
order:

1. `GridTown`, the built-in town, and `OpenDriveMap` (what
   `client.generate_opendrive_world(xodr)` sent);
2. a path to an `.xodr` file;
3. `<name>.xodr` in `--maps-dir`;
4. a map of a mounted **content pack**: the OpenDRIVE its `carla-pack.json`
   names for it (`maps[].xodr`, relative to the pack's `Content/`), loaded as
   the map's package (`/<Pack>/Maps/<Map>`);
5. one of **CARLA's towns**: `Town01_Opt` … `Town07_Opt`, `Town10HD_Opt`,
   `Town_C`, `Mine_01`, `Town11`, `Town12`, `Town13`, `Town15`.

`client.get_available_maps()` lists them all.

### CARLA's towns

CARLA keeps its towns' OpenDRIVE in its content repository (Bitbucket
[`carla-simulator/carla-content`](https://bitbucket.org/carla-simulator/carla-content),
Git LFS), not in carla-simulator/carla. mini-carla pins one commit of it
(`src/content.rs`, branch `ue58-dev-carla`) with each town's SHA-256, downloads
a town the first time it is loaded, verifies it, and caches it in
`$MINI_CARLA_CACHE_DIR` (default `$XDG_CACHE_HOME/mini-carla`, else
`~/.cache/mini-carla`). Downloads honour `HTTPS_PROXY` and use the system's
certificates (`SSL_CERT_FILE`). They range from 0.1 MB (`Mine_01`) to 89 MB
(`Town13`), so the first `load_world` of a large town takes a while; fetch them
ahead of time:

```sh
mini-carla --fetch-carla-maps Town10HD_Opt Town13   # or every town, without names
MINI_CARLA_OFFLINE=1 mini-carla --map Town13        # never download: the cache must have it
```

(`mini_carla.fetch_carla_maps("Town10HD_Opt")` from Python.)
`MINI_CARLA_CARLA_CONTENT_URL` replaces the base URL a town's path in that
repository (`Maps/OpenDrive/Town01_Opt.xodr`) is appended to, for a mirror.

### Content packs

A [CARLA content pack](https://github.com/carla-simulator/carla/blob/ue58-dev/Docs/content_authoring_packs.md)
is a folder holding `carla-pack.json`. mini-carla handles them as a CARLA
server does, reading only the manifest and each map's OpenDRIVE:

- at start it mounts every pack folder inside the directories of
  `--packs-dir DIR[;DIR...]` (CARLA's `-carla-packs=`) and `$CARLA_PACKS`;
- `client.mount_content_pack(path)` mounts the pack at `path` (the folder or
  its `carla-pack.json`) and returns its `ContentPackInfo`; it raises
  `RuntimeError` when there is no manifest, it is invalid, or a pack of the same
  name is mounted;
- `client.unmount_content_pack(name)` returns `True`, and raises when the pack
  is unknown or not mounted, or one of its maps is the current world;
- `client.get_content_packs()` lists every pack it knows, mounted or not.

So a pack deployed with carla-pack-registry (`carla-pack install --server`)
works unchanged. Base release, platform and the cooked containers are not
checked: a pack built for any CARLA release mounts. A map without an `xodr`
in the manifest cannot be loaded.

### The static background: a pack's point cloud map

mini-carla has no meshes, so buildings, walls and trees are not there -- except
for a content pack built for Autoware. Such a pack carries its map's Autoware
map directory (Lanelet2 map, `map_projector_info.yaml`, `pointcloud_map.pcd`)
and lists it in `Content/Config/roadgen_asset.json`, the map's `autoware`
format (`pointcloud_map` in its `files`, else `pointcloud_map.pcd` in its
folder), as roadgen's `carla_pack_assets` writes it; the pack is read when it
is mounted. Loading that map reads the point cloud (not again when the same
map is reloaded) as the map's **static background**. So does an `.xodr`
served from that Autoware map directory without mounting the pack -- a path
given to `load_world`, or a `--maps-dir` `<Name>.xodr` linked to it --
whose pack is found by walking up from where the file (the link followed)
lies: a pack roadgen wrote, its OpenDRIVE beside the Lanelet2 map, runs with
its background without being cooked for CARLA
(`src/occlusion.rs`), and `sensor.other.obstacle` does not see through it, as
CARLA's does not see through the meshes: an actor behind a building is not
detected. The point cloud is in the Autoware map frame, which is CARLA's with
y flipped when the map's projector is `Local` (`map_projector_info.yaml`, or
none). Another projector (MGRS, UTM) shifts the map by an offset mini-carla
does not know, so such a map has no background (with a message); a host that
knows the offset (autoware_carla_scenario) can still read it through Python.
Any other map, or a pack without one, has no background, and nothing changes.

The background is occupied voxels: the ground is the lowest point of each 4 m
cell, a point 0.5 m to 3 m above it occupies its 0.5 m voxel, and a group of
touching occupied cells smaller than 2 m (a pole, a post, a sign box, a tree
trunk) is dropped. A line of sight is blocked by an occupied voxel on it, but
for the metre next to either end. `PCD` files `DATA ascii` and `binary` are
read; `binary_compressed` is refused (the map loads without a background, with
a message).

The same model is in the wheel for Python (`mini_carla.occlusion`), for a host
that measures what a road user sees from the same point cloud --
autoware_carla_scenario's route search does, for its blind corners:

```python
from mini_carla.occlusion import Occlusion, autoware_pointcloud

pcd = autoware_pointcloud("TownPack/Content/HDMaps/Town/autoware/lanelet2_map.osm")
background = Occlusion.from_files([pcd])                # None: not a pack's Autoware map
background.visible((x, y, 1.2), [(tx, ty, 1.3)])        # [True] / [False], map frame
background.first_blocked((x, y, 1.2), (tx, ty, 1.3))    # metres to the first voxel, or None
```

## Python launcher

```sh
pip install mini-carla         # Linux x86_64 / aarch64 wheels
pip install ./simulator        # from a checkout: builds the wheel with maturin (needs cargo)
```

The wheel is a PyO3 extension (`pyext/`, `mini_carla._native`) holding the
whole simulator: the `mini-carla` command it installs is a Python script that
runs it in its process (`mini_carla._native.serve`), and `mini_carla.occlusion`
is the static background beside it.

Its version is typesafe-carla's: both are released together
(`tools/bump_version.py` sets them all).

```python
from mini_carla import Simulator

with Simulator(port=2000, sync=True, fixed_delta=0.05) as sim:
    ...   # run your typesafe_carla program against localhost:2000
```

`Simulator(port=0)` picks a free port pair. From a source checkout without
installing, `PYTHONPATH=simulator/python` works too: the launcher finds
`target/release/mini-carla`, or builds it with cargo. There is also a
command line:

```sh
python -m mini_carla --port 2000 --sync --fixed-delta 0.05
```

## With typesafe_carla

```sh
cmake -S . -B build-carla -DTSC_CARLA_GIT_REF=ue58-dev && cmake --build build-carla -j
export TYPESAFE_CARLA_LIB=$PWD/build-carla/libtypesafe_carla_ffi.so
uv run python examples/traffic.py
```

(With an installed wheel, `TYPESAFE_CARLA_CARLA_REF=ue58-dev` selects the
matching native library.)

## Rendering sensors

mini-carla cannot produce images, point clouds or radar returns. What
spawning a camera, LiDAR or radar does is set by `--rendering-sensors`
(default `$MINI_CARLA_RENDERING_SENSORS`, else `error`):

- `error`: the spawn fails, as before. A program that needs the data finds
  out at once.
- `warn`: the sensor is spawned, and mini-carla prints one warning per
  blueprint. The sensor can be attached, listened to, stopped and destroyed,
  but its callback is never called. A scenario that attaches a camera for
  recording or for an agent it does not use then runs on.

```sh
MINI_CARLA_RENDERING_SENSORS=warn mini-carla --sync --fixed-delta 0.05
```

The Python launcher passes its environment on, so the variable works with
`mini_carla.Simulator` too. G-buffers and textures are refused either way.

## Recorder

`client.start_recorder(name, additional_data)` records the episode to a file
in CARLA 1.0's format (`ACarlaRecorder`): the same header, packets and
records, byte for byte in layout, and in CARLA's units (centimetres,
`FQuat::Euler` rotations). A name without a directory goes in
`--recorder-dir` (default: the working directory), as CARLA puts it in its
`Saved` folder. A frame is written at the end of each tick, as CARLA writes
it after the world ticked.

Each frame holds what CARLA's does: actors created (every actor there is
when the recording starts, with their blueprint attributes), destroyed and
attached; the collisions a `sensor.other.collision` reports; door changes;
the positions of vehicles, walkers, walker controllers and the spectator;
traffic light states; vehicle controls, lights and wheels; walker speeds;
bike speeds; the weather (when the recording starts and when set). With
`additional_data`, also velocities, bounding boxes, trigger boxes, traffic
light times, the platform time and walker bones. Left out: scene lights
(mini-carla has none) and the vehicles' physics control, whose record is a
raw memory dump of LibCarla structs. Tyres report no rotation, as
`get_wheel_pitch_angle` does.

The three `show_recorder_*` queries are CARLA's (`CarlaRecorderQuery`),
text included: run on the same file, CARLA 1.0 and mini-carla answer the
same, byte for byte, except that mini-carla does not print the physics
control records in a CARLA file (`show_all`). CARLA's quirks are kept so
the text matches: a frame's duration is the next frame's (the last one's is
-1), `show_recorder_collisions` forgets the last actor created when one is
destroyed, and a file ending in a frame's end prints its blank line twice.

## How it is put together

- `src/rpc.rs` — rpclib's msgpack-rpc framing and every RPC function LibCarla's
  `client::detail::Client` calls (`Response<T>` / `Metadata` encodings).
- `src/stream.rs` — LibCarla's streaming protocol (stream id handshake,
  size-prefixed messages); the latest world snapshot is replayed to late
  subscribers so a synchronous `tick()` never waits for a missed frame.
- `src/world.rs` — actors, kinematics, traffic lights, sensors, and the
  per-frame `EpisodeStateSerializer` snapshot (whole states; traffic lights
  and signs are static actors served by `get_static_actors`, as ue58-dev
  expects).
- `src/odr.rs` — adapter over `xodr` (lane lookup, heights, signals, spawn
  points); `src/gridmap.rs` generates GridTown.
- `src/blueprints.rs` — the blueprint library (CARLA's boxes, physics
  control and props: `data/carla-1.0-blueprints.json`, written by
  `tools/carla_blueprints.py` and `tools/carla_props_from_content.py`).
- `src/recorder.rs` — CARLA's recorder files and their queries.
- `src/occlusion.rs` — the static background, from a content pack's Autoware
  point cloud map ([The static background](#the-static-background-a-packs-point-cloud-map)).
- `src/cli.rs` — the command line, which the executable (`src/main.rs`) and
  the Python extension (`pyext/`, `mini_carla._native.serve`) run.
- `src/lib.rs` — all of the above as the `mini_carla` library, which the
  executable serves and other hosts can drive directly.

```sh
cargo test --workspace
```

## As a library, and in the browser

The crate is a library (`mini_carla`) as well as the executable. Its world
runs without the server around it: `World::new(Arc::new(Streams::default()),
0, None, seed)`, a map from text (`World::load_opendrive`), `World::spawn`,
the server's actor commands by name (`rpc::actor_command`), `World::tick`,
and `OpenDrive::lane_outlines` to draw the roads.

It builds for WebAssembly with its default features off (the `fetch`
feature downloads CARLA's towns; its TLS stack does not build for
`wasm32-unknown-unknown`):

```toml
[dependencies]
mini-carla = { git = "https://github.com/hakuturu583/typesafe_carla", tag = "<release tag>", default-features = false }
```

```sh
cargo build --lib --no-default-features --target wasm32-unknown-unknown
```

There the wall clock does not advance: run the world synchronously
(`fixed_delta_seconds`). [`wasm/`](wasm/README.md) is `mini-carla-wasm`, a
wasm-bindgen API over it for JavaScript; CI builds both for wasm32 and runs
the bound module in Node, so a change that breaks either fails here.

## Compatibility

Against typesafe_carla's own server test suite (`tests/test_integration.py`,
written for a real CARLA server), built for `ue58-dev`: 14 of 25 programs
pass unchanged. Of the others, 10 stop at the first camera/LiDAR spawn or
recorder call (by design; counted before mini-carla had a recorder, and the
replayer is still refused), and `test_optional_none` walks `get_left_lane()`
from the first waypoint that has one, which on a two-way single-lane road
alternates between lanes 1 and -1 forever (LibCarla's `Map::GetLeft`); it
relies on a CARLA town's road order.

With the Traffic Manager driving 24 vehicles on GridTown for 60 s
(synchronous, 20 Hz), vehicles stay within 5 cm of the lane center on
average (0.7 m at most, in turns), stop at red lights and never enter a
junction on red.

## Speed

Synchronous mode, 0.05 s steps, on a 4-core cloud VM:

| | ms per tick | × real time |
|---|---|---|
| server alone, 36 vehicles + 25 walkers | 0.34 | ~150 |
| server alone, 300 vehicles + 200 walkers | 1.8 | ~28 |
| typesafe_carla client, 36 vehicles, own control | 0.67 | ~75 |
| typesafe_carla client, 36 vehicles under the Traffic Manager + 25 walkers | 2.2 | ~23 |

With the Traffic Manager, most of a tick is the TM itself (in the client).
`cargo test --release bench_tick -- --ignored --nocapture` measures the server.
