# mini-carla-wasm

mini-carla's world in a browser (or Node): a [wasm-bindgen](https://github.com/rustwasm/wasm-bindgen)
API over the `mini_carla` library. No server, sockets or threads -- spawning
goes through `World::spawn` and every actor command through
`rpc::actor_command`, the same code the `mini-carla` executable runs for a
CARLA client. Its version is mini-carla's (`tools/bump_version.py`).

```sh
rustup target add wasm32-unknown-unknown
cargo build -p mini-carla-wasm --release --target wasm32-unknown-unknown
# The CLI must match the wasm-bindgen version in Cargo.lock.
cargo install wasm-bindgen-cli --version <that version> --locked
wasm-bindgen --target web --out-dir pkg target/wasm32-unknown-unknown/release/mini_carla_wasm.wasm
```

```js
import init, { MiniCarla } from "./pkg/mini_carla_wasm.js";
await init();
const sim = new MiniCarla(1n);            // GridTown, synchronous, 0.05 s a tick
sim.load_opendrive(await (await fetch("map.xodr")).text());
const [at] = JSON.parse(sim.spawn_points());
const ego = sim.spawn("vehicle.mini.cooper", JSON.stringify(at), '{"role_name": "hero"}');
sim.apply_vehicle_control(ego, JSON.stringify({ throttle: 0.5, steer: 0.0 }));
for (let i = 0; i < 20; i++) sim.tick();
const actors = JSON.parse(sim.actors());   // location, rotation, velocity, speed, extent, ...
const lanes = JSON.parse(sim.lane_outlines(2.0)); // centre and edges of every lane
```

Values cross as JSON strings, in CARLA's coordinates (left-handed, metres,
degrees). `call(method, argsJson)` reaches any other RPC method of the
server, with its msgpack arguments written as JSON.

What differs from the executable: nothing is downloaded (give the map as
OpenDRIVE text, or use the built-in `GridTown`), there is no wall clock (the
world always runs synchronously; the snapshot's platform time reads zero),
and there are no streams (sensors spawn but nobody can subscribe).

A Rust host that embeds the world in its own WebAssembly module (one
wasm-bindgen module per page is simplest) can depend on `mini-carla` with
`default-features = false` directly instead, or use `MiniCarla::world_mut`.

`tests/smoke.cjs` runs the module bound for Node, as CI does.
