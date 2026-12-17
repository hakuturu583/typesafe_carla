# typesafe_carla for Pyodide

`import typesafe_carla.carla as carla` in a browser (Pyodide), with the
production client underneath: LibCarla's own client and typesafe_carla's C
ABI shim, compiled with Emscripten, talking to a mini-carla linked into the
same WebAssembly module. Status: **prototype** -- the native stack below the
Python layer is the production code; the Python layer is a stand-in for the
end-to-end slice (see "Python layer").

```
Python (Pyodide)   typesafe_carla.carla          prototype: python/carla_prototype.py
                        │                         target: pycarla's _runtime.py + _spec.json
                        ▼
CPython extension  _native.cpython-314-wasm32-emscripten.so   (one side module)
  ext/_native.c         │  C ABI (native/include/typesafe_carla/ffi.h), unchanged
  native/src/*.cpp      ▼  the shim, unchanged
  LibCarla client       │  carla::client / road / opendrive / geom ..., unchanged
                        │    + pyodide/carla-patches (wasm32: size_t is 32 bits)
  transport/            ▼  carla/rpc/Client.h, carla/streaming/Client.h shadowed:
                        │    msgpack-rpc bytes and stream payloads, in-process
  simulator/capi (Rust) ▼  mc_inproc_call -> mini_carla::rpc::dispatch (the TCP
                             server's own function), Streams' in-process sinks
```

## Build

```sh
source <emsdk>/emsdk_env.sh            # Emscripten $EMSCRIPTEN_VERSION (versions.env)
rustup toolchain install 1.93.0 --target wasm32-unknown-emscripten
pyodide/build.sh --carla-ref 1.0       # -> dist-pyodide/typesafe_carla-<v>-cp314-cp314-pyodide_2026_0_wasm32.whl
```

`build.sh` fetches what the native build fetches: CARLA at the commit
`tools/resolve_carla_ref.sh` resolves, with `cmake/carla-patches` and
`pyodide/carla-patches`, and Boost, rpclib and Recast at the versions CARLA's
`CMake/Options.cmake` names. Toolchain versions are `versions.env` (a Pyodide
release fixes its Emscripten, Python and wheel platform).

## Test

```sh
npm install pyodide@314.0.8
node pyodide/tests/smoke.mjs dist-pyodide/*.whl         # the slice, in Pyodide
python pyodide/tests/compare_native.py --wheel dist-pyodide/*.whl \
    --mini-carla simulator/target/release/mini-carla \
    --python <python with typesafe-carla> --node-modules node_modules
```

`tests/slice.py` is run unchanged by both clients: natively (the CPython
package over TCP to the `mini-carla` executable) and in Pyodide
(in-process). `compare_native.py` requires the two results to be equal; they
are, to the last bit (positions, waypoint `s`).

## The seam

LibCarla reaches the network in exactly two classes, and the build replaces
exactly those, by include-path shadowing (`transport/include` comes before
LibCarla's sources; no LibCarla file is edited for it):

- `carla::rpc::Client` (rpclib). The replacement encodes a call exactly as
  rpclib's `client::call` does (`[0, msgid, name, [Metadata, args...]]`),
  hands the bytes to `mc_inproc_call`, and decodes `[1, msgid, error,
  result]` as rpclib does (an error becomes `::rpc::rpc_error`). Only
  rpclib's msgpack headers, `rpc_error.cc` and its format library are built;
  its asio client is not.
- `carla::streaming::Client` (one asio TCP connection per stream). The
  replacement subscribes the stream id in the token to mini-carla's
  `Streams`, which gained in-process sinks next to TCP subscribers; the same
  `publish` feeds both.

There are no threads (Pyodide is single-threaded). A stream message
published during a call is queued and delivered when the call returns,
before its result reaches LibCarla. So `tick()` (`tick_cue`) returns with the
frame's snapshot already in the episode, which is what LibCarla's
`SynchronizeFrame` waits for; sensor data arrives the same way, and the shim
queues it for typesafe_carla's dispatch points as it does natively.

## Known gaps

- Traffic Manager: `TrafficManagerLocal` runs a worker thread and an rpclib
  server (`TrafficManagerServer`); neither exists here. The rpclib server and
  client symbols are left undefined (they abort if reached), so
  `set_autopilot` / `get_trafficmanager` fail. Needs a single-threaded TM
  mode (the synchronous-mode step run inline from `tick()`), proposed upstream
  or as a patch here.
- `wait_for_tick()` in synchronous mode waits for a tick no one else can
  make: it times out (natively it blocks until another client ticks).
- Asynchronous mode: nothing ticks the world in real time; the in-process
  world is synchronous (as `mini-carla-wasm`'s).
- Server lifecycle: every `Client(host, port)` reaches the in-process server
  for that port, made on first use with the executable's defaults
  (`mc_inproc_start` to choose map, seed, CARLA ref). The `mini_carla`
  launcher's Pyodide flavour should call it instead of spawning a process.
- `carla/Version.h`: `build.sh` fetches a commit as the native build does,
  but applies the wasm32 patch to the work tree first, so the string reads
  `1.0-<hash>-dirty` where the native one reads `1.0-<hash>`. Only the
  version-mismatch warning text differs; computing it before patching (as
  `cmake/FetchCarla.cmake` does) makes it equal.

## Python layer

Codon cannot target Pyodide: its LLVM is built for the host and NVPTX only,
and `--pyext` hard-codes a 64-bit CPython ABI (`PyObject` as `{i64, ptr}`),
while Pyodide is wasm32. So `_carla.so` -- the Codon library compiled as an
extension -- has no Pyodide build, and the production Python API (pycarla's
generated `_runtime.py` + `_spec.json` over `_carla`) needs another `_carla`.

`ctypes` works in Pyodide against this module (checked:
`ctypes.CDLL(_native.__file__).tsc_client_create(...)`), so the C ABI is
reachable from Python with the declarations `_ffi.codon` already has.
