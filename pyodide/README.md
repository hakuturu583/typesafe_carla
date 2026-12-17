# typesafe_carla for Pyodide

`import typesafe_carla.carla as carla` in a browser (Pyodide), with the
production client underneath: LibCarla's own client and typesafe_carla's C
ABI shim, compiled with Emscripten, talking to a mini-carla linked into the
same WebAssembly module. The Python layer is the typed package itself
(`python/typesafe_carla/carla`, over the C ABI through ctypes), unchanged.

```
Python (Pyodide)   typesafe_carla.carla          python/typesafe_carla/carla (ctypes)
                        │
                        ▼
CPython extension  _native.cpython-314-wasm32-emscripten.so   (one side module)
  ext/_native.c         │  C ABI (native/include/typesafe_carla/ffi.h), unchanged
  native/src/*.cpp      ▼  the shim, unchanged
  LibCarla client       │  carla::client / road / opendrive / geom ..., unchanged
                        │    + pyodide/carla-patches (wasm32 widths, no threads)
                        │    + LIBCARLA_TM_SINGLE_THREADED (cmake/carla-patches/0004)
  transport/            ▼  carla/rpc/Client.h, carla/streaming/Client.h shadowed:
                        │    msgpack-rpc bytes and stream payloads, in-process
  simulator/capi (Rust) ▼  mc_inproc_call -> mini_carla::rpc::dispatch (the TCP
                             server's own function), Streams' in-process sinks
```

## Build

```sh
source <emsdk>/emsdk_env.sh            # Emscripten $EMSCRIPTEN_VERSION (versions.env)
rustup toolchain install 1.93.0 --target wasm32-unknown-emscripten
pyodide/build.sh                        # -> dist-pyodide/typesafe_carla-<v>-cp314-cp314-pyemscripten_2026_0_wasm32.whl
```

`build.sh` builds the CARLA ref `versions.env`'s `PYODIDE_CARLA_REF` names
(ue58-dev, the client autoware_carla_scenario runs mini-carla with;
`--carla-ref` another), and its in-process mini-carla starts its world laid out
for that ref (`MINI_CARLA_INPROC_REF`, the capi's `DEFAULT_CARLA_REF`), so a
run in Pyodide is the run natively on `mini-carla --carla-ref` that ref.
It fetches what the native build fetches: CARLA at the commit
`tools/resolve_carla_ref.sh` resolves, with `cmake/carla-patches` and
`pyodide/carla-patches`, and Boost, rpclib and Recast at the versions CARLA's
`CMake/Options.cmake` names, and pugixml at the release ue58-dev's
`CMake/Dependencies.cmake` names (up to 1.0 LibCarla vendors it; a clone of
its tag where archive downloads are blocked). Toolchain versions are `versions.env` (a Pyodide
release fixes its Emscripten, Python and wheel platform).

## Test

```sh
npm install pyodide@314.0.8
pip download --no-deps -d wheels typing_extensions    # no micropip network in Node
node pyodide/tests/smoke.mjs dist-pyodide/*.whl --with wheels/typing_extensions-*.whl
#   [--env NAME=VALUE]... [script.py]: another script (default: tests/slice.py)
python pyodide/tests/compare_native.py --wheel dist-pyodide/*.whl \
    --mini-carla simulator/target/release/mini-carla \
    --python <python with typesafe-carla> --node-modules node_modules \
    --with wheels/typing_extensions-*.whl [--fixture]
```

`compare_native.py` runs two scripts unchanged with both clients: natively
(the CPython package over TCP to a fresh `mini-carla --sync --fixed-delta
0.05`) and in Pyodide (in-process).

- `tests/slice.py`, the end-to-end slice: the results are equal, to the last
  bit.
- `tests/parity/trace.py`, the wide trace (every recorded section), compared
  by `tests/parity/compare.py --pyodide`. The comparison is exact except
  where the two builds differ by construction; each exception is listed in
  `compare.py` with why:
  - `UNORDERED`: lists LibCarla builds by iterating `std::unordered_map`s
    (topology, `generate_waypoints`, landmarks, crosswalks). Emscripten's
    libc++ and glibc's libstdc++ order buckets differently, so the same
    items come in another order: compared as multisets.
  - `LIBM_TOLERANCE`: floats derived from libm, in the simulated state of
    moving actors (vehicle and walker motion, sensor readings of a moving
    vehicle). mini-carla calls the C library's `sin`, `cos`, `atan2`, ...:
    glibc natively, musl in Emscripten, which round some results
    differently in the last bit. Allowed: 4 units in the last place of the
    value's precision (float32 for CARLA's float fields). Observed (CARLA
    1.0): at most 2 float32 ulps.
  Sensor messages are compared for the frames both runs received (natively
  a stream connects asynchronously, so the first frame varies).

`pyodide/tests/in_process.py` (run with `smoke.mjs`) checks the in-process
simulator below.

## The in-process simulator

There is no `mini-carla` process to launch in Pyodide. A launcher -- such
as autoware_carla_scenario's -- finds the in-process one through an entry
point, the only coupling between the two:

| | |
|---|---|
| entry point group | `autoware_carla_scenario.in_process_simulator` |
| name | `mini_carla` |
| object | `typesafe_carla.carla.in_process:InProcessSimulator` (a class; `InProcessSimulator(port=2000)`) |

It is registered in `pyproject.toml` and in the Pyodide wheel
(`build_wheel.py`, `entry_points.txt`). The contract:

```python
class InProcessSimulator(Protocol):
    def serve_map(self, name: str, xodr_path: str) -> None: ...
    def close(self) -> None: ...
```

- `serve_map(name, xodr_path)` offers the OpenDRIVE file `xodr_path` (a path
  on Pyodide's virtual file system) as the map `name` and loads it. The
  last component of `name` is the map's short name (`"Carla/Maps/Town01"`:
  `Town01`), as `load_world` and `get_available_maps` use it. Calling it
  again replaces the map (the previous map's actors are gone). A missing
  file raises `FileNotFoundError`, a file the server cannot load
  `CarlaError`.
- After `serve_map`, a plain `carla.Client(host, port)` in the same process
  connects to it, whatever the port. The world is synchronous
  (`fixed_delta_seconds` 0.05), as `mini-carla --sync`'s.
- `close()` stops serving and frees the server once no client holds it; a
  later client gets a fresh default world (GridTown). Closing again does
  nothing. It is also a context manager.
- Natively there is no in-process server: constructing it raises
  `CarlaError` (launch the executable instead).

Underneath are mini-carla's `mc_inproc_serve_map` and `mc_inproc_stop`
(`simulator/capi`).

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

Where LibCarla would wait for another thread, `pyodide/carla-patches/0002`
does the work inline:

- `wait_for_tick()`: an asynchronous world (which nothing ticks in real
  time) ticks once and the frame is delivered at once
  (`mc_inproc_await_tick`); a synchronous world, which only a client's
  `tick()` advances, raises the timeout the wait would end in, at once
  (natively it blocks until another client ticks).
- Traffic Manager: built with `LIBCARLA_TM_SINGLE_THREADED`
  (`cmake/carla-patches/0004`): no RPC server or client and no worker
  thread; the TM starts synchronous and `World.tick()` steps it. Its
  episode reset runs inline instead of on a reset thread.

## Known gaps

- Traffic Manager: asynchronous mode (`set_synchronous_mode(False)`) still
  starts a worker thread, which fails here. CARLA 0.10.0's TM steps on its
  worker thread even in synchronous mode, so a 0.10.0 build has no working
  TM (the release refs ue5-dev, ue58-dev and 1.0 do).
- V2X: CAM payloads are LibCarla structs copied as bytes, with `long`
  fields (32 bits on wasm32, 64 natively). mini-carla sends none; a payload
  from a 64-bit server would be misread.
- `carla/Version.h`: `build.sh` fetches a commit as the native build does,
  but applies the patches to the work tree first, so the string reads
  `1.0-<hash>-dirty` where the native one reads `1.0-<hash>`. Only the
  version-mismatch warning text differs; computing it before patching (as
  `cmake/FetchCarla.cmake` does) makes it equal.

## Python layer

`ctypes` works in Pyodide against this module, so the typed package --
`typesafe_carla.carla` over the C ABI through ctypes (`_loader.py` loads
`_native*.so` under Emscripten) -- runs unchanged. Its ctypes declarations
must match the C ABI's widths on wasm32 too (`size_t` and `long` are 32
bits there): `tests/test_ctypes_widths.py` checks every buffer the package
passes.
