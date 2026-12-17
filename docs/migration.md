# Migrating to typesafe_carla 1.0: Codon removed

typesafe_carla 1.0 removes Codon (issue #147). Up to 0.x, typesafe_carla was a
Codon library: programs were compiled and type-checked by a bundled Codon
compiler (`typesafe-codon`), and `import typesafe_carla.carla` was that Codon
code compiled as a CPython extension. From 1.0 it is an ordinary, fully
annotated Python package (`py.typed`) over the same C ABI, checked by a
Python type checker such as [ty](https://github.com/astral-sh/ty). The C ABI,
the C++ shim, LibCarla, the CARLA refs and `TYPESAFE_CARLA_CARLA_REF` are
unchanged.

This is a breaking release: the pull request that makes it needs the
`release:major` label.

## What is gone

| Removed | Instead |
|---|---|
| Codon programs (`import typesafe_carla as carla`, `.codon` files) | Python programs: `import typesafe_carla.carla as carla` |
| `typesafe-codon run main.py` / `build -release` | `python main.py` |
| `typesafe-codon --strict`, `TYPESAFE_CARLA_STRICT=1` at compile time | `ty check --error deprecated` (static); `TYPESAFE_CARLA_STRICT=1` at run time |
| `typesafe-codon info` | `typesafe_carla.paths.native_info()`, `paths.carla_refs()`, `carla.libcarla_git_ref()` |
| `typesafe-codon pycarla`, the first-import build into `~/.cache/typesafe_carla/pycarla`, the prebuilt `typesafe_carla/carla/_prebuilt` | nothing to build: the package is pure Python over the native library |
| the `typesafe-carla-toolchain` distribution (the pinned Codon) | no compiler is needed; drop it from your dependencies |
| `CODON_PATH`, `TYPESAFE_CARLA_PYCARLA_DIR`, `TYPESAFE_CARLA_PYCARLA_BUILD` | not read any more |
| `TYPESAFE_CARLA_CHECK_REF` (the compile-time check of APIs a CARLA ref lacks) | a `NotImplementedError` at run time with that ref's library; each such method's docstring names the refs |
| `TSC_PYCARLA_REDIRECT` (the upstream test harness) | `TSC_UPSTREAM_REDIRECT` |
| the `codon` mode of `tools/upstream_tests.py` (`--mode codon`, `--mode all`) | `--mode cpython` (the default): the tests run unmodified under CPython |

## Porting a Codon program

Most Codon programs were already valid Python. Change the import and run it
with Python:

```diff
- import typesafe_carla as carla
+ import typesafe_carla.carla as carla
```

Then replace the Codon-only constructs:

- `List[int]()`, `Dict[str, int]()`: `[]`, `{}` (annotate if needed:
  `frames: list[int] = []`).
- `unwrap(x)`: narrow the `Optional` instead (`assert x is not None`, or
  `if x is not None:`). A type checker now narrows after an `is not None`
  check, which Codon did not.
- `image.raw_data_ptr()` returned a `Ptr[u8]`; it is now a `ctypes` `c_uint8`
  array over the same bytes. `raw_data` is a read-only `memoryview` (it was a
  `RawData` view), so `np.frombuffer(m.raw_data, dtype=np.uint8)` and
  `bytes(m.raw_data)` work directly; `m.raw_data.tobytes()` still works.
- Type annotations that used Codon types (`Ptr[...]`, `Static[...]`) are
  plain Python types now.

Run a type checker on the result:

```sh
uv add --dev ty
uv run ty check --error deprecated main.py
```

## Behaviour that changed

- **Static checking is the type checker's.** Wrong argument types, a method
  the actor kind does not have, a misspelt enumeration member, an unknown V2X
  dict key or an un-narrowed `Optional` are ty errors instead of compile
  errors. Python does not stop a program that has type errors from running:
  run the check in CI.
- **Compatibility shortcuts.** The `Actor` methods of other actor kinds
  (`world.get_actor(i).apply_control(...)`) are `@deprecated`: ty reports
  them (a warning, an error with `--error deprecated`), and they still warn
  once at run time. A `Location` passed as a `Vector3D`, or the reverse,
  type-checks; it warns at run time only. `TYPESAFE_CARLA_STRICT=1` makes
  every shortcut a `TypeError` at run time.
- **An API the loaded CARLA ref lacks** raises `NotImplementedError` (Codon:
  a compile error for that ref; the CPython package: `CarlaError`).
- **Callbacks run on the callback thread by default**, as in CARLA's Python
  API: it starts at the first `listen(callback)`, `listen_to_gbuffer` or
  `on_tick`. Codon programs had it off by default.
  `TYPESAFE_CARLA_CALLBACK_THREAD=0` restores the dispatch points
  (`World.tick()` & co.) until `carla.start_callback_thread()`.
- **Exceptions form a hierarchy.** `TimeoutError`, `ActorTypeError` and
  `VersionError` derive from `CarlaError`, which derives from
  `RuntimeError`; `except carla.CarlaError` catches them all (Codon could
  not).
- **Using a `None` lookup result** raises `AttributeError`, as in Python
  (Codon: `ValueError`, "optional unpack failed").
- **Enumerations are `IntEnum`s** (`IntFlag` for the bit flags).
  `str(member)` and f-strings still give the member's name (`"RL"`), as
  before and as in the official API (a format spec such as `:d` formats the
  value). A value outside the enumeration (`carla.VehicleDoor(4)`) now
  raises `ValueError`; Codon and the official API accepted it.
- **`==` between unrelated types** answers `False`, as in the official API
  (Codon: a compile error).
- **Vector variables rebind.** `loc = loc + offset` makes `loc` a `Vector3D`
  and `loc /= k` works, as in the official API (Codon: compile errors). Pass
  it where a `Location` is expected and it converts with a warning, as
  before.
- **`raw_data`** is a read-only `memoryview` of the measurement's buffer
  (Codon: a `RawData` view): writing through it raises `TypeError`, and
  unlike `RawData` it is not hashable.
- **`listen()` callbacks get the measurement's own class** (`Image`,
  `IMUMeasurement`, ...), as in the official API; Codon passed a
  `SensorData`. Every measurement class derives from `SensorData`, so
  `data.as_image()` keeps working, and a callback is still typed
  `Callable[[SensorData], object]`.
- **The GIL** is released around every native call (`ctypes`), as before
  with the CPython package; `TYPESAFE_CARLA_HOLD_GIL=1` still keeps it held.
  `attach_current_thread()` / `detach_current_thread()` do nothing.

## For contributors

- `codon/`, `toolchain/`, the launcher (`cli.py`, `toolchain.py`),
  `carla_build.py`, `pycarla/` and `tools/pycarla.py` are gone. The API is
  `python/typesafe_carla/carla/*.py`.
- `tests/compile/{pass,fail,strict_fail}` became `tests/typecheck/{pass,fail}`
  (ty, `# E: <rule>` markers), and Codon runtime tests became Python
  (`tests/unit`, `tests/runtime_fail`).
- The binding generator no longer emits Codon declarations;
  `tools/ffi_ctypes.py` generates the `ctypes` declarations (`_ffi_c.py`) from
  `ffi.h`.
- See `CLAUDE.md` for the rules that replaced the Codon ones.
