# typesafe_carla

Statically typed CARLA (UE5) client for Python: typed package
`typesafe_carla.carla` (`python/typesafe_carla/carla/`, `py.typed`) → ctypes →
C ABI (`native/include/typesafe_carla/ffi.h`) → C++ shim → LibCarla. Design:
`docs/design.md`. Status and milestones: `README.md`. Release process:
`docs/releasing.md`. Codon was removed in 1.0 (issue #147):
`docs/migration.md`.

## Commands

```sh
TSC_BACKEND=mock uv sync                                  # dev install
cmake -S . -B build -DTSC_BACKEND=mock && cmake --build build -j
ctest --test-dir build                                    # C ABI tests
uv run ruff check python && uv run ruff format --check python
uv run ty check                                           # strict type check of the package
uv run pytest                                             # type-check pass/fail, runtime, architecture
uv run python examples/connect.py
uv run python -m tools.bindgen generate                   # after editing bindings/*.yaml
uv run python -m tools.ffi_ctypes                         # after any ffi.h change: regenerates _ffi_c.py
uv run python -m tools.bindgen validate --build-dir build # spec vs LibCarla/mock headers (docs/bindgen.md)

# Real LibCarla (CARLA UE5; default ref ue5-dev). Slow first build.
cmake -S . -B build-carla -DTSC_CARLA_GIT_REF=ue5-dev && cmake --build build-carla -j
# add -DPREFER_CLONE=ON where GitHub archive downloads are blocked
```

## Rules

- No Codon, and the official `carla` package is never imported
  (`tests/test_architecture.py`). Every function is annotated (ruff `ANN`);
  `ty check` on the package must pass, and a public `Any` checks nothing for
  users. Silence ty only where it is wrong, with `# ty: ignore[<rule>]` and
  a comment saying why. Python 3.10 syntax (`typing_extensions` for newer
  names).
- C ABI: opaque refcounted handles, status codes + thread-local error,
  output pointers for structs, no exceptions across the boundary. Any ABI
  change bumps `TSC_ABI_VERSION_*` in both `ffi.h` and `_ffi.py`, and
  regenerates `_ffi_c.py` (`tools/ffi_ctypes.py`, needs libclang; never edit
  it by hand, it is excluded from ruff).
- New API needs a `tests/typecheck/pass` program and, where misuse is
  possible, a `tests/typecheck/fail` one; mark each expected ty diagnostic at
  the end of its line (`# E: invalid-argument-type`, several comma-separated).
  A pass program may expect only `deprecated`. Behaviour goes in a runtime
  test (`tests/unit/*.py`, run on the mock by `tests/test_runtime.py`); a
  program that must fail at run time goes in `tests/runtime_fail/` with an
  `# expect-error:` line (`# carla-ref: <ref>` to run it as that ref's
  library; `runtime_fail/strict/` runs with `TYPESAFE_CARLA_STRICT=1`).
- Python-API compatibility shortcuts (not statically checked): an Actor
  shortcut is a method of `Actor` decorated
  `@deprecated("Actor.<name> is a compatibility shortcut: ...", category=None)`
  (ty reports it; `--error deprecated` makes it an error), whose body first
  calls `compat_shortcut("Actor.<name>", "[tsc-compat] Actor.<name>...",
  "<instead>")` (`_strict.py`: a warning once, a `TypeError` with
  `TYPESAFE_CARLA_STRICT=1`), then converts with `as_*()`.
  `tests/test_architecture.py` checks every shortcut.
- A C function that only checks a handle, converts arguments and calls one
  LibCarla method belongs in `bindings/*.yaml` (generated), not hand-written.
  Never edit generated code (`native/src/generated/`, marked blocks in
  `ffi.h`, `_ffi_c.py`). A method that a supported LibCarla lacks gets
  `optional: {name: Class.python_name, missing_in: [<CARLA refs>]}`: the
  generated code calls it through `TSC_CALL_OPTIONAL` (TSC_ERROR where it is
  missing), and `validate` accepts it missing only on a libcarla build of a
  listed ref (never on the mock).
  Put argument validation and struct conversion in the type (`to_carla`
  overload or `check_*` helper in `internal.hpp`) so the function stays
  generatable. What stays hand-written and why: `docs/bindgen.md`.
- A new API parameter that takes a `Vector3D` or a `Location` is annotated
  `Vector3D` (a `Location` is one) and goes through `geometry._vector_arg` /
  `_location_arg` (`_vector_or` / `_location_or` if optional), which call
  `compat_shortcut` for a `Location` passed as a vector (or the reverse). ty
  cannot see that path, so it needs a `tests/runtime_fail/strict` case.
- The mock (`native/mock`) mirrors LibCarla UE5 (ue5-dev) signatures *and
  behaviour* (return values, empty results, exceptions), plus the ue58-dev
  additions (it has the union of the release refs' API, as `validate` needs);
  keep it in sync with any LibCarla API the shim starts using. Where 0.10.0 behaves differently,
  the shim maps both to one documented status.
- Releases build every CARLA ref in `tools/release_carla_refs.txt` (ue5-dev,
  the default, ue58-dev, and 1.0, the CARLA 1.0 release tag cut from
  ue58-dev, with its LibCarla API) into one wheel, a native library per ref
  (`_native/refs/<ref>/`, `TYPESAFE_CARLA_CARLA_REF`). The C ABI and Python
  API are their union: a LibCarla method only some refs have is `optional`
  with the others in `missing_in` (e.g. a ue58-dev-only method:
  `missing_in: ["0.10.0", "ue5-dev"]`; 1.0 has it, so it is not listed), and
  its Python method first calls
  `carla_api_missing_in("<optional name>", <the same refs>)` (`_carla_ref.py`):
  a `NotImplementedError` with the library of one of them. Say so in the
  docstring. `tests/test_architecture.py` checks the pairing; a
  `tests/runtime_fail` case uses a `# carla-ref: <ref>` line.
- LibCarla patches live in `cmake/carla-patches/*.patch` (applied by
  `cmake/FetchCarla.cmake` to the fetched sources, never to
  `TSC_CARLA_SOURCE_DIR`; README there). Each must apply to every ref in
  `tools/release_carla_refs.txt` (and `0.10.0`, which CI builds) or be in it
  already (applies in reverse: skipped), is proposed upstream, and is removed
  once every ref has the fix. Their patch id
  (`tools/carla_patches.py` = `tsc_carla_patch_id`) keys the fetch stamp, the
  LibCarla prebuilt's manifest and name, and `BUILD_INFO.json`.
- Versions: `python/typesafe_carla/__init__.py` and mini-carla's
  (`simulator/Cargo.toml`, its `Cargo.lock` entry,
  `simulator/python/mini_carla/__init__.py`) must agree; change them
  with `tools/bump_version.py`.

## Python layer notes

- Native memory is owned by `_ffi.Handle` objects, released when they are
  collected; zero-copy views (`raw_data`, `raw_data_ptr()`) keep their
  measurement alive.
- `ctypes` releases the GIL around every native call (`CDLL`);
  `TYPESAFE_CARLA_HOLD_GIL=1` loads with `PyDLL`. The callback thread
  (`_callbacks.py`) starts at the first callback registration
  (`TYPESAFE_CARLA_CALLBACK_THREAD=0`: dispatch points only); tests run
  with it off (`tests/conftest.py`).
- `TrafficLight` and `TrafficSign` stay siblings below `Actor`, as in the
  Codon releases (the official API derives one from the other).
