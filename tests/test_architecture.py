"""Architecture rules that must hold for every change (design sections 3, 19)."""

from __future__ import annotations

import ast
import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
PACKAGE = ROOT / "python" / "typesafe_carla" / "carla"
SOURCES = sorted(PACKAGE.glob("*.py"))
HEADER = ROOT / "native" / "include" / "typesafe_carla" / "ffi.h"


def test_package_is_typed():
    """The package ships its inline types (PEP 561): no stubs to keep in step."""
    assert (PACKAGE / "__init__.py") in SOURCES
    assert (PACKAGE / "py.typed").is_file()
    assert (PACKAGE.parent / "py.typed").is_file()


def test_no_carla_import():
    """The package never imports CARLA's own Python module."""
    banned = re.compile(r"^\s*(import\s+carla\b|from\s+carla\b)", re.MULTILINE)
    offenders = [p.name for p in SOURCES if banned.search(p.read_text())]
    assert not offenders, offenders


def test_ffi_ctypes_up_to_date():
    """_ffi_c.py is generated from ffi.h (`python -m tools.ffi_ctypes`)."""
    pytest.importorskip("clang.cindex")
    from tools import ffi_ctypes

    assert ffi_ctypes.main(["--check"]) == 0, "run `uv run python -m tools.ffi_ctypes`"


def test_abi_version_matches_header():
    header = HEADER.read_text()
    ffi = (PACKAGE / "_ffi.py").read_text()
    for part in ("MAJOR", "MINOR"):
        h = re.search(rf"#define TSC_ABI_VERSION_{part} (\d+)", header).group(1)
        c = re.search(rf"^TSC_ABI_VERSION_{part} = (\d+)", ffi, re.MULTILINE).group(1)
        assert h == c, f"ABI {part}: ffi.h={h} _ffi.py={c}"


def test_versions_agree():
    """One version for the Python package, CMake and mini-carla (tools/bump_version.py)."""
    py = re.search(r'^__version__ = "(.+)"', (ROOT / "python" / "typesafe_carla" / "__init__.py")
                   .read_text(), re.MULTILINE).group(1)
    from tools import bump_version
    assert bump_version.current_version(ROOT) == py


def test_generated_bindings_up_to_date():
    """The code generated from bindings/*.yaml matches the spec
    (regenerate with `uv run python -m tools.bindgen generate`)."""
    from tools.bindgen import emit, spec

    stale = [str(path.relative_to(ROOT)) for path in emit.stale(spec.load())]
    assert not stale, f"out of date: {stale}; run `{emit.REGENERATE}`"


def test_generated_functions_are_not_hand_written():
    """A generated function has exactly one definition: the generated one."""
    from tools.bindgen import spec

    names = {f.name for f in spec.load().generated()}
    hand_written = ROOT / "native" / "src"
    duplicates = [f"{p.name}: {name}" for p in hand_written.glob("*.cpp")
                  for name in re.findall(r"^(?:tsc_status_t|size_t) (tsc_\w+)\(", p.read_text(),
                                         re.MULTILINE)
                  if name in names]
    assert not duplicates, duplicates


def test_bindgen_handle_outputs_and_multi_parameter_inputs(tmp_path):
    """Generator extensions (issue #22): a handle output is made inside
    new_handle (so *out is NULL on failure) and crosses as `T **out`; an input
    type with a c_param template (string_in) expands to several C parameters."""
    from tools.bindgen import emit, spec

    s = spec.load()
    by_name = {f.name: f for f in s.functions}
    f = by_name["tsc_map_get_landmarks_from_id"]
    assert f.c_params() == ["const tsc_map_t *map", "const char *opendrive_id, size_t opendrive_id_len",
                            "tsc_landmark_list_t **out"]
    shim = emit.shim(s)
    assert "return new_handle(__func__, out, [&] {" in shim
    assert "return new_or_null<tsc_waypoint>(map_of(map).GetWaypointXODR(" in shim
    # A handle input type (to_carla only) cannot make an output handle.
    (tmp_path / "types.yaml").write_text(
        "bad:\n  c: tsc_waypoint_t\n  handle: true\n  to_carla: \"waypoint_of({})\"\n")
    (tmp_path / "x.yaml").write_text(
        "class: carla::client::Map\nprefix: map\nself: {type: tsc_map_t, name: map, get: map_of}\n"
        "blocks:\n  x:\n    f: {call: F, out: bad}\n")
    with pytest.raises(spec.SpecError, match="no from_carla"):
        spec.load(tmp_path)


def _actor_class() -> ast.ClassDef:
    tree = ast.parse((PACKAGE / "actor.py").read_text())
    return next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "Actor")


def _is_deprecated(fn: ast.FunctionDef) -> bool:
    return any(isinstance(d, ast.Call) and getattr(d.func, "id", None) == "deprecated"
               for d in fn.decorator_list)


def test_actor_shortcuts_are_deprecated_and_marked():
    """Every Actor compatibility shortcut is `@deprecated` (a type error with
    ty's `deprecated` rule as an error), with category=None, and calls
    compat_shortcut("Actor.<name>", "[tsc-compat] Actor.<name>...") before
    anything else that may fail (a warning at run time, an error with
    TYPESAFE_CARLA_STRICT=1)."""
    shortcuts = [n for n in _actor_class().body
                 if isinstance(n, ast.FunctionDef) and _is_deprecated(n)]
    assert len(shortcuts) == 72
    for fn in shortcuts:
        decorator = next(d for d in fn.decorator_list if isinstance(d, ast.Call))
        assert any(k.arg == "category" and isinstance(k.value, ast.Constant) and k.value.value is None
                   for k in decorator.keywords), fn.name
        calls = [c for c in ast.walk(fn) if isinstance(c, ast.Call)
                 and getattr(c.func, "id", None) == "compat_shortcut"]
        assert calls, fn.name
        for call in calls:
            name, what = (a.value for a in call.args[:2])  # type: ignore[attr-defined]
            assert name == f"Actor.{fn.name}", fn.name
            assert what.startswith(f"[tsc-compat] Actor.{fn.name}"), fn.name


# Optional LibCarla methods whose Python API calls them only for non-default
# arguments, a run-time choice: they stay CarlaError at run time.
_RUNTIME_ONLY_OPTIONALS = {
    "Client.start_recorder(stop_replayer=False)",
    "Client.replay_file(replay_weather, offset, map_override)",
}


def test_optional_methods_are_checked_against_the_carla_ref():
    """A method whose LibCarla call is `optional` (bindings/*.yaml) raises
    NotImplementedError with a library built for a ref in its `missing_in`:
    its Python method calls carla_api_missing_in with the same name and refs
    (_carla_ref.py)."""
    from tools.bindgen import spec

    sources = "\n".join(p.read_text() for p in SOURCES)
    optionals = {f.optional: f.missing_in for f in spec.load().generated() if f.optional}
    assert optionals.keys() >= _RUNTIME_ONLY_OPTIONALS
    missing = []
    for name, refs in sorted(optionals.items()):
        if name in _RUNTIME_ONLY_OPTIONALS:
            continue
        assert len(refs) <= 3, f"{name}: carla_api_missing_in takes up to 3 refs"
        call = f'carla_api_missing_in("{name}", ' + ", ".join(f'"{r}"' for r in refs) + ")"
        if call not in sources:
            missing.append(call)
    assert not missing, f"not in python/typesafe_carla/carla: {missing}"
