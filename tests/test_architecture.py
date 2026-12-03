"""Architecture rules that must hold for every change (design sections 3, 19)."""

from __future__ import annotations

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CODON_SOURCES = sorted((ROOT / "codon" / "typesafe_carla").glob("*.codon"))


def test_codon_sources_exist():
    assert (ROOT / "codon" / "typesafe_carla" / "__init__.codon") in CODON_SOURCES


def test_no_python_interop_in_core():
    """No CPython fallback: `from python import ...`, pyobj and @python are banned."""
    banned = re.compile(r"^\s*(from\s+python\s+import|import\s+python\b)|\bpyobj\b|@python\b",
                        re.MULTILINE)
    offenders = [p.name for p in CODON_SOURCES if banned.search(p.read_text())]
    assert not offenders, f"Python interop in core library: {offenders}"


def test_ffi_declarations_match_header():
    """Every function _ffi.codon imports is declared in ffi.h."""
    header = (ROOT / "native" / "include" / "typesafe_carla" / "ffi.h").read_text()
    declared = set(re.findall(r"\b(tsc_\w+)\s*\(", header))
    ffi = (ROOT / "codon" / "typesafe_carla" / "_ffi.codon").read_text()
    imported = set(re.findall(r"from C import LIB\.(tsc_\w+)\(", ffi))
    assert imported, "no C imports found"
    missing = imported - declared
    assert not missing, f"imported but not in ffi.h: {sorted(missing)}"


def test_ffi_structs_cross_by_pointer():
    """Codon passes an @tuple argument as separate scalars, which does not match
    the C calling convention for a struct passed by value. Structs cross as Ptr."""
    ffi = (ROOT / "codon" / "typesafe_carla" / "_ffi.codon").read_text()
    structs = set(re.findall(r"^@tuple\s*\nclass (\w+)", ffi, re.MULTILINE))
    assert "CColor" in structs
    offenders = []
    for name, args in re.findall(r"^from C import LIB\.(tsc_\w+)\(([^)]*)\)", ffi, re.MULTILINE):
        by_value = [a.strip() for a in args.split(",") if a.strip() in structs]
        if by_value:
            offenders.append((name, by_value))
    assert not offenders, f"structs passed by value across the C ABI: {offenders}"


def test_abi_version_matches_header():
    header = (ROOT / "native" / "include" / "typesafe_carla" / "ffi.h").read_text()
    ffi = (ROOT / "codon" / "typesafe_carla" / "_ffi.codon").read_text()
    for part in ("MAJOR", "MINOR"):
        h = re.search(rf"#define TSC_ABI_VERSION_{part} (\d+)", header).group(1)
        c = re.search(rf"^TSC_ABI_VERSION_{part} = (\d+)", ffi, re.MULTILINE).group(1)
        assert h == c, f"ABI {part}: ffi.h={h} _ffi.codon={c}"


def test_versions_agree():
    """One version for the Python package, the Codon module and CMake."""
    py = re.search(r'^__version__ = "(.+)"', (ROOT / "python" / "typesafe_carla" / "__init__.py")
                   .read_text(), re.MULTILINE).group(1)
    codon = re.search(r'^__version__ = "(.+)"', (ROOT / "codon" / "typesafe_carla" /
                                                  "__init__.codon").read_text(),
                      re.MULTILINE).group(1)
    assert py == codon
    # typesafe-carla-sim is released with the same version (tools/bump_version.py).
    from tools import bump_version
    assert bump_version.current_version(ROOT) == py


def test_toolchain_matches_supported_codon():
    from typesafe_carla import toolchain

    tc_pyproject = (ROOT / "toolchain" / "pyproject.toml").read_text()
    tc_version = re.search(r'^version = "(.+)"', tc_pyproject, re.MULTILINE).group(1)
    hook = (ROOT / "toolchain" / "hatch_build.py").read_text()
    codon = re.search(r'^CODON_VERSION = "(.+)"', hook, re.MULTILINE).group(1)
    package = (ROOT / "toolchain" / "src" / "typesafe_carla_toolchain" / "__init__.py").read_text()
    assert re.search(r'^CODON_VERSION = "(.+)"', package, re.MULTILINE).group(1) == codon
    assert tc_version.split(".post")[0] == codon
    assert toolchain.is_supported_version(codon)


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
    assert f.codon_params() == ["cobj", "cobj, int", "Ptr[cobj]"]
    shim = emit.shim(s)
    assert "return new_handle(__func__, out, [&] {" in shim
    assert "return new_or_null<tsc_waypoint>(map_of(map).GetWaypointXODR(" in shim
    # A handle input type (to_carla only) cannot make an output handle.
    (tmp_path / "types.yaml").write_text(
        "bad:\n  c: tsc_waypoint_t\n  handle: true\n  to_carla: \"waypoint_of({})\"\n")
    (tmp_path / "x.yaml").write_text(
        "class: carla::client::Map\nprefix: map\nself: {type: tsc_map_t, name: map, get: map_of}\n"
        "blocks:\n  x:\n    f: {call: F, out: bad}\n")
    import pytest
    with pytest.raises(spec.SpecError, match="no from_carla"):
        spec.load(tmp_path)


def actor_shortcuts() -> list[tuple[str, str, str, str]]:
    """(name, parameters, first statement, second statement) of each public
    method _actor_compat.codon adds to Actor (docstrings skipped)."""
    compat = (ROOT / "codon" / "typesafe_carla" / "_actor_compat.codon").read_text()
    actor_block = compat.split("@extend\nclass Actor:", 1)[1]
    methods = re.findall(r"^    def (\w+)\((.*?)\).*?:\n(?:        \"\"\"[\s\S]*?\"\"\"\n)?(.*)\n(.*)\n",
                         actor_block, re.MULTILINE)
    return [m for m in methods if not m[0].startswith("_")]


def test_actor_shortcuts_reject_subclasses_and_are_marked():
    """Every Actor compatibility shortcut is a compile error on typed subclasses,
    then a strict-mode error / warning through compat_shortcut.

    Subclasses inherit methods added to Actor; only a generic `self: S` lets
    _plain_actor_only() see the real static type and reject it.
    """
    shortcuts = actor_shortcuts()
    assert len(shortcuts) == 73  # 67 + Actor.send (issue #42) + 5 ue58-dev wheel methods
    for name, params, first, second in shortcuts:
        assert params.startswith("self: S") and "S: type" in params, name
        assert first.strip().startswith(f'_plain_actor_only(self, "{name}'), name
        assert second.strip().startswith(
            f'compat_shortcut("Actor.{name}", "[tsc-compat] Actor.{name}'), name


# Optional LibCarla methods whose Codon API calls them only for non-default
# arguments, a run-time choice: they stay CarlaError at run time.
_RUNTIME_ONLY_OPTIONALS = {
    "Client.start_recorder(stop_replayer=False)",
    "Client.replay_file(replay_weather, offset, map_override)",
}


def test_optional_methods_are_checked_against_the_carla_ref():
    """A method whose LibCarla call is `optional` (bindings/*.yaml) is a compile
    error when the program is built for a ref in its `missing_in`: its Codon
    method calls carla_api_missing_in with the same name and refs
    (_carla_ref.codon)."""
    from tools.bindgen import spec

    sources = "\n".join(p.read_text() for p in CODON_SOURCES)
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
    assert not missing, f"not in codon/typesafe_carla: {missing}"


# Issue #122: the native calls that wait for the server (or parse a map), and
# so release an embedding runtime's lock while they run (pycarla: the GIL; see
# codon/typesafe_carla/_blocking.codon). Adding one is a deliberate change.
BLOCKING_CALLS = {
    "tsc_world_tick", "tsc_world_wait_for_tick", "tsc_world_apply_settings_ext",
    "tsc_world_get_map", "tsc_world_get_static_actors", "tsc_tick_listener_wait_for_frame",
    "tsc_client_get_world", "tsc_client_load_world", "tsc_client_reload_world",
    "tsc_client_load_world_if_different", "tsc_client_generate_opendrive_world",
    "tsc_client_replay_file", "tsc_client_replay_file_ex", "tsc_client_apply_batch_sync",
    "tsc_sensor_wait_for_data",
}


def test_blocking_calls_bracket_only_the_native_call():
    """Each blocking call releases the lock for its native call alone: the next
    statement takes it back, before the status is checked (which may raise)
    and before anything else runs Codon code."""
    bracket = re.compile(
        r"^(?P<ind>\s*)blk = _blocking_begin\(\)[^\n]*\n"
        r"(?P=ind)rc = (?P<fn>tsc_\w+)\([^\n]*(?:\n(?P=ind) [^\n]*)*\)\n"
        r"(?P=ind)_blocking_end\(blk\)\n"
        # (a reference taken for the wait may be dropped first: native only)
        r"(?:(?P=ind)tsc_handle_release\(\w+\)\n)?"
        r"(?P=ind)_check\(rc\)\n", re.MULTILINE)
    found, stray = set(), []
    for p in CODON_SOURCES:
        text = p.read_text()
        calls = [m["fn"] for m in bracket.finditer(text)]
        found.update(calls)
        uses = re.findall(r"=\s*_blocking_begin\(\)", text)  # (not the definition)
        if len(uses) != len(calls):
            stray.append(p.name)
    assert not stray, f"_blocking_begin() not in the `blk = ...; rc = tsc_...(...); " \
                      f"_blocking_end(blk); _check(rc)` pattern: {stray}"
    assert found == BLOCKING_CALLS, (sorted(found - BLOCKING_CALLS), sorted(BLOCKING_CALLS - found))
