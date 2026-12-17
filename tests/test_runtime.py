"""Runtime tests: the programs in tests/unit, the examples, and the run-time
checks no type checker makes (tests/runtime_fail), against the mock backend.

Each unit program asserts its own expectations and prints OK. They need the
mock backend's in-memory server; with the real LibCarla backend they are
skipped (the CARLA integration suite covers that case).
"""

from __future__ import annotations

import json
import re
from pathlib import Path

import pytest

TESTS = Path(__file__).resolve().parent
UNIT = sorted((TESTS / "unit").glob("test_*.py"))
COMPAT = TESTS / "unit" / "compat"
RUNTIME_FAIL = sorted((TESTS / "runtime_fail").rglob("*.py"))
EXAMPLES = TESTS.parent / "examples"
_WARNING = "typesafe_carla: warning: "


@pytest.fixture(autouse=True)
def _require_mock(backend: str) -> None:
    if backend != "mock":
        pytest.skip(f"needs the mock backend (built: {backend})")


@pytest.mark.parametrize("source", UNIT, ids=lambda p: p.stem)
def test_unit(run_python, source: Path) -> None:
    result = run_python(str(source))
    assert result.returncode == 0, result.stdout + result.stderr
    assert result.stdout.strip().endswith("OK"), result.stdout


@pytest.mark.parametrize("example", sorted(EXAMPLES.glob("*.py")), ids=lambda p: p.stem)
def test_example_runs(run_python, example: Path) -> None:
    result = run_python(str(example))
    assert result.returncode == 0, result.stdout + result.stderr


# A runtime_fail program states the error it ends with (`# expect-error:`),
# and the CARLA ref the library claims to be built from (`# carla-ref:`, an
# API that ref's LibCarla lacks). Those under strict/ run with
# TYPESAFE_CARLA_STRICT=1 (a Location/Vector3D compatibility conversion).
_RUN_FOR_REF = """
import runpy, sys
import typesafe_carla.carla._carla_ref as carla_ref
if sys.argv[2]:
    carla_ref.CARLA_REF = sys.argv[2]
runpy.run_path(sys.argv[1], run_name="__main__")
"""


@pytest.mark.parametrize("source", RUNTIME_FAIL,
                         ids=lambda p: str(p.relative_to(TESTS / "runtime_fail").with_suffix("")))
def test_runtime_fail(run_python, source: Path) -> None:
    text = source.read_text()
    expected = re.search(r"^# expect-error: (.*)$", text, re.M)
    assert expected, f"{source.name}: no `# expect-error:` line"
    ref = re.search(r"^# carla-ref: (\S+)$", text, re.M)
    strict = source.parent.name == "strict"
    result = run_python("-c", _RUN_FOR_REF, str(source), ref[1] if ref else "",
                        env={"TYPESAFE_CARLA_STRICT": "1" if strict else "0"})
    assert result.returncode != 0, result.stdout + result.stderr
    last = result.stderr.strip().splitlines()[-1]
    assert expected[1].strip() in last, result.stderr


_COMPAT_PROGRAM = """
import typesafe_carla.carla as carla
world = carla.Client("localhost", 2000).get_world()
actor = world.get_actors()[0]
# world.get_actors() gives a Vehicle at run time, whose own apply_control
# needs no shortcut: call the plain Actor's, as a statically plain Actor would.
for i in range(3):
    carla.Actor.apply_control(actor, carla.VehicleControl(throttle=0.1 * i))
print("OK")
"""

_STATIC_PROGRAM = _COMPAT_PROGRAM.replace("carla.Actor.apply_control(actor, ",
                                          "actor.as_vehicle().apply_control(")

_RUNTIME_WARNING = ("typesafe_carla: warning: Actor.apply_control(VehicleControl) without "
                    "as_vehicle() is a Python-API compatibility path")


def test_compat_path_warns_once(run_python) -> None:
    result = run_python("-c", _COMPAT_PROGRAM)
    assert result.returncode == 0, result.stderr
    assert result.stdout.strip() == "OK"
    assert result.stderr.count(_RUNTIME_WARNING) == 1, result.stderr
    assert "DeprecationWarning" not in result.stderr, result.stderr


def test_compat_warnings_can_be_silenced(run_python) -> None:
    result = run_python("-c", _COMPAT_PROGRAM, env={"TYPESAFE_CARLA_COMPAT_WARNINGS": "0"})
    assert result.returncode == 0, result.stderr
    assert "warning" not in result.stderr.lower(), result.stderr


@pytest.mark.parametrize("strict", ["0", "1"], ids=["default", "strict"])
def test_static_path_does_not_warn(run_python, strict: str) -> None:
    result = run_python("-c", _STATIC_PROGRAM, env={"TYPESAFE_CARLA_STRICT": strict})
    assert result.returncode == 0, result.stderr
    assert result.stdout.strip() == "OK"
    assert "warning" not in result.stderr.lower(), result.stderr


def test_program_without_compat_path_does_not_warn(run_python) -> None:
    result = run_python(str(EXAMPLES / "connect.py"))
    assert result.returncode == 0, result.stderr
    assert "warning" not in result.stderr.lower(), result.stderr


def test_strict_rejects_compat_path(run_python) -> None:
    result = run_python("-c", _COMPAT_PROGRAM, env={"TYPESAFE_CARLA_STRICT": "1"})
    assert result.returncode != 0
    assert "strict mode: call as_vehicle() first" in result.stderr, result.stderr


def test_compat_warning_printed_once_per_api(run_python) -> None:
    """A Location passed as a Vector3D (or the reverse) warns once per API, on stderr (#10)."""
    result = run_python(str(COMPAT / "location_as_vector.py"),
                        env={"TYPESAFE_CARLA_COMPAT_WARNINGS": "1", "TYPESAFE_CARLA_STRICT": "0"})
    assert result.returncode == 0, result.stdout + result.stderr
    assert result.stdout.strip().endswith("OK")
    warnings = [line for line in result.stderr.splitlines() if line.startswith(_WARNING)]
    assert len(warnings) == 3, result.stderr
    assert "a Location passed as a Vector3D to Actor.set_target_velocity" in warnings[0]
    assert "a Location passed as a Vector3D to Actor.add_force" in warnings[1]
    assert "a Vector3D passed as a Location to Actor.set_location" in warnings[2]
    assert "carla.Location(v)" in warnings[2]
    assert "location.as_vector()" in warnings[0] and "[tsc-compat]" not in result.stderr


def test_compat_warning_silenced(run_python) -> None:
    result = run_python(str(COMPAT / "location_as_vector.py"),
                        env={"TYPESAFE_CARLA_COMPAT_WARNINGS": "0", "TYPESAFE_CARLA_STRICT": "0"})
    assert result.returncode == 0, result.stdout + result.stderr
    assert "warning" not in result.stderr.lower(), result.stderr


@pytest.mark.parametrize("strict", ["0", "1"], ids=["default", "strict"])
def test_no_compat_warning_for_explicit_conversion(run_python, strict: str) -> None:
    result = run_python(str(COMPAT / "explicit_as_vector.py"),
                        env={"TYPESAFE_CARLA_COMPAT_WARNINGS": "1", "TYPESAFE_CARLA_STRICT": strict})
    assert result.returncode == 0, result.stdout + result.stderr
    assert "warning" not in result.stderr.lower(), result.stderr


def test_strict_rejects_location_as_vector(run_python) -> None:
    result = run_python(str(COMPAT / "location_as_vector.py"), env={"TYPESAFE_CARLA_STRICT": "1"})
    assert result.returncode != 0
    assert ("strict mode: convert with location.as_vector() (Location as Vector3D is a "
            "Python-API compatibility shortcut)") in result.stderr, result.stderr


def test_enum_names_and_values_match_the_official_module(run_python) -> None:
    """Issue #33: `names` / `values` of every enumeration match those of the
    official CARLA 0.10.0 Python module (tests/compatibility/official_enums.json,
    dumped from it): the same member names and values, and the same value keys."""
    official = json.loads((TESTS / "compatibility" / "official_enums.json").read_text())
    program = (
        "import json, sys\n"
        "import typesafe_carla.carla as carla\n"
        "out = {}\n"
        "for e in sys.argv[1:]:\n"
        "    cls = getattr(carla, e)\n"
        "    out[e] = {'names': {k: int(v) for k, v in cls.names.items()},\n"
        "              'values': sorted(int(k) for k in cls.values)}\n"
        "print(json.dumps(out))\n"
    )
    result = run_python("-c", program, *sorted(official))
    assert result.returncode == 0, result.stderr
    assert json.loads(result.stdout) == official


_AUTOSTART_PROGRAM = """
import typesafe_carla.carla as carla
world = carla.Client("localhost", 2000).get_world()
lib = world.get_blueprint_library()

def gnss() -> carla.Sensor:
    return world.spawn_actor(lib.find("sensor.other.gnss"), carla.Transform()).as_sensor()

# Polling mode and reads never start it: only a callback registration does.
p = gnss()
p.listen()
print(p.has_callback, p.pending_count, p.poll() is None, carla.callback_thread_running())
g = gnss()
g.listen(lambda data: None)
print(carla.callback_thread_running())
# An explicit stop wins: nothing restarts it, not even another registration.
carla.stop_callback_thread()
print(g.has_callback, g.is_listening, p.poll() is None, p.pending_count >= 0)
p.listen()
errors: list[str] = []
def cb(data: carla.SensorData) -> None:
    try:
        g.stop()  # inside a dispatch-point callback
    except carla.CarlaError as e:
        errors.append(str(e))
g.listen(cb)
tick_id = world.on_tick(lambda s: None)
world.tick()
print(carla.callback_thread_running(), errors, g.has_callback)
world.remove_on_tick(tick_id)
p.destroy()
g.destroy()
print("OK")
"""

_EXPLICIT_START_PROGRAM = """
import typesafe_carla.carla as carla
world = carla.Client("localhost", 2000).get_world()
lib = world.get_blueprint_library()
carla.start_callback_thread()
carla.stop_callback_thread()  # the program decided: the variable no longer applies
g = world.spawn_actor(lib.find("sensor.other.gnss"), carla.Transform()).as_sensor()
g.listen(lambda data: None)
print(carla.callback_thread_running())
g.destroy()
print("OK")
"""


@pytest.mark.parametrize("value, expected", [
    ("1", "False 0 True False True True True True True False [] False OK"),
    ("0", "False 0 True False False True True True True False [] False OK"),
    (None, "False 0 True False True True True True True False [] False OK")])
def test_callback_thread_environment_variable(run_python, value: str | None, expected: str) -> None:
    """Issue #86: the callback thread starts once, at the first callback
    registration (TYPESAFE_CARLA_CALLBACK_THREAD unset or 1); reads, polling
    mode and an explicit stop never restart it. 0 keeps the dispatch points."""
    result = run_python("-c", _AUTOSTART_PROGRAM, env={"TYPESAFE_CARLA_CALLBACK_THREAD": value})
    assert result.returncode == 0, result.stdout + result.stderr
    assert " ".join(result.stdout.split()) == expected, result.stdout


def test_callback_thread_explicit_choice_beats_environment(run_python) -> None:
    result = run_python("-c", _EXPLICIT_START_PROGRAM, env={"TYPESAFE_CARLA_CALLBACK_THREAD": "1"})
    assert result.returncode == 0, result.stdout + result.stderr
    assert result.stdout.split() == ["False", "OK"], result.stdout


_STUCK_AT_EXIT_PROGRAM = """
import time
import typesafe_carla.carla as carla
world = carla.Client("localhost", 2000).get_world()
lib = world.get_blueprint_library()
carla.start_callback_thread()
g = world.spawn_actor(lib.find("sensor.other.gnss"), carla.Transform()).as_sensor()
def cb(data: carla.SensorData) -> None:
    print("callback", flush=True)
    time.sleep(4.0)
g.listen(cb)
world.tick()
time.sleep(0.3)
print("OK")
"""


def test_callback_thread_stuck_at_exit_warns(run_python) -> None:
    """Issue #86: a callback still running 2 s after the program ended does
    not hang the exit; it is reported."""
    result = run_python("-c", _STUCK_AT_EXIT_PROGRAM)
    assert result.returncode == 0, result.stdout + result.stderr
    assert result.stdout.split() == ["callback", "OK"], result.stdout
    assert "a callback was still running 2 s after the program ended" in result.stderr
