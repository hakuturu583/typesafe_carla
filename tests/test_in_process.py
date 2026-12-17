"""The in-process simulator seam (typesafe_carla.carla.in_process).

Its behaviour is tested where the server is: mini-carla's in-process C API
natively (`cargo test -p mini-carla-capi`: serve, replace, alias ports,
stop), and the Python object in Pyodide (pyodide/tests/in_process.py, CI's
pyodide job). Here: the entry point both wheels register, and the native
build's refusal.
"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
GROUP = "autoware_carla_scenario.in_process_simulator"
TARGET = "typesafe_carla.carla.in_process:InProcessSimulator"


def test_both_wheels_register_the_entry_point() -> None:
    tomllib = pytest.importorskip("tomllib")  # Python 3.11+
    project = tomllib.loads((ROOT / "pyproject.toml").read_text())["project"]
    assert project["entry-points"][GROUP] == {"mini_carla": TARGET}
    spec = importlib.util.spec_from_file_location("build_wheel", ROOT / "pyodide/build_wheel.py")
    assert spec is not None and spec.loader is not None
    build_wheel = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(build_wheel)
    assert build_wheel.ENTRY_POINTS[GROUP] == {"mini_carla": TARGET}


def test_the_target_exists() -> None:
    module, _, name = TARGET.partition(":")
    path = ROOT / "python" / (module.replace(".", "/") + ".py")
    assert f"class {name}:" in path.read_text()


def test_native_build_refuses() -> None:
    sys.path.insert(0, str(ROOT / "python"))
    try:
        from typesafe_carla.carla import in_process
    except Exception as e:  # noqa: BLE001 - no native library here (PathError, OSError, ...)
        pytest.skip(f"typesafe_carla.carla does not load: {e}")
    if in_process.available():
        pytest.skip("this library has the in-process server")
    from typesafe_carla.carla import CarlaError

    with pytest.raises(CarlaError, match="only the Pyodide build"):
        in_process.InProcessSimulator()
