"""tests/parity/compare.py: what it accepts as equal, and what it does not."""

from __future__ import annotations

import struct
import sys
from pathlib import Path
from typing import Any

sys.path.insert(0, str(Path(__file__).resolve().parent / "parity"))

import compare as cmp  # noqa: E402


def f32_next(x: float, n: int = 1) -> str:
    bits = struct.unpack("<I", struct.pack("<f", x))[0]
    return repr(struct.unpack("<f", struct.pack("<I", bits + n))[0])


def doc(trace_z: str, topology: list[Any], gnss_frames: list[int], geometry: str = "0.5") -> dict[str, Any]:
    return {
        "geometry": {"x": geometry},
        "spawn_drive": {"trace": ["ok", [[["Vector3D", "0.0", "0.0", trace_z]]]]},
        "map": {"topology": ["ok", topology]},
        "sensors": {
            "sensor.other.gnss": [["GnssMeasurement", f, "0.1"] for f in gnss_frames],
            "listening": [False],
        },
    }


def test_ulps_measures_float32_values_in_float32() -> None:
    assert cmp.ulps(1.0, float(f32_next(1.0, 3))) == 3
    assert cmp.ulps(-1.0, -float(f32_next(1.0, 2))) == 2
    assert cmp.ulps(0.0, -0.0) == 0
    assert cmp.ulps(0.1, 0.1 + 2**-56) == 1  # 0.1 is no float32: float64 ulps
    assert cmp.ulps(float("nan"), 1.0) == float("inf")


def test_identical_documents() -> None:
    a = doc("3.3", [[1, 2], [3, 4]], [5, 6])
    assert cmp.compare(a, a)[0] == 0
    assert cmp.compare(a, a, pyodide=True)[0] == 0


def test_libm_tolerance_only_where_listed_and_only_with_pyodide() -> None:
    near = doc(f32_next(3.3, 4), [[1, 2], [3, 4]], [5, 6])
    base = doc(repr(struct.unpack("<f", struct.pack("<f", 3.3))[0]), [[1, 2], [3, 4]], [5, 6])
    assert cmp.compare(base, near, pyodide=True)[0] == 0
    assert cmp.compare(base, near)[0] == 1  # native against native: exact
    far = doc(f32_next(3.3, 5), [[1, 2], [3, 4]], [5, 6])
    assert cmp.compare(base, far, pyodide=True)[0] == 1
    # Outside LIBM_TOLERANCE, exact even with --pyodide.
    assert (
        cmp.compare(
            base,
            doc(base["spawn_drive"]["trace"][1][0][0][3], [[1, 2], [3, 4]], [5, 6], f32_next(0.5)),
            pyodide=True,
        )[0]
        == 1
    )


def test_unordered_lists_only_with_pyodide() -> None:
    a = doc("1.0", [[1, 2], [3, 4]], [5])
    b = doc("1.0", [[3, 4], [1, 2]], [5])
    assert cmp.compare(a, b, pyodide=True)[0] == 0
    assert cmp.compare(a, b)[0] > 0
    assert cmp.compare(a, doc("1.0", [[3, 4], [1, 3]], [5]), pyodide=True)[0] > 0


def test_crosswalks_compare_as_closed_polygons() -> None:
    p, q, r = ["L", "0"], ["L", "1"], ["L", "2"]
    a = {"map": {"crosswalks": ["ok", [p, q, p, r, q, r]]}}
    b = {"map": {"crosswalks": ["ok", [r, q, r, p, q, p]]}}
    assert cmp.compare(a, b, pyodide=True)[0] == 0
    # The same points, grouped into other polygons, differ.
    c = {"map": {"crosswalks": ["ok", [p, r, p, q, q, r]]}}
    assert cmp.compare(a, c, pyodide=True)[0] > 0


def test_sensor_messages_compare_on_common_frames() -> None:
    a = doc("1.0", [], [49, 50, 51, 52])
    b = doc("1.0", [], [51, 52, 53])
    assert cmp.compare(a, b)[0] == 0
    b["sensors"]["sensor.other.gnss"][0][2] = "0.2"
    assert cmp.compare(a, b)[0] == 1
    bad, report = cmp.compare(a, doc("1.0", [], [60]))
    assert bad == 1 and "no frame in common" in report[0]
    assert cmp.compare(doc("1.0", [], []), doc("1.0", [], []))[0] == 0


def test_compare_leaves_its_arguments_alone() -> None:
    a = doc("1.0", [[3, 4], [1, 2]], [1, 2])
    before = repr(a)
    cmp.compare(a, doc("1.0", [[1, 2], [3, 4]], [2]), pyodide=True)
    assert repr(a) == before
