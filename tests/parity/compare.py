"""Compares two trace.py outputs and lists every difference.

    python tests/parity/compare.py <expected.json> <actual.json> [--pyodide]

The differences the typed package makes on purpose are in INTENDED, each with
why; anything else is reported and fails (exit status 1). Values are compared
exactly (floats by their repr), except:

- SENSOR_STREAMS: the messages of a sensor are compared frame by frame, for
  the frames both runs received (at least one).
- With --pyodide, for a Pyodide run against a native one (or the reverse):
  UNORDERED lists are compared as multisets, and the floats under
  LIBM_TOLERANCE may differ by that many units in the last place. Each entry
  says why the two builds differ there; everything else stays exact.
"""

from __future__ import annotations

import argparse
import copy
import json
import math
import re
import struct
import sys
from pathlib import Path
from typing import Any

# Section path prefix -> why the typed package differs from the Codon one.
INTENDED: dict[str, str] = {
    "geometry.errors[0][2]": "TypeError message: Python's, not Codon's dispatch message",
    "geometry.errors[1][2]": "TypeError message: Python's, not Codon's dispatch message",
    "values.presets": "WeatherParameters presets (ClearNoon, ...) exist; the Codon package lacked them",
}


# trace.py's sensor sections: frame -> message. Natively a stream connects
# asynchronously (a TCP connection per stream), so the first frame a listener
# receives varies from run to run; in Pyodide it is the first frame after
# listen(). The messages of a frame are compared, for the frames both runs
# have.
SENSOR_STREAMS = "sensors.sensor."

# Pyodide against native: lists whose order is std::unordered_map iteration
# order. LibCarla keeps roads, junctions and signals in unordered_maps
# (road::MapData::GetRoads(), ...): Emscripten's libc++ and glibc's libstdc++
# order their buckets differently, so these lists hold the same items in
# another order. Compared as multisets (crosswalks: of their closed polygons).
UNORDERED: dict[str, str] = {
    "map.topology": "MapData::GetRoads() order",
    "map.generate_waypoints": "MapData::GetRoads() order",
    "map.landmarks": "MapData::GetSignals() / road order",
    "map.crosswalks": "MapData::GetRoads() order (a list of closed polygons)",
}

# Pyodide against native: floats derived from libm, in units in the last
# place of the value's own precision (float32 for CARLA's float fields, the
# value round-trips through float32; float64 otherwise). mini-carla simulates
# with Rust's f32/f64 sin, cos, atan2, ..., which call the C library's libm:
# glibc natively, Emscripten's (musl's) in Pyodide, and the two round some
# results differently in the last bit. Such a difference enters the
# simulated state and is carried by everything read from the moving actors
# afterwards. Observed (CARLA 1.0, 30 ticks of spawn_drive): at most 2 float32
# ulps, in the angular velocity and acceleration; the tolerance leaves twice
# that. Code identity is what the comparison checks, not bit identity.
LIBM_TOLERANCE: dict[str, tuple[int, str]] = {
    "spawn_drive.trace": (4, "vehicle dynamics (mini-carla, libm)"),
    "batch.trace": (4, "vehicle dynamics (mini-carla, libm)"),
    "walker.trace": (4, "walker motion (mini-carla, libm)"),
    "sensors.sensor.": (4, "sensor readings of a moving vehicle (mini-carla, libm)"),
    "debug_and_misc.snapshot_find": (4, "vehicle dynamics (mini-carla, libm)"),
}


def _prefixed(path: str, prefix: str) -> bool:
    return path == prefix or path.startswith(prefix) and (prefix[-1] in ".[" or path[len(prefix)] in ".[")


def by_frame(messages: Any) -> dict[int, Any] | None:
    """A sensor's messages (trace.py's describe()) keyed by frame, or None if
    they are not a list of them."""
    if not isinstance(messages, list) or not all(isinstance(m, list) and len(m) > 1 for m in messages):
        return None
    return {int(m[1]): m for m in messages}


def align_sensors(exp: Any, act: Any) -> tuple[Any, Any, list[str]]:
    """Keeps, in each sensor section, the frames both runs received."""
    problems: list[str] = []
    es, as_ = exp.get("sensors"), act.get("sensors")
    if not (isinstance(es, dict) and isinstance(as_, dict)):
        return exp, act, problems
    for key in sorted(set(es) & set(as_)):
        if not ("sensors." + key).startswith(SENSOR_STREAMS):
            continue
        e, a = by_frame(es[key]), by_frame(as_[key])
        if e is None or a is None:
            continue
        common = sorted(set(e) & set(a))
        if (e or a) and not common:
            problems.append(f"sensors.{key}: no frame in common (expected {sorted(e)}, actual {sorted(a)})")
        es[key] = {str(f): e[f] for f in common}
        as_[key] = {str(f): a[f] for f in common}
    return exp, act, problems


def _crosswalk_polygons(points: list[Any]) -> list[Any]:
    polygons: list[list[Any]] = []
    current: list[Any] = []
    for p in points:
        current.append(p)
        if len(current) > 1 and p == current[0]:
            polygons.append(current)
            current = []
    if current:
        polygons.append(current)
    return polygons


def unordered(doc: Any) -> Any:
    """`doc` with the UNORDERED lists sorted (as `raises` records them: ["ok", list])."""
    for path in UNORDERED:
        section, key = path.split(".", 1)
        value = doc.get(section, {}).get(key) if isinstance(doc.get(section), dict) else None
        if not (
            isinstance(value, list) and len(value) == 2 and value[0] == "ok" and isinstance(value[1], list)
        ):
            continue
        items = _crosswalk_polygons(value[1]) if path == "map.crosswalks" else value[1]
        doc[section][key] = ["ok", sorted(items, key=lambda x: json.dumps(x, sort_keys=True))]
    return doc


def flatten(v: Any, path: str, out: dict[str, Any]) -> None:
    if isinstance(v, dict):
        for k, x in v.items():
            flatten(x, f"{path}.{k}" if path else str(k), out)
    elif isinstance(v, list):
        out[path + ".len"] = len(v)
        for i, x in enumerate(v):
            flatten(x, f"{path}[{i}]", out)
    else:
        out[path] = v


_FLOAT = re.compile(r"^-?(\d+\.\d*(e[-+]?\d+)?|\d+e[-+]?\d+|inf|nan)$")


def _ordered(bits: int, width: int) -> int:
    """An IEEE float's bits as an integer that orders like the float."""
    sign = 1 << (width - 1)
    return bits if bits < sign else sign - bits


def _is_f32(x: float) -> bool:
    return math.isnan(x) or struct.unpack("<f", struct.pack("<f", x))[0] == x


def ulps(a: float, b: float) -> float:
    """The distance from a to b in units in the last place: of float32 if both
    are float32 values (CARLA's float fields), else of float64."""
    if math.isnan(a) or math.isnan(b):
        return 0 if math.isnan(a) and math.isnan(b) else math.inf
    if math.isinf(a) or math.isinf(b):
        return 0 if a == b else math.inf
    if _is_f32(a) and _is_f32(b):
        ia = _ordered(struct.unpack("<I", struct.pack("<f", a))[0], 32)
        ib = _ordered(struct.unpack("<I", struct.pack("<f", b))[0], 32)
    else:
        ia = _ordered(struct.unpack("<Q", struct.pack("<d", a))[0], 64)
        ib = _ordered(struct.unpack("<Q", struct.pack("<d", b))[0], 64)
    return abs(ia - ib)


def tolerance(path: str) -> tuple[int, str] | None:
    for prefix, entry in LIBM_TOLERANCE.items():
        if _prefixed(path, prefix):
            return entry
    return None


def close(a: Any, b: Any, ulps_allowed: int) -> bool:
    if a == b:
        return True
    if ulps_allowed and isinstance(a, str) and isinstance(b, str) and _FLOAT.match(a) and _FLOAT.match(b):
        return ulps(float(a), float(b)) <= ulps_allowed
    return False


def intended(path: str) -> str | None:
    for prefix, why in INTENDED.items():
        if path == prefix or path.startswith(prefix + ".") or path.startswith(prefix + "["):
            return why
    return None


def compare(expected: Any, actual: Any, pyodide: bool = False) -> tuple[int, list[str]]:
    """The number of unexpected differences between two trace documents, and
    the report. `pyodide`: one side is the Pyodide build, the other a native
    run of the same package (UNORDERED, LIBM_TOLERANCE; INTENDED, which is
    about the Codon-built package, does not apply)."""
    expected, actual, problems = align_sensors(copy.deepcopy(expected), copy.deepcopy(actual))
    if pyodide:
        expected, actual = unordered(expected), unordered(actual)
    exp: dict[str, Any] = {}
    act: dict[str, Any] = {}
    flatten(expected, "", exp)
    flatten(actual, "", act)
    report = list(problems)
    bad = len(problems)
    seen_intended: set[str] = set()
    worst: dict[str, float] = {}
    for path in sorted(set(exp) | set(act)):
        e, x = exp.get(path, "<missing>"), act.get(path, "<missing>")
        allowed = tolerance(path) if pyodide else None
        if close(e, x, allowed[0] if allowed else 0):
            if allowed and e != x:
                why = allowed[1]
                worst[why] = max(worst.get(why, 0), ulps(float(e), float(x)))
            continue
        why = None if pyodide else intended(path)
        if why is not None:
            seen_intended.add(why)
            continue
        bad += 1
        report.append(f"{path}:\n  expected {e!r}\n  actual   {x!r}")
    report += [f"intended: {why}" for why in sorted(seen_intended)]
    report += [f"within tolerance: {why}: up to {n:g} ulp(s)" for why, n in sorted(worst.items())]
    report.append(f"{bad} unexpected difference(s)")
    return bad, report


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("expected")
    ap.add_argument("actual")
    ap.add_argument(
        "--pyodide",
        action="store_true",
        help="one side is the Pyodide build: UNORDERED lists as multisets, LIBM_TOLERANCE",
    )
    a = ap.parse_args()
    bad, report = compare(
        json.loads(Path(a.expected).read_text()), json.loads(Path(a.actual).read_text()), a.pyodide
    )
    print("\n".join(report))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
