"""Compares two trace.py outputs and lists every difference.

    python tests/parity/compare.py <expected.json> <actual.json> [--tolerance ULPS]

The differences the typed package makes on purpose are in INTENDED, each with
why; anything else is reported and fails (exit status 1). --tolerance accepts
floats within that many units in the last place: for the Pyodide build, whose
libm (Emscripten's musl) rounds some functions differently from glibc.
"""

from __future__ import annotations

import argparse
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


def ulps(a: float, b: float) -> float:
    if math.isnan(a) and math.isnan(b):
        return 0
    ia = struct.unpack("<q", struct.pack("<d", a))[0]
    ib = struct.unpack("<q", struct.pack("<d", b))[0]
    return abs(ia - ib)


def close(a: Any, b: Any, tolerance: int) -> bool:
    if a == b:
        return True
    if tolerance and isinstance(a, str) and isinstance(b, str) and _FLOAT.match(a) and _FLOAT.match(b):
        return ulps(float(a), float(b)) <= tolerance
    return False


def intended(path: str) -> str | None:
    for prefix, why in INTENDED.items():
        if path == prefix or path.startswith(prefix + ".") or path.startswith(prefix + "["):
            return why
    return None


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("expected")
    ap.add_argument("actual")
    ap.add_argument("--tolerance", type=int, default=0, help="accepted float difference, in ulps")
    a = ap.parse_args()
    exp: dict[str, Any] = {}
    act: dict[str, Any] = {}
    flatten(json.loads(Path(a.expected).read_text()), "", exp)
    flatten(json.loads(Path(a.actual).read_text()), "", act)
    bad = 0
    seen_intended: set[str] = set()
    for path in sorted(set(exp) | set(act)):
        e, x = exp.get(path, "<missing>"), act.get(path, "<missing>")
        if close(e, x, a.tolerance):
            continue
        why = intended(path)
        if why is not None:
            seen_intended.add(why)
            continue
        bad += 1
        print(f"{path}:\n  expected {e!r}\n  actual   {x!r}")
    for why in sorted(seen_intended):
        print(f"intended: {why}")
    print(f"{bad} unexpected difference(s)")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
