"""Packs the Pyodide build into a wheel (PROTOTYPE layout).

    python pyodide/build_wheel.py <build dir> <out dir>

typesafe_carla/__init__.py is the package's; typesafe_carla/carla/ holds the
extension module and (for now) the prototype classes.
"""

from __future__ import annotations

import base64
import hashlib
import re
import sys
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PLATFORM = dict(l.split("=", 1) for l in (ROOT / "pyodide/versions.env").read_text().splitlines() if l and not l.startswith("#"))["PYODIDE_PLATFORM"]
PY = "cp314"


def main() -> None:
    build, out = Path(sys.argv[1]), Path(sys.argv[2])
    version = re.search(r'__version__ = "([^"]+)"', (ROOT / "python/typesafe_carla/__init__.py").read_text()).group(1)
    ext = next(build.glob("_native.cpython-*-wasm32-emscripten.so"))
    files = {
        "typesafe_carla/__init__.py": (ROOT / "python/typesafe_carla/__init__.py").read_bytes(),
        "typesafe_carla/carla/__init__.py": b"from .carla_prototype import *  # noqa: F401,F403\n",
        "typesafe_carla/carla/carla_prototype.py": (ROOT / "pyodide/python/carla_prototype.py").read_bytes(),
        f"typesafe_carla/carla/{ext.name}": ext.read_bytes(),
    }
    dist = f"typesafe_carla-{version}.dist-info"
    files[f"{dist}/METADATA"] = f"Metadata-Version: 2.1\nName: typesafe-carla\nVersion: {version}\n".encode()
    files[f"{dist}/WHEEL"] = f"Wheel-Version: 1.0\nGenerator: typesafe_carla\nRoot-Is-Purelib: false\nTag: {PY}-{PY}-{PLATFORM}\n".encode()
    record = []
    for name, data in files.items():
        digest = base64.urlsafe_b64encode(hashlib.sha256(data).digest()).rstrip(b"=").decode()
        record.append(f"{name},sha256={digest},{len(data)}")
    record.append(f"{dist}/RECORD,,")
    files[f"{dist}/RECORD"] = ("\n".join(record) + "\n").encode()
    out.mkdir(parents=True, exist_ok=True)
    wheel = out / f"typesafe_carla-{version}-{PY}-{PY}-{PLATFORM}.whl"
    with zipfile.ZipFile(wheel, "w", zipfile.ZIP_DEFLATED) as z:
        for name, data in files.items():
            z.writestr(name, data)
    print(wheel)


if __name__ == "__main__":
    main()
