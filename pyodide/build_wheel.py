"""Packs the Pyodide build into a wheel.

    python pyodide/build_wheel.py <build dir> <out dir>

The wheel holds the same typed Python package the native wheel has
(`python/typesafe_carla/__init__.py` and `python/typesafe_carla/carla/`),
plus the side module, `typesafe_carla/carla/_native.cpython-*-wasm32-emscripten.so`,
which `_loader.py` loads with ctypes under Pyodide. Its metadata, dependencies
(typing-extensions: Pyodide's micropip installs them, or a caller unpacks them
itself) and entry points are pyproject.toml's, as the native wheel's are; the
platform tag is the Pyodide release's (PEP 783, pyodide/versions.env).
"""

from __future__ import annotations

import base64
import hashlib
import re
import sys
import tomllib
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PLATFORM = dict(
    line.split("=", 1)
    for line in (ROOT / "pyodide/versions.env").read_text().splitlines()
    if line and not line.startswith("#")
)["PYODIDE_PLATFORM"]
PY = "cp314"
PROJECT = tomllib.loads((ROOT / "pyproject.toml").read_text())["project"]
# Entry points the package registers (pyproject.toml [project.entry-points]).
ENTRY_POINTS: dict[str, dict[str, str]] = PROJECT.get("entry-points", {})


def metadata(version: str) -> str:
    """Core metadata 2.4 from pyproject.toml's [project], as a build backend writes it."""
    lines = [
        "Metadata-Version: 2.4",
        f"Name: {PROJECT['name']}",
        f"Version: {version}",
        f"Summary: {PROJECT['description']}",
        f"License-Expression: {PROJECT['license']}",
        *(f"License-File: {name}" for name in PROJECT.get("license-files", [])),
        f"Keywords: {','.join(PROJECT.get('keywords', []))}",
        *(f"Classifier: {c}" for c in PROJECT.get("classifiers", [])),
        f"Requires-Python: {PROJECT['requires-python']}",
        *(f"Requires-Dist: {d}" for d in PROJECT.get("dependencies", [])),
        *(f"Project-URL: {k}, {v}" for k, v in PROJECT.get("urls", {}).items()),
        "Description-Content-Type: text/markdown",
    ]
    return "\n".join(lines) + "\n\n" + (ROOT / PROJECT["readme"]).read_text()


def package_files() -> dict[str, bytes]:
    """typesafe_carla/__init__.py and typesafe_carla/carla/*.py, as in the source tree."""
    files = {"typesafe_carla/__init__.py": (ROOT / "python/typesafe_carla/__init__.py").read_bytes()}
    for path in sorted((ROOT / "python/typesafe_carla/carla").glob("*.py")):
        files[f"typesafe_carla/carla/{path.name}"] = path.read_bytes()
    typed = ROOT / "python/typesafe_carla/carla/py.typed"
    if typed.exists():
        files["typesafe_carla/carla/py.typed"] = typed.read_bytes()
    return files


def main() -> None:
    build, out = Path(sys.argv[1]), Path(sys.argv[2])
    found = re.search(r'__version__ = "([^"]+)"', (ROOT / "python/typesafe_carla/__init__.py").read_text())
    assert found, "no __version__ in python/typesafe_carla/__init__.py"
    version = found.group(1)
    ext = next(build.glob("_native.cpython-*-wasm32-emscripten.so"))
    files = package_files()
    files[f"typesafe_carla/carla/{ext.name}"] = ext.read_bytes()
    dist = f"typesafe_carla-{version}.dist-info"
    files[f"{dist}/METADATA"] = metadata(version).encode()
    for name in PROJECT.get("license-files", []):
        files[f"{dist}/licenses/{name}"] = (ROOT / name).read_bytes()
    files[f"{dist}/WHEEL"] = (
        f"Wheel-Version: 1.0\nGenerator: typesafe_carla\nRoot-Is-Purelib: false\nTag: {PY}-{PY}-{PLATFORM}\n".encode()
    )
    if ENTRY_POINTS:
        files[f"{dist}/entry_points.txt"] = "".join(
            f"[{group}]\n" + "".join(f"{name} = {target}\n" for name, target in entries.items()) + "\n"
            for group, entries in ENTRY_POINTS.items()
        ).encode()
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
