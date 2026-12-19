#!/usr/bin/env python3
"""Bumps the release version in every place that has to agree on it.

The package version lives in several files, and a test
(tests/test_architecture.py) and the release workflow refuse to go on unless
they match: `python/typesafe_carla/__init__.py` (what PyPI sees, read by
scikit-build-core), and mini-carla's, which is released with the same version:
`simulator/Cargo.toml` (the crate, and through maturin the wheel), its entry
in `simulator/Cargo.lock`, and its Python launcher's `__version__` -- and
mini-carla-wasm's (`simulator/wasm/Cargo.toml`, the same lock file), the
browser build of the same simulator, mini-carla-capi's
(`simulator/capi/Cargo.toml`), its in-process C ABI, and mini-carla-python's
(`simulator/pyext/Cargo.toml`), the extension the wheel is built from. The auto-release job calls this rather than editing by hand.

    tools/bump_version.py patch          # 0.1.0 -> 0.1.1
    tools/bump_version.py minor          # 0.1.0 -> 0.2.0
    tools/bump_version.py major          # 0.1.0 -> 1.0.0
    tools/bump_version.py 1.4.2          # set exactly

The single line printed to stdout is the new version, which the workflow reads
back to form the tag. Nothing else is printed there, so it can be captured
directly.
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
_DUNDER = re.compile(r'(?m)^(__version__ = )"([^"]+)"')
# Each file and the one place in it that holds the version: group 1 is what
# precedes the quoted version, group 2 the version.
VERSIONS = (
    (Path("python/typesafe_carla/__init__.py"), _DUNDER),
    (Path("simulator/python/mini_carla/__init__.py"), _DUNDER),
    # The first `version` of Cargo.toml is [package]'s.
    (Path("simulator/Cargo.toml"), re.compile(r'(?m)^(version = )"([^"]+)"')),
    (Path("simulator/Cargo.lock"), re.compile(r'(name = "mini-carla"\nversion = )"([^"]+)"')),
    (Path("simulator/wasm/Cargo.toml"), re.compile(r'(?m)^(version = )"([^"]+)"')),
    (
        Path("simulator/Cargo.lock"),
        re.compile(r'(name = "mini-carla-wasm"\nversion = )"([^"]+)"'),
    ),
    (Path("simulator/capi/Cargo.toml"), re.compile(r'(?m)^(version = )"([^"]+)"')),
    (
        Path("simulator/Cargo.lock"),
        re.compile(r'(name = "mini-carla-capi"\nversion = )"([^"]+)"'),
    ),
    # The wheel's version: maturin builds it from the extension crate.
    (Path("simulator/pyext/Cargo.toml"), re.compile(r'(?m)^(version = )"([^"]+)"')),
    (
        Path("simulator/Cargo.lock"),
        re.compile(r'(name = "mini-carla-python"\nversion = )"([^"]+)"'),
    ),
)
VERSION_FILES = tuple(rel for rel, _ in VERSIONS)


def current_version(root: Path = ROOT) -> str:
    # One entry per place: a file may hold several (Cargo.lock's two crates).
    versions = {}
    for rel, pattern in VERSIONS:
        match = pattern.search((root / rel).read_text())
        if match is None:
            raise SystemExit(f"could not find the version in {rel}")
        versions[f"{rel}: {match.group(1).strip()}"] = match.group(2)
    if len(set(versions.values())) != 1:
        raise SystemExit(f"the package versions disagree: {versions}")
    return next(iter(versions.values()))


def next_version(current: str, spec: str) -> str:
    if spec not in {"major", "minor", "patch"}:
        if not re.fullmatch(r"\d+\.\d+\.\d+", spec):
            raise SystemExit(f"expected major|minor|patch or an X.Y.Z version, got {spec!r}")
        return spec
    if not re.fullmatch(r"\d+\.\d+\.\d+", current):
        raise SystemExit(f"cannot bump {current!r}: not an X.Y.Z version; give one explicitly")
    major, minor, patch = (int(part) for part in current.split("."))
    if spec == "major":
        return f"{major + 1}.0.0"
    if spec == "minor":
        return f"{major}.{minor + 1}.0"
    return f"{major}.{minor}.{patch + 1}"


def set_version(version: str, root: Path = ROOT) -> None:
    for rel, pattern in VERSIONS:
        path = root / rel
        text, count = pattern.subn(rf'\g<1>"{version}"', path.read_text(), count=1)
        if count != 1:
            raise SystemExit(f"failed to rewrite the version in {rel}")
        path.write_text(text)


def main(argv: list[str] | None = None, root: Path = ROOT) -> None:
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 1:
        raise SystemExit(__doc__)
    version = next_version(current_version(root), argv[0])
    set_version(version, root)
    print(version)


if __name__ == "__main__":
    main()
