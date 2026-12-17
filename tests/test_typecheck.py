"""The static typing contract: ty on the programs in tests/typecheck.

Every program is checked as a user's code would be (`deprecated` is an error:
the Actor compatibility shortcuts). A line that must be reported ends with
`# E: <rule>[, <rule>...]`, the ty rules reported on it; every other line must
be clean.

- pass/: correct programs. They may carry `deprecated` markers only (the
  shortcuts, which work, are what they show).
- fail/: each program has at least one marker: the misuse it shows.
- examples/ and tests/distribution/main.py: clean.

What no type checker reports (the Location/Vector3D compatibility
conversions, an API a CARLA ref lacks) is in tests/runtime_fail, checked at
run time.
"""

from __future__ import annotations

import re
import shutil
import subprocess
import sys
from collections import defaultdict
from functools import cache
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
PROGRAMS = ROOT / "tests" / "typecheck"
CLEAN = sorted((ROOT / "examples").glob("*.py")) + [ROOT / "tests" / "distribution" / "main.py"]
MARKER = re.compile(r"#\s*E:\s*([\w, -]+?)\s*$")
DIAGNOSTIC = re.compile(r"^(?P<path>[^:\n]+):(?P<line>\d+):\d+: \w+\[(?P<rule>[\w-]+)\] (?P<message>.*)$", re.M)

# The ty options a user's project would set (pyproject.toml's [tool.ty]).
TY_ARGS = [
    "--python-version",
    "3.10",
    "--extra-search-path",
    "python",
    "--extra-search-path",
    "tests/unit",
    "--error",
    "deprecated",
    "--error-on-warning",
    "--output-format",
    "concise",
    "--color",
    "never",
]


def _ty() -> str | None:
    local = Path(sys.executable).parent / "ty"
    if local.exists():
        return str(local)
    return shutil.which("ty")


def _programs(kind: str) -> list[Path]:
    return sorted((PROGRAMS / kind).glob("*.py"))


@cache
def _diagnostics() -> dict[Path, list[tuple[int, str, str]]]:
    """ty once over every program: per file, (line, rule, message)."""
    ty = _ty()
    if ty is None:
        pytest.skip("ty is not installed (uv sync installs it)")
    files = [str(p.relative_to(ROOT)) for p in _programs("pass") + _programs("fail") + CLEAN]
    run = subprocess.run([ty, "check", *TY_ARGS, *files], cwd=ROOT, capture_output=True, text=True)
    if run.returncode not in (0, 1):
        raise AssertionError(f"ty failed ({run.returncode}):\n{run.stdout}{run.stderr}")
    found: dict[Path, list[tuple[int, str, str]]] = defaultdict(list)
    for m in DIAGNOSTIC.finditer(run.stdout):
        found[(ROOT / m["path"]).resolve()].append((int(m["line"]), m["rule"], m["message"]))
    return found


def _expected(path: Path) -> set[tuple[int, str]]:
    expected = set()
    for n, line in enumerate(path.read_text().splitlines(), 1):
        m = MARKER.search(line)
        if m:
            expected |= {(n, rule.strip()) for rule in m[1].split(",") if rule.strip()}
    return expected


def _check(path: Path) -> set[tuple[int, str]]:
    found = _diagnostics().get(path.resolve(), [])
    got = {(line, rule) for line, rule, _ in found}
    want = _expected(path)
    if got != want:
        text = "\n".join(f"  {line}: {rule}: {message}" for line, rule, message in sorted(found))
        raise AssertionError(
            f"{path.relative_to(ROOT)}: unexpected {sorted(got - want)}, missing {sorted(want - got)}\n"
            f"ty reported:\n{text or '  nothing'}"
        )
    return want


@pytest.mark.parametrize("path", _programs("pass"), ids=lambda p: p.stem)
def test_pass(path: Path) -> None:
    want = _check(path)
    assert {rule for _, rule in want} <= {"deprecated"}, "a pass program marks only shortcuts"


@pytest.mark.parametrize("path", _programs("fail"), ids=lambda p: p.stem)
def test_fail(path: Path) -> None:
    assert _check(path), "a fail program needs a `# E: <rule>` marker"


@pytest.mark.parametrize("path", CLEAN, ids=lambda p: p.stem)
def test_clean(path: Path) -> None:
    assert not _check(path)


def test_every_actor_shortcut_is_deprecated() -> None:
    """pass/actor_compat.py calls every Actor compatibility shortcut, and ty
    reports each as deprecated: the set matches the @deprecated methods."""
    import typesafe_carla.carla as carla

    declared = {
        name
        for name, value in vars(carla.Actor).items()
        if hasattr(value, "__deprecated__") or hasattr(getattr(value, "fget", None), "__deprecated__")
    }
    reported = {
        m[1]
        for _, rule, message in _diagnostics()[(PROGRAMS / "pass" / "actor_compat.py").resolve()]
        if rule == "deprecated" and (m := re.search(r"Actor\.(\w+) is a compatibility shortcut", message))
    }
    assert declared, "no @deprecated Actor shortcut"
    assert reported == declared
