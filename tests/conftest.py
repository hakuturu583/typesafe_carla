from __future__ import annotations

import os
import subprocess
import sys
from collections.abc import Callable
from pathlib import Path

import pytest

from typesafe_carla import paths

ROOT = Path(__file__).resolve().parent.parent

# Programs, not pytest modules: run by test_runtime.py (unit, runtime_fail),
# test_typecheck.py (typecheck), test_integration.py (integration) and
# test_upstream.py (CARLA's own tests, upstream/ported); the others are tools.
collect_ignore_glob = ["upstream/*", "unit/*", "integration/*", "typecheck/*", "runtime_fail/*",
                       "compatibility/*", "distribution/*", "parity/*"]


def _native_library() -> tuple[Path | None, str]:
    try:
        return paths.native_library(), ""
    except paths.PathError as e:
        return None, str(e)


_LIBRARY, _SKIP_REASON = _native_library()

Run = Callable[..., "subprocess.CompletedProcess[str]"]


@pytest.fixture(scope="session")
def run_python() -> Run:
    """Runs a Python program (a path, or `-c` and its text) with the checkout's
    package and native library, and returns the CompletedProcess.

    tests/unit is on the import path (`_support`). The callback thread is off
    unless `env` sets TYPESAFE_CARLA_CALLBACK_THREAD: the unit programs drive
    the dispatch points themselves.
    """
    if _LIBRARY is None:
        pytest.skip(_SKIP_REASON)

    def run(*args: str, timeout: float = 300, env: dict[str, str | None] | None = None,
            cwd: Path | None = None) -> subprocess.CompletedProcess[str]:
        merged = {
            **os.environ,
            "PYTHONPATH": os.pathsep.join([str(ROOT / "python"), str(ROOT / "tests" / "unit")]),
            "TYPESAFE_CARLA_LIB": str(_LIBRARY),
            "TYPESAFE_CARLA_CALLBACK_THREAD": "0",
        }
        for key, value in (env or {}).items():
            if value is None:
                merged.pop(key, None)
            else:
                merged[key] = value
        return subprocess.run([sys.executable, *args], capture_output=True, text=True,
                              timeout=timeout, cwd=cwd or ROOT, env=merged)

    return run


@pytest.fixture(scope="session")
def backend() -> str:
    if _LIBRARY is None:
        pytest.skip(_SKIP_REASON)
    return paths.native_info(_LIBRARY)["backend"]


def pytest_terminal_summary(terminalreporter: pytest.TerminalReporter) -> None:
    """Per-file pass / xfail / skip counts of CARLA's own tests (test_upstream.py)."""
    lines = [value for reports in terminalreporter.stats.values() for r in reports
             for key, value in getattr(r, "user_properties", ()) if key == "upstream_counts"]
    if lines:
        terminalreporter.section("CARLA PythonAPI tests (tests/upstream)")
        for line in sorted(set(lines)):
            terminalreporter.write_line(line)
