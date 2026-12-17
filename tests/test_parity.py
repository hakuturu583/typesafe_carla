"""Parity with the last Codon-built package (tests/parity/README.md).

tests/parity/trace.py runs against a fresh mini-carla server, and its result
must equal tests/parity/fixtures/trace_1.0.json up to the differences
tests/parity/compare.py lists as intended. Needs a mini-carla executable
(TSC_MINI_CARLA, or `mini-carla` on PATH) and a native library built for
CARLA 1.0 (the libcarla backend; an installed wheel selects it with
TYPESAFE_CARLA_CARLA_REF=1.0, which run_trace.py sets).
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

PARITY = Path(__file__).resolve().parent / "parity"


def test_trace_matches_the_fixture(backend: str, tmp_path: Path) -> None:
    mini_carla = os.environ.get("TSC_MINI_CARLA") or shutil.which("mini-carla")
    if not mini_carla:
        pytest.skip("needs a mini-carla executable: set TSC_MINI_CARLA or put mini-carla on PATH")
    if backend != "libcarla":
        pytest.skip(f"needs the libcarla backend built for CARLA 1.0 (built: {backend})")
    sys.path.insert(0, str(PARITY))
    try:
        import run_trace
    finally:
        sys.path.remove(str(PARITY))
    actual = tmp_path / "trace.json"
    actual.write_text(json.dumps(run_trace.run(mini_carla, sys.executable), sort_keys=True, indent=1))
    result = subprocess.run([sys.executable, str(PARITY / "compare.py"),
                             str(PARITY / "fixtures" / "trace_1.0.json"), str(actual)],
                            capture_output=True, text=True)
    assert result.returncode == 0, result.stdout + result.stderr
