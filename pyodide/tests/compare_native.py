"""Runs the recorded traces natively and in Pyodide, and compares them.

    python pyodide/tests/compare_native.py --wheel <pyodide wheel> --mini-carla <binary> \\
        [--python <python with typesafe_carla.carla>] [--node-modules <dir with pyodide>] \\
        [--with <pure-Python wheel>]... [--fixture]

Each script is run unchanged by both clients: natively (typesafe_carla.carla
over TCP to a fresh `mini-carla --sync --fixed-delta 0.05`, both as the
ref the Pyodide wheel is built for, versions.env's PYODIDE_CARLA_REF)
and in Pyodide under Node (smoke.mjs: the same package over the in-process
mini-carla). The scripts:

- pyodide/tests/slice.py, the end-to-end slice: its results must be equal.
- tests/parity/trace.py, the wide trace: compared with
  tests/parity/compare.py --pyodide, which compares exactly except where the
  two builds differ by construction (the lists LibCarla builds from
  unordered maps, and the floats derived from libm: compare.py's UNORDERED
  and LIBM_TOLERANCE, each with why).

--fixture also compares a native trace as CARLA 1.0 with the recorded one,
tests/parity/fixtures/trace_1.0.json (the Codon-built package, 0.15.2;
compare.py's INTENDED lists the differences made on purpose). `--with` names
wheels Pyodide needs besides the package (typing-extensions; there is no
network for micropip).
"""

from __future__ import annotations

import argparse
import json
import os
import socket
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
PARITY = ROOT / "tests/parity"
sys.path.insert(0, str(PARITY))

from compare import compare  # noqa: E402

FIXTURE = PARITY / "fixtures/trace_1.0.json"
FIXTURE_REF = "1.0"


def pyodide_carla_ref() -> str:
    """The CARLA ref the Pyodide wheel is built for (versions.env)."""
    for line in (HERE.parent / "versions.env").read_text().splitlines():
        if line.startswith("PYODIDE_CARLA_REF="):
            return line.split("=", 1)[1].strip()
    raise SystemExit("pyodide/versions.env: no PYODIDE_CARLA_REF")


# script -> (host variable, port variable)
SCRIPTS = {
    HERE / "slice.py": ("TSC_SLICE_HOST", "TSC_SLICE_PORT"),
    PARITY / "trace.py": ("TSC_TRACE_HOST", "TSC_TRACE_PORT"),
}


def free_port() -> int:
    """An even free port whose successor (the stream port) is free too."""
    while True:
        with socket.socket() as s:
            s.bind(("127.0.0.1", 0))
            port = s.getsockname()[1] & ~1
        try:
            with socket.socket() as s:
                s.bind(("127.0.0.1", port + 1))
            return port
        except OSError:
            continue


def last_json(text: str, what: str) -> Any:
    for line in reversed(text.splitlines()):
        if line.startswith("{"):
            return json.loads(line)
    raise SystemExit(f"{what}: no result in:\n{text[-4000:]}")


def run_native(script: Path, mini_carla: str, python: str, carla_ref: str) -> Any:
    host_var, port_var = SCRIPTS[script]
    port = free_port()
    server = subprocess.Popen(
        [mini_carla, "--port", str(port), "--sync", "--fixed-delta", "0.05", "--carla-ref", carla_ref],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE,
        text=True,
    )
    try:
        for _ in range(200):
            try:
                socket.create_connection(("127.0.0.1", port), 0.1).close()
                break
            except OSError:
                time.sleep(0.05)
        # The native wheel carries a library per CARLA ref: the one mini-carla lays its world out for.
        env = dict(
            os.environ, **{host_var: "127.0.0.1", port_var: str(port), "TYPESAFE_CARLA_CARLA_REF": carla_ref}
        )
        done = subprocess.run([python, str(script)], env=env, capture_output=True, text=True, timeout=600)
    finally:
        server.terminate()
        server.wait()
    if done.returncode:
        raise SystemExit(f"native {script.name} failed:\n{done.stdout[-4000:]}\n{done.stderr[-4000:]}")
    return last_json(done.stdout, f"native {script.name}")


def run_pyodide(script: Path, wheel: str, extra: list[str], node_modules: str | None) -> Any:
    runner = HERE / "smoke.mjs"
    if node_modules:
        # ESM resolves `pyodide` from the script's directory upwards: run a
        # copy placed next to that node_modules.
        run_dir = Path(node_modules).resolve().parent / "tsc-smoke"
        run_dir.mkdir(exist_ok=True)
        for f in ("smoke.mjs", "slice.py"):
            (run_dir / f).write_text((HERE / f).read_text())
        runner = run_dir / "smoke.mjs"
    cmd = ["node", str(runner), str(Path(wheel).resolve())]
    for w in extra:
        cmd += ["--with", str(Path(w).resolve())]
    cmd.append(str(script))
    done = subprocess.run(cmd, capture_output=True, text=True, timeout=1200)
    if done.returncode:
        raise SystemExit(f"pyodide {script.name} failed:\n{done.stdout[-4000:]}\n{done.stderr[-4000:]}")
    return last_json(done.stdout, f"pyodide {script.name}")


def report(title: str, bad: int, lines: list[str]) -> int:
    print(f"== {title}")
    print("\n".join(lines))
    return bad


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--wheel", required=True)
    ap.add_argument("--mini-carla", required=True)
    ap.add_argument("--python", default=sys.executable)
    ap.add_argument("--node-modules", default=None)
    ap.add_argument("--with", dest="extra", action="append", default=[], help="another wheel for Pyodide")
    ap.add_argument(
        "--fixture", action="store_true", help=f"also compare the native trace with {FIXTURE.name}"
    )
    a = ap.parse_args()

    ref = pyodide_carla_ref()
    bad = 0
    for script in SCRIPTS:
        native = run_native(script, a.mini_carla, a.python, ref)
        browser = run_pyodide(script, a.wheel, a.extra, a.node_modules)
        if script.name == "slice.py":
            print("== slice.py")
            print("native :", json.dumps(native, sort_keys=True))
            print("pyodide:", json.dumps(browser, sort_keys=True))
            equal = native == browser
            print("equal" if equal else "DIFFERENT")
            bad += 0 if equal else 1
            continue
        bad += report(f"{script.name}: native vs pyodide", *compare(native, browser, pyodide=True))
        if a.fixture:
            as_fixture = (
                native if ref == FIXTURE_REF else run_native(script, a.mini_carla, a.python, FIXTURE_REF)
            )
            bad += report(
                f"{script.name}: {FIXTURE.name} vs native",
                *compare(json.loads(FIXTURE.read_text()), as_fixture),
            )
    print("equivalent" if bad == 0 else f"{bad} unexpected difference(s) in all")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
