"""Runs slice.py natively (typesafe_carla.carla over TCP to the mini-carla
executable) and in Pyodide (in-process), and checks the results are equal.

    python pyodide/tests/compare_native.py --wheel <pyodide wheel> --mini-carla <binary> \
        [--python <python with typesafe-carla installed>] [--node-modules <dir with pyodide>]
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

HERE = Path(__file__).resolve().parent


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def last_json(text: str) -> dict:
    for line in reversed(text.splitlines()):
        if line.startswith("{"):
            return json.loads(line)
    raise SystemExit(f"no result in:\n{text}")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--wheel", required=True)
    ap.add_argument("--mini-carla", required=True)
    ap.add_argument("--python", default=sys.executable)
    ap.add_argument("--node-modules", default=None)
    a = ap.parse_args()

    port = free_port() & ~1  # the stream port is port + 1
    server = subprocess.Popen([a.mini_carla, "--port", str(port), "--sync", "--fixed-delta", "0.05"],
                              stderr=subprocess.PIPE, text=True)
    try:
        for _ in range(100):
            try:
                socket.create_connection(("127.0.0.1", port), 0.1).close()
                break
            except OSError:
                time.sleep(0.1)
        # The native wheel carries a library per CARLA ref; mini-carla speaks 1.0 by default.
        env = dict(os.environ, TSC_SLICE_HOST="127.0.0.1", TSC_SLICE_PORT=str(port))
        env.setdefault("TYPESAFE_CARLA_CARLA_REF", "1.0")
        native = subprocess.run([a.python, str(HERE / "slice.py")], env=env, capture_output=True, text=True)
    finally:
        server.terminate()
        server.wait()
    if native.returncode:
        raise SystemExit(f"native run failed:\n{native.stdout}\n{native.stderr}")

    script = HERE / "smoke.mjs"
    if a.node_modules:
        # ESM resolves `pyodide` from the script's directory upwards: run a
        # copy placed next to that node_modules.
        run_dir = Path(a.node_modules).resolve().parent / "tsc-smoke"
        run_dir.mkdir(exist_ok=True)
        for f in ("smoke.mjs", "slice.py"):
            (run_dir / f).write_text((HERE / f).read_text())
        script = run_dir / "smoke.mjs"
    browser = subprocess.run(["node", str(script), str(Path(a.wheel).resolve())], capture_output=True, text=True)
    if browser.returncode:
        raise SystemExit(f"pyodide run failed:\n{browser.stdout}\n{browser.stderr}")

    n, b = last_json(native.stdout), last_json(browser.stdout)
    print("native :", json.dumps(n, sort_keys=True))
    print("pyodide:", json.dumps(b, sort_keys=True))
    if n != b:
        print("DIFFERENT")
        return 1
    print("equal")
    return 0


if __name__ == "__main__":
    sys.exit(main())
