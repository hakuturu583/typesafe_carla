"""Runs trace.py natively against a fresh mini-carla server and prints its JSON.

    python tests/parity/run_trace.py --mini-carla <binary> [--python <python>] [--out <file>]

The Python must have typesafe_carla installed (or importable); the server is
started with `--sync --fixed-delta 0.05` on a free even port (the stream port
is port + 1).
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


def run(mini_carla: str, python: str, script: Path = HERE / "trace.py", extra_env: dict[str, str] | None = None) -> dict:
    port = free_port()
    server = subprocess.Popen([mini_carla, "--port", str(port), "--sync", "--fixed-delta", "0.05"],
                              stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
    try:
        for _ in range(200):
            try:
                socket.create_connection(("127.0.0.1", port), 0.1).close()
                break
            except OSError:
                time.sleep(0.05)
        env = dict(os.environ, TSC_TRACE_HOST="127.0.0.1", TSC_TRACE_PORT=str(port), **(extra_env or {}))
        env.setdefault("TYPESAFE_CARLA_CARLA_REF", "1.0")
        done = subprocess.run([python, str(script)], env=env, capture_output=True, text=True, timeout=600)
    finally:
        server.terminate()
        server.wait()
    if done.returncode:
        raise SystemExit(f"trace failed:\n{done.stdout[-4000:]}\n{done.stderr[-4000:]}")
    for line in reversed(done.stdout.splitlines()):
        if line.startswith("{"):
            return json.loads(line)
    raise SystemExit(f"no result in:\n{done.stdout}\n{done.stderr}")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--mini-carla", required=True)
    ap.add_argument("--python", default=sys.executable)
    ap.add_argument("--out")
    ap.add_argument("--script", default="trace.py", help="trace.py or bench.py, beside this file")
    a = ap.parse_args()
    result = run(a.mini_carla, a.python, HERE / a.script)
    text = json.dumps(result, sort_keys=True, indent=1)
    if a.out:
        Path(a.out).write_text(text + "\n")
    else:
        print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
