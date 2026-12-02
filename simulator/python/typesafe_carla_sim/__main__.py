"""``python -m typesafe_carla_sim``: runs the simulator in the foreground.

    python -m typesafe_carla_sim --port 2000 --sync --fixed-delta 0.05
    python -m typesafe_carla_sim --map path/to/Town.xodr
    python -m typesafe_carla_sim --build          # (re)build from source first
"""

from __future__ import annotations

import argparse
import signal
import sys

from . import Simulator, SimulatorError, build


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(prog="python -m typesafe_carla_sim", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--host", default="0.0.0.0")
    p.add_argument("--port", type=int, default=2000, help="RPC port; streaming uses port + 1 (0: pick a free pair)")
    p.add_argument("--map", help="GridTown (default), a name in --maps-dir, or an .xodr file")
    p.add_argument("--maps-dir", help="directory of <Name>.xodr maps")
    p.add_argument("--sync", action="store_true", help="start in synchronous mode")
    p.add_argument("--fixed-delta", type=float, help="fixed step in seconds")
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--verbose", action="store_true", help="log every RPC call")
    p.add_argument("--server-version", help="version string to report (LibCarla warns on a mismatch)")
    p.add_argument("--build", action="store_true", help="cargo build --release first (source checkout)")
    args = p.parse_args(argv)
    try:
        if args.build:
            build()
        sim = Simulator(port=args.port, host=args.host, map=args.map, maps_dir=args.maps_dir, sync=args.sync,
                        fixed_delta=args.fixed_delta, seed=args.seed, verbose=args.verbose, log=sys.stderr,
                        server_version=args.server_version)
        sim.start()
    except SimulatorError as e:
        print(f"error: {e}", file=sys.stderr)
        return 1
    print(f"typesafe-carla-sim running: RPC {args.host}:{sim.port}, streaming {sim.streaming_port} (Ctrl-C to stop)", file=sys.stderr)

    def _stop(*_):
        sim.stop()
        sys.exit(0)

    signal.signal(signal.SIGTERM, _stop)
    try:
        return sim.wait()
    except KeyboardInterrupt:
        sim.stop()
        return 0


if __name__ == "__main__":
    sys.exit(main())
