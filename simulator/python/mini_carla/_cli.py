"""The ``mini-carla`` command: the simulator, run in this process by the
extension (``mini_carla._native.serve``).

The simulator serves until the process is stopped. SIGINT and SIGTERM get
their default actions back, so Ctrl-C and ``Simulator.stop()`` end it as they
end the executable: the simulator runs in Rust, where Python's own handlers
would wait for it.
"""

from __future__ import annotations

import signal
import sys
from typing import Optional, Sequence


def main(argv: Optional[Sequence[str]] = None) -> int:
    from . import _native

    signal.signal(signal.SIGINT, signal.SIG_DFL)
    signal.signal(signal.SIGTERM, signal.SIG_DFL)
    return _native.serve(list(sys.argv[1:] if argv is None else argv))


def entry() -> None:
    sys.exit(main())


if __name__ == "__main__":
    entry()
