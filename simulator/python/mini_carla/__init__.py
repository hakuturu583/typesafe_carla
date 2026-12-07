"""Python launcher for mini-carla, a CARLA-compatible traffic
simulator without rendering (LibCarla ue58-dev protocol).

    from mini_carla import Simulator

    with Simulator(port=2000, sync=True, fixed_delta=0.05) as sim:
        ...  # connect typesafe_carla (or any ue58-dev LibCarla client) to sim.port

The simulator itself is a Rust executable. It is found, in this order, at
``$MINI_CARLA_BIN``, next to this interpreter's scripts (where the
wheel installs it), on ``PATH``, or in this source checkout's
``target/release`` (``build()`` runs ``cargo build --release`` there).
"""

from __future__ import annotations

import os
import shutil
import signal
import socket
import subprocess
import sys
import sysconfig
import tempfile
import time
from pathlib import Path
from typing import IO, Optional, Sequence, Union

__version__ = "0.15.0"
__all__ = ["Simulator", "SimulatorError", "find_binary", "build", "launch", "fetch_carla_maps", "__version__"]

BINARY = "mini-carla"
ENV_BIN = "MINI_CARLA_BIN"
# simulator/python/mini_carla/__init__.py -> simulator/
_SOURCE_ROOT = Path(__file__).resolve().parents[2]

PathLike = Union[str, os.PathLike]


class SimulatorError(RuntimeError):
    """The simulator could not be found, built or started."""


def _is_crate(root: Path) -> bool:
    return (root / "Cargo.toml").is_file() and (root / "src" / "main.rs").is_file()


def find_binary() -> Optional[Path]:
    """The simulator executable, or None if there is none yet."""
    explicit = os.environ.get(ENV_BIN)
    if explicit:
        p = Path(explicit)
        if not p.is_file():
            raise SimulatorError(f"{ENV_BIN}={explicit} is not a file")
        return p
    candidates = [Path(sysconfig.get_path("scripts")) / BINARY, Path(sys.executable).parent / BINARY]
    for c in candidates:
        if c.is_file() and os.access(c, os.X_OK):
            return c
    on_path = shutil.which(BINARY)
    if on_path:
        return Path(on_path)
    if _is_crate(_SOURCE_ROOT):
        built = _SOURCE_ROOT / "target" / "release" / BINARY
        if built.is_file():
            return built
    return None


def build(release: bool = True, quiet: bool = False) -> Path:
    """Builds the simulator from this source checkout with cargo."""
    if not _is_crate(_SOURCE_ROOT):
        raise SimulatorError("not a source checkout: install the mini-carla wheel, or set " + ENV_BIN)
    cargo = shutil.which("cargo")
    if cargo is None:
        raise SimulatorError("cargo is needed to build mini-carla (https://rustup.rs)")
    cmd = [cargo, "build", "--bin", BINARY] + (["--release"] if release else [])
    result = subprocess.run(cmd, cwd=_SOURCE_ROOT, stdout=subprocess.DEVNULL if quiet else None, stderr=subprocess.PIPE if quiet else None, text=True)
    if result.returncode != 0:
        raise SimulatorError(f"cargo build failed:\n{result.stderr or ''}")
    return _SOURCE_ROOT / "target" / ("release" if release else "debug") / BINARY


def _binary(auto_build: bool) -> Path:
    found = find_binary()
    if found is not None:
        return found
    if auto_build:
        return build(quiet=True)
    raise SimulatorError(f"{BINARY} not found: install the wheel, set {ENV_BIN}, or call mini_carla.build()")


def _port_open(host: str, port: int) -> bool:
    try:
        with socket.create_connection((host, port), timeout=0.2):
            return True
    except OSError:
        return False


def free_port(host: str = "127.0.0.1") -> int:
    """A free TCP port whose successor (the streaming port) is free as well."""
    for _ in range(100):
        with socket.socket() as s:
            s.bind((host, 0))
            port = s.getsockname()[1]
        if port >= 65535:
            continue
        try:
            with socket.socket() as a, socket.socket() as b:
                a.bind((host, port))
                b.bind((host, port + 1))
            return port
        except OSError:
            continue
    raise SimulatorError("no free port pair found")


class Simulator:
    """A mini-carla process.

    Args:
        port: RPC port (CARLA's ``-carla-rpc-port``); the streaming port is
            ``port + 1``. ``0`` picks a free pair.
        host: address to listen on.
        map: ``"GridTown"`` (built in), a map name found in ``maps_dir``, a
            content pack's map, a CARLA town (``"Town10HD_Opt"``: its
            OpenDRIVE is downloaded once and cached, see
            ``fetch_carla_maps``), or a path to an ``.xodr`` file.
        maps_dir: directory of ``<Name>.xodr`` files offered by
            ``client.get_available_maps()`` / ``load_world()``.
        packs_dir: a directory, or several, whose content-pack folders
            (each holding a ``carla-pack.json``) are mounted at start, as
            CARLA's ``-carla-packs=``; ``$CARLA_PACKS`` is read too.
            ``client.mount_content_pack(folder)`` mounts one later.
        sync: start in synchronous mode (the client ticks the world).
        fixed_delta: fixed simulation step in seconds (``None``: real time).
        seed: random seed (walker destinations, episode ids).
        verbose: log every RPC call to the simulator's stderr.
        log: where the simulator's output goes: a path, an open file, or
            ``None`` for a temporary file (see ``log_path``).
        extra_args: more command-line arguments.
        auto_build: build with cargo when no executable is found.
        server_version: what the server reports as its version; LibCarla
            logs a mismatch warning unless it equals the client's own
            (e.g. ``"1.0-d795c0dc1"``).
    """

    def __init__(
        self,
        port: int = 2000,
        host: str = "127.0.0.1",
        map: Optional[PathLike] = None,
        maps_dir: Optional[PathLike] = None,
        packs_dir: Union[None, PathLike, Sequence[PathLike]] = None,
        sync: bool = False,
        fixed_delta: Optional[float] = None,
        seed: int = 1,
        verbose: bool = False,
        log: Union[None, PathLike, IO[str]] = None,
        extra_args: Sequence[str] = (),
        auto_build: bool = True,
        server_version: Optional[str] = None,
    ) -> None:
        self.host = host
        self.port = port if port else free_port(host)
        self.map = None if map is None else str(map)
        self.maps_dir = None if maps_dir is None else str(maps_dir)
        if packs_dir is None:
            self.packs_dirs: list[str] = []
        elif isinstance(packs_dir, (str, os.PathLike)):
            self.packs_dirs = [os.fspath(packs_dir)]
        else:
            self.packs_dirs = [os.fspath(d) for d in packs_dir]
        self.sync = sync
        self.fixed_delta = fixed_delta
        self.seed = seed
        self.verbose = verbose
        self.extra_args = list(extra_args)
        self.auto_build = auto_build
        self.server_version = server_version
        self._log_arg = log
        self._log_file: Optional[IO[str]] = None
        self.log_path: Optional[Path] = None
        self.process: Optional[subprocess.Popen] = None

    @property
    def streaming_port(self) -> int:
        return self.port + 1

    def command(self) -> list[str]:
        cmd = [str(_binary(self.auto_build)), "--host", self.host, "--port", str(self.port), "--seed", str(self.seed)]
        if self.map:
            cmd += ["--map", self.map]
        if self.maps_dir:
            cmd += ["--maps-dir", self.maps_dir]
        if self.packs_dirs:
            cmd += ["--packs-dir", ";".join(self.packs_dirs)]
        if self.sync:
            cmd.append("--sync")
        if self.fixed_delta is not None:
            cmd += ["--fixed-delta", repr(float(self.fixed_delta))]
        if self.verbose:
            cmd.append("--verbose")
        if self.server_version:
            cmd += ["--server-version", self.server_version]
        return cmd + self.extra_args

    def start(self, timeout: float = 30.0) -> "Simulator":
        """Starts the process and waits until both ports accept connections."""
        if self.running:
            return self
        connect_host = "127.0.0.1" if self.host in ("0.0.0.0", "") else self.host
        if _port_open(connect_host, self.port):
            raise SimulatorError(f"port {self.port} is already in use (another simulator or CARLA server?)")
        cmd = self.command()
        if self._log_arg is None:
            fd, name = tempfile.mkstemp(prefix="mini-carla-", suffix=".log")
            self._log_file = os.fdopen(fd, "w")
            self.log_path = Path(name)
        elif isinstance(self._log_arg, (str, os.PathLike)):
            self.log_path = Path(self._log_arg)
            self._log_file = open(self.log_path, "w")
        else:
            self._log_file = self._log_arg
        self.process = subprocess.Popen(cmd, stdout=self._log_file, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.process.poll() is not None:
                raise SimulatorError(f"mini-carla exited with {self.process.returncode}:\n{self.read_log()}")
            if _port_open(connect_host, self.port) and _port_open(connect_host, self.streaming_port):
                return self
            time.sleep(0.05)
        self.stop()
        raise SimulatorError(f"mini-carla did not open port {self.port} within {timeout} s:\n{self.read_log()}")

    def read_log(self) -> str:
        if self._log_file is not None:
            try:
                self._log_file.flush()
            except (OSError, ValueError):
                pass
        if self.log_path is not None and self.log_path.exists():
            return self.log_path.read_text(errors="replace")
        return ""

    @property
    def running(self) -> bool:
        return self.process is not None and self.process.poll() is None

    def wait(self, timeout: Optional[float] = None) -> int:
        """Waits for the process to exit; returns its exit code."""
        if self.process is None:
            raise SimulatorError("not started")
        return self.process.wait(timeout)

    def stop(self, timeout: float = 5.0) -> None:
        """Stops the process (SIGTERM, then SIGKILL)."""
        if self.process is not None and self.process.poll() is None:
            self.process.send_signal(signal.SIGTERM)
            try:
                self.process.wait(timeout)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        if self._log_file is not None and self._log_file is not self._log_arg:
            self._log_file.close()
        self._log_file = None

    def __enter__(self) -> "Simulator":
        return self.start()

    def __exit__(self, *exc) -> None:
        self.stop()

    def __repr__(self) -> str:
        state = "running" if self.running else "stopped"
        return f"<Simulator {self.host}:{self.port} map={self.map or 'GridTown'} {state}>"


def launch(**kwargs) -> Simulator:
    """Starts a Simulator (see its arguments) and returns it, running."""
    return Simulator(**kwargs).start()


def fetch_carla_maps(*names: str, auto_build: bool = True) -> dict[str, Path]:
    """Downloads the OpenDRIVE of CARLA's towns (all of them without names)
    into mini-carla's cache, so that a simulator loads them offline
    (``MINI_CARLA_OFFLINE=1``); returns each town's cached file.

    They come from CARLA's content repository (Bitbucket
    ``carla-simulator/carla-content``) at the commit mini-carla pins, checked
    against their SHA-256. ``$MINI_CARLA_CACHE_DIR`` overrides the cache
    (default ``~/.cache/mini-carla``).
    """
    out = subprocess.run(
        [str(_binary(auto_build)), "--fetch-carla-maps", *names], check=True, stdout=subprocess.PIPE, text=True
    ).stdout
    return {name: Path(path) for name, path in (line.split(" ", 1) for line in out.splitlines() if line)}


def dump_default_map(path: PathLike) -> Path:
    """Writes the built-in GridTown OpenDRIVE to ``path``."""
    subprocess.run([str(_binary(True)), "--dump-map", str(path)], check=True)
    return Path(path)

