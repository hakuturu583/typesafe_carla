"""Tests of the Python launcher: python -m pytest simulator/python/tests"""

import socket
import struct

import pytest

import typesafe_carla_sim as sim_mod
from typesafe_carla_sim import Simulator, SimulatorError


def _rpc(port, method, *args):
    """One msgpack-rpc call, as LibCarla makes it (Metadata first)."""
    msgpack = pytest.importorskip("msgpack")
    with socket.create_connection(("127.0.0.1", port), timeout=5) as s:
        s.sendall(msgpack.packb([0, 1, method, [[False], *args]]))
        unpacker = msgpack.Unpacker(raw=False)
        while True:
            unpacker.feed(s.recv(65536))
            for msg in unpacker:
                return msg


def test_start_stop_and_ports():
    with Simulator(port=0, sync=True, fixed_delta=0.05) as sim:
        assert sim.running
        for port in (sim.port, sim.streaming_port):
            socket.create_connection(("127.0.0.1", port), timeout=2).close()
        assert "GridTown" in sim.read_log()
    assert not sim.running


def test_port_in_use():
    with Simulator(port=0) as sim:
        with pytest.raises(SimulatorError, match="in use"):
            Simulator(port=sim.port).start()


def test_bad_map_fails_fast():
    with pytest.raises(SimulatorError, match="not found"):
        Simulator(port=0, map="NoSuchTown").start()


def test_rpc_roundtrip():
    with Simulator(port=0, sync=True) as sim:
        kind, _, err, result = _rpc(sim.port, "version")
        assert kind == 1 and err is None
        assert result == [[1, "1.0.0-typesafe-carla-sim"]]
        _, _, _, frame = _rpc(sim.port, "tick_cue")
        assert frame[0][0] == 1 and frame[0][1] >= 1


def test_world_stream():
    with Simulator(port=0, sync=True, fixed_delta=0.05) as sim:
        with socket.create_connection(("127.0.0.1", sim.streaming_port), timeout=5) as s:
            s.sendall(struct.pack("<I", 1))  # the episode stream
            size = struct.unpack("<I", s.recv(4, socket.MSG_WAITALL))[0]
            data = s.recv(size, socket.MSG_WAITALL)
        sensor_type, frame = struct.unpack_from("<QQ", data)
        assert sensor_type == 17  # FWorldObserver
        assert frame >= 1


def test_dump_default_map(tmp_path):
    path = sim_mod.dump_default_map(tmp_path / "GridTown.xodr")
    assert path.read_text().startswith("<?xml")
