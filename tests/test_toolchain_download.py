"""The Codon download of toolchain/hatch_build.py retries a flaky endpoint.

A scheduled CI run that stops because GitHub answered one request with a 5xx
looks exactly like a real breakage, so the download tries again; only the
pinned sha256 decides what is accepted (that part is the build hook's).
"""

from __future__ import annotations

import importlib.util
import sys
import types
import urllib.error
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent


def _load_hatch_build():
    """toolchain/hatch_build.py with hatchling stubbed: it is a build
    dependency of that wheel, not a test dependency of this repository, and
    the module needs no more of it than the base class."""
    if "hatchling" not in sys.modules:
        names = ["hatchling", "hatchling.builders", "hatchling.builders.hooks",
                 "hatchling.builders.hooks.plugin",
                 "hatchling.builders.hooks.plugin.interface"]
        for name in names:
            sys.modules[name] = types.ModuleType(name)
        sys.modules[names[-1]].BuildHookInterface = type("BuildHookInterface", (), {})
    spec = importlib.util.spec_from_file_location(
        "tsc_hatch_build", ROOT / "toolchain" / "hatch_build.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


hatch_build = _load_hatch_build()


class _Response:
    def __init__(self, data: bytes) -> None:
        self._data = data

    def read(self) -> bytes:
        return self._data

    def __enter__(self):
        return self

    def __exit__(self, *_) -> bool:
        return False


def _http_error(code: int) -> urllib.error.HTTPError:
    return urllib.error.HTTPError("https://example/x", code, "boom", {}, None)


@pytest.fixture(autouse=True)
def _no_sleep(monkeypatch):
    slept: list[float] = []
    monkeypatch.setattr(hatch_build.time, "sleep", slept.append)
    return slept


def _urlopen(monkeypatch, answers):
    """Each call takes the next answer: an exception is raised, bytes are
    returned. Returns the list of calls made."""
    calls: list[str] = []

    def fake(url, timeout=None):
        calls.append(url)
        answer = answers[len(calls) - 1]
        if isinstance(answer, Exception):
            raise answer
        return _Response(answer)

    monkeypatch.setattr(hatch_build.urllib.request, "urlopen", fake)
    return calls


def test_a_server_error_is_tried_again(monkeypatch, _no_sleep):
    calls = _urlopen(monkeypatch, [_http_error(502), _http_error(503), b"codon"])
    assert hatch_build._download("https://example/x") == b"codon"
    assert len(calls) == 3
    assert _no_sleep == [2, 4]  # it waits longer each time


def test_a_dropped_connection_is_tried_again(monkeypatch):
    calls = _urlopen(monkeypatch, [urllib.error.URLError("reset"), b"codon"])
    assert hatch_build._download("https://example/x") == b"codon"
    assert len(calls) == 2


def test_a_rate_limit_is_tried_again(monkeypatch):
    calls = _urlopen(monkeypatch, [_http_error(429), b"codon"])
    assert hatch_build._download("https://example/x") == b"codon"
    assert len(calls) == 2


def test_a_missing_file_is_not(monkeypatch):
    """A 404 is the answer, not a hiccup: it fails at once, with its own error."""
    calls = _urlopen(monkeypatch, [_http_error(404)])
    with pytest.raises(urllib.error.HTTPError):
        hatch_build._download("https://example/x")
    assert len(calls) == 1


def test_it_gives_up_and_says_so(monkeypatch):
    calls = _urlopen(monkeypatch, [_http_error(503)] * hatch_build._ATTEMPTS)
    with pytest.raises(RuntimeError, match=r"after \d+ attempts"):
        hatch_build._download("https://example/x")
    assert len(calls) == hatch_build._ATTEMPTS
