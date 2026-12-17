# Callback registry and dispatcher (design section 15): sensor callbacks
# (Sensor.listen) and world tick callbacks (World.on_tick, issue #21).
#
# LibCarla's threads only fill native queues (one per sensor, one per tick
# callback). As in CARLA's Python API, callbacks run as soon as their data
# arrives (issue #89): on one background thread, the callback thread, started
# at the first callback registration (listen, listen_to_gbuffer, on_tick). It
# waits for LibCarla's queue signal through ctypes, without the GIL.
#
# Where no thread can be started (Pyodide), or after stop_callback_thread(),
# callbacks run on the program's thread at the dispatch points (World.tick(),
# World.wait_for_tick(), Client.apply_batch(_sync)(do_tick=True)) and in
# dispatch_callbacks().
#
# Sensor callbacks are keyed by actor id and stream (the measurements, or one
# G-buffer texture of Sensor.listen_to_gbuffer, issue #33), so destroying a
# sensor through any handle (an Actor, a world.get_actor(id) handle, a batch
# DestroyActor) drops its callbacks; tick callbacks by (client, LibCarla
# callback id), as LibCarla keeps them per client (Simulator), across
# load_world.
#
# Every registry operation and every delivered item holds one lock, _lock, so
# once stop() returns no callback of the stream runs, not even one in
# progress. The lock is fair (_gate): the callback thread, which re-takes it
# for every item, cannot starve the program's stop() or destroy().

from __future__ import annotations

import atexit
import os
import sys
import threading
import time
import traceback
from collections.abc import Callable
from ctypes import c_int32, c_size_t, c_uint64, c_void_p

from ._ffi import (
    Handle,
    last_error,
    tsc_handle_release,
    tsc_handle_retain,
    tsc_queue_signal_count,
    tsc_queue_signal_notify,
    tsc_queue_signal_wait,
    tsc_sensor_gbuffer_pending_count,
    tsc_sensor_gbuffer_poll,
    tsc_sensor_pending_count,
    tsc_sensor_poll,
    tsc_sensor_stop,
    tsc_sensor_stop_gbuffer,
    tsc_tick_listener_pending_count,
    tsc_tick_listener_poll,
    tsc_tick_listener_stop,
    tsc_tick_listener_wait_for_frame,
    tsc_world_get_client_token,
)
from ._rt import _cobj
from .errors import CarlaError, _check

__all__ = [
    "attach_current_thread",
    "auto_dispatch",
    "callback_thread_running",
    "detach_current_thread",
    "dispatch_callbacks",
    "dispatch_sensor_callbacks",
    "queue_signal_count",
    "set_auto_dispatch",
    "start_callback_thread",
    "stop_callback_thread",
    "wait_queue_signal",
]


class _Listener:
    __slots__ = ("active", "actor_id", "callback", "callback_id", "client_token", "gbuffer", "handle", "tick")

    def __init__(
        self,
        actor_id: int,
        tick: bool,
        client_token: int,
        callback_id: int,
        handle: Handle,
        callback: Callable[[int], None],
        gbuffer: int = -1,
    ) -> None:
        self.actor_id = actor_id  # the sensor actor; -1 for a tick callback
        self.gbuffer = gbuffer  # sensors: the G-buffer texture id, or -1 for the measurements
        self.tick = tick  # a World.on_tick callback (handle: a tick listener)
        self.client_token = client_token  # tick callbacks: the world's episode id
        self.callback_id = callback_id  # tick callbacks: LibCarla's callback id
        self.handle = handle  # the listening sensor / tick listener; keeps the stream alive
        # Takes ownership of one new handle: a SensorData (sensor.py wraps it)
        # or a WorldSnapshot (world.py).
        self.callback = callback
        self.active = True  # False once unregistered (the list may be iterated meanwhile)


_listeners: list[_Listener] = []  # in registration order
_dispatching = False
_auto_dispatch = True  # whether the dispatch points (World.tick(), ...) dispatch

# The callback thread. TYPESAFE_CARLA_CALLBACK_THREAD=0 keeps callbacks at the
# dispatch points until start_callback_thread() is called.
_thread: threading.Thread | None = None
_thread_pid = 0
_thread_stop = False  # asks the callback thread to exit
_autostart_pending = os.environ.get("TYPESAFE_CARLA_CALLBACK_THREAD", "1") not in ("", "0")
_atexit_registered = False

_lock = threading.RLock()
_gate = threading.Lock()
_owner = threading.local()


class _Locked:
    """`with _Locked():` holds _lock, fairly (see the module comment)."""

    __slots__ = ()

    def __enter__(self) -> None:
        depth = getattr(_owner, "depth", 0)
        if depth:  # re-entrant: no gate
            _lock.acquire()
        else:
            with _gate:
                _lock.acquire()
        _owner.depth = depth + 1

    def __exit__(self, *exc: object) -> None:
        _owner.depth -= 1
        _lock.release()


def _threaded() -> bool:
    return _thread is not None and _thread_pid == os.getpid()


def _maybe_autostart() -> None:
    """Starts the callback thread at the first callback registration
    (Sensor.listen(callback), listen_to_gbuffer, World.on_tick), unless the
    program started or stopped it itself, or no thread can be started. Not
    from a callback being dispatched (it would race with that dispatch):
    then at the next registration."""
    global _autostart_pending
    if _autostart_pending and not _threaded() and not _dispatching:
        try:
            start_callback_thread()
        except RuntimeError:
            _autostart_pending = False  # e.g. Pyodide: callbacks stay at the dispatch points


def _find_callback(actor_id: int, gbuffer: int = -1) -> int:
    """The sensor stream's listener: the measurements, or a G-buffer texture."""
    with _Locked():
        for i, entry in enumerate(_listeners):
            if not entry.tick and entry.actor_id == actor_id and entry.gbuffer == gbuffer:
                return i
        return -1


def _find_tick_callback(client_token: int, callback_id: int) -> int:
    for i, entry in enumerate(_listeners):
        if entry.tick and entry.client_token == client_token and entry.callback_id == callback_id:
            return i
    return -1


def _pop_item(listener: _Listener) -> _cobj:
    """The oldest queued item (a new handle), or None."""
    if not listener.tick:
        return _pop(listener.handle, listener.gbuffer)
    out = c_void_p()
    _check(tsc_tick_listener_poll(listener.handle.ptr, out))
    return out.value


def _pop(h: Handle, gbuffer: int = -1) -> _cobj:
    """The oldest queued measurement of a sensor (a new handle), or None; of
    one of its G-buffer textures if gbuffer >= 0."""
    out = c_void_p()
    if gbuffer < 0:
        _check(tsc_sensor_poll(h.ptr, out))
    else:
        _check(tsc_sensor_gbuffer_poll(h.ptr, gbuffer, out))
    return out.value


def _pending(listener: _Listener) -> int:
    """How many items are queued for the listener."""
    out = c_size_t()
    if listener.tick:
        _check(tsc_tick_listener_pending_count(listener.handle.ptr, out))
    elif listener.gbuffer < 0:
        _check(tsc_sensor_pending_count(listener.handle.ptr, out))
    else:
        _check(tsc_sensor_gbuffer_pending_count(listener.handle.ptr, listener.gbuffer, out))
    return out.value


def _stop_stream(h: Handle, gbuffer: int) -> None:
    """Stops a sensor's measurements (gbuffer < 0) or one G-buffer texture;
    best effort: the stream may already be gone."""
    if gbuffer < 0:
        tsc_sensor_stop(h.ptr)
    else:
        tsc_sensor_stop_gbuffer(h.ptr, gbuffer)


def _discard_pending(h: Handle, gbuffer: int = -1) -> None:
    while True:
        p = _pop(h, gbuffer)
        if not p:
            break
        tsc_handle_release(p)  # now: it may own a large buffer


def _remove(i: int) -> None:
    """Unregisters _listeners[i]: stops its stream and discards what it has
    not received (best effort: the stream may already be gone). The caller
    holds _Locked."""
    listener = _listeners.pop(i)
    listener.active = False
    if listener.tick:
        tsc_tick_listener_stop(listener.handle.ptr)  # also drops the queued snapshots
        listener.handle.release()
    else:
        _stop_stream(listener.handle, listener.gbuffer)
        _discard_pending(listener.handle, listener.gbuffer)


def _unregister_stream(actor_id: int, gbuffer: int = -1) -> bool:
    """Drops the callback of one stream of this sensor actor (its measurements,
    or a G-buffer texture), if any: stops the stream and discards what it has
    not received. Returns whether there was one."""
    with _Locked():
        if not _listeners:
            return False
        i = _find_callback(actor_id, gbuffer)
        if i < 0:
            return False
        _remove(i)
        return True


def _unregister_callback(actor_id: int) -> bool:
    """Drops every callback of this sensor actor (it has been destroyed): its
    measurements and any G-buffer textures left (_stop_gbuffers should have
    run before the destroy). Returns whether there was one."""
    with _Locked():
        found = False
        i = 0
        while i < len(_listeners):
            if not _listeners[i].tick and _listeners[i].actor_id == actor_id:
                _remove(i)
                found = True
            else:
                i += 1
        return found


def _stop_gbuffers(actor_id: int) -> None:
    """Stops and drops this sensor actor's G-buffer callbacks. Call it BEFORE
    destroying the actor: LibCarla's StopGBuffer asks the server for the
    stream token first, which fails once the actor is gone, and the stream
    would then never be unsubscribed (its client keeps reconnecting)."""
    with _Locked():
        i = 0
        while i < len(_listeners):
            entry = _listeners[i]
            if not entry.tick and entry.actor_id == actor_id and entry.gbuffer >= 0:
                _remove(i)
            else:
                i += 1


def _register_callback(
    actor_id: int, handle: Handle, callback: Callable[[int], None], gbuffer: int = -1
) -> None:
    with _Locked():
        _unregister_stream(actor_id, gbuffer)
        _listeners.append(_Listener(actor_id, False, 0, 0, handle, callback, gbuffer))
    _maybe_autostart()


def _register_tick_callback(
    client_token: int, callback_id: int, handle: Handle, callback: Callable[[int], None]
) -> None:
    with _Locked():
        _listeners.append(_Listener(-1, True, client_token, callback_id, handle, callback))
    _maybe_autostart()


def _unregister_tick_callback(client_token: int, callback_id: int) -> bool:
    """Removes a World.on_tick callback and drops its queued snapshots.
    Returns whether there was one."""
    with _Locked():
        i = _find_tick_callback(client_token, callback_id)
        if i < 0:
            return False
        _remove(i)
        return True


def _await_tick_callbacks(world_ptr: _cobj, frame: int, seconds: float) -> None:
    """Waits (up to `seconds` in all) until every on_tick callback of the
    world's client has received the snapshot of `frame`. LibCarla publishes a
    tick before it runs the OnTick callbacks, so World.tick() can return
    first; this makes the dispatch that follows deliver that frame. On
    timeout the snapshot is delivered at a later dispatch point instead.
    Does nothing when the dispatch points do not dispatch (the callback
    thread, or set_auto_dispatch(False)): nothing would follow to deliver it."""
    if _threaded() or not _auto_dispatch or not any(entry.tick for entry in _listeners):
        return
    token = c_uint64()
    _check(tsc_world_get_client_token(world_ptr, token))
    deadline = time.monotonic() + max(seconds, 0.0)
    reached = c_int32()
    for entry in list(_listeners):
        if entry.tick and entry.active and entry.client_token == token.value:
            left = max(deadline - time.monotonic(), 0.0)
            p = entry.handle.ptr
            if not p:
                continue  # released meanwhile (removed)
            # Our own reference for the wait: the GIL is released while it
            # blocks, and another thread may remove this callback (_remove
            # releases the listener's handle) meanwhile.
            tsc_handle_retain(p)
            rc = tsc_tick_listener_wait_for_frame(p, frame, left, reached)
            tsc_handle_release(p)
            _check(rc)


def _deliver(listener: _Listener, on_thread: bool = False) -> int:
    """Delivers what was queued when the listener's turn began, in arrival
    order, one item at a time under _Locked: a stop() (or any other
    unregistration), which takes it too, keeps any further callback of the
    stream from starting once it returns. on_thread: the callback thread,
    which also stops on _thread_stop and reports a callback's exception
    instead of propagating it."""
    count = 0
    with _Locked():
        if not listener.active:
            return 0
        n = _pending(listener)
    for _ in range(n):
        with _Locked():
            if not listener.active or (on_thread and _thread_stop):
                break
            p = _pop_item(listener)
            if not p:
                break
            count += 1
            if on_thread:
                _call_reporting(listener, p)
            else:
                listener.callback(p)
    return count


def dispatch_callbacks() -> int:
    """Runs every registered callback on what has been queued for it: the
    callbacks of every sensor in callback mode (Sensor.listen) on the
    queued measurements, and the World.on_tick callbacks on the queued world
    snapshots. Returns how many items were delivered.

    Callbacks are visited in the order they were registered; each one's
    items are delivered in arrival order. Only items already queued when a
    callback's turn starts are delivered, so a call always returns. Never
    blocks.

    While the callback thread runs (the default once a callback is
    registered, where threads exist), that thread delivers everything: this
    returns 0 at once, and so do the dispatch points (World.tick(),
    World.wait_for_tick(), Client.apply_batch(_sync)(..., do_tick=True)).

    If a callback raises, the pass still visits every other callback, then the
    first exception propagates to the caller (e.g. out of World.tick(), after
    the simulation has advanced); later exceptions of the same pass are
    dropped. The raising callback's remaining items stay queued for the
    next dispatch. A dispatch started from inside a callback (e.g. a callback
    that ticks) does nothing and returns 0.
    """
    global _dispatching
    if _threaded():
        return 0
    with _Locked():
        if _dispatching or not _listeners:
            return 0
        _dispatching = True
        snapshot = list(_listeners)  # callbacks may stop or listen
    count = 0
    k = 0
    finished = False
    try:
        while k < len(snapshot):
            if snapshot[k].active:
                count += _deliver(snapshot[k])
            k += 1
        finished = True
    finally:
        if not finished:
            # snapshot[k] raised: still drain the others, so one failing
            # callback cannot starve them, then let the first exception go on.
            for j in range(k + 1, len(snapshot)):
                if snapshot[j].active:
                    try:
                        _deliver(snapshot[j])
                    except BaseException:  # noqa: BLE001 - the first one propagates
                        pass
        with _Locked():
            _dispatching = False
    return count


def dispatch_sensor_callbacks() -> int:
    """The same as dispatch_callbacks() (the name from before World.on_tick):
    it runs the World.on_tick callbacks too."""
    return dispatch_callbacks()


def _dispatch_point() -> int:
    """What World.tick(), wait_for_tick() and apply_batch(_sync)(do_tick=True)
    run after the tick: dispatch_callbacks(), unless set_auto_dispatch(False)
    (an external dispatcher delivers) or the callback thread runs."""
    if not _auto_dispatch:
        return 0
    return dispatch_callbacks()


def set_auto_dispatch(enabled: bool, lock: bool = True) -> None:
    """Whether World.tick(), World.wait_for_tick() and
    Client.apply_batch(_sync)(..., do_tick=True) run the queued callbacks
    (True, the default) when the callback thread does not run. With False
    only dispatch_callbacks() runs them: for a program that runs its own
    dispatcher thread calling dispatch_callbacks(), so callbacks never run
    inside a tick. `lock` is accepted for compatibility: the registry is
    always locked. Disabling it cancels the automatic start of the callback
    thread."""
    global _auto_dispatch, _autostart_pending
    del lock
    _auto_dispatch = enabled
    if not enabled:
        _autostart_pending = False  # an external dispatcher was chosen


def auto_dispatch() -> bool:
    """See set_auto_dispatch()."""
    return _auto_dispatch


# --- Issue #86: the callback thread ----------------------------------------------


def queue_signal_count() -> int:
    """A process-wide counter that LibCarla's threads increment whenever they
    queue a measurement or world snapshot (any sensor, polling or callback
    mode, and any tick listener). For an external dispatcher: read it, call
    dispatch_callbacks(), then wait_queue_signal(count, timeout)."""
    out = c_uint64()
    _check(tsc_queue_signal_count(out))
    return out.value


def wait_queue_signal(seen: int, timeout: float) -> int:
    """Blocks up to `timeout` seconds until queue_signal_count() differs from
    `seen` (at once if it already does); returns the count. A timeout is not
    an error. The GIL is released while it blocks."""
    out = c_uint64()
    _check(tsc_queue_signal_wait(seen, timeout, out))
    return out.value


def attach_current_thread() -> bool:
    """Kept for compatibility (Codon's collector had to know every thread):
    nothing to do. Returns False."""
    return False


def detach_current_thread() -> None:
    """Kept for compatibility: nothing to do."""


def _on_callback_thread() -> bool:
    return _threaded() and threading.current_thread() is _thread


def _report(kind: str, message: str) -> None:
    """An exception escaped a callback on the callback thread (or the thread
    failed). As LibCarla's Python binding, print it and keep delivering."""
    sys.stderr.write("typesafe_carla: callback thread: " + kind + ": " + message + "\n")
    sys.stderr.flush()


def _call_reporting(listener: _Listener, p: int) -> None:
    """Runs the callback; an exception is reported, not propagated."""
    try:
        listener.callback(p)
    except Exception as e:  # noqa: BLE001 - reported, as the Python API does
        _report(type(e).__name__, str(e) + "\n" + traceback.format_exc())


def _thread_pass() -> None:
    with _Locked():
        snapshot = list(_listeners)
    for entry in snapshot:
        if _thread_stop:
            return
        if not entry.active:
            continue
        try:
            _deliver(entry, True)
        except CarlaError as e:  # polling the native queue failed
            _report("CarlaError", str(e))


def _thread_main() -> None:
    """The callback thread: drain, then block until LibCarla queues more."""
    global _thread
    seq = c_uint64()
    failed = False
    while not _thread_stop:
        if tsc_queue_signal_count(seq) != 0:
            failed = True
            break
        seen = seq.value
        _thread_pass()
        if _thread_stop:
            break
        # The timeout only bounds a missed wake-up; pushes wake it at once.
        if tsc_queue_signal_wait(seen, 1.0, seq) != 0:
            failed = True
            break
    if failed:
        _report(
            "stopped",
            "the queue signal failed (" + last_error() + "); callbacks run at the dispatch points again",
        )
        with _Locked():
            _thread = None


def _stop_at_exit() -> None:
    """atexit: stop the callback thread before the interpreter finalizes. If a
    callback does not return within 2 s, warn and exit anyway: _thread_stop
    keeps any further callback from starting."""
    global _thread_stop
    thread = _thread
    if thread is None or not _threaded() or _on_callback_thread():
        return
    _thread_stop = True
    tsc_queue_signal_notify()
    thread.join(2.0)
    if thread.is_alive():
        sys.stderr.write(
            "typesafe_carla: warning: a callback was still running 2 s after "
            "the program ended; exiting without waiting for it\n"
        )
        sys.stderr.flush()


def start_callback_thread() -> None:
    """Starts the callback thread (issue #86): a background thread that runs
    the sensor (Sensor.listen, listen_to_gbuffer) and World.on_tick callbacks
    as soon as LibCarla queues their data, as the CARLA Python API does on
    its streaming threads. The program's thread may then block (e.g. wait on
    its own queue after World.tick()) and still receive data. Idempotent: a
    call while it runs (also from a callback on it) does nothing.

    It starts by itself at the first callback registration
    (TYPESAFE_CARLA_CALLBACK_THREAD=0 turns that off). While it runs:
    - every callback runs on it, one at a time, never inside World.tick()
      etc.; dispatch_callbacks() returns 0;
    - per stream, items arrive in order; streams are visited in
      registration order;
    - listen/stop/destroy (and the other stream operations) wait for the
      callback in progress, so once stop() returns no further callback of
      that stream starts. Do not make a callback wait for the program's
      thread while it may be stopping or destroying a sensor (deadlock);
    - an exception from a callback is printed to stderr and the thread goes
      on (the Python API's behaviour), instead of propagating.

    Raises CarlaError while dispatch_callbacks() runs (e.g. from a callback
    at a dispatch point), and RuntimeError where threads cannot be started
    (Pyodide). It is stopped at interpreter exit; stop_callback_thread()
    stops it earlier."""
    global _thread, _thread_pid, _thread_stop, _autostart_pending, _atexit_registered
    if _threaded():
        _autostart_pending = False
        return
    if _dispatching:  # the dispatch in progress would race with the thread
        raise CarlaError(
            "start_callback_thread() cannot be called while "
            "dispatch_callbacks() runs (from a callback, or beside an "
            "external dispatcher)"
        )
    _autostart_pending = False
    _thread_stop = False
    thread = threading.Thread(target=_thread_main, name="typesafe_carla callbacks", daemon=True)
    thread.start()  # RuntimeError where there are no threads
    _thread = thread
    _thread_pid = os.getpid()
    if not _atexit_registered:
        _atexit_registered = True
        atexit.register(_stop_at_exit)


def stop_callback_thread() -> None:
    """Stops the callback thread, waiting for the callback in progress; then
    callbacks run at the dispatch points again (undelivered data is kept for
    them). Idempotent; also cancels the automatic start. Raises CarlaError
    from a callback on that thread."""
    global _thread, _thread_stop, _autostart_pending
    _autostart_pending = False
    thread = _thread
    if thread is None or not _threaded():
        _thread = None
        return
    if _on_callback_thread():
        raise CarlaError("stop_callback_thread() cannot be called from a callback")
    _thread_stop = True
    tsc_queue_signal_notify()
    thread.join()
    _thread = None
    _thread_stop = False


def callback_thread_running() -> bool:
    """Whether the callback thread runs (start_callback_thread())."""
    return _threaded()
