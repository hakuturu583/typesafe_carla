# The Python-API compatibility shortcuts (README: "Writing new scenarios").
#
# A shortcut is a path the static check cannot verify for the actor kind or
# the argument type: `world.get_actor(i).apply_control(...)` on a plain Actor,
# a Vector3D passed where a Location is expected, ... The Actor shortcuts are
# declared `@deprecated` (typing_extensions), so a type checker reports every
# use (ty's `deprecated` rule; make it an error for a strict check); a
# Location passed as a Vector3D, or the reverse, type-checks. At run time
# each prints a warning the first time it is used, and is an error with
# TYPESAFE_CARLA_STRICT=1.

from __future__ import annotations

import os
import sys
import threading

__all__ = ["STRICT", "compat_shortcut"]

STRICT = os.environ.get("TYPESAFE_CARLA_STRICT", "0") not in ("", "0")

_warned: set[str] = set()
_lock = threading.Lock()


def compat_shortcut(name: str, what: str, instead: str) -> None:
    """Marks the Python-API compatibility shortcut `name`: a TypeError in strict
    mode, otherwise a warning once per `what` (which starts with
    "[tsc-compat] ") that it is not statically checked."""
    if STRICT:
        raise TypeError("strict mode: " + instead + " (" + name + " is a Python-API compatibility shortcut)")
    with _lock:
        if what in _warned:
            return
        _warned.add(what)
    if os.getenv("TYPESAFE_CARLA_COMPAT_WARNINGS", "1") == "0":
        return
    # The Actor shortcuts are @deprecated; a Location passed as a Vector3D (or
    # the reverse) type-checks, as both are Vector3D.
    reported = "a type checker reports it as deprecated; " if name.startswith("Actor.") else ""
    sys.stderr.write(
        f"typesafe_carla: warning: {what[13:]} is a Python-API compatibility path that is not "
        f"statically checked; {instead} ({reported}"
        f"TYPESAFE_CARLA_STRICT=1 makes it an error, TYPESAFE_CARLA_COMPAT_WARNINGS=0 silences "
        f"this warning)\n"
    )
