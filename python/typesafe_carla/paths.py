"""Locates the files typesafe_carla ships: the native library and the C header.

Two layouts are supported:

* installed wheel::

      site-packages/typesafe_carla/_native/libtypesafe_carla_ffi.so
      site-packages/typesafe_carla/_native/refs/<CARLA ref>/libtypesafe_carla_ffi.so

  A release wheel carries one native library per CARLA ref it was built
  for (``tools/release_carla_refs.txt``): the default ref's in ``_native/``,
  every other one's in ``_native/refs/<ref>/``, each with its own
  ``BUILD_INFO.json`` and license notices. ``TYPESAFE_CARLA_CARLA_REF``
  selects one (default: the one in ``_native/``). A client must match the
  server's CARLA branch: their RPC messages differ.

* source checkout (development)::

      <repo>/native/include/typesafe_carla/ffi.h
      <repo>/build/libtypesafe_carla_ffi.so      (cmake -S . -B build)
"""

from __future__ import annotations

import os
import sys
from collections.abc import MutableMapping
from pathlib import Path

LIBRARY_NAME = "libtypesafe_carla_ffi.so"

ENV_LIB = "TYPESAFE_CARLA_LIB"
ENV_BUILD_DIR = "TYPESAFE_CARLA_BUILD_DIR"
ENV_CARLA_REF = "TYPESAFE_CARLA_CARLA_REF"
# _native/<REFS_DIR>/<ref>/: the native libraries of the non-default CARLA refs.
REFS_DIR = "refs"

_PACKAGE_DIR = Path(__file__).resolve().parent


class PathError(RuntimeError):
    pass


def _source_root() -> Path | None:
    """The repository root when running from a source checkout."""
    root = _PACKAGE_DIR.parent.parent
    if (root / "native" / "include" / "typesafe_carla" / "ffi.h").is_file():
        return root
    return None


def _installed_dirs(name: str) -> list[Path]:
    """Candidate data directories next to the installed package.

    For editable installs the Python sources stay in the checkout while
    CMake-installed data goes to site-packages, so also look at every
    ``typesafe_carla`` directory on the import path.
    """
    import sys

    dirs = [_PACKAGE_DIR / name]
    for entry in sys.path:
        candidate = Path(entry or ".") / "typesafe_carla" / name
        if candidate not in dirs:
            dirs.append(candidate)
    return dirs


def include_dir() -> Path:
    """Directory holding ``typesafe_carla/ffi.h``, the C ABI header (for sensor
    plugins: docs/design.md "Sensor sources")."""
    root = _source_root()
    if root is not None:
        return root / "native" / "include"
    for candidate in _installed_dirs("_include"):
        if (candidate / "typesafe_carla" / "ffi.h").is_file():
            return candidate
    raise PathError("typesafe_carla C header not found; the installation is incomplete")


def _recorded_ref(directory: Path) -> str | None:
    """The CARLA ref BUILD_INFO.json in `directory` names, if any."""
    import json

    try:
        return json.loads((directory / "BUILD_INFO.json").read_text()).get("carla_git_ref")
    except (OSError, ValueError, AttributeError):
        return None


def _native_dirs(native: Path) -> dict[str, Path]:
    """{CARLA ref: directory of its library} of one ``_native`` directory, the
    default ref (``_native/`` itself) first."""
    found: dict[str, Path] = {}
    if (native / LIBRARY_NAME).is_file():
        found[_recorded_ref(native) or ""] = native
    refs = native / REFS_DIR
    if refs.is_dir():
        for d in sorted(refs.iterdir()):
            if (d / LIBRARY_NAME).is_file():
                found.setdefault(d.name, d)
    return found


def carla_refs() -> dict[str, Path]:
    """The CARLA refs this installation has a native library for, the default
    first: {ref: library}. Empty if there is none (a checkout without a build)."""
    for candidate in _installed_dirs("_native"):
        found = _native_dirs(candidate)
        if found:
            return {ref: d / LIBRARY_NAME for ref, d in found.items()}
    return {}


def native_library() -> Path:
    """Absolute path of libtypesafe_carla_ffi.so (of the CARLA ref
    ``TYPESAFE_CARLA_CARLA_REF`` selects, if set)."""
    override = os.environ.get(ENV_LIB)
    if override:
        path = Path(override).expanduser().resolve()
        if not path.is_file():
            raise PathError(f"{ENV_LIB}={override} does not exist")
        return path
    wanted = os.environ.get(ENV_CARLA_REF) or None
    # In a source checkout the developer's CMake build wins over whatever an
    # (editable) install compiled, so that rebuilding is enough to test changes.
    root = _source_root()
    if root is not None:
        explicit = os.environ.get(ENV_BUILD_DIR)
        build_dir = Path(explicit).expanduser().resolve() if explicit else root / "build"
        if (build_dir / LIBRARY_NAME).is_file():
            built = _recorded_ref(build_dir)
            if wanted is not None and built != wanted:
                raise PathError(
                    f"{ENV_CARLA_REF}={wanted}, but {build_dir} is built from "
                    f"CARLA {built}; configure it with -DTSC_CARLA_GIT_REF={wanted} "
                    f"or unset {ENV_CARLA_REF}"
                )
            return (build_dir / LIBRARY_NAME).resolve()
        if explicit:
            raise PathError(f"{ENV_BUILD_DIR}={explicit}: no {LIBRARY_NAME} in {build_dir}")
    for candidate in _installed_dirs("_native"):
        found = _native_dirs(candidate)
        if not found:
            continue
        if wanted is None:
            return (next(iter(found.values())) / LIBRARY_NAME).resolve()
        if wanted in found:
            return (found[wanted] / LIBRARY_NAME).resolve()
        raise PathError(
            f"{ENV_CARLA_REF}={wanted}: this installation has native libraries for "
            f"CARLA {', '.join(r or '?' for r in found)} only"
        )
    hint = "run `cmake -S . -B build && cmake --build build`" if root else "reinstall typesafe-carla"
    raise PathError(f"{LIBRARY_NAME} not found; {hint} or set {ENV_LIB}")


def _read_build_info(directory: Path) -> dict[str, str]:
    import json

    info = directory / "BUILD_INFO.json"
    if not info.is_file():
        return {}
    return json.loads(info.read_text())


def build_info() -> dict[str, str]:
    """Contents of BUILD_INFO.json next to the native library (empty if absent).

    Keys: typesafe_carla, build_commit, backend, carla_version, carla_git_ref,
    carla_git_commit, carla_patches (the LibCarla patch id, cmake/carla-patches;
    absent in older builds).
    """
    return _read_build_info(native_library().parent)


_NATIVE_STRINGS = {
    "backend": "tsc_backend_name",
    "libcarla_version": "tsc_libcarla_version",
    "carla_git_ref": "tsc_libcarla_git_ref",
    "carla_git_commit": "tsc_libcarla_git_commit",
    "build_commit": "tsc_build_commit",
}


def native_info(lib: Path | None = None) -> dict[str, str]:
    """Version strings reported by the loaded native library.

    Keys: abi ("major.minor") plus those of ``_NATIVE_STRINGS``; getters an
    older ABI lacks read "n/a (older ABI)". Raises OSError if it cannot load.
    """
    import ctypes

    so = ctypes.CDLL(str(lib or native_library()))
    abi = so.tsc_abi_version()
    info = {"abi": f"{abi >> 16}.{abi & 0xFFFF}"}
    for key, name in _NATIVE_STRINGS.items():
        fn = getattr(so, name, None)
        if fn is None:
            info[key] = "n/a (older ABI)"
        else:
            fn.restype = ctypes.c_char_p
            info[key] = fn().decode()
    return info


ENV_SENSOR_PLUGIN = "TYPESAFE_CARLA_SENSOR_PLUGIN"
SENSOR_PLUGIN_GROUP = "typesafe_carla.sensor_plugins"


def sensor_plugin() -> tuple[str, str] | None:
    """The sensor plugin to load (ABI 5.3, docs/design.md "Sensor sources"), as
    (path, origin): ``TYPESAFE_CARLA_SENSOR_PLUGIN`` if set (empty: none), else
    the first installed package whose ``typesafe_carla.sensor_plugins`` entry
    point (a callable returning the plugin's path, or None when the package is
    not configured, e.g. carla_canvas without ``CARLA_CANVAS_CONFIG``) gives one.
    """
    if ENV_SENSOR_PLUGIN in os.environ:
        path = os.environ[ENV_SENSOR_PLUGIN]
        return (path, ENV_SENSOR_PLUGIN) if path else None
    from importlib.metadata import entry_points

    for ep in sorted(entry_points(group=SENSOR_PLUGIN_GROUP), key=lambda e: e.name):
        try:
            path = ep.load()()
        except Exception as e:  # a broken plugin package must not break the import
            print(f"typesafe_carla: sensor plugin entry point {ep.name!r} failed: {e}", file=sys.stderr)
            continue
        if path:
            return str(path), f"entry point {ep.name!r} ({ep.value})"
    return None


def set_sensor_plugin_environment(env: MutableMapping[str, str] | None = None) -> str | None:
    """Sets TYPESAFE_CARLA_SENSOR_PLUGIN in env (default os.environ) from
    sensor_plugin() unless already set; returns the path, or None."""
    target: MutableMapping[str, str] = os.environ if env is None else env
    if ENV_SENSOR_PLUGIN in target:
        return target[ENV_SENSOR_PLUGIN] or None
    found = sensor_plugin()
    if found is None:
        return None
    target[ENV_SENSOR_PLUGIN] = found[0]
    return found[0]


ENV_CACHE_DIR = "TYPESAFE_CARLA_CACHE_DIR"


def _cache_root() -> Path:
    explicit = os.environ.get(ENV_CACHE_DIR)
    if explicit:
        return Path(explicit).expanduser()
    xdg = os.environ.get("XDG_CACHE_HOME")
    return (Path(xdg) if xdg else Path.home() / ".cache") / "typesafe-carla"
