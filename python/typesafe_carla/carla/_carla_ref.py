# The CARLA ref the native library was built from, and the APIs some refs'
# LibCarla lacks.
#
# Codon checked these at compile time, against the ref a program was built
# for. Here the loaded library's ref decides, when the API is called.

from __future__ import annotations

from ._ffi import c_str, tsc_libcarla_git_ref

__all__ = ["CARLA_REF", "carla_api_missing_in"]

#: The CARLA branch, tag or SHA the loaded LibCarla was built from
#: ("local" / "mock" otherwise).
CARLA_REF: str = c_str(tsc_libcarla_git_ref())


def carla_api_missing_in(api: str, r1: str, r2: str = "", r3: str = "") -> None:
    """Raises NotImplementedError if the native library is built from CARLA
    `r1`, `r2` or `r3`, whose LibCarla has no `api`."""
    if CARLA_REF and CARLA_REF in (r1, r2, r3):
        raise NotImplementedError(
            f"{api} is not in LibCarla {CARLA_REF}: use a native library built for another CARLA "
            "ref (TYPESAFE_CARLA_CARLA_REF)"
        )
