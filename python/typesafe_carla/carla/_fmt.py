# Float formatting for str(): the CARLA Python API's text format.
#
# The official binding prints floats two ways (PythonAPI/carla/include/PythonAPI.h):
#   - std::to_string(v), i.e. printf("%f"): fixed, 6 decimals ("1.000000");
#   - `out << v` on a default std::ostream, i.e. printf("%g"): 6 significant
#     digits, trailing zeros removed ("0.05", "1e-07", "300").
# Python's %-formatting does both exactly as glibc does: the double's exact
# decimal value rounded half-to-even ("%f" of 0.0078125 is "0.007812"), the
# sign of -0.0 kept ("-0.000000"), every integer digit of large values
# ("100000002004087734272.000000"). Only NaN is spelled here, with its sign
# ("-nan"), as glibc spells it.
#
# Most LibCarla fields are `float`; C++ widens them to double before
# formatting, so the *32 variants round to float32 first (Location(x=1e20)
# prints 100000002004087734272.000000, as in the official module).


from __future__ import annotations

import math
from collections.abc import Iterable

from ._eq import _fields
from ._rt import _f32


def _sign(x: float) -> str:
    return "-" if math.copysign(1.0, x) < 0.0 else ""


def _special(x: float) -> str:
    """nan/inf spelled as glibc does ("" for finite values)."""
    if math.isnan(x):
        return _sign(x) + "nan"
    if math.isinf(x):
        return _sign(x) + "inf"
    return ""


def fmt_f(x: float, precision: int = 6) -> str:
    """printf("%.<precision>f", x); with the default, std::to_string(double).
    Python's %-formatting rounds exactly as glibc's printf; only nan and inf
    are spelled differently (glibc keeps a NaN's sign)."""
    return _special(x) or "%.*f" % (precision, x)


def fmt_g(x: float, precision: int = 6) -> str:
    """printf("%.<precision>g", x); with the default, `std::ostream << x`."""
    return _special(x) or "%.*g" % (max(precision, 1), x)


def fmt_f32(x: float) -> str:
    """std::to_string of a C++ `float` field."""
    return fmt_f(_f32(x))


def fmt_g32(x: float) -> str:
    """`std::ostream << v` of a C++ `float` field."""
    return fmt_g(_f32(x))


def fmt_bool(b: bool) -> str:
    """The binding's boolalpha(): "True" / "False"."""
    return "True" if b else "False"


def fmt_b01(b: bool) -> str:
    """A C++ bool through std::to_string or `<<` (no boolalpha): "1" / "0"."""
    return "1" if b else "0"


def fmt_list(items: Iterable[object]) -> str:
    """The binding's PrintList: `[a, b]`, items as their str()."""
    return "[" + ", ".join([str(x) for x in items]) + "]"


def fmt_fields(name: str, obj: object) -> str:
    """`Name(field=value, ...)` over obj's fields in declaration order: floats
    as C++ `float` through std::to_string, bools as boolalpha, the rest by
    str(). The Python API's format for its plain-field value types.

    Convention: a field named `_x` is the storage behind a property `x` (as
    the copying vector setters, e.g. WalkerControl.direction) and prints as
    `x`. Classes formatted here must not have other private fields."""
    parts = []
    for k in _fields(obj):
        v = getattr(obj, k)
        # A field behind a property (`_direction` for `direction`) by its public name.
        key = k[1:] if k.startswith("_") else k
        if isinstance(v, bool):
            parts.append(key + "=" + fmt_bool(v))
        elif isinstance(v, float):
            parts.append(key + "=" + fmt_f32(v))
        else:
            parts.append(key + "=" + str(v))
    return name + "(" + ", ".join(parts) + ")"
