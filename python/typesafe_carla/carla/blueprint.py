# Blueprints: BlueprintLibrary, ActorBlueprint, ActorAttribute.


from __future__ import annotations

from collections.abc import Iterator
from ctypes import (
    c_int32,
    c_size_t,
    c_void_p,
)

from ._enum import _Enum, _finish
from ._eq import _f32_eq
from ._ffi import (
    TSC_INVALID_ARGUMENT,
    TSC_TYPE_ERROR,
    CActorAttribute,
    CColor,
    CString,
    CStringList,
    Handle,
    copy_string,
    take_string,
    take_string_list,
    tsc_actor_attribute_free,
    tsc_actor_blueprint_get_attribute,
    tsc_actor_blueprint_get_attribute_ids,
    tsc_actor_blueprint_get_id,
    tsc_actor_blueprint_get_recommended_values,
    tsc_actor_blueprint_get_tags,
    tsc_actor_blueprint_has_attribute,
    tsc_actor_blueprint_has_tag,
    tsc_actor_blueprint_match_tags,
    tsc_actor_blueprint_set_attribute,
    tsc_actor_blueprint_size,
    tsc_blueprint_library_filter,
    tsc_blueprint_library_filter_by_attribute,
    tsc_blueprint_library_find,
    tsc_blueprint_library_get,
    tsc_blueprint_library_size,
)
from ._fmt import fmt_bool, fmt_g32, fmt_list
from ._rt import _cstr
from .errors import CarlaError, _check, _normalize_index


@_finish
class ActorAttributeType(_Enum):
    Bool = 0
    Int = 1
    Float = 2
    String = 3
    RGBColor = 4


def _type_name(t: int) -> str:
    if t == ActorAttributeType.Bool:
        return "bool"
    if t == ActorAttributeType.Int:
        return "int"
    if t == ActorAttributeType.Float:
        return "float"
    if t == ActorAttributeType.String:
        return "str"
    if t == ActorAttributeType.RGBColor:
        return "RGBColor"
    return "unknown"


class Color:
    r: int
    g: int
    b: int
    a: int
    __slots__ = ("r", "g", "b", "a")

    def __init__(self, r: int = 0, g: int = 0, b: int = 0, a: int = 255) -> None:
        self.r = r
        self.g = g
        self.b = b
        self.a = a

    def __eq__(self, other: object) -> bool:
        """r, g and b, as LibCarla: alpha is not compared."""
        if not isinstance(other, Color):
            return NotImplemented
        return self.r == other.r and self.g == other.g and self.b == other.b

    def __ne__(self, other: object) -> bool:
        return not (self == other)

    __hash__ = object.__hash__  # identity, as the Python API's

    def _to_c(self) -> CColor:
        for v in (self.r, self.g, self.b, self.a):
            if v < 0 or v > 255:
                raise CarlaError(f"color component {v} is out of [0, 255]", TSC_INVALID_ARGUMENT)
        return CColor(int(self.r), int(self.g), int(self.b), int(self.a))

    def __repr__(self) -> str:
        return f"Color({self.r},{self.g},{self.b},{self.a})"


def _no_values() -> list[str]:
    # Not inline in ActorAttribute.__init__: its parameter `type` shadows the
    # builtin that List[str] needs in Codon 0.19 (also in an annotation there).
    return []


class ActorAttribute:
    """A snapshot of one blueprint attribute. Typed accessors check the type."""

    id: str
    type: int  # ActorAttributeType
    is_modifiable: bool
    # The values the blueprint suggests (often none), as the Python API's
    # recommended_values; BlueprintLibrary.filter_by_attribute matches them.
    recommended_values: list[str]
    _value: str
    __slots__ = ("id", "type", "is_modifiable", "recommended_values", "_value")

    def __init__(self, id: str, type: int, is_modifiable: bool, value: str) -> None:
        self.id = id
        self.type = type
        self.is_modifiable = is_modifiable
        self._value = value
        self.recommended_values = _no_values()

    def _expect(self, t: int) -> None:
        if self.type != t:
            raise CarlaError(
                f"attribute '{self.id}' is {_type_name(self.type)}, not {_type_name(t)}", TSC_TYPE_ERROR
            )

    def as_bool(self) -> bool:
        """As LibCarla: "true" or "false" in any case; anything else raises."""
        self._expect(ActorAttributeType.Bool)
        v = self._value.lower()
        if v == "true":
            return True
        if v == "false":
            return False
        raise CarlaError(f"attribute '{self.id}' has invalid bool '{self._value}'")

    def as_int(self) -> int:
        self._expect(ActorAttributeType.Int)
        return int(self._value)

    def as_float(self) -> float:
        self._expect(ActorAttributeType.Float)
        return float(self._value)

    def as_str(self) -> str:
        self._expect(ActorAttributeType.String)
        return self._value

    # int() / float() / bool() as the official Python API, whose binding
    # defines __int__, __float__ and __bool__ (and __nonzero__) as
    # As<int>, As<float> and As<bool>: each reads the attribute as that type
    # and raises CarlaError on any other type. So `if attr:` raises for an
    # attribute that is not a Bool (test an Optional with `is None`).
    def __int__(self) -> int:
        return self.as_int()

    def __float__(self) -> float:
        return self.as_float()

    def __bool__(self) -> bool:
        return self.as_bool()

    def as_color(self) -> Color:
        self._expect(ActorAttributeType.RGBColor)
        parts = self._value.split(",")
        if len(parts) < 3:
            raise CarlaError(f"attribute '{self.id}' has malformed color '{self._value}'")
        return Color(
            int(parts[0].strip()),
            int(parts[1].strip()),
            int(parts[2].strip()),
            int(parts[3].strip()) if len(parts) > 3 else 255,
        )

    # == / != as the official Python API (LibCarla's ActorAttributeValueAccess
    # through its Boost.Python overloads). Against another attribute: the same
    # type and value (the ids are not compared). Against a str or Color: the
    # attribute read as that type (CarlaError on a mismatched type, as
    # LibCarla's BadAttributeCast; a Color without alpha). Against a float,
    # an int or a bool: the attribute read as a FLOAT, compared in float32.
    # Boost.Python's float converter accepts any Python int (bools too) and
    # it is tried before the int and bool overloads, so in the Python API
    # `int_attr == 4` and `bool_attr == True` raise and `float_attr == 1` is
    # True; so they do here. Compare `attr.as_int() == n` (or `int(attr)`)
    # instead.
    def __eq__(self, other: object) -> bool:
        if isinstance(other, ActorAttribute):
            return self.type == other.type and self._value == other._value
        if isinstance(other, Color):
            return self.as_color() == other
        if isinstance(other, str):
            return self.as_str() == other
        if isinstance(other, (int, float)):  # bools too: see above, as the official module
            return _f32_eq(self.as_float(), float(other))
        return NotImplemented

    def __ne__(self, other: object) -> bool:
        return not (self == other)

    __hash__ = object.__hash__  # identity, as the Python API's

    def __repr__(self) -> str:
        """As the Python API's str(): `ActorAttribute(id=..,type=..,value=..)`,
        with "(const)" before the ")" for a non-modifiable attribute. (The
        binding registers both `As<std::string>` and the ostream form as
        __str__; boost.python tries the later one first.)"""
        t = self.type
        if t == ActorAttributeType.String:
            v = ",type=str,value=" + self._value
        elif t == 5:  # rpc::ActorAttributeType::Vector
            v = ",type=vector,value= (not implemented yet)"
        elif t < 0 or t > 5:
            v = ",INVALID"
        else:
            v = ",type=" + ("Color" if t == ActorAttributeType.RGBColor else _type_name(t)) + ",value="
            # Never raise from str(): a value the typed accessor rejects
            # (LibCarla's atoi/atof are lenient) prints as its raw text.
            try:
                if t == ActorAttributeType.Bool:
                    v += fmt_bool(self.as_bool())
                elif t == ActorAttributeType.Int:
                    v += str(self.as_int())
                elif t == ActorAttributeType.Float:
                    v += fmt_g32(self.as_float())
                else:
                    v += str(self.as_color())
            except Exception:
                v += self._value
        return "ActorAttribute(id=" + self.id + v + ("" if self.is_modifiable else "(const)") + ")"


class ActorBlueprint:
    """A copy of a library blueprint; set_attribute does not affect the library."""

    _h: Handle
    __slots__ = ("_h",)

    def __init__(self, h: Handle) -> None:
        self._h = h

    @property
    def id(self) -> str:
        out = (CString * (1))()
        _check(tsc_actor_blueprint_get_id(self._h.ptr, out))
        return take_string(out)

    def has_tag(self, tag: str) -> bool:
        out = (c_int32 * (1))()
        _check(tsc_actor_blueprint_has_tag(self._h.ptr, *_cstr(tag), out))
        return int(out[0]) != 0

    @property
    def tags(self) -> list[str]:
        """The blueprint's tags (in LibCarla's order, which is unspecified)."""
        out = (CStringList * (1))()
        _check(tsc_actor_blueprint_get_tags(self._h.ptr, out))
        return take_string_list(out)

    def match_tags(self, wildcard_pattern: str) -> bool:
        """Whether the id or any tag matches the shell-style wildcard pattern."""
        out = (c_int32 * (1))()
        _check(tsc_actor_blueprint_match_tags(self._h.ptr, *_cstr(wildcard_pattern), out))
        return int(out[0]) != 0

    def has_attribute(self, id: str) -> bool:
        out = (c_int32 * (1))()
        _check(tsc_actor_blueprint_has_attribute(self._h.ptr, *_cstr(id), out))
        return int(out[0]) != 0

    def get_attribute(self, id: str) -> ActorAttribute:
        """Raises IndexError if the blueprint has no such attribute."""
        out = (CActorAttribute * (1))()
        _check(tsc_actor_blueprint_get_attribute(self._h.ptr, *_cstr(id), out))
        a = out[0]
        result = ActorAttribute(
            copy_string(a.id), int(a.type), int(a.is_modifiable) != 0, copy_string(a.value)
        )
        tsc_actor_attribute_free(out)
        values = (CStringList * (1))()
        _check(tsc_actor_blueprint_get_recommended_values(self._h.ptr, *_cstr(id), values))
        result.recommended_values = take_string_list(values)
        return result

    def __len__(self) -> int:
        """The number of attributes."""
        out = (c_size_t * (1))()
        _check(tsc_actor_blueprint_size(self._h.ptr, out))
        return out[0]

    def __iter__(self) -> Iterator[ActorAttribute]:
        """The attributes (snapshots, as get_attribute returns), in LibCarla's
        order, which is unspecified (the Python API iterates the same way)."""
        out = (CStringList * (1))()
        _check(tsc_actor_blueprint_get_attribute_ids(self._h.ptr, out))
        for id in take_string_list(out):
            yield self.get_attribute(id)

    def set_attribute(self, id: str, value: str) -> None:
        """Raises IndexError for unknown attributes, CarlaError for invalid values."""
        _check(tsc_actor_blueprint_set_attribute(self._h.ptr, *_cstr(id), *_cstr(value)))

    def __repr__(self) -> str:
        return f"ActorBlueprint(id={self.id},tags=[{', '.join(self.tags)}])"


class BlueprintLibrary:
    _h: Handle
    __slots__ = ("_h",)

    def __init__(self, h: Handle) -> None:
        self._h = h

    def __len__(self) -> int:
        return tsc_blueprint_library_size(self._h.ptr)

    def _get(self, i: int) -> ActorBlueprint:
        out = (c_void_p * (1))()
        _check(tsc_blueprint_library_get(self._h.ptr, i, out))
        return ActorBlueprint(Handle(out[0]))

    def __getitem__(self, index: int) -> ActorBlueprint:
        return self._get(_normalize_index(index, len(self), "blueprint library"))

    def __iter__(self) -> Iterator[ActorBlueprint]:
        for i in range(len(self)):
            yield self._get(i)

    def find(self, id: str) -> ActorBlueprint:
        """Raises IndexError if no blueprint has this id."""
        out = (c_void_p * (1))()
        _check(tsc_blueprint_library_find(self._h.ptr, *_cstr(id), out))
        return ActorBlueprint(Handle(out[0]))

    def filter(self, wildcard_pattern: str) -> BlueprintLibrary:
        out = (c_void_p * (1))()
        _check(tsc_blueprint_library_filter(self._h.ptr, *_cstr(wildcard_pattern), out))
        return BlueprintLibrary(Handle(out[0]))

    def filter_by_attribute(self, name: str, value: str) -> BlueprintLibrary:
        """The blueprints whose attribute `name` has `value` (or lists it among
        its recommended values)."""
        out = (c_void_p * (1))()
        _check(tsc_blueprint_library_filter_by_attribute(self._h.ptr, *_cstr(name), *_cstr(value), out))
        return BlueprintLibrary(Handle(out[0]))

    def __repr__(self) -> str:
        return fmt_list(self)
