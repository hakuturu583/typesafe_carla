"""simulator/tools/carla_props_from_content.py: reading a UStaticMesh's
ExtendedBounds from an editor .uasset, on packages built here (no network;
the real meshes are in CARLA's content repository, not in this one)."""

from __future__ import annotations

import importlib.util
import struct
from pathlib import Path
from types import ModuleType

import pytest

TOOL = Path(__file__).resolve().parent.parent / "simulator" / "tools" / "carla_props_from_content.py"


def _tool() -> ModuleType:
    spec = importlib.util.spec_from_file_location("carla_props_from_content", TOOL)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


tool = _tool()

NAMES = [
    "/Script/CoreUObject",
    "BoxExtent",
    "BoxSphereBounds",
    "DoubleProperty",
    "ExtendedBounds",
    "FloatProperty",
    "None",
    "Origin",
    "SphereRadius",
    "StructProperty",
    "Vector",
]


def _fstr(s: str) -> bytes:
    raw = s.encode("latin-1") + b"\0"
    return struct.pack("<i", len(raw)) + raw


def _n(name: str) -> bytes:
    return struct.pack("<ii", NAMES.index(name), 0)


def _tag(ue5: int, name: str, ty: str, value: bytes, struct_name: str = "") -> bytes:
    """A property tag and its value, as the given UE5 object version writes it."""
    if ue5 >= 1012:
        if struct_name:
            type_name = _n(ty) + struct.pack("<i", 1) + _n(struct_name) + struct.pack("<i", 1)
            type_name += _n("/Script/CoreUObject") + struct.pack("<i", 0)
        else:
            type_name = _n(ty) + struct.pack("<i", 0)
        flags = 0x08 if struct_name else 0
        return _n(name) + type_name + struct.pack("<i", len(value)) + bytes([flags]) + value
    head = _n(name) + _n(ty) + struct.pack("<ii", len(value), 0)
    if struct_name:
        head += _n(struct_name) + bytes(16)
    head += b"\0"  # no property GUID
    if ue5 >= 1011:
        head += b"\0"  # no extensions
    return head + value


def _bounds(ue5: int, origin: tuple, extent: tuple, radius: float) -> bytes:
    fmt, radius_ty = ("<3d", "DoubleProperty") if ue5 >= 1004 else ("<3f", "FloatProperty")
    inner = (
        _tag(ue5, "Origin", "StructProperty", struct.pack(fmt, *origin), "Vector")
        + _tag(ue5, "BoxExtent", "StructProperty", struct.pack(fmt, *extent), "Vector")
        + _tag(ue5, "SphereRadius", radius_ty, struct.pack(fmt[:1] + fmt[2], radius))
        + _n("None")
    )
    return _tag(ue5, "ExtendedBounds", "StructProperty", inner, "BoxSphereBounds")


def _package(ue5: int, body: bytes) -> bytes:
    def header(name_offset: int) -> bytes:
        return (
            struct.pack("<Iiiiii", tool.PACKAGE_TAG, -8, 864, 522, ue5, 0)
            + struct.pack("<i", 0)  # custom versions
            + struct.pack("<i", 0)  # total header size
            + _fstr("/Game/Carla/Static/Dynamic/SM_Test")
            + struct.pack("<Iii", 0, len(NAMES), name_offset)
        )

    names = b"".join(_fstr(n) + bytes(4) for n in NAMES)
    offset = len(header(0))
    return header(offset) + names + bytes(37) + body + bytes(11)


@pytest.mark.parametrize("ue5", [1013, 1012, 1011, 1009, 1001])
def test_reads_the_extended_bounds(ue5: int) -> None:
    extent = (22.981, 23.572, 40.337)
    radius = sum(e * e for e in extent) ** 0.5
    data = _package(ue5, _bounds(ue5, (1.197, 0.0, 40.337), extent, radius))
    origin, ext, r = tool.Package(data, "SM_Test").bounds()
    assert origin == pytest.approx((1.197, 0.0, 40.337), rel=1e-6)
    assert ext == pytest.approx(extent, rel=1e-6)
    assert r == pytest.approx(radius, rel=1e-6)


def test_fails_on_none_or_several_bounds() -> None:
    one = _bounds(1013, (0, 0, 10), (5, 5, 10), 12.25)
    with pytest.raises(ValueError, match="2 ExtendedBounds"):
        tool.Package(_package(1013, one + one), "SM_Test").bounds()
    with pytest.raises(ValueError, match="0 ExtendedBounds"):
        tool.Package(_package(1013, b""), "SM_Test").bounds()


def test_fails_on_implausible_bounds() -> None:
    data = _package(1013, _bounds(1013, (0, 0, 10), (5, 5, 10), 1.0))
    with pytest.raises(ValueError, match="implausible"):
        tool.Package(data, "SM_Test").bounds()


def test_fails_on_a_git_lfs_pointer() -> None:
    with pytest.raises(ValueError, match="not an Unreal package"):
        tool.Package(b"version https://git-lfs.github.com/spec/v1\n", "SM_Test")


def test_mesh_path_to_repository_file() -> None:
    assert (
        tool.mesh_file("/Game/Carla/Static/Dynamic/Construction/SM_ConstructionCone.SM_ConstructionCone")
        == "Static/Dynamic/Construction/SM_ConstructionCone.uasset"
    )
    with pytest.raises(ValueError):
        tool.mesh_file("/MyPack/Static/SM_X.SM_X")
