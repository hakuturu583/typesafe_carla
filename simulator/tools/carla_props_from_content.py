"""Writes the `props` section of data/carla-1.0-blueprints.json: CARLA's
static.prop.* blueprints with the bounding box of each prop's mesh, read
from CARLA's content repository (no CARLA server needed).

    python tools/carla_props_from_content.py [--ref ue58-dev-carla] [-o data/carla-1.0-blueprints.json]

CARLA builds its prop blueprints (`APropActorFactory::GetDefinitions`,
ue58-dev) from `Content/Carla/Config/PropParameters.json`: one
`static.prop.<Name, lower case>` per entry, with the entry's mesh, size,
base type and subtype. That file and every mesh it names are in the content
repository (Bitbucket carla-simulator/carla-content, branch
ue58-dev-carla, `/Game/Carla/` = the repository's root). An editor
`.uasset` of a `UStaticMesh` holds the mesh's `ExtendedBounds`
(`FBoxSphereBounds`: Origin, BoxExtent, SphereRadius, UE5 doubles in cm) as
tagged properties; the actor's bounding box CARLA reports for a prop is
that box (location = Origin, extent = BoxExtent) in metres. This tool reads
the package's name map, finds the one `ExtendedBounds` property tag and
parses it; a mesh with no such tag, or more than one, fails the run.

`static.prop.mesh` (`AStaticMeshFactory`, any mesh by `mesh_path`) has no
entry in PropParameters.json: src/blueprints.rs defines it.

Downloads go to a temporary directory and are not kept. Honours
`HTTPS_PROXY` and `SSL_CERT_FILE` (urllib / OpenSSL).
"""

from __future__ import annotations

import argparse
import json
import math
import struct
import sys
import urllib.request

REPO = "carla-simulator/carla-content"
API = f"https://api.bitbucket.org/2.0/repositories/{REPO}"
RAW = f"https://bitbucket.org/{REPO}/raw"
CATALOGUE = "Config/PropParameters.json"
PACKAGE_TAG = 0x9E2A83C1


def fetch(url: str) -> bytes:
    with urllib.request.urlopen(url, timeout=120) as r:
        return r.read()


def resolve(ref: str) -> str:
    """The commit a branch (or tag, or commit) of the content repository names."""
    if len(ref) == 40 and all(c in "0123456789abcdef" for c in ref):
        return ref
    for kind in ("branches", "tags"):
        try:
            return json.loads(fetch(f"{API}/refs/{kind}/{ref}"))["target"]["hash"]
        except Exception:  # noqa: BLE001 - try the other kind
            continue
    sys.exit(f"cannot resolve '{ref}' in {REPO}")


def mesh_file(mesh_path: str) -> str:
    """`/Game/Carla/Static/X/SM_A.SM_A` -> `Static/X/SM_A.uasset`."""
    if not mesh_path.startswith("/Game/Carla/"):
        raise ValueError(f"mesh outside /Game/Carla/: {mesh_path}")
    return mesh_path[len("/Game/Carla/") :].split(".")[0] + ".uasset"


class Package:
    """The parts of an editor `.uasset` (FPackageFileSummary, UE5) needed to
    read one property: the name map."""

    def __init__(self, data: bytes, what: str) -> None:
        self.b = data
        self.what = what
        self.p = 0
        if self.u32() != PACKAGE_TAG:
            raise ValueError(f"{what}: not an Unreal package (a Git LFS pointer?)")
        legacy = self.i32()
        if legacy > -8:
            raise ValueError(f"{what}: legacy file version {legacy}: not a UE5 package")
        if legacy != -4:
            self.i32()  # LegacyUE3Version
        self.i32()  # FileVersionUE4
        self.ue5 = self.i32()
        self.i32()  # FileVersionLicenseeUE
        if legacy <= -9:
            self.p += 20 + 4  # SavedHash, TotalHeaderSize
        custom = self.i32()
        self.p += 20 * custom  # custom versions (GUID, version)
        if legacy > -9:
            self.i32()  # TotalHeaderSize
        self.string()  # PackageName
        self.u32()  # PackageFlags
        count, offset = self.i32(), self.i32()
        self.p = offset
        self.names = []
        for _ in range(count):
            self.names.append(self.string())
            self.p += 4  # the name's two 16-bit hashes

    def i32(self) -> int:
        v = struct.unpack_from("<i", self.b, self.p)[0]
        self.p += 4
        return v

    def u32(self) -> int:
        v = struct.unpack_from("<I", self.b, self.p)[0]
        self.p += 4
        return v

    def string(self) -> str:
        n = self.i32()
        if n < 0:
            s = self.b[self.p : self.p - 2 * n].decode("utf-16-le")
            self.p += -2 * n
        else:
            s = self.b[self.p : self.p + n].decode("latin-1")
            self.p += n
        return s[:-1]

    def fname(self) -> str:
        k, _number = struct.unpack_from("<ii", self.b, self.p)
        self.p += 8
        if not 0 <= k < len(self.names):
            raise ValueError(f"{self.what}: bad name index {k} at {self.p - 8}")
        return self.names[k]

    def type_name(self) -> tuple[str, list]:
        name = self.fname()
        return (name, [self.type_name() for _ in range(self.i32())])

    def tag(self) -> tuple[str, tuple[str, list], int, int] | None:
        """A property tag: name, type, size, flags; None at `None`."""
        name = self.fname()
        if name == "None":
            return None
        if self.ue5 < 1012:
            return self.old_tag(name)
        # FPropertyTypeName (UE5 object version 1012,
        # PROPERTY_TAG_COMPLETE_TYPE_NAME, and later).
        ty = self.type_name()
        size = self.i32()
        flags = self.b[self.p]
        self.p += 1
        if flags & 0x01:
            self.i32()  # ArrayIndex
        if flags & 0x02:
            self.p += 16  # PropertyGuid
        if flags & 0x04:
            raise ValueError(f"{self.what}: property extensions on {name} are not handled")
        return name, ty, size, flags

    def old_tag(self, name: str) -> tuple[str, tuple[str, list], int, int]:
        """A property tag before UE5 object version 1012: the type's
        parameters follow the size and array index."""
        ty = self.fname()
        size = self.i32()
        self.i32()  # ArrayIndex
        params: list = []
        if ty == "StructProperty":
            params = [(self.fname(), [])]
            self.p += 16  # StructGuid
        elif ty == "BoolProperty":
            self.p += 1
        elif ty in ("ByteProperty", "EnumProperty", "ArrayProperty", "SetProperty", "OptionalProperty"):
            params = [(self.fname(), [])]
        elif ty == "MapProperty":
            params = [(self.fname(), []), (self.fname(), [])]
        has_guid = self.b[self.p]
        self.p += 1
        if has_guid:
            self.p += 16
        if self.ue5 >= 1011:  # PROPERTY_TAG_EXTENSION_AND_OVERRIDABLE_SERIALIZATION
            if self.b[self.p]:
                raise ValueError(f"{self.what}: property extensions on {name} are not handled")
            self.p += 1
        return name, (ty, params), size, 0

    def bounds(self) -> tuple[tuple[float, float, float], tuple[float, float, float], float]:
        """The UStaticMesh's ExtendedBounds: origin, extent (cm), radius."""
        if "ExtendedBounds" not in self.names:
            raise ValueError(f"{self.what}: no ExtendedBounds in the name map")
        key = struct.pack("<ii", self.names.index("ExtendedBounds"), 0)
        hits = []
        at = self.b.find(key)
        while at >= 0:
            hits.append(at)
            at = self.b.find(key, at + 1)
        found = []
        for h in hits:
            self.p = h
            try:
                tag = self.tag()
            except (ValueError, struct.error):
                continue
            if (
                tag is None
                or tag[1][0] != "StructProperty"
                or [t[0] for t in tag[1][1]] != ["BoxSphereBounds"]
            ):
                continue
            end = self.p + tag[2]
            fields: dict[str, tuple[float, ...]] = {}
            while self.p < end:
                t = self.tag()
                if t is None:
                    break
                name, ty, size, _ = t
                # UE5 large world coordinates are doubles; floats before
                # (UE5 object version 1004).
                if name in ("Origin", "BoxExtent") and ty[0] == "StructProperty" and size in (12, 24):
                    fields[name] = struct.unpack_from("<3d" if size == 24 else "<3f", self.b, self.p)
                elif (
                    name == "SphereRadius" and ty[0] in ("DoubleProperty", "FloatProperty") and size in (4, 8)
                ):
                    fields[name] = struct.unpack_from("<d" if size == 8 else "<f", self.b, self.p)
                self.p += size
            if set(fields) == {"Origin", "BoxExtent", "SphereRadius"}:
                found.append(fields)
        if len(found) != 1:
            raise ValueError(f"{self.what}: {len(found)} ExtendedBounds properties (want 1)")
        f = found[0]
        origin, extent, (radius,) = f["Origin"], f["BoxExtent"], f["SphereRadius"]
        norm = math.sqrt(sum(e * e for e in extent))
        # A sanity check of the parse: the sphere reaches past the box's
        # largest half size, and about to its corner (equal for most meshes;
        # a few, built from other source data, have a larger sphere).
        if not all(e > 0 for e in extent) or not max(extent) - 1e-3 <= radius <= 1.5 * norm:
            raise ValueError(f"{self.what}: implausible bounds {origin} {extent} {radius}")
        return origin, extent, radius  # type: ignore[return-value]


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ref", default="ue58-dev-carla", help="branch, tag or commit of carla-content")
    ap.add_argument("-o", "--out", default="data/carla-1.0-blueprints.json")
    args = ap.parse_args()
    commit = resolve(args.ref)
    catalogue = json.loads(fetch(f"{RAW}/{commit}/{CATALOGUE}"))["Props"]
    props = {}
    for entry in catalogue:
        bp_id = "static.prop." + entry["Name"].lower()
        mesh = entry["Mesh"]
        origin, extent, _ = Package(fetch(f"{RAW}/{commit}/{mesh_file(mesh)}"), mesh).bounds()
        m = lambda v: round(v / 100.0, 4)  # noqa: E731 - cm -> m
        props[bp_id] = {
            "name": entry["Name"],
            "mesh_path": mesh,
            "size": entry.get("Size", "").lower(),
            "base_type": entry.get("BaseType", ""),
            "subtype": entry.get("SubType", ""),
            "extent": [m(e) for e in extent],
            "centre": [m(o) for o in origin],
        }
        print(f"{bp_id:36} extent {props[bp_id]['extent']} centre {props[bp_id]['centre']}")
    with open(args.out) as f:
        data = json.load(f)
    data["props"] = props
    data["props_source"] = {
        "repository": f"https://bitbucket.org/{REPO}",
        "ref": args.ref,
        "commit": commit,
        "catalogue": CATALOGUE,
        "boxes": "each mesh's UStaticMesh ExtendedBounds (Origin, BoxExtent), cm -> m",
        "tool": "tools/carla_props_from_content.py",
    }
    with open(args.out, "w") as f:
        json.dump(data, f, indent=1, sort_keys=True)
        f.write("\n")
    print(f"{len(props)} props from {REPO}@{commit} -> {args.out}")


if __name__ == "__main__":
    main()
