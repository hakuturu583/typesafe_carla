"""Writes data/carla-1.0-props.json: CARLA 1.0's props (static.prop.*), with
their attributes and boxes, for mini-carla's blueprint library.

    python tools/carla_props.py --bp-library Docs/bp_library.md [-o data/carla-1.0-props.json]
    TYPESAFE_CARLA_CARLA_REF=1.0 python tools/carla_props.py --port 2000 [-o ...]

With --bp-library (CARLA 1.0's `Docs/bp_library.md`, its "Props" section),
it writes each prop's attributes as CARLA lists them. A prop's box is then
estimated from its `subtype` and `size` (`"box": "estimated"`), unless the
output file already holds one measured, which is kept.

With --port it reads the boxes from a running CARLA 1.0 instead
(`"box": "measured"`): it spawns each prop of the file once (synchronous
mode), at the map's first spawn point, and reads its `bounding_box`.

`static.prop.mesh` (any mesh, by its `mesh_path`) is left out: mini-carla
reads no meshes, so it could not know its box.
"""

import argparse
import json
import re
from pathlib import Path

# Half-extents (m), x along the prop's forward axis, of a prop whose box was
# not measured: by subtype where it says more than the size, else by size.
SUBTYPE_BOX = {
    "cones": (0.18, 0.18, 0.36),
    "barriers": (0.90, 0.25, 0.50),
    "construction": (0.40, 0.60, 0.65),
}
SIZE_BOX = {
    "tiny": (0.10, 0.10, 0.10),
    "small": (0.30, 0.30, 0.40),
    "medium": (0.60, 0.60, 0.75),
    "big": (1.20, 1.20, 1.20),
    "huge": (2.50, 2.50, 2.00),
}
LEFT_OUT = {"static.prop.mesh"}


def parse_bp_library(text: str) -> dict:
    """The props of a bp_library.md: id -> attributes, as CARLA lists them."""
    section = text.split("\n## Props", 1)[1].split("\n## ", 1)[0]
    props = {}
    for block in section.split("\n### ")[1:]:
        name = block.split("\n", 1)[0].strip()
        if not name.startswith("static.prop.") or name in LEFT_OUT:
            continue
        attrs = []
        for line in block.splitlines():
            m = re.match(r"\| `(\w+)` \| (\w+) \| (.*?) \| (.*?) \| (yes|no) \|$", line)
            if not m:
                continue
            ident, ty, default, values, modifiable = m.groups()
            unquote = lambda v: v.strip().strip("`")  # noqa: E731
            recommended = [unquote(v) for v in values.split(",") if unquote(v)]
            attrs.append(
                {
                    "id": ident,
                    "type": ty.lower(),
                    "value": unquote(default),
                    "recommended": recommended,
                    "modifiable": modifiable == "yes",
                }
            )
        props[name] = {"attributes": attrs}
    return props


def estimate(entry: dict) -> None:
    attrs = {a["id"]: a["value"] for a in entry["attributes"]}
    extent = SUBTYPE_BOX.get(attrs.get("subtype", ""))
    if extent is None:
        extent = SIZE_BOX.get(attrs.get("size", ""), SIZE_BOX["small"])
    entry["extent"] = list(extent)
    # A prop's mesh stands on its origin.
    entry["centre"] = [0.0, 0.0, extent[2]]
    entry["box"] = "estimated"


def measure(props: dict, port: int) -> None:
    import typesafe_carla.carla as carla

    client = carla.Client("127.0.0.1", port)
    client.set_timeout(120)
    world = client.get_world()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = 0.05
    world.apply_settings(settings)
    lib = world.get_blueprint_library()
    spot = world.get_map().get_spawn_points()[0]
    for name, entry in sorted(props.items()):
        actor = world.try_spawn_actor(lib.find(name), spot)
        if actor is None:
            print(f"{name}: not spawned, box left {entry.get('box')}")
            continue
        world.tick()
        box = actor.bounding_box
        r = lambda v: round(v, 3)  # noqa: E731
        entry["extent"] = [r(box.extent.x), r(box.extent.y), r(box.extent.z)]
        entry["centre"] = [r(box.location.x), r(box.location.y), r(box.location.z)]
        entry["box"] = "measured"
        actor.destroy()
        world.tick()


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--bp-library", type=Path, help="CARLA 1.0's Docs/bp_library.md")
    ap.add_argument("--port", type=int, help="measure the boxes on a running CARLA 1.0")
    ap.add_argument("-o", "--out", type=Path, default=Path("data/carla-1.0-props.json"))
    args = ap.parse_args()
    old = json.loads(args.out.read_text())["props"] if args.out.exists() else {}
    if args.bp_library is not None:
        props = parse_bp_library(args.bp_library.read_text())
        for name, entry in props.items():
            kept = old.get(name, {})
            if kept.get("box") == "measured":
                entry.update({k: kept[k] for k in ("extent", "centre", "box")})
            else:
                estimate(entry)
    else:
        props = old
    if args.port is not None:
        measure(props, args.port)
    out = {"carla": "1.0", "props": dict(sorted(props.items()))}
    args.out.write_text(json.dumps(out, indent=1, sort_keys=True) + "\n")
    print(f"{args.out}: {len(props)} props")


if __name__ == "__main__":
    main()
