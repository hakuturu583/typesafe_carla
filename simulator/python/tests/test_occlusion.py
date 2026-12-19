"""mini_carla.occlusion: the static background through the extension."""

from pathlib import Path

import pytest

# The extension is in the wheel, not in the source tree (maturin builds it).
pytest.importorskip("mini_carla._native")

from mini_carla import occlusion  # noqa: E402
from mini_carla.occlusion import Occlusion  # noqa: E402


def _wall(x: float, y0: float, y1: float, height: float) -> list[tuple[float, float, float]]:
    points = []
    y = y0
    while y <= y1:
        z = 0.0
        while z <= height:
            points.append((x, y, z))
            z += 0.25
        y += 0.25
    return points


def _ground() -> list[tuple[float, float, float]]:
    return [(float(x), float(y), 0.0) for x in range(-30, 31) for y in range(-30, 31)]


def test_a_wall_hides_what_is_behind_it() -> None:
    background = Occlusion.from_points(_ground() + _wall(5.0, -10.0, 10.0, 4.0))
    assert len(background) > 0
    assert background.visible((0.0, 0.0, 1.2), [(10.0, 0.0, 1.3), (-10.0, 0.0, 1.3)]) == [False, True]
    hit = background.first_blocked((0.0, 0.0, 1.2), (10.0, 0.0, 1.3))
    assert hit is not None and 4.5 <= hit <= 5.5
    assert background.ground_at(1.0, 1.0) == 0.0
    assert background.ground_at(500.0, 0.0) is None


def test_a_pole_hides_nothing() -> None:
    background = Occlusion.from_points(_ground() + _wall(5.0, 0.0, 0.2, 8.0))
    assert background.visible((0.0, 0.0, 1.2), [(10.0, 0.0, 1.3)]) == [True]


def test_from_files_and_the_pack_lookup(tmp_path: Path) -> None:
    pack = tmp_path / "TownPack"
    auto = pack / "Content/HDMaps/Town/autoware"
    auto.mkdir(parents=True)
    (pack / "Content/Config").mkdir()
    (pack / "carla-pack.json").write_text('{"name": "TownPack"}')
    (pack / occlusion.ASSET_FILE).write_text(
        '{"schema": 1, "maps": {"Town": {"formats": {"autoware": '
        '{"type": "directory", "path": "Content/HDMaps/Town/autoware"}}}}}'
    )
    osm = auto / "lanelet2_map.osm"
    osm.write_text("")
    assert occlusion.autoware_pointcloud(osm) is None
    points = _ground() + _wall(5.0, -10.0, 10.0, 4.0)
    body = "\n".join(f"{x} {y} {z}" for x, y, z in points)
    (auto / "pointcloud_map.pcd").write_text(
        "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
        f"WIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\nDATA ascii\n{body}\n"
    )
    pcd = occlusion.autoware_pointcloud(osm)
    assert pcd is not None and pcd.resolve() == (auto / "pointcloud_map.pcd").resolve()
    assert occlusion.pack_pointcloud(pack, "Town") == pcd
    background = Occlusion.from_files([pcd])
    assert background.visible((0.0, 0.0, 1.2), [(10.0, 0.0, 1.3)]) == [False]
