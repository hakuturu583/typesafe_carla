"""A map's static background, from a content pack's Autoware point cloud map.

The same model mini-carla's ``sensor.other.obstacle`` does not see through
(``simulator/src/occlusion.rs``, where its parameters are documented), for a
host that measures what a road user sees -- autoware_carla_scenario's route
search, for one:

    from mini_carla.occlusion import Occlusion, autoware_pointcloud

    pcd = autoware_pointcloud("Packs/TownPack/Content/HDMaps/Town/autoware/lanelet2_map.osm")
    if pcd is not None:
        background = Occlusion.from_files([pcd])
        background.visible((x, y, z + 1.2), [(tx, ty, tz + 1.3)])

Points are in the point cloud map's frame (Autoware's, the Lanelet2 map's).
Only a content pack built for Autoware carries one: a pack lists its map's
Autoware folder -- Lanelet2 map, projector info, ``pointcloud_map.pcd`` -- in
``Content/Config/roadgen_asset.json`` (``autoware`` format), and
:func:`pack_pointcloud` / :func:`autoware_pointcloud` find it there; for any
other map they return ``None``.
"""

from __future__ import annotations

from ._native import (
    ASSET_FILE,
    END_CLEARANCE_M,
    GROUND_CELL_M,
    OBSTACLE_MAX_HEIGHT_M,
    OBSTACLE_MIN_HEIGHT_M,
    OCCLUDER_MIN_SIZE_M,
    VOXEL_M,
    Occlusion,
    autoware_pointcloud,
    pack_pointcloud,
)

__all__ = [
    "ASSET_FILE",
    "END_CLEARANCE_M",
    "GROUND_CELL_M",
    "OBSTACLE_MAX_HEIGHT_M",
    "OBSTACLE_MIN_HEIGHT_M",
    "OCCLUDER_MIN_SIZE_M",
    "VOXEL_M",
    "Occlusion",
    "autoware_pointcloud",
    "pack_pointcloud",
]
