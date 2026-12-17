# LibCarla patches

Fixes to upstream CARLA's LibCarla that typesafe_carla needs before upstream
has them. `cmake/FetchCarla.cmake` applies every `*.patch` here, in file-name
order, with `git apply` to the CARLA sources it fetches (never to a
`TSC_CARLA_SOURCE_DIR` tree, which is the user's). Their identity, the
*patch id* (`tools/carla_patches.py`, `tsc_carla_patch_id` in
`cmake/CarlaPatches.cmake`), is recorded in `BUILD_INFO.json`, in a LibCarla
prebuilt's `prebuilt.json` and in its artifact name, so a build never mixes
patched and unpatched LibCarla.

Rules:

- A patch is a `git diff` (paths `LibCarla/...` from the CARLA root),
  optionally preceded by a description, which `git apply` ignores.
- It must apply to every ref in `tools/release_carla_refs.txt` (and to the
  other refs CI builds, e.g. `0.10.0`), or be in it already (a ref that took
  the fix upstream: the patch applies in reverse and is skipped); CI's
  `libcarla` job fails to configure otherwise. `TSC_CARLA_PATCH_CHECK_DIRS=<carla checkout>[:...] uv run pytest
  tests/test_carla_patches.py` checks local checkouts.
- Each is proposed upstream, and is removed once every ref we build has the
  fix.

| Patch | Why | Upstream |
|---|---|---|
| `0001-trafficmanager-free-inmemorymap.patch` | The Traffic Manager's `InMemoryMap` leaks its whole waypoint graph (shared_ptr cycles between `SimpleWaypoint`s; ~400 MB on a large map) on every TM shut down and map change. | in ue58-dev and 1.0 (carla-simulator/carla#9975); still needed by ue5-dev and 0.10.0 |
| `0002-trafficmanager-clear-junction-entrances.patch` | The Traffic Manager's `LocalizationStage` never forgets a vehicle's junction entrance (`vehicles_at_junction_entrance`) on `RemoveActor`/`Reset`: it keeps removed vehicles' waypoints (of a destroyed `InMemoryMap`) alive and hands them to a vehicle that reuses the actor id. | in ue58-dev and 1.0 (carla-simulator/carla#9977); still needed by ue5-dev (no longer developed upstream) and 0.10.0 |
| `0003-trafficmanager-guard-empty-junction-traversal.patch` | `InMemoryMap::SetUpRoadOption` reads `front()`/`back()` of an empty vector when a junction entry's branch does not start on a junction waypoint, so `Client.get_trafficmanager()` segfaults on such a map. | in ue58-dev and 1.0 (carla-simulator/carla commit 507ac172); still needed by ue5-dev (no longer developed upstream) and 0.10.0 |
| `0004-trafficmanager-single-threaded.patch` | A Traffic Manager for a client without threads (`LIBCARLA_TM_SINGLE_THREADED`, defined by the Pyodide build only): no RPC server or client, no worker thread; the TM starts synchronous and `World.tick()` steps it. Native builds are unchanged. Works with the ue5-dev, ue58-dev and 1.0 TMs; applies to, but does not work with, 0.10.0's (its TM steps on its worker thread). | to propose |

Not patched here, although LibCarla needs it: ue5-dev's `GeoProjection`
mirrors latitudes north-south (it takes CARLA's left-handed y as the
northing; carla-simulator/carla#10128, in ue58-dev and 1.0), and 1.0's does
for a UTM projection with an `<offset>` (it negates y twice; #10382, in
ue58-dev only). CARLA 0.10.0 has no `GeoProjection.cpp`, so a patch would
neither apply to it nor be in it. `native/src/geo.cpp` corrects the
conversions instead, for whichever LibCarla it is built against.
