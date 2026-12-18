"""Writes data/carla-1.0-blueprints.json: the boxes of CARLA 1.0's vehicles
and pedestrians, and each vehicle's physics control (what
src/powertrain.rs needs), from a running CARLA 1.0 server; with --props,
also the box CARLA reports for each static.prop.* the file's `props` section
has (tools/carla_props_from_content.py writes that section from the meshes'
bounds; this checks it against a server). Other sections are kept.

    TYPESAFE_CARLA_CARLA_REF=1.0 python tools/carla_blueprints.py [--port 2000] [-o data/carla-1.0-blueprints.json]

Spawns every vehicle.* and walker.pedestrian.* blueprint (and prop) once (synchronous
mode, 0.05 s), on the map loaded (it needs a free straight road along x
at y = -1.75 from x = 100 for 400 m: EuroNcapTrack's westbound lane).
"""
import argparse
import json

import typesafe_carla.carla as carla

# rpc::VehiclePhysicsControl / WheelPhysicsControl fields (CARLA 1.0); a
# wheel's location, old_location and velocity depend on where it is, and are
# left out.
VEHICLE = ["torque_curve", "max_torque", "max_rpm", "idle_rpm", "brake_effect", "rev_up_moi", "rev_down_rate",
           "differential_type", "front_rear_split", "use_automatic_gears", "gear_change_time", "final_ratio",
           "forward_gear_ratios", "reverse_gear_ratios", "change_up_rpm", "change_down_rpm",
           "transmission_efficiency", "mass", "drag_coefficient", "center_of_mass", "chassis_width",
           "chassis_height", "downforce_coefficient", "drag_area", "inertia_tensor_scale", "sleep_threshold",
           "sleep_slope_limit", "steering_curve", "use_sweep_wheel_collision"]
WHEEL = ["axle_type", "offset", "wheel_radius", "wheel_width", "wheel_mass", "cornering_stiffness",
         "friction_force_multiplier", "side_slip_modifier", "slip_threshold", "skid_threshold", "max_steer_angle",
         "affected_by_steering", "affected_by_brake", "affected_by_handbrake", "affected_by_engine", "abs_enabled",
         "traction_control_enabled", "max_wheelspin_rotation", "external_torque_combine_method",
         "lateral_slip_graph", "suspension_axis", "suspension_force_offset", "suspension_max_raise",
         "suspension_max_drop", "suspension_damping_ratio", "wheel_load_ratio", "spring_rate", "spring_preload",
         "suspension_smoothing", "rollbar_scaling", "sweep_shape", "sweep_type", "max_brake_torque",
         "max_hand_brake_torque", "wheel_index"]


def plain(v):
    if isinstance(v, (int, float, bool, str)):
        return round(v, 4) if isinstance(v, float) else v
    if hasattr(v, "x") and hasattr(v, "y") and not hasattr(v, "__len__"):
        if hasattr(v, "z"):
            return [round(v.x, 4), round(v.y, 4), round(v.z, 4)]
        return {"x": round(v.x, 4), "y": round(v.y, 4)}
    if hasattr(v, "__int__") and not hasattr(v, "__len__"):
        return int(v)  # an enum
    return [plain(e) for e in v]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=2000)
    ap.add_argument("-o", "--out", default="data/carla-1.0-blueprints.json")
    ap.add_argument("--props", action="store_true", help="also measure the static.prop.* boxes")
    args = ap.parse_args()
    try:
        with open(args.out) as f:
            old = json.load(f)
    except FileNotFoundError:
        old = {}
    client = carla.Client("127.0.0.1", args.port)
    client.set_timeout(120)
    world = client.get_world()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = 0.05
    world.apply_settings(settings)
    world.tick()
    lib = world.get_blueprint_library()
    out = {**old, "carla": client.get_server_version(), "vehicles": {}, "walkers": {}}
    x = 100.0
    for bp in sorted(lib.filter("vehicle.*"), key=lambda b: b.id):
        start = carla.Transform(carla.Location(x=x, y=-1.75, z=1.0), carla.Rotation(yaw=180.0))
        x += 15.0
        actor = world.spawn_actor(bp, start)
        for _ in range(5):
            world.tick()
        pc = actor.get_physics_control()
        here = actor.get_transform().location
        entry = {k: plain(getattr(pc, k)) for k in VEHICLE}
        entry["wheels"] = []
        for wheel in pc.wheels:
            w = {k: plain(getattr(wheel, k)) for k in WHEEL}
            # The wheel centre in the actor's frame, m (CARLA 1.0 reports
            # wheel locations in world metres; the actor heads -x).
            w["offset_x"] = round(here.x - wheel.location.x, 3)
            w["offset_y"] = round(here.y - wheel.location.y, 3)
            w["offset_z"] = round(wheel.location.z - here.z, 3)
            entry["wheels"].append(w)
        bb = actor.bounding_box
        entry["extent"] = [round(bb.extent.x, 3), round(bb.extent.y, 3), round(bb.extent.z, 3)]
        entry["centre"] = [round(bb.location.x, 3), round(bb.location.y, 3), round(bb.location.z, 3)]
        out["vehicles"][bp.id] = entry
        actor.destroy()
        world.tick()
    for bp in sorted(lib.filter("walker.pedestrian.*"), key=lambda b: b.id):
        actor = world.spawn_actor(bp, carla.Transform(carla.Location(x=x, y=-12.0, z=1.2)))
        x += 3.0
        for _ in range(10):
            world.tick()
        bb = actor.bounding_box
        out["walkers"][bp.id] = {
            "extent": [round(bb.extent.x, 3), round(bb.extent.y, 3), round(bb.extent.z, 3)],
            "centre": [round(bb.location.x, 3), round(bb.location.y, 3), round(bb.location.z, 3)],
        }
        actor.destroy()
        world.tick()
    props = out.get("props", {})
    for bp in sorted(lib.filter("static.prop.*"), key=lambda b: b.id) if args.props else []:
        if bp.id not in props:
            continue  # static.prop.mesh, or a prop the content's catalogue lacks
        actor = world.spawn_actor(bp, carla.Transform(carla.Location(x=x, y=-20.0, z=0.5)))
        x += 10.0
        world.tick()
        bb = actor.bounding_box
        props[bp.id]["extent"] = [round(bb.extent.x, 4), round(bb.extent.y, 4), round(bb.extent.z, 4)]
        props[bp.id]["centre"] = [round(bb.location.x, 4), round(bb.location.y, 4), round(bb.location.z, 4)]
        props[bp.id]["measured"] = f"CARLA {out['carla']}"
        actor.destroy()
        world.tick()
    settings.synchronous_mode = False
    world.apply_settings(settings)
    with open(args.out, "w") as f:
        json.dump(out, f, indent=1, sort_keys=True)
        f.write("\n")
    print(f"{len(out['vehicles'])} vehicles, {len(out['walkers'])} walkers -> {args.out}")


if __name__ == "__main__":
    main()
