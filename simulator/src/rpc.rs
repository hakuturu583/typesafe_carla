//! The RPC server: rpclib's msgpack-rpc over TCP (`[0, id, method, params]`
//! in, `[1, id, error, result]` out), with CARLA's functions bound under the
//! names LibCarla's `client::detail::Client` calls. Every call's first
//! parameter is `carla::rpc::Metadata` (`[is_async]`).

use crate::msg::*;
use crate::stream::Streams;
use crate::world::*;
use rmpv::Value;
use std::io::{BufReader, BufWriter, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::{Arc, Mutex};

pub const SERVER_VERSION: &str = "1.0.0-mini-carla";

pub type Shared = Arc<Mutex<World>>;

pub fn serve(world: Shared, listener: TcpListener, verbose: bool) {
    for conn in listener.incoming() {
        let Ok(conn) = conn else { continue };
        let world = world.clone();
        std::thread::spawn(move || {
            if let Err(e) = connection(world, conn, verbose) {
                if verbose {
                    eprintln!("[rpc] connection closed: {e}");
                }
            }
        });
    }
}

/// Sends what the world queued for the streams (outside the world lock).
pub fn publish(streams: &Streams, outbox: Vec<(u32, crate::stream::Message)>) {
    for (id, msg) in outbox {
        streams.publish(id, msg);
    }
}

fn connection(world: Shared, conn: TcpStream, verbose: bool) -> Result<(), String> {
    conn.set_nodelay(true).ok();
    let mut reader = BufReader::new(conn.try_clone().map_err(|e| e.to_string())?);
    let mut writer = BufWriter::new(conn);
    loop {
        let msg = rmpv::decode::read_value(&mut reader).map_err(|e| e.to_string())?;
        if let Some(resp) = dispatch(&world, msg, verbose)? {
            rmpv::encode::write_value(&mut writer, &resp).map_err(|e| e.to_string())?;
            writer.flush().map_err(|e| e.to_string())?;
        }
    }
}

/// Handles one msgpack-rpc message from a client -- a request
/// `[0, msgid, method, params]` or a notification `[2, method, params]` --
/// and returns the response to send (`[1, msgid, error, result]`; None for a
/// notification). What the call queued for the streams is published after
/// the world lock is released, before the response is returned. The TCP
/// server (`connection`) and in-process clients (`capi/`) both go through
/// here, so they see the same server.
pub fn dispatch(world: &Shared, msg: Value, verbose: bool) -> Result<Option<Value>, String> {
    let Value::Array(mut items) = msg else {
        return Err("a message is not an array".into());
    };
    let (msgid, method, params) = match (items.first().and_then(|k| k.as_u64()), items.len()) {
        (Some(0), 4..) => (
            Some(items[1].clone()),
            2,
            std::mem::replace(&mut items[3], Value::Nil),
        ),
        (Some(2), 3..) => (None, 1, std::mem::replace(&mut items[2], Value::Nil)),
        _ => return Err(format!("unexpected message {}", Value::Array(items))),
    };
    let method = items[method].as_str().ok_or("the method is not a string")?;
    let params = match params {
        Value::Array(a) => a,
        other => vec![other],
    };
    // Drop the Metadata argument LibCarla prepends.
    let args = params.get(1..).unwrap_or(&[]);
    let (result, outbox, streams) = {
        let mut w = world.lock().unwrap();
        let result = handle(&mut w, method, args);
        (result, w.take_outbox(), w.streams.clone())
    };
    publish(&streams, outbox);
    if verbose {
        match &result {
            Ok(_) => eprintln!("[rpc] {method}"),
            Err(e) => eprintln!("[rpc] {method}: error: {e}"),
        }
    }
    Ok(msgid.map(|id| match result {
        Ok(v) => Value::Array(vec![u(1), id, Value::Nil, v]),
        Err(e) => Value::Array(vec![u(1), id, Value::from(e), Value::Nil]),
    }))
}

fn arg(args: &[Value], k: usize) -> Result<&Value, String> {
    args.get(k).ok_or_else(|| format!("missing argument {k}"))
}
fn arg_id(args: &[Value], k: usize) -> Result<ActorId, String> {
    Ok(as_u64(arg(args, k)?)? as ActorId)
}

fn ok<T: Into<Value>>(v: T) -> Result<Value, String> {
    Ok(response_ok(v.into()))
}
fn void() -> Result<Value, String> {
    Ok(response_void_ok())
}
fn fail(msg: &str) -> Result<Value, String> {
    Ok(response_err(msg))
}

/// Wraps an actor command's outcome as Response<void>.
fn void_of(r: Result<(), String>) -> Result<Value, String> {
    match r {
        Ok(()) => void(),
        Err(e) => Ok(response_void_err(&e)),
    }
}

// --- actor operations ----------------------------------------------------------
//
// One function per thing that can be done to an actor, shared by the RPC
// function of that name and by the batch command with the same effect. Each
// takes the arguments that follow the actor id.

type ActorOp = fn(&mut World, ActorId, &[Value]) -> Result<(), String>;

/// The operation of each batch command (`carla::rpc::Command::CommandType`
/// index); SpawnActor (0), DestroyActor (1) and ConsoleCommand (20) are not
/// operations on an actor.
const COMMAND_OPS: [&str; 22] = [
    "",
    "",
    "apply_control_to_vehicle",
    "apply_ackermann_control_to_vehicle",
    "apply_control_to_walker",
    "apply_physics_control",
    "set_actor_transform",
    "apply_walker_state",
    "set_actor_target_velocity",
    "set_actor_target_angular_velocity",
    "add_actor_impulse",
    "add_actor_force",
    "add_actor_angular_impulse",
    "add_actor_torque",
    "set_actor_simulate_physics",
    "set_actor_enable_gravity",
    "set_actor_autopilot",
    "show_vehicle_debug_telemetry",
    "set_vehicle_light_state",
    "set_actor_location",
    "",
    "set_traffic_light_state",
];

/// The actor commands `handle` and `apply_batch` run (`apply_control_to_vehicle`,
/// `set_actor_transform`, `set_actor_target_velocity`, ...), by name, on the
/// actor `id` with the command's remaining msgpack arguments: for a host that
/// drives the world directly (`mini-carla-wasm`) with the server's semantics.
pub fn actor_command(
    w: &mut World,
    method: &str,
    id: ActorId,
    args: &[Value],
) -> Result<(), String> {
    let op = actor_op(method).ok_or_else(|| format!("unknown actor command '{method}'"))?;
    op(w, id, args)
}

fn actor_op(name: &str) -> Option<ActorOp> {
    Some(match name {
        "apply_control_to_vehicle" => op_vehicle_control,
        "apply_ackermann_control_to_vehicle" => op_ackermann_control,
        "apply_control_to_walker" => op_walker_control,
        "apply_physics_control" => op_physics_control,
        "set_actor_transform" => op_transform,
        "set_actor_location" => op_location,
        "apply_walker_state" => op_walker_state,
        "set_actor_target_velocity" => op_target_velocity,
        "set_actor_target_angular_velocity" => op_angular_velocity,
        "add_actor_impulse" | "add_actor_impulse_at_location" => op_impulse,
        "add_actor_force" | "add_actor_force_at_location" => op_force,
        "enable_actor_constant_velocity" => op_constant_velocity,
        "disable_actor_constant_velocity" => |w, id, _| {
            w.actor_mut(id)?.const_vel = None;
            Ok(())
        },
        "enable_actor_constant_acceleration" => |w, id, a| {
            w.actor_mut(id)?.const_acc = Some(Vec3::from_value(arg(a, 0)?)?);
            Ok(())
        },
        "disable_actor_constant_acceleration" => |w, id, _| {
            w.actor_mut(id)?.const_acc = None;
            Ok(())
        },
        "set_actor_simulate_physics" => |w, id, a| {
            w.actor_mut(id)?.physics = as_bool(arg(a, 0)?)?;
            Ok(())
        },
        "set_actor_collisions" => |w, id, a| {
            w.actor_mut(id)?.collisions = as_bool(arg(a, 0)?)?;
            Ok(())
        },
        "set_actor_enable_gravity" => |w, id, a| {
            w.actor_mut(id)?.gravity = as_bool(arg(a, 0)?)?;
            Ok(())
        },
        "set_actor_dead" => op_dead,
        // No angular dynamics, server-side autopilot or debug drawing: accepted.
        "add_actor_angular_impulse"
        | "add_actor_torque"
        | "set_actor_autopilot"
        | "show_vehicle_debug_telemetry" => |w, id, _| w.actor_mut(id).map(|_| ()),
        "set_vehicle_light_state" => |w, id, a| {
            w.vehicle_mut(id)?.light_state = light_state_arg(arg(a, 0)?)?;
            Ok(())
        },
        "open_vehicle_door" => |w, id, a| op_door(w, id, a, true),
        "close_vehicle_door" => |w, id, a| op_door(w, id, a, false),
        "set_wheel_steer_direction"
        | "set_wheel_pitch_angle"
        | "set_wheel_suspension_offset"
        | "set_wheel_animation_override" => |w, id, _| w.vehicle_mut(id).map(|_| ()),
        "set_traffic_light_state" => |w, id, a| w.set_light_state(id, as_u64(arg(a, 0)?)? as u8),
        "set_traffic_light_green_time" => {
            |w, id, a| w.set_light_time(id, TL_GREEN, as_f32(arg(a, 0)?)?)
        }
        "set_traffic_light_yellow_time" => {
            |w, id, a| w.set_light_time(id, TL_YELLOW, as_f32(arg(a, 0)?)?)
        }
        "set_traffic_light_red_time" => {
            |w, id, a| w.set_light_time(id, TL_RED, as_f32(arg(a, 0)?)?)
        }
        "freeze_traffic_light" => |w, id, a| {
            w.light_mut(id)?.frozen = as_bool(arg(a, 0)?)?;
            Ok(())
        },
        _ => return None,
    })
}

fn op_vehicle_control(w: &mut World, id: ActorId, a: &[Value]) -> Result<(), String> {
    let c = VehicleControl::from_value(arg(a, 0)?)?;
    let v = w.vehicle_mut(id)?;
    v.control = c;
    v.ackermann = None;
    Ok(())
}

fn op_ackermann_control(w: &mut World, id: ActorId, a: &[Value]) -> Result<(), String> {
    w.vehicle_mut(id)?.ackermann = Some(AckermannControl::from_value(arg(a, 0)?)?);
    Ok(())
}

fn op_walker_control(w: &mut World, id: ActorId, a: &[Value]) -> Result<(), String> {
    w.walker_mut(id)?.control = WalkerControl::from_value(arg(a, 0)?)?;
    Ok(())
}

fn op_physics_control(w: &mut World, id: ActorId, a: &[Value]) -> Result<(), String> {
    let pc = arg(a, 0)?;
    let v = w.vehicle_mut(id)?;
    if let Ok(f) = arr(pc, 30) {
        if let Some(m) = as_f32(&f[17]).ok().filter(|m| *m > 0.0) {
            v.mass = m;
        }
        if let Value::Array(wheels) = &f[28] {
            let max = wheels
                .iter()
                .filter_map(|wh| arr(wh, 11).ok().and_then(|x| as_f32(&x[10]).ok()))
                .fold(0.0f32, f32::max);
            if max > 1.0 {
                v.max_steer_deg = max;
            }
        }
    }
    v.physics_control = Some(pc.clone());
    Ok(())
}

/// Teleports an actor (moves an attached one relative to its parent).
fn place(w: &mut World, id: ActorId, set: impl FnOnce(&mut Transform)) -> Result<(), String> {
    let a = w.actor_mut(id)?;
    set(if a.parent != 0 {
        &mut a.relative
    } else {
        &mut a.tf
    });
    a.grounded_at = None;
    if a.outside_snapshot() {
        w.bump_static_version();
    }
    Ok(())
}

fn op_transform(w: &mut World, id: ActorId, a: &[Value]) -> Result<(), String> {
    let tf = Transform::from_value(arg(a, 0)?)?;
    place(w, id, |t| *t = tf)
}

fn op_location(w: &mut World, id: ActorId, a: &[Value]) -> Result<(), String> {
    let loc = Vec3::from_value(arg(a, 0)?)?;
    place(w, id, |t| t.location = loc)
}

/// ApplyWalkerState (client-side walker navigation): a pose and a speed.
fn op_walker_state(w: &mut World, id: ActorId, a: &[Value]) -> Result<(), String> {
    let tf = Transform::from_value(arg(a, 0)?)?;
    let speed = as_f32(arg(a, 1)?)?;
    op_transform(w, id, a)?;
    let fwd = tf.rotation.forward();
    if let Ok(m) = w.walker_mut(id) {
        m.control.direction = fwd;
        m.control.speed = 0.0;
    }
    w.actor_mut(id)?.vel = fwd.scale(speed);
    Ok(())
}

fn op_target_velocity(w: &mut World, id: ActorId, a: &[Value]) -> Result<(), String> {
    let vel = Vec3::from_value(arg(a, 0)?)?;
    let actor = w.actor_mut(id)?;
    let fwd = actor.tf.rotation.forward();
    match &mut actor.kind {
        Kind::Vehicle(v) => v.set_speed(vel.dot(&fwd)),
        Kind::Walker(m) => {
            let sp = vel.len2d();
            m.control.speed = sp;
            if sp > 0.0 {
                m.control.direction = vel.scale(1.0 / sp);
            }
        }
        _ => {}
    }
    actor.vel = vel;
    Ok(())
}

fn op_angular_velocity(w: &mut World, id: ActorId, a: &[Value]) -> Result<(), String> {
    w.actor_mut(id)?.ang_vel = Vec3::from_value(arg(a, 0)?)?;
    Ok(())
}

fn add_impulse(w: &mut World, id: ActorId, impulse: Vec3) -> Result<(), String> {
    let actor = w.actor_mut(id)?;
    let fwd = actor.tf.rotation.forward();
    if let Kind::Vehicle(v) = &mut actor.kind {
        v.speed += impulse.scale(1.0 / v.mass).dot(&fwd);
    }
    Ok(())
}

fn op_impulse(w: &mut World, id: ActorId, a: &[Value]) -> Result<(), String> {
    add_impulse(w, id, Vec3::from_value(arg(a, 0)?)?)
}

/// A force acts over one simulation step.
fn op_force(w: &mut World, id: ActorId, a: &[Value]) -> Result<(), String> {
    let dt = w.last_dt as f32;
    add_impulse(w, id, Vec3::from_value(arg(a, 0)?)?.scale(dt))
}

fn op_constant_velocity(w: &mut World, id: ActorId, a: &[Value]) -> Result<(), String> {
    w.actor_mut(id)?.const_vel = Some(Vec3::from_value(arg(a, 0)?)?);
    Ok(())
}

fn op_dead(w: &mut World, id: ActorId, _: &[Value]) -> Result<(), String> {
    let a = w.actor_mut(id)?;
    a.physics = false;
    a.vel = Vec3::ZERO;
    Ok(())
}

fn op_door(w: &mut World, id: ActorId, a: &[Value], open: bool) -> Result<(), String> {
    let door = as_u64(arg(a, 0)?)? as u32;
    let v = w.vehicle_mut(id)?;
    let mask = if door >= 4 { 0x0F } else { 1u8 << door };
    if open {
        v.open_doors |= mask
    } else {
        v.open_doors &= !mask
    }
    w.record(|r, _| r.door(id, door as u8, open));
    Ok(())
}

fn light_state_arg(v: &Value) -> Result<u32, String> {
    match v {
        Value::Array(a) if !a.is_empty() => Ok(as_u64(&a[0])? as u32),
        other => Ok(as_u64(other)? as u32),
    }
}

/// Executes one `carla::rpc::Command` (`[[index, payload]]`). `subject` is
/// the actor a command chained with `then` acts on (the one just spawned).
fn command(w: &mut World, cmd: &Value, subject: Option<ActorId>) -> Result<ActorId, String> {
    let variant = arr(&arr(cmd, 1)?[0], 2)?;
    let index = as_u64(&variant[0])? as usize;
    let p = arr(&variant[1], 1)?;
    let target =
        || -> Result<ActorId, String> { subject.map_or_else(|| Ok(as_u64(&p[0])? as ActorId), Ok) };
    match index {
        0 => {
            let desc = ActorDescription::from_value(&p[0])?;
            let tf = Transform::from_value(arg(p, 1)?)?;
            let parent = match p.get(2) {
                Some(v) => as_opt(v)?.map(as_u64).transpose()?.unwrap_or(0) as ActorId,
                None => 0,
            };
            let new_id = w.spawn(desc, tf, parent)?;
            if let Some(Value::Array(after)) = p.get(3) {
                for c in after {
                    command(w, c, Some(new_id))?;
                }
            }
            Ok(new_id)
        }
        1 => {
            let id = target()?;
            if w.destroy(id) {
                Ok(id)
            } else {
                Err(format!("unable to destroy actor {id}"))
            }
        }
        20 => Ok(0),
        k => {
            let op = COMMAND_OPS
                .get(k)
                .and_then(|name| actor_op(name))
                .ok_or_else(|| format!("unsupported command {k}"))?;
            let id = target()?;
            op(w, id, &p[1..])?;
            Ok(id)
        }
    }
}

/// A blueprint's physics control on CARLA 1.0
/// (`data/carla-1.0-blueprints.json`) as `rpc::VehiclePhysicsControl`, with
/// the wheels where they are now.
fn carla_physics_control(
    pc: &serde_json::Value,
    offsets: &[Vec3],
    tf: &Transform,
    vel: Vec3,
    dt: f32,
) -> Value {
    use serde_json::Value as J;
    let fl = |j: &J| f(j.as_f64().unwrap_or(0.0) as f32);
    let int = |j: &J| i(j.as_i64().unwrap_or(0));
    let uint = |j: &J| u(j.as_u64().unwrap_or(0));
    let boolean = |j: &J| b(j.as_bool().unwrap_or(false));
    let vec3 = |j: &J| {
        let a = |k: usize| j.get(k).and_then(J::as_f64).unwrap_or(0.0) as f32;
        Vec3::new(a(0), a(1), a(2)).to_value()
    };
    let floats = |j: &J| {
        Value::Array(
            j.as_array()
                .map(|a| a.iter().map(fl).collect())
                .unwrap_or_default(),
        )
    };
    let curve = |j: &J| {
        Value::Array(
            j.as_array()
                .map(|a| {
                    a.iter()
                        .map(|p| {
                            v2(
                                p["x"].as_f64().unwrap_or(0.0) as f32,
                                p["y"].as_f64().unwrap_or(0.0) as f32,
                            )
                        })
                        .collect()
                })
                .unwrap_or_default(),
        )
    };
    let wheels = pc["wheels"]
        .as_array()
        .map(|ws| {
            ws.iter()
                .zip(offsets)
                .map(|(w, offset)| {
                    let [location, old_location, velocity] = wheel_motion(tf, vel, offset, dt);
                    Value::Array(vec![
                        uint(&w["axle_type"]),
                        vec3(&w["offset"]),
                        fl(&w["wheel_radius"]),
                        fl(&w["wheel_width"]),
                        fl(&w["wheel_mass"]),
                        fl(&w["cornering_stiffness"]),
                        fl(&w["friction_force_multiplier"]),
                        fl(&w["side_slip_modifier"]),
                        fl(&w["slip_threshold"]),
                        fl(&w["skid_threshold"]),
                        fl(&w["max_steer_angle"]),
                        boolean(&w["affected_by_steering"]),
                        boolean(&w["affected_by_brake"]),
                        boolean(&w["affected_by_handbrake"]),
                        boolean(&w["affected_by_engine"]),
                        boolean(&w["abs_enabled"]),
                        boolean(&w["traction_control_enabled"]),
                        fl(&w["max_wheelspin_rotation"]),
                        uint(&w["external_torque_combine_method"]),
                        curve(&w["lateral_slip_graph"]),
                        vec3(&w["suspension_axis"]),
                        vec3(&w["suspension_force_offset"]),
                        fl(&w["suspension_max_raise"]),
                        fl(&w["suspension_max_drop"]),
                        fl(&w["suspension_damping_ratio"]),
                        fl(&w["wheel_load_ratio"]),
                        fl(&w["spring_rate"]),
                        fl(&w["spring_preload"]),
                        int(&w["suspension_smoothing"]),
                        fl(&w["rollbar_scaling"]),
                        uint(&w["sweep_shape"]),
                        uint(&w["sweep_type"]),
                        fl(&w["max_brake_torque"]),
                        fl(&w["max_hand_brake_torque"]),
                        int(&w["wheel_index"]),
                        location,
                        old_location,
                        velocity,
                    ])
                })
                .collect()
        })
        .unwrap_or_default();
    Value::Array(vec![
        curve(&pc["torque_curve"]),
        fl(&pc["max_torque"]),
        fl(&pc["max_rpm"]),
        fl(&pc["idle_rpm"]),
        fl(&pc["brake_effect"]),
        fl(&pc["rev_up_moi"]),
        fl(&pc["rev_down_rate"]),
        uint(&pc["differential_type"]),
        fl(&pc["front_rear_split"]),
        boolean(&pc["use_automatic_gears"]),
        fl(&pc["gear_change_time"]),
        fl(&pc["final_ratio"]),
        floats(&pc["forward_gear_ratios"]),
        floats(&pc["reverse_gear_ratios"]),
        fl(&pc["change_up_rpm"]),
        fl(&pc["change_down_rpm"]),
        fl(&pc["transmission_efficiency"]),
        fl(&pc["mass"]),
        fl(&pc["drag_coefficient"]),
        vec3(&pc["center_of_mass"]),
        fl(&pc["chassis_width"]),
        fl(&pc["chassis_height"]),
        fl(&pc["downforce_coefficient"]),
        fl(&pc["drag_area"]),
        vec3(&pc["inertia_tensor_scale"]),
        fl(&pc["sleep_threshold"]),
        fl(&pc["sleep_slope_limit"]),
        curve(&pc["steering_curve"]),
        Value::Array(wheels),
        boolean(&pc["use_sweep_wheel_collision"]),
    ])
}

fn v2(x: f32, y: f32) -> Value {
    Value::Array(vec![f(x), f(y)])
}

/// Where a vehicle's wheels are (front left, front right, rear left, rear
/// right; front and rear of a two-wheeler), in the vehicle's own frame, m.
fn wheel_offsets(v: &VehicleModel, extent: Vec3) -> Vec<Vec3> {
    if let Some(wheels) = v.carla_physics().and_then(|pc| pc["wheels"].as_array()) {
        let g = |w: &serde_json::Value, k: &str| w[k].as_f64().unwrap_or(0.0) as f32;
        return wheels
            .iter()
            .map(|w| Vec3::new(g(w, "offset_x"), g(w, "offset_y"), g(w, "offset_z")))
            .collect();
    }
    let at = |front: bool, left: bool| {
        Vec3::new(
            if front { 0.5 } else { -0.5 } * v.wheelbase,
            if left { -0.85 } else { 0.85 } * extent.y,
            0.3,
        )
    };
    if v.wheels == 2 {
        vec![at(true, true), at(false, true)]
    } else {
        vec![
            at(true, true),
            at(true, false),
            at(false, true),
            at(false, false),
        ]
    }
}

/// A wheel's `location`, `old_location` and `velocity`, as CARLA 1.0
/// reports them (measured): the wheel centre in world coordinates, m
/// (`geom::Location` converts UE's centimetres), the body's velocity, m/s,
/// and where the centre was one step before.
fn wheel_motion(tf: &Transform, vel: Vec3, offset: &Vec3, dt: f32) -> [Value; 3] {
    let location = tf.apply(offset);
    let velocity = vel;
    let old = location.sub(&velocity.scale(dt));
    [location.to_value(), old.to_value(), velocity.to_value()]
}

fn physics_control_value(
    v: &VehicleModel,
    extent: Vec3,
    tf: &Transform,
    vel: Vec3,
    dt: f32,
) -> Value {
    let offsets = wheel_offsets(v, extent);
    if let Some(pc) = &v.physics_control {
        // What was applied, with the wheels where they are now.
        let mut pc = pc.clone();
        if let Value::Array(f) = &mut pc {
            if let Some(Value::Array(wheels)) = f.get_mut(28) {
                for (wheel, offset) in wheels.iter_mut().zip(&offsets) {
                    if let Value::Array(x) = wheel {
                        if x.len() >= 38 {
                            let [l, o, s] = wheel_motion(tf, vel, offset, dt);
                            x[35] = l;
                            x[36] = o;
                            x[37] = s;
                        }
                    }
                }
            }
        }
        return pc;
    }
    if let Some(pc) = v.carla_physics() {
        return carla_physics_control(pc, &offsets, tf, vel, dt);
    }
    let wheel = |index: usize| {
        let front = index == 0 || (v.wheels != 2 && index == 1);
        let [location, old_location, velocity] = wheel_motion(tf, vel, &offsets[index], dt);
        Value::Array(vec![
            u(if front { 0 } else { 1 }),
            Vec3::ZERO.to_value(),
            f(35.0),
            f(20.0),
            f(30.0),
            f(1000.0),
            f(3.0),
            f(1.0),
            f(20.0),
            f(20.0),
            f(if front { v.max_steer_deg } else { 0.0 }),
            b(front),
            b(true),
            b(!front),
            b(true),
            b(false),
            b(false),
            f(30.0),
            u(0),
            Value::Array(vec![]),
            Vec3::new(0.0, 0.0, -1.0).to_value(),
            Vec3::ZERO.to_value(),
            f(10.0),
            f(10.0),
            f(0.5),
            f(0.5),
            f(250.0),
            f(50.0),
            i(0),
            f(0.15),
            u(0),
            u(0),
            f(1500.0),
            f(3000.0),
            i(index as i64),
            location,
            old_location,
            velocity,
        ])
    };
    let wheels = (0..offsets.len()).map(wheel).collect();
    Value::Array(vec![
        Value::Array(vec![v2(0.0, 500.0), v2(5000.0, 500.0)]),
        f(300.0),
        f(5000.0),
        f(1.0),
        f(1.0),
        f(1.0),
        f(600.0),
        u(0),
        f(0.5),
        b(true),
        f(0.5),
        f(4.0),
        Value::Array([2.85f32, 2.02, 1.35, 1.0].iter().map(|x| f(*x)).collect()),
        Value::Array(vec![f(2.86)]),
        f(4500.0),
        f(2000.0),
        f(0.9),
        f(v.mass),
        f(0.3),
        Vec3::ZERO.to_value(),
        f(extent.y * 200.0),
        f(extent.z * 200.0),
        f(0.3),
        f(0.0),
        Vec3::new(1.0, 1.0, 1.0).to_value(),
        f(10.0),
        f(0.866),
        Value::Array(vec![v2(0.0, 1.0), v2(10.0, 0.5)]),
        Value::Array(wheels),
        b(false),
    ])
}

/// A coarse rig: a vehicle's root and wheels, a walker's main bones (no
/// animation), relative to the actor.
pub(crate) fn bones(a: &Actor) -> Vec<(&'static str, Transform)> {
    let at = |x: f32, y: f32, z: f32, yaw: f32| Transform::at(Vec3::new(x, y, z), yaw);
    match &a.kind {
        Kind::Vehicle(v) => {
            let (x, y, steer) = (
                v.wheelbase * 0.5,
                a.bbox.extent.y * 0.85,
                v.steer.to_degrees(),
            );
            let mut out = vec![("root", Transform::default())];
            if v.wheels == 2 {
                out.extend([
                    ("wheel_front", at(x, 0.0, 0.35, steer)),
                    ("wheel_rear", at(-x, 0.0, 0.35, 0.0)),
                ]);
            } else {
                out.extend([
                    ("wheel_front_left", at(x, -y, 0.35, steer)),
                    ("wheel_front_right", at(x, y, 0.35, steer)),
                    ("wheel_rear_left", at(-x, -y, 0.35, 0.0)),
                    ("wheel_rear_right", at(-x, y, 0.35, 0.0)),
                ]);
            }
            out
        }
        Kind::Walker(_) => {
            let h = a.bbox.extent.z;
            vec![
                ("crl_root", at(0.0, 0.0, -h, 0.0)),
                ("crl_hips__C", at(0.0, 0.0, -0.05 * h, 0.0)),
                ("crl_spine__C", at(0.0, 0.0, 0.25 * h, 0.0)),
                ("crl_neck__C", at(0.0, 0.0, 0.7 * h, 0.0)),
                ("crl_Head__C", at(0.0, 0.0, 0.85 * h, 0.0)),
                ("crl_hand__L", at(0.0, -0.25, 0.0, 0.0)),
                ("crl_hand__R", at(0.0, 0.25, 0.0, 0.0)),
                ("crl_foot__L", at(0.0, -0.1, -0.95 * h, 0.0)),
                ("crl_foot__R", at(0.0, 0.1, -0.95 * h, 0.0)),
            ]
        }
        _ => vec![("root", Transform::default())],
    }
}

fn transforms<'a>(v: impl IntoIterator<Item = &'a Transform>) -> Value {
    Value::Array(v.into_iter().map(|t| t.to_value()).collect())
}

fn walker_of_controller(w: &World, id: ActorId) -> ActorId {
    match w.actors.get(&id) {
        Some(a) if matches!(a.kind, Kind::WalkerController) => a.parent,
        _ => id,
    }
}

/// The map's furniture (traffic lights and signs) with a semantic tag (0xFF: any).
fn level_objects(w: &World, tag: u8) -> impl Iterator<Item = &Actor> {
    w.actors
        .values()
        .filter(move |a| a.is_static() && (tag == 0xFF || a.tags.contains(&tag)))
}

pub fn handle(w: &mut World, method: &str, args: &[Value]) -> Result<Value, String> {
    if let Some(op) = actor_op(method) {
        return void_of(op(w, arg_id(args, 0)?, &args[1..]));
    }
    match method {
        // -- server / episode ------------------------------------------------
        "version" => ok(w.server_version.clone()),
        "get_episode_info" => ok(Value::Array(vec![
            u(w.episode_id),
            Value::Array(vec![bin(&w.episode_token())]),
        ])),
        "get_map_info" => ok(Value::Array(vec![
            s(&w.map_name),
            transforms(&w.spawn_points),
        ])),
        "get_map_data" => ok(w.map.xml.as_str()),
        "get_navigation_mesh" | "request_file" => ok(bin(&[])),
        "get_required_files" => ok(Value::Array(vec![])),
        "get_names_of_all_objects" => ok(Value::Array(
            level_objects(w, 0xFF).map(|a| s(&a.name())).collect(),
        )),
        "get_available_maps" => ok(list(&w.available_maps(), |x| s(x))),
        "load_new_episode" => {
            let name = as_str(arg(args, 0)?)?;
            let reset = args.get(1).map(as_bool).transpose()?.unwrap_or(true);
            let r = w.load_map(&name, reset);
            if r.is_ok() {
                // Publish the new episode's first state right away.
                w.tick();
            }
            void_of(r)
        }
        "load_map_layer" | "unload_map_layer" => void(),
        "copy_opendrive_to_file" => {
            let xodr = as_str(arg(args, 0)?)?;
            void_of(crate::odr::OpenDrive::parse(&xodr).map(|_| w.custom_opendrive = Some(xodr)))
        }
        "get_actor_definitions" => ok(Value::Array(
            w.blueprints
                .iter()
                .enumerate()
                .map(|(k, bp)| bp.to_value(k as u32 + 1))
                .collect(),
        )),
        "get_spectator" => {
            let a = w
                .actors
                .values()
                .find(|a| matches!(a.kind, Kind::Spectator))
                .ok_or("no spectator")?;
            ok(w.actor_value(a))
        }
        "get_episode_settings" => ok(w.settings.to_value()),
        "set_episode_settings" => {
            w.settings = EpisodeSettings::from_value(arg(args, 0)?)?;
            ok(u(w.frame))
        }
        "get_weather_parameters" => ok(w.weather.to_value()),
        "set_weather_parameters" => {
            w.weather = Weather::from_value(arg(args, 0)?)?;
            let weather = w.weather.clone();
            w.record(|r, _| r.weather(&weather));
            void()
        }
        "is_weather_enabled" => ok(true),
        "get_imu_gravity" => ok(f(w.imu_gravity)),
        "set_imu_gravity" => {
            w.imu_gravity = as_f32(arg(args, 0)?)?;
            void()
        }
        "tick_cue" => {
            if w.settings.synchronous_mode {
                ok(u(w.tick()))
            } else {
                ok(u(w.frame + 1))
            }
        }
        "apply_batch" => {
            let do_tick = args.get(1).map(as_bool).transpose()?.unwrap_or(false);
            let responses: Vec<Value> = arr(arg(args, 0)?, 0)?
                .iter()
                .map(|c| match command(w, c, None) {
                    Ok(id) => response_ok(u(id as u64)),
                    Err(e) => response_err(&e),
                })
                .collect();
            if do_tick && w.settings.synchronous_mode {
                w.tick();
            }
            Ok(Value::Array(responses))
        }
        // -- actors ------------------------------------------------------------
        "get_actors_by_id" => {
            let ids = arr(arg(args, 0)?, 0)?;
            let mut out = Vec::with_capacity(ids.len());
            for v in ids {
                if let Some(a) = w.actors.get(&(as_u64(v)? as ActorId)) {
                    out.push(w.actor_value(a));
                }
            }
            ok(Value::Array(out))
        }
        "get_static_actors" => ok(Value::Array(
            w.actors
                .values()
                .filter(|a| a.outside_snapshot())
                .map(|a| w.static_actor_value(a))
                .collect(),
        )),
        "spawn_actor" | "spawn_actor_with_parent" => {
            let desc = ActorDescription::from_value(arg(args, 0)?)?;
            let tf = Transform::from_value(arg(args, 1)?)?;
            let parent = if method == "spawn_actor_with_parent" {
                arg_id(args, 2)?
            } else {
                0
            };
            match w.spawn(desc, tf, parent) {
                Ok(id) => ok(w.actor_value(&w.actors[&id])),
                Err(e) => fail(&e),
            }
        }
        "destroy_actor" => {
            let id = arg_id(args, 0)?;
            if w.destroy(id) {
                ok(true)
            } else {
                fail(&format!("unable to destroy actor {id}: not found"))
            }
        }
        "get_actor_component_world_transform" => ok(w.actor_mut(arg_id(args, 0)?)?.tf.to_value()),
        "get_actor_component_relative_transform" => ok(Transform::default().to_value()),
        "get_vehicle_bone_world_transforms" | "get_actor_bone_world_transforms" => {
            let a = w.actor_mut(arg_id(args, 0)?)?;
            ok(transforms(
                &bones(a)
                    .iter()
                    .map(|(_, t)| a.tf.compose(t))
                    .collect::<Vec<_>>(),
            ))
        }
        "get_actor_bone_relative_transforms" => ok(transforms(
            bones(w.actor_mut(arg_id(args, 0)?)?).iter().map(|(_, t)| t),
        )),
        "get_actor_bone_names" => ok(Value::Array(
            bones(w.actor_mut(arg_id(args, 0)?)?)
                .iter()
                .map(|(n, _)| s(n))
                .collect(),
        )),
        "get_actor_socket_world_transforms"
        | "get_actor_socket_relative_transforms"
        | "get_actor_component_names"
        | "get_actor_socket_names" => ok(Value::Array(vec![])),
        "get_actor_name" => ok(w.actor_mut(arg_id(args, 0)?)?.name()),
        "get_actor_class_name" => ok(w.actor_mut(arg_id(args, 0)?)?.desc.id.clone()),
        // -- vehicles ----------------------------------------------------------
        "get_ackermann_controller_settings" => ok(list(
            &w.vehicle_mut(arg_id(args, 0)?)?.ackermann_settings,
            |x| f(*x),
        )),
        "apply_ackermann_controller_settings" => {
            let a = arr(arg(args, 1)?, 6)?;
            let mut st = [0.0f32; 6];
            for (k, x) in a.iter().take(6).enumerate() {
                st[k] = as_f32(x)?;
            }
            void_of(
                w.vehicle_mut(arg_id(args, 0)?)
                    .map(|v| v.ackermann_settings = st),
            )
        }
        "get_physics_control" => {
            let dt = w.delta_seconds() as f32;
            let a = w.actor_mut(arg_id(args, 0)?)?;
            let extent = a.bbox.extent;
            match &a.kind {
                Kind::Vehicle(v) => ok(physics_control_value(v, extent, &a.tf, a.vel, dt)),
                _ => Err(format!("actor {} is not a vehicle", a.id)),
            }
        }
        "get_telemetry_data" => {
            let v = w.vehicle_mut(arg_id(args, 0)?)?;
            let c = v.control;
            let wheels = (0..v.wheels.max(2))
                .map(|_| Value::Array(vec![f(0.0), f(0.0), f(v.speed / 0.35)]))
                .collect();
            ok(Value::Array(vec![
                f(v.speed),
                f(c.steer),
                f(c.throttle),
                f(c.brake),
                f(1000.0 + v.speed.abs() * 100.0),
                i(if c.reverse { -1 } else { 1 }),
                Value::Array(wheels),
            ]))
        }
        "get_vehicle_light_state" => ok(Value::Array(vec![u(w
            .vehicle_mut(arg_id(args, 0)?)?
            .light_state as u64)])),
        "get_vehicle_light_states" => ok(Value::Array(
            w.actors
                .values()
                .filter_map(|a| match &a.kind {
                    Kind::Vehicle(v) => {
                        Some(Value::Array(vec![u(a.id as u64), u(v.light_state as u64)]))
                    }
                    _ => None,
                })
                .collect(),
        )),
        "get_wheel_steer_angle" => {
            let v = w.vehicle_mut(arg_id(args, 0)?)?;
            let front = as_u64(arg(args, 1)?)? <= 1;
            ok(f(if front { v.steer.to_degrees() } else { 0.0 }))
        }
        "get_wheel_pitch_angle" | "get_wheel_suspension_offset" => {
            w.vehicle_mut(arg_id(args, 0)?)?;
            ok(f(0.0))
        }
        "enable_carsim" | "use_carsim_road" | "enable_chrono_physics" => void(),
        // -- walkers -----------------------------------------------------------
        "get_bones_transform" => {
            let a = w.actor_mut(arg_id(args, 0)?)?;
            let h = a.bbox.extent.z;
            let out: Vec<Value> = bones(a)
                .iter()
                .map(|(name, rel)| {
                    let mut comp = *rel;
                    comp.location.z += h;
                    Value::Array(vec![
                        s(name),
                        a.tf.compose(rel).to_value(),
                        comp.to_value(),
                        rel.to_value(),
                    ])
                })
                .collect();
            ok(Value::Array(vec![Value::Array(out)]))
        }
        "set_bones_transform" | "blend_pose" | "get_pose_from_animation" => void(),
        "is_navigation_server_side" => ok(true),
        "get_random_location_from_navigation" => match w.random_sidewalk_point() {
            Some(p) => ok(p.to_value()),
            None => fail("the map has no walkable area"),
        },
        "walker_start_navigation"
        | "walker_go_to_location"
        | "walker_set_max_speed"
        | "walker_stop_navigation" => {
            let id = walker_of_controller(w, arg_id(args, 0)?);
            let target = match method {
                "walker_start_navigation" => w.random_sidewalk_point(),
                "walker_go_to_location" => Some(Vec3::from_value(arg(args, 1)?)?),
                _ => None,
            };
            let Ok(m) = w.walker_mut(id) else {
                return ok(false);
            };
            match method {
                "walker_start_navigation" => {
                    m.nav = Some(Nav {
                        target,
                        max_speed: 0.0,
                    })
                }
                "walker_go_to_location" => m.nav.get_or_insert_with(Nav::default).target = target,
                "walker_set_max_speed" => {
                    m.nav.get_or_insert_with(Nav::default).max_speed = as_f32(arg(args, 1)?)?
                }
                _ => {
                    m.nav = None;
                    m.control.speed = 0.0;
                }
            }
            ok(true)
        }
        "set_pedestrians_cross_factor" | "set_pedestrians_seed" => ok(true),
        // -- traffic lights ----------------------------------------------------
        "freeze_all_traffic_lights" => {
            w.all_frozen = as_bool(arg(args, 0)?)?;
            void()
        }
        "reset_traffic_light_group" => {
            let g = w.light_mut(arg_id(args, 0)?)?.group;
            w.reset_group(g);
            void()
        }
        "reset_all_traffic_lights" => {
            for g in 0..w.groups.len() {
                w.reset_group(g);
            }
            void()
        }
        "get_group_traffic_lights" => {
            let g = w.light_mut(arg_id(args, 0)?)?.group;
            ok(list(&w.groups[g].members, |x| u(*x as u64)))
        }
        "get_light_boxes" => {
            let id = arg_id(args, 0)?;
            w.light_mut(id)?;
            let a = &w.actors[&id];
            let c = a.tf.location;
            let head = BoundingBox {
                location: Vec3::new(c.x, c.y, c.z + 3.0),
                extent: Vec3::new(0.2, 0.2, 0.5),
                rotation: a.tf.rotation,
            };
            ok(Value::Array(vec![head.to_value()]))
        }
        // -- traffic manager registry -------------------------------------------
        "is_traffic_manager_running" => ok(w
            .traffic_managers
            .contains_key(&(as_u64(arg(args, 0)?)? as u16))),
        "get_traffic_manager_running" => {
            let (ip, p) = w
                .traffic_managers
                .get(&(as_u64(arg(args, 0)?)? as u16))
                .cloned()
                .unwrap_or_default();
            ok(Value::Array(vec![s(&ip), u(p as u64)]))
        }
        "add_traffic_manager_running" => {
            let a = arr(arg(args, 0)?, 2)?;
            let port = as_u64(&a[1])? as u16;
            let fresh = !w.traffic_managers.contains_key(&port);
            if fresh {
                w.traffic_managers.insert(port, (as_str(&a[0])?, port));
            }
            ok(fresh)
        }
        "destroy_traffic_manager" => {
            w.traffic_managers.remove(&(as_u64(arg(args, 0)?)? as u16));
            void()
        }
        // -- sensors -----------------------------------------------------------
        "get_sensor_token" => {
            let stream = as_u64(arg(args, 0)?)? as u32;
            ok(Value::Array(vec![bin(&token_bytes(stream, w.stream_port))]))
        }
        "enable_sensor_for_ros" | "disable_sensor_for_ros" | "send" => void(),
        "is_sensor_enabled_for_ros" => ok(false),
        "get_gbuffer_token" => fail("G-buffers need a renderer, which mini-carla does not have"),
        // -- queries -----------------------------------------------------------
        "get_ego_spawn_points" => ok(transforms(&w.spawn_points)),
        "get_all_level_BBs" => {
            let tag = as_u64(arg(args, 0)?)? as u8;
            ok(Value::Array(
                level_objects(w, tag)
                    .map(|a| a.world_bbox().to_value())
                    .collect(),
            ))
        }
        "get_environment_objects" => {
            let tag = as_u64(arg(args, 0)?)? as u8;
            ok(Value::Array(
                level_objects(w, tag)
                    .map(|a| {
                        Value::Array(vec![
                            a.tf.to_value(),
                            a.world_bbox().to_value(),
                            u(1_000_000 + a.id as u64),
                            s(&a.name()),
                            u(a.tags.first().copied().unwrap_or(0) as u64),
                        ])
                    })
                    .collect(),
            ))
        }
        "query_lights_state" => ok(Value::Array(vec![])),
        "get_content_packs" => ok(Value::Array(w.packs.iter().map(|p| p.to_value()).collect())),
        "enable_environment_objects"
        | "update_lights_state"
        | "update_day_night_cycle"
        | "draw_debug_shape"
        | "clear_debug_shape"
        | "clear_debug_string" => void(),
        "set_publish_tf" => {
            w.publish_tf = as_bool(arg(args, 0)?)?;
            void()
        }
        "get_publish_tf" => ok(w.publish_tf),
        "project_point" => {
            let loc = Vec3::from_value(arg(args, 0)?)?;
            let dir = Vec3::from_value(arg(args, 1)?)?;
            let dist = as_f32(arg(args, 2)?)?;
            let n = dir.len();
            let hit = (n > 0.0)
                .then(|| ground_hit(w, loc, dir.scale(1.0 / n), dist))
                .flatten();
            let (found, p, label) = match hit {
                Some(p) => (true, p, 1),
                None => (false, Vec3::ZERO, 0),
            };
            ok(Value::Array(vec![
                b(found),
                Value::Array(vec![p.to_value(), u(label)]),
            ]))
        }
        "cast_ray" => {
            let a = Vec3::from_value(arg(args, 0)?)?;
            let d = Vec3::from_value(arg(args, 1)?)?.sub(&a);
            let len = d.len();
            let hit = (len > 0.0)
                .then(|| ground_hit(w, a, d.scale(1.0 / len), len))
                .flatten();
            ok(Value::Array(
                hit.into_iter()
                    .map(|p| Value::Array(vec![p.to_value(), u(1)]))
                    .collect(),
            ))
        }
        "has_sky_light_map" => ok(false),
        "set_sky_light_map"
        | "clear_sky_light_map"
        | "spawn_custom_mesh"
        | "apply_texture_to_actor"
        | "apply_texture_to_actor_float"
        | "apply_color_texture_to_objects"
        | "apply_float_color_texture_to_objects" => void_of(Err(
            "textures and meshes need a renderer, which mini-carla does not have".into(),
        )),
        "mount_content_pack" => {
            let path = as_str(arg(args, 0)?)?;
            match w.mount_pack(&path) {
                Ok(p) => ok(p.to_value()),
                Err(e) => fail(&e),
            }
        }
        "unmount_content_pack" => {
            let name = as_str(arg(args, 0)?)?;
            match w.unmount_pack(&name) {
                Ok(()) => ok(true),
                Err(e) => fail(&e),
            }
        }
        // -- recorder ------------------------------------------------------------
        "start_recorder" => {
            let name = as_str(arg(args, 0)?)?;
            let additional_data = args.get(1).map(as_bool).transpose()?.unwrap_or(false);
            ok(w.start_recorder(&name, additional_data))
        }
        "stop_recorder" => {
            w.recorder = None;
            void()
        }
        "show_recorder_file_info" => {
            let path = recorder_path(w, arg(args, 0)?)?;
            let show_all = args.get(1).map(as_bool).transpose()?.unwrap_or(false);
            ok(crate::recorder::query_info(&path, show_all))
        }
        "show_recorder_collisions" => {
            let path = recorder_path(w, arg(args, 0)?)?;
            let category = |k: usize| -> Result<u8, String> { Ok(as_i64(arg(args, k)?)? as u8) };
            ok(crate::recorder::query_collisions(
                &path,
                category(1)?,
                category(2)?,
            ))
        }
        "show_recorder_actors_blocked" => {
            let path = recorder_path(w, arg(args, 0)?)?;
            let min_time = as_f64(arg(args, 1)?)?;
            let min_distance = as_f64(arg(args, 2)?)?;
            ok(crate::recorder::query_blocked(
                &path,
                min_time,
                min_distance,
            ))
        }
        "replay_file" => fail("the replayer is not supported by mini-carla"),
        "stop_replayer"
        | "set_replayer_time_factor"
        | "set_replayer_ignore_hero"
        | "set_replayer_ignore_spectator" => void(),
        _ => Err(format!(
            "rpc::rpc_error: function '{method}' is not supported by mini-carla"
        )),
    }
}

/// The file a recorder query names (`GetRecorderFilename`).
fn recorder_path(w: &World, name: &Value) -> Result<std::path::PathBuf, String> {
    Ok(crate::recorder::recorder_path(
        &w.recorder_dir,
        &as_str(name)?,
    ))
}

/// Where a ray (unit direction) first meets the road surface within `dist`.
fn ground_hit(w: &World, from: Vec3, dir: Vec3, dist: f32) -> Option<Vec3> {
    let mut t = 0.0;
    while t <= dist {
        let p = from.add(&dir.scale(t));
        let g = w.ground_z(p.x, p.y, p.z);
        if p.z <= g {
            return Some(Vec3::new(p.x, p.y, g));
        }
        t += 0.25;
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::stream::Streams;

    fn world() -> World {
        let mut w = World::new(Arc::new(Streams::default()), 2001, None, 3);
        w.load_map("GridTown", true).unwrap();
        w
    }

    fn desc_of(id: &str) -> ActorDescription {
        ActorDescription {
            uid: 0,
            id: id.into(),
            attributes: vec![],
        }
    }

    #[test]
    fn wheel_locations_are_world_metres() {
        let mut w = world();
        let tf = Transform {
            location: Vec3::new(10.0, 20.0, 1.0),
            rotation: Rotation {
                pitch: 0.0,
                yaw: 90.0,
                roll: 0.0,
            },
        };
        let id = w.spawn(desc_of("vehicle.lincoln.mkz"), tf, 0).unwrap();
        let a = &w.actors[&id];
        let Kind::Vehicle(v) = &a.kind else { panic!() };
        let pc = physics_control_value(v, a.bbox.extent, &a.tf, Vec3::ZERO, 0.05);
        let wheels = match &arr(&pc, 30).unwrap()[28] {
            Value::Array(x) => x.clone(),
            _ => panic!(),
        };
        assert_eq!(wheels.len(), 4);
        let at = |k: usize| Vec3::from_value(&arr(&wheels[k], 38).unwrap()[35]).unwrap();
        // The rear axle's midpoint: behind the origin along the heading (+y
        // at yaw 90), where CARLA 1.0 has the blueprint's rear wheels.
        let rear = at(2).add(&at(3)).scale(0.5).sub(&a.tf.location);
        let carla = v.carla_physics().unwrap()["wheels"][2]["offset_x"]
            .as_f64()
            .unwrap() as f32;
        assert!((rear.y - carla).abs() < 0.01, "{rear:?} vs {carla}");
        assert!(rear.x.abs() < 0.01, "{rear:?}");
    }

    #[test]
    fn spawn_and_batch() {
        let mut w = world();
        let sp = w.spawn_points[3];
        let desc = ActorDescription {
            uid: 1,
            id: "vehicle.tesla.model3".into(),
            attributes: vec![],
        };
        let r = handle(&mut w, "spawn_actor", &[desc.to_value(), sp.to_value()]).unwrap();
        // [[1, actor]]
        let actor = &arr(&arr(&r, 1).unwrap()[0], 2).unwrap()[1];
        let id = as_u64(&arr(actor, 7).unwrap()[0]).unwrap();
        // A batch: control + an unknown actor.
        let ctl = Value::Array(vec![
            f(0.5),
            f(0.0),
            f(0.0),
            b(false),
            b(false),
            b(false),
            i(0),
        ]);
        let cmd =
            |idx: u64, payload: Value| Value::Array(vec![Value::Array(vec![u(idx), payload])]);
        let batch = Value::Array(vec![
            cmd(2, Value::Array(vec![u(id), ctl.clone()])),
            cmd(2, Value::Array(vec![u(9999), ctl])),
        ]);
        let r = handle(&mut w, "apply_batch", &[batch, b(false)]).unwrap();
        let rs = arr(&r, 2).unwrap();
        assert_eq!(
            as_u64(&arr(&arr(&rs[0], 1).unwrap()[0], 2).unwrap()[0]).unwrap(),
            1
        );
        assert_eq!(
            as_u64(&arr(&arr(&rs[1], 1).unwrap()[0], 2).unwrap()[0]).unwrap(),
            0
        );
        // Spawn with `then`.
        let sp2 = w.spawn_points[7];
        let spawn = Value::Array(vec![
            ActorDescription {
                uid: 1,
                id: "vehicle.ue4.audi.tt".into(),
                attributes: vec![],
            }
            .to_value(),
            sp2.to_value(),
            optional(None),
            Value::Array(vec![cmd(16, Value::Array(vec![u(0), b(true)]))]),
        ]);
        let r = handle(
            &mut w,
            "apply_batch",
            &[Value::Array(vec![cmd(0, spawn)]), b(false)],
        )
        .unwrap();
        let inner = arr(&arr(&arr(&r, 1).unwrap()[0], 1).unwrap()[0], 2).unwrap();
        assert_eq!(as_u64(&inner[0]).unwrap(), 1, "{r}");
    }

    #[test]
    fn rendering_sensor_is_an_error_response() {
        let mut w = world();
        let desc = ActorDescription {
            uid: 1,
            id: "sensor.camera.rgb".into(),
            attributes: vec![],
        };
        let r = handle(
            &mut w,
            "spawn_actor",
            &[desc.to_value(), Transform::default().to_value()],
        )
        .unwrap();
        let inner = arr(&arr(&r, 1).unwrap()[0], 2).unwrap();
        assert_eq!(as_u64(&inner[0]).unwrap(), 0);
    }

    #[test]
    fn unknown_function_is_rpc_error() {
        let mut w = world();
        assert!(handle(&mut w, "no_such_function", &[]).is_err());
    }
}
