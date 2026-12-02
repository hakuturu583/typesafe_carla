//! The RPC server: rpclib's msgpack-rpc over TCP (`[0, id, method, params]`
//! in, `[1, id, error, result]` out), with CARLA's functions bound under the
//! names LibCarla's `client::detail::Client` calls. Every call's first
//! parameter is `carla::rpc::Metadata` (`[is_async]`).

use crate::msg::*;
use crate::world::*;
use rmpv::Value;
use std::io::{BufReader, BufWriter, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::{Arc, Mutex};

pub const SERVER_VERSION: &str = "1.0.0-typesafe-carla-sim";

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

fn connection(world: Shared, conn: TcpStream, verbose: bool) -> Result<(), String> {
    conn.set_nodelay(true).ok();
    let mut reader = BufReader::new(conn.try_clone().map_err(|e| e.to_string())?);
    let mut writer = BufWriter::new(conn);
    loop {
        let msg = rmpv::decode::read_value(&mut reader).map_err(|e| e.to_string())?;
        let items = arr(&msg, 3)?;
        let kind = as_u64(&items[0])?;
        let (msgid, method, params) = match kind {
            0 if items.len() >= 4 => (Some(items[1].clone()), as_str(&items[2])?, items[3].clone()),
            2 => (None, as_str(&items[1])?, items[2].clone()),
            _ => return Err(format!("unexpected message {msg}")),
        };
        let params = match params {
            Value::Array(a) => a,
            other => vec![other],
        };
        // Drop the Metadata argument LibCarla prepends.
        let args: &[Value] = if params.is_empty() {
            &params
        } else {
            &params[1..]
        };
        let result = {
            let mut w = world.lock().unwrap();
            handle(&mut w, &method, args)
        };
        if verbose {
            match &result {
                Ok(_) => eprintln!("[rpc] {method}"),
                Err(e) => eprintln!("[rpc] {method}: error: {e}"),
            }
        }
        if let Some(id) = msgid {
            let resp = match result {
                Ok(v) => Value::Array(vec![u(1), id, Value::Nil, v]),
                Err(e) => Value::Array(vec![u(1), id, Value::from(e), Value::Nil]),
            };
            rmpv::encode::write_value(&mut writer, &resp).map_err(|e| e.to_string())?;
            writer.flush().map_err(|e| e.to_string())?;
        }
    }
}

fn arg<'a>(args: &'a [Value], k: usize) -> Result<&'a Value, String> {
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

fn not_found(id: ActorId) -> String {
    format!("unable to find actor {id}")
}

fn with_actor<R>(w: &mut World, id: ActorId, f: impl FnOnce(&mut Actor) -> R) -> Result<R, String> {
    w.actors.get_mut(&id).map(f).ok_or_else(|| not_found(id))
}

fn vehicle_mut(w: &mut World, id: ActorId) -> Result<&mut VehicleModel, String> {
    match w.actors.get_mut(&id) {
        Some(Actor {
            kind: Kind::Vehicle(v),
            ..
        }) => Ok(v),
        Some(_) => Err(format!("actor {id} is not a vehicle")),
        None => Err(not_found(id)),
    }
}

fn walker_mut(w: &mut World, id: ActorId) -> Result<&mut WalkerModel, String> {
    match w.actors.get_mut(&id) {
        Some(Actor {
            kind: Kind::Walker(m),
            ..
        }) => Ok(m),
        Some(_) => Err(format!("actor {id} is not a walker")),
        None => Err(not_found(id)),
    }
}

fn light_mut(w: &mut World, id: ActorId) -> Result<&mut TrafficLightModel, String> {
    match w.actors.get_mut(&id) {
        Some(Actor {
            kind: Kind::TrafficLight(t),
            ..
        }) => Ok(t),
        Some(_) => Err(format!("actor {id} is not a traffic light")),
        None => Err(not_found(id)),
    }
}

/// Wraps an actor command's outcome as Response<void>.
fn void_of(r: Result<(), String>) -> Result<Value, String> {
    match r {
        Ok(()) => void(),
        Err(e) => Ok(response_void_err(&e)),
    }
}

pub fn set_transform(w: &mut World, id: ActorId, tf: Transform) -> Result<(), String> {
    with_actor(w, id, |a| {
        if a.parent != 0 {
            a.relative = tf;
        } else {
            a.tf = tf;
        }
    })
}

fn set_location(w: &mut World, id: ActorId, loc: Vec3) -> Result<(), String> {
    with_actor(w, id, |a| {
        if a.parent != 0 {
            a.relative.location = loc;
        } else {
            a.tf.location = loc;
        }
    })
}

fn set_target_velocity(w: &mut World, id: ActorId, vel: Vec3) -> Result<(), String> {
    with_actor(w, id, |a| {
        let fwd = a.tf.rotation.forward();
        match &mut a.kind {
            Kind::Vehicle(v) => v.speed = vel.x * fwd.x + vel.y * fwd.y + vel.z * fwd.z,
            Kind::Walker(m) => {
                let sp = vel.len2d();
                m.control.speed = sp;
                if sp > 0.0 {
                    m.control.direction = vel.scale(1.0 / sp);
                }
            }
            _ => {}
        }
        a.vel = vel;
    })
}

fn add_impulse(w: &mut World, id: ActorId, impulse: Vec3) -> Result<(), String> {
    with_actor(w, id, |a| {
        let fwd = a.tf.rotation.forward();
        if let Kind::Vehicle(v) = &mut a.kind {
            let dv = impulse.scale(1.0 / v.mass);
            v.speed += dv.x * fwd.x + dv.y * fwd.y + dv.z * fwd.z;
        }
    })
}

fn set_light_state(w: &mut World, id: ActorId, state: u8) -> Result<(), String> {
    let t = light_mut(w, id)?;
    if t.state != state {
        t.state = state;
        t.elapsed = 0.0;
    }
    Ok(())
}

/// Executes one `carla::rpc::Command` (`[[index, payload]]`).
fn command(w: &mut World, cmd: &Value) -> Result<ActorId, String> {
    let variant = arr(&arr(cmd, 1)?[0], 2)?;
    let index = as_u64(&variant[0])?;
    let p = arr(&variant[1], 1)?;
    let id = || -> Result<ActorId, String> { Ok(as_u64(&p[0])? as ActorId) };
    match index {
        0 => {
            let desc = ActorDescription::from_value(&p[0])?;
            let tf =
                Transform::from_value(arr(&variant[1], 2)?.get(1).ok_or("missing transform")?)?;
            let parent = match p.get(2) {
                Some(v) => as_opt(v)?.map(as_u64).transpose()?.unwrap_or(0) as ActorId,
                None => 0,
            };
            let new_id = w.spawn(desc, tf, parent)?;
            if let Some(Value::Array(after)) = p.get(3) {
                for c in after {
                    let mut c = c.clone();
                    // The commands chained with `then` act on the new actor.
                    if let Value::Array(outer) = &mut c {
                        if let Some(Value::Array(var)) = outer.get_mut(0) {
                            if let Some(Value::Array(payload)) = var.get_mut(1) {
                                if !payload.is_empty()
                                    && !matches!(payload[0], Value::Array(_) | Value::String(_))
                                {
                                    payload[0] = u(new_id as u64);
                                }
                            }
                        }
                    }
                    command(w, &c)?;
                }
            }
            Ok(new_id)
        }
        1 => {
            let i = id()?;
            if w.destroy(i) {
                Ok(i)
            } else {
                Err(format!("unable to destroy actor {i}"))
            }
        }
        2 => {
            let i = id()?;
            let c = VehicleControl::from_value(&p[1])?;
            let v = vehicle_mut(w, i)?;
            v.control = c;
            v.ackermann = None;
            Ok(i)
        }
        3 => {
            let i = id()?;
            let c = AckermannControl::from_value(&p[1])?;
            vehicle_mut(w, i)?.ackermann = Some(c);
            Ok(i)
        }
        4 => {
            let i = id()?;
            let c = WalkerControl::from_value(&p[1])?;
            walker_mut(w, i)?.control = c;
            Ok(i)
        }
        5 => {
            let i = id()?;
            apply_physics_control(w, i, &p[1])?;
            Ok(i)
        }
        6 => {
            let i = id()?;
            set_transform(w, i, Transform::from_value(&p[1])?)?;
            Ok(i)
        }
        7 => {
            let i = id()?;
            let tf = Transform::from_value(&p[1])?;
            let speed = as_f32(&p[2])?;
            set_transform(w, i, tf)?;
            let fwd = tf.rotation.forward();
            if let Ok(m) = walker_mut(w, i) {
                m.control.direction = fwd;
                m.control.speed = 0.0;
            }
            with_actor(w, i, |a| a.vel = fwd.scale(speed))?;
            Ok(i)
        }
        8 => {
            let i = id()?;
            set_target_velocity(w, i, Vec3::from_value(&p[1])?)?;
            Ok(i)
        }
        9 => {
            let i = id()?;
            let v = Vec3::from_value(&p[1])?;
            with_actor(w, i, |a| a.ang_vel = v)?;
            Ok(i)
        }
        10 | 11 => {
            let i = id()?;
            let mut v = Vec3::from_value(&p[1])?;
            if index == 11 {
                v = v.scale(w.delta_seconds() as f32);
            }
            add_impulse(w, i, v)?;
            Ok(i)
        }
        12 | 13 => Ok(id()?),
        14 => {
            let i = id()?;
            let en = as_bool(&p[1])?;
            with_actor(w, i, |a| a.physics = en)?;
            Ok(i)
        }
        15 => {
            let i = id()?;
            let en = as_bool(&p[1])?;
            with_actor(w, i, |a| a.gravity = en)?;
            Ok(i)
        }
        16 | 17 => {
            let i = id()?;
            with_actor(w, i, |_| ())?;
            Ok(i)
        }
        18 => {
            let i = id()?;
            let st = light_state_arg(&p[1])?;
            vehicle_mut(w, i)?.light_state = st;
            Ok(i)
        }
        19 => {
            let i = id()?;
            set_location(w, i, Vec3::from_value(&p[1])?)?;
            Ok(i)
        }
        20 => Ok(0),
        21 => {
            let i = id()?;
            set_light_state(w, i, as_u64(&p[1])? as u8)?;
            Ok(i)
        }
        _ => Err(format!("unsupported command {index}")),
    }
}

fn light_state_arg(v: &Value) -> Result<u32, String> {
    match v {
        Value::Array(a) if !a.is_empty() => Ok(as_u64(&a[0])? as u32),
        other => Ok(as_u64(other)? as u32),
    }
}

fn apply_physics_control(w: &mut World, id: ActorId, pc: &Value) -> Result<(), String> {
    let v = vehicle_mut(w, id)?;
    if let Ok(a) = arr(pc, 30) {
        if let Ok(m) = as_f32(&a[17]) {
            if m > 0.0 {
                v.mass = m;
            }
        }
        if let Value::Array(wheels) = &a[28] {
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

fn v2(x: f32, y: f32) -> Value {
    Value::Array(vec![f(x), f(y)])
}

fn physics_control_value(v: &VehicleModel, extent: Vec3) -> Value {
    if let Some(pc) = &v.physics_control {
        return pc.clone();
    }
    let wheel = |front: bool, left: bool| {
        let off = Vec3::ZERO;
        let loc = Vec3::new(
            if front {
                v.wheelbase * 50.0
            } else {
                -v.wheelbase * 50.0
            },
            if left {
                -extent.y * 85.0
            } else {
                extent.y * 85.0
            },
            30.0,
        );
        Value::Array(vec![
            u(if front { 0 } else { 1 }),
            off.to_value(),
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
            i(-1),
            loc.to_value(),
            loc.to_value(),
            Vec3::ZERO.to_value(),
        ])
    };
    let wheels = if v.wheels == 2 {
        vec![wheel(true, true), wheel(false, true)]
    } else {
        vec![
            wheel(true, true),
            wheel(true, false),
            wheel(false, true),
            wheel(false, false),
        ]
    };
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

/// A vehicle's root and wheel "bones" (a walker's root only), relative or world.
fn bones(a: &Actor, world_frame: bool) -> Vec<Transform> {
    let mut rel = vec![Transform::default()];
    if let Kind::Vehicle(v) = &a.kind {
        let (x, y) = (v.wheelbase * 0.5, a.bbox.extent.y * 0.85);
        let steer = v.steer.to_degrees();
        let wheels: &[(f32, f32, f32)] = if v.wheels == 2 {
            &[(x, 0.0, steer), (-x, 0.0, 0.0)]
        } else {
            &[(x, -y, steer), (x, y, steer), (-x, -y, 0.0), (-x, y, 0.0)]
        };
        for &(wx, wy, yaw) in wheels {
            rel.push(Transform {
                location: Vec3::new(wx, wy, 0.35),
                rotation: Rotation {
                    pitch: 0.0,
                    yaw,
                    roll: 0.0,
                },
            });
        }
    }
    if world_frame {
        rel.iter().map(|t| a.tf.compose(t)).collect()
    } else {
        rel
    }
}

fn transforms(v: &[Transform]) -> Value {
    list(v, |t| t.to_value())
}

fn walker_of_controller(w: &World, id: ActorId) -> ActorId {
    match w.actors.get(&id) {
        Some(a) if matches!(a.kind, Kind::WalkerController) => a.parent,
        _ => id,
    }
}

pub fn handle(w: &mut World, method: &str, args: &[Value]) -> Result<Value, String> {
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
            w.actors
                .values()
                .filter(|a| a.is_static())
                .map(|a| s(&format!("{}_{}", a.desc.id, a.id)))
                .collect(),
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
            match crate::odr::OpenDrive::parse(&xodr) {
                Ok(_) => {
                    w.custom_opendrive = Some(xodr);
                    void()
                }
                Err(e) => Ok(response_void_err(&e)),
            }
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
            let st = EpisodeSettings::from_value(arg(args, 0)?)?;
            w.settings = st;
            ok(u(w.frame))
        }
        "get_weather_parameters" => ok(w.weather.to_value()),
        "set_weather_parameters" => {
            w.weather = Weather::from_value(arg(args, 0)?)?;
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
                let frame = w.tick();
                ok(u(frame))
            } else {
                ok(u(w.frame + 1))
            }
        }
        "apply_batch" => {
            let cmds = arr(arg(args, 0)?, 0)?.clone();
            let do_tick = args.get(1).map(as_bool).transpose()?.unwrap_or(false);
            let responses: Vec<Value> = cmds
                .iter()
                .map(|c| match command(w, c) {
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
            let mut out = Vec::new();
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
                .filter(|a| a.is_static())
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
        "set_actor_location" => void_of(set_location(
            w,
            arg_id(args, 0)?,
            Vec3::from_value(arg(args, 1)?)?,
        )),
        "set_actor_transform" => void_of(set_transform(
            w,
            arg_id(args, 0)?,
            Transform::from_value(arg(args, 1)?)?,
        )),
        "set_actor_target_velocity" => void_of(set_target_velocity(
            w,
            arg_id(args, 0)?,
            Vec3::from_value(arg(args, 1)?)?,
        )),
        "set_actor_target_angular_velocity" => {
            let v = Vec3::from_value(arg(args, 1)?)?;
            void_of(with_actor(w, arg_id(args, 0)?, |a| a.ang_vel = v))
        }
        "enable_actor_constant_velocity" => {
            let v = Vec3::from_value(arg(args, 1)?)?;
            void_of(with_actor(w, arg_id(args, 0)?, |a| a.const_vel = Some(v)))
        }
        "disable_actor_constant_velocity" => {
            void_of(with_actor(w, arg_id(args, 0)?, |a| a.const_vel = None))
        }
        "enable_actor_constant_acceleration" => {
            let v = Vec3::from_value(arg(args, 1)?)?;
            void_of(with_actor(w, arg_id(args, 0)?, |a| a.const_acc = Some(v)))
        }
        "disable_actor_constant_acceleration" => {
            void_of(with_actor(w, arg_id(args, 0)?, |a| a.const_acc = None))
        }
        "add_actor_impulse" | "add_actor_impulse_at_location" => void_of(add_impulse(
            w,
            arg_id(args, 0)?,
            Vec3::from_value(arg(args, 1)?)?,
        )),
        "add_actor_force" | "add_actor_force_at_location" => {
            let dt = w.delta_seconds() as f32;
            void_of(add_impulse(
                w,
                arg_id(args, 0)?,
                Vec3::from_value(arg(args, 1)?)?.scale(dt),
            ))
        }
        "add_actor_angular_impulse" | "add_actor_torque" => {
            void_of(with_actor(w, arg_id(args, 0)?, |_| ()))
        }
        "get_actor_component_world_transform" => {
            let tf = with_actor(w, arg_id(args, 0)?, |a| a.tf)?;
            ok(tf.to_value())
        }
        "get_actor_component_relative_transform" => ok(Transform::default().to_value()),
        "get_vehicle_bone_world_transforms"
        | "get_actor_bone_world_transforms"
        | "get_actor_bone_relative_transforms" => {
            let id = arg_id(args, 0)?;
            let world_frame = method != "get_actor_bone_relative_transforms";
            ok(transforms(&with_actor(w, id, |a| bones(a, world_frame))?))
        }
        "get_actor_socket_world_transforms" | "get_actor_socket_relative_transforms" => {
            ok(Value::Array(vec![]))
        }
        "get_actor_bone_names" => {
            let n = with_actor(w, arg_id(args, 0)?, |a| bones(a, false).len())?;
            let names = [
                "root",
                "wheel_front_left",
                "wheel_front_right",
                "wheel_rear_left",
                "wheel_rear_right",
            ];
            let names: Vec<&str> = if n == 3 {
                vec!["root", "wheel_front", "wheel_rear"]
            } else {
                names[..n].to_vec()
            };
            ok(list(&names, |x| s(x)))
        }
        "get_actor_component_names" | "get_actor_socket_names" => ok(Value::Array(vec![])),
        "set_actor_simulate_physics" => {
            let en = as_bool(arg(args, 1)?)?;
            void_of(with_actor(w, arg_id(args, 0)?, |a| a.physics = en))
        }
        "set_actor_collisions" => {
            let en = as_bool(arg(args, 1)?)?;
            void_of(with_actor(w, arg_id(args, 0)?, |a| a.collisions = en))
        }
        "set_actor_enable_gravity" => {
            let en = as_bool(arg(args, 1)?)?;
            void_of(with_actor(w, arg_id(args, 0)?, |a| a.gravity = en))
        }
        "set_actor_dead" => void_of(with_actor(w, arg_id(args, 0)?, |a| {
            a.physics = false;
            a.vel = Vec3::ZERO;
        })),
        "get_actor_name" => {
            let id = arg_id(args, 0)?;
            ok(format!(
                "{}_{id}",
                with_actor(w, id, |a| a.desc.id.clone())?
            ))
        }
        "get_actor_class_name" => ok(with_actor(w, arg_id(args, 0)?, |a| a.desc.id.clone())?),
        // -- vehicles ----------------------------------------------------------
        "apply_control_to_vehicle" => {
            let c = VehicleControl::from_value(arg(args, 1)?)?;
            void_of(vehicle_mut(w, arg_id(args, 0)?).map(|v| {
                v.control = c;
                v.ackermann = None;
            }))
        }
        "apply_ackermann_control_to_vehicle" => {
            let c = AckermannControl::from_value(arg(args, 1)?)?;
            void_of(vehicle_mut(w, arg_id(args, 0)?).map(|v| v.ackermann = Some(c)))
        }
        "get_ackermann_controller_settings" => {
            let v = vehicle_mut(w, arg_id(args, 0)?)?;
            ok(list(&v.ackermann_settings, |x| f(*x)))
        }
        "apply_ackermann_controller_settings" => {
            let a = arr(arg(args, 1)?, 6)?;
            let mut st = [0.0f32; 6];
            for (k, x) in a.iter().take(6).enumerate() {
                st[k] = as_f32(x)?;
            }
            void_of(vehicle_mut(w, arg_id(args, 0)?).map(|v| v.ackermann_settings = st))
        }
        "get_physics_control" => {
            let id = arg_id(args, 0)?;
            let extent = with_actor(w, id, |a| a.bbox.extent)?;
            let v = vehicle_mut(w, id)?;
            ok(physics_control_value(v, extent))
        }
        "apply_physics_control" => {
            void_of(apply_physics_control(w, arg_id(args, 0)?, arg(args, 1)?))
        }
        "get_telemetry_data" => {
            let v = vehicle_mut(w, arg_id(args, 0)?)?;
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
        "get_vehicle_light_state" => {
            let v = vehicle_mut(w, arg_id(args, 0)?)?;
            ok(Value::Array(vec![u(v.light_state as u64)]))
        }
        "set_vehicle_light_state" => {
            let st = light_state_arg(arg(args, 1)?)?;
            void_of(vehicle_mut(w, arg_id(args, 0)?).map(|v| v.light_state = st))
        }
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
        "open_vehicle_door" | "close_vehicle_door" => {
            let door = as_u64(arg(args, 1)?)? as u32;
            let open = method == "open_vehicle_door";
            void_of(vehicle_mut(w, arg_id(args, 0)?).map(|v| {
                let mask = if door >= 4 { 0x0F } else { 1u8 << door };
                if open {
                    v.open_doors |= mask
                } else {
                    v.open_doors &= !mask
                }
            }))
        }
        "get_wheel_steer_angle" => {
            let v = vehicle_mut(w, arg_id(args, 0)?)?;
            let wheel = as_u64(arg(args, 1)?)?;
            ok(f(if wheel <= 1 {
                v.steer.to_degrees()
            } else {
                0.0
            }))
        }
        "get_wheel_pitch_angle" | "get_wheel_suspension_offset" => {
            vehicle_mut(w, arg_id(args, 0)?)?;
            ok(f(0.0))
        }
        "set_wheel_steer_direction"
        | "set_wheel_pitch_angle"
        | "set_wheel_suspension_offset"
        | "set_wheel_animation_override" => void_of(vehicle_mut(w, arg_id(args, 0)?).map(|_| ())),
        "set_actor_autopilot"
        | "show_vehicle_debug_telemetry"
        | "enable_carsim"
        | "use_carsim_road"
        | "enable_chrono_physics" => void(),
        // -- walkers -----------------------------------------------------------
        "apply_control_to_walker" => {
            let c = WalkerControl::from_value(arg(args, 1)?)?;
            void_of(walker_mut(w, arg_id(args, 0)?).map(|m| m.control = c))
        }
        "get_bones_transform" => {
            let a = w.actors.get(&arg_id(args, 0)?).ok_or("actor not found")?;
            // A coarse skeleton of the walker's box, enough to name and place
            // the main bones (no animation).
            let h = a.bbox.extent.z;
            let skeleton = [
                ("crl_root", 0.0, 0.0, -h),
                ("crl_hips__C", 0.0, 0.0, -0.05 * h),
                ("crl_spine__C", 0.0, 0.0, 0.25 * h),
                ("crl_neck__C", 0.0, 0.0, 0.7 * h),
                ("crl_Head__C", 0.0, 0.0, 0.85 * h),
                ("crl_hand__L", 0.0, -0.25, 0.0),
                ("crl_hand__R", 0.0, 0.25, 0.0),
                ("crl_foot__L", 0.0, -0.1, -0.95 * h),
                ("crl_foot__R", 0.0, 0.1, -0.95 * h),
            ];
            let bones: Vec<Value> = skeleton
                .iter()
                .map(|(name, x, y, z)| {
                    let rel = Transform {
                        location: Vec3::new(*x, *y, *z),
                        rotation: Rotation::default(),
                    };
                    let comp = Transform {
                        location: Vec3::new(*x, *y, *z + h),
                        rotation: Rotation::default(),
                    };
                    Value::Array(vec![
                        s(name),
                        a.tf.compose(&rel).to_value(),
                        comp.to_value(),
                        rel.to_value(),
                    ])
                })
                .collect();
            ok(Value::Array(vec![Value::Array(bones)]))
        }
        "set_bones_transform" | "blend_pose" | "get_pose_from_animation" => void(),
        "is_navigation_server_side" => ok(true),
        "get_random_location_from_navigation" => match w.random_sidewalk_point() {
            Some(p) => ok(p.to_value()),
            None => fail("the map has no walkable area"),
        },
        "walker_start_navigation" => {
            let id = walker_of_controller(w, arg_id(args, 0)?);
            let target = w.random_sidewalk_point();
            let speed = w
                .actors
                .get(&id)
                .and_then(|a| a.desc.attr_f32("speed"))
                .unwrap_or(1.3);
            match walker_mut(w, id) {
                Ok(m) => {
                    m.nav = Some(Nav {
                        target,
                        max_speed: speed,
                    });
                    ok(true)
                }
                Err(_) => ok(false),
            }
        }
        "walker_go_to_location" => {
            let id = walker_of_controller(w, arg_id(args, 0)?);
            let dest = Vec3::from_value(arg(args, 1)?)?;
            match walker_mut(w, id) {
                Ok(m) => {
                    let nav = m.nav.get_or_insert(Nav {
                        target: None,
                        max_speed: 1.3,
                    });
                    nav.target = Some(dest);
                    ok(true)
                }
                Err(_) => ok(false),
            }
        }
        "walker_set_max_speed" => {
            let id = walker_of_controller(w, arg_id(args, 0)?);
            let speed = as_f32(arg(args, 1)?)?;
            match walker_mut(w, id) {
                Ok(m) => {
                    m.nav
                        .get_or_insert(Nav {
                            target: None,
                            max_speed: speed,
                        })
                        .max_speed = speed;
                    ok(true)
                }
                Err(_) => ok(false),
            }
        }
        "walker_stop_navigation" => {
            let id = walker_of_controller(w, arg_id(args, 0)?);
            match walker_mut(w, id) {
                Ok(m) => {
                    m.nav = None;
                    m.control.speed = 0.0;
                    ok(true)
                }
                Err(_) => ok(false),
            }
        }
        "set_pedestrians_cross_factor" | "set_pedestrians_seed" => ok(true),
        // -- traffic lights ----------------------------------------------------
        "set_traffic_light_state" => void_of(set_light_state(
            w,
            arg_id(args, 0)?,
            as_u64(arg(args, 1)?)? as u8,
        )),
        "set_traffic_light_green_time"
        | "set_traffic_light_yellow_time"
        | "set_traffic_light_red_time" => {
            let t = as_f32(arg(args, 1)?)?;
            let r = light_mut(w, arg_id(args, 0)?).map(|l| match method {
                "set_traffic_light_green_time" => l.green = t,
                "set_traffic_light_yellow_time" => l.yellow = t,
                _ => l.red = t,
            });
            if r.is_ok() {
                // The times are static-actor data: clients refetch them.
                w.bump_static_version();
            }
            void_of(r)
        }
        "freeze_traffic_light" => {
            let fz = as_bool(arg(args, 1)?)?;
            void_of(light_mut(w, arg_id(args, 0)?).map(|l| l.frozen = fz))
        }
        "freeze_all_traffic_lights" => {
            w.all_frozen = as_bool(arg(args, 0)?)?;
            void()
        }
        "reset_traffic_light_group" => {
            let g = light_mut(w, arg_id(args, 0)?)?.group;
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
            let g = light_mut(w, arg_id(args, 0)?)?.group;
            ok(list(&w.groups[g].members, |x| u(*x as u64)))
        }
        "get_light_boxes" => {
            let id = arg_id(args, 0)?;
            light_mut(w, id)?;
            let a = &w.actors[&id];
            let c = a.tf.location;
            ok(Value::Array(vec![BoundingBox {
                location: Vec3::new(c.x, c.y, c.z + 3.0),
                extent: Vec3::new(0.2, 0.2, 0.5),
                rotation: a.tf.rotation,
            }
            .to_value()]))
        }
        // -- traffic manager registry -------------------------------------------
        "is_traffic_manager_running" => {
            let port = as_u64(arg(args, 0)?)? as u16;
            ok(w.traffic_managers.contains_key(&port))
        }
        "get_traffic_manager_running" => {
            let port = as_u64(arg(args, 0)?)? as u16;
            let (ip, p) = w.traffic_managers.get(&port).cloned().unwrap_or_default();
            ok(Value::Array(vec![s(&ip), u(p as u64)]))
        }
        "add_traffic_manager_running" => {
            let a = arr(arg(args, 0)?, 2)?;
            let ip = as_str(&a[0])?;
            let port = as_u64(&a[1])? as u16;
            if w.traffic_managers.contains_key(&port) {
                ok(false)
            } else {
                w.traffic_managers.insert(port, (ip, port));
                ok(true)
            }
        }
        "destroy_traffic_manager" => {
            let port = as_u64(arg(args, 0)?)? as u16;
            w.traffic_managers.remove(&port);
            void()
        }
        // -- sensors -----------------------------------------------------------
        "get_sensor_token" => {
            let stream = as_u64(arg(args, 0)?)? as u32;
            ok(Value::Array(vec![bin(&token_bytes(stream, w.stream_port))]))
        }
        "enable_sensor_for_ros" | "disable_sensor_for_ros" | "send" => void(),
        "is_sensor_enabled_for_ros" => ok(false),
        "get_gbuffer_token" => {
            fail("G-buffers need a renderer, which typesafe_carla_sim does not have")
        }
        // -- queries -----------------------------------------------------------
        "get_ego_spawn_points" => ok(transforms(&w.spawn_points)),
        "get_all_level_BBs" => {
            let tag = as_u64(arg(args, 0)?)? as u8;
            ok(Value::Array(
                w.actors
                    .values()
                    .filter(|a| a.is_static() && (tag == 0xFF || a.tags.contains(&tag)))
                    .map(|a| {
                        BoundingBox {
                            location: a.tf.apply(&a.bbox.location),
                            extent: a.bbox.extent,
                            rotation: a.tf.rotation,
                        }
                        .to_value()
                    })
                    .collect(),
            ))
        }
        "get_environment_objects" => {
            // The map's furniture: traffic light and sign poles.
            let tag = as_u64(arg(args, 0)?)? as u8;
            ok(Value::Array(
                w.actors
                    .values()
                    .filter(|a| a.is_static() && (tag == 0xFF || a.tags.contains(&tag)))
                    .map(|a| {
                        let bb = BoundingBox {
                            location: a.tf.apply(&a.bbox.location),
                            extent: a.bbox.extent,
                            rotation: a.tf.rotation,
                        };
                        Value::Array(vec![
                            a.tf.to_value(),
                            bb.to_value(),
                            u(1_000_000 + a.id as u64),
                            s(&format!("{}_{}", a.desc.id, a.id)),
                            u(a.tags.first().copied().unwrap_or(0) as u64),
                        ])
                    })
                    .collect(),
            ))
        }
        "query_lights_state" | "get_content_packs" => ok(Value::Array(vec![])),
        "enable_environment_objects"
        | "update_lights_state"
        | "update_day_night_cycle"
        | "draw_debug_shape"
        | "clear_debug_shape"
        | "clear_debug_string"
        | "set_publish_tf" => void(),
        "get_publish_tf" => ok(w.publish_tf),
        "project_point" => {
            let loc = Vec3::from_value(arg(args, 0)?)?;
            let dir = Vec3::from_value(arg(args, 1)?)?;
            let dist = as_f32(arg(args, 2)?)?;
            let hit = ground_hit(w, loc, dir, dist);
            match hit {
                Some(p) => ok(Value::Array(vec![
                    b(true),
                    Value::Array(vec![p.to_value(), u(1)]),
                ])),
                None => ok(Value::Array(vec![
                    b(false),
                    Value::Array(vec![Vec3::ZERO.to_value(), u(0)]),
                ])),
            }
        }
        "cast_ray" => {
            let a = Vec3::from_value(arg(args, 0)?)?;
            let bpt = Vec3::from_value(arg(args, 1)?)?;
            let d = bpt.sub(&a);
            let len = d.len();
            let mut hits = Vec::new();
            if len > 0.0 {
                if let Some(p) = ground_hit(w, a, d.scale(1.0 / len), len) {
                    hits.push(Value::Array(vec![p.to_value(), u(1)]));
                }
            }
            ok(Value::Array(hits))
        }
        "has_sky_light_map" => ok(false),
        "set_sky_light_map"
        | "clear_sky_light_map"
        | "spawn_custom_mesh"
        | "apply_texture_to_actor"
        | "apply_texture_to_actor_float"
        | "apply_color_texture_to_objects"
        | "apply_float_color_texture_to_objects" => Ok(response_void_err(
            "textures and meshes need a renderer, which typesafe_carla_sim does not have",
        )),
        "mount_content_pack" => fail("content packs are not supported by typesafe_carla_sim"),
        "unmount_content_pack" => ok(false),
        // -- recorder ------------------------------------------------------------
        "start_recorder"
        | "show_recorder_file_info"
        | "show_recorder_collisions"
        | "show_recorder_actors_blocked"
        | "replay_file" => fail("the recorder is not supported by typesafe_carla_sim"),
        "stop_recorder"
        | "stop_replayer"
        | "set_replayer_time_factor"
        | "set_replayer_ignore_hero"
        | "set_replayer_ignore_spectator" => void(),
        _ => Err(format!(
            "rpc::rpc_error: function '{method}' is not supported by typesafe_carla_sim"
        )),
    }
}

fn ground_hit(w: &World, from: Vec3, dir: Vec3, dist: f32) -> Option<Vec3> {
    let n = dir.len();
    if n <= 0.0 {
        return None;
    }
    let d = dir.scale(1.0 / n);
    let step = 0.25f32;
    let mut t = 0.0;
    while t <= dist {
        let p = from.add(&d.scale(t));
        let g = w.ground_z(p.x, p.y, p.z);
        if p.z <= g {
            return Some(Vec3::new(p.x, p.y, g));
        }
        t += step;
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

    fn meta(args: Vec<Value>) -> Vec<Value> {
        args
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
        let r = handle(
            &mut w,
            "spawn_actor",
            &meta(vec![desc.to_value(), sp.to_value()]),
        )
        .unwrap();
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
                id: "vehicle.audi.a2".into(),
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
