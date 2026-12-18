//! mini-carla's world in the browser.
//!
//! [`MiniCarla`] drives the simulator library directly -- no RPC server, no
//! sockets, no threads -- with the semantics of the server's own commands:
//! spawning goes through `World::spawn` and every actor command
//! (`apply_control_to_vehicle`, `set_actor_transform`, ...) through
//! `rpc::actor_command`, the code the `mini-carla` executable runs for a
//! CARLA client. Values cross the boundary as JSON strings, in CARLA's
//! coordinates (left-handed, metres, degrees).
//!
//! The world runs synchronously: every [`MiniCarla::tick`] advances
//! `fixed_delta_seconds` (0.05 s unless set). There is no wall clock on
//! `wasm32-unknown-unknown`, and nothing is downloaded: a map is given as
//! OpenDRIVE text, or is the built-in `GridTown`.
//!
//! [`MiniCarla::call`] reaches any other RPC method of the server, with its
//! msgpack arguments written as JSON, for what this API does not wrap.

use std::sync::Arc;

use mini_carla::msg::{ActorDescription, Rotation, Transform, Vec3};
use mini_carla::rpc;
use mini_carla::stream::Streams;
use mini_carla::world::{Kind, World, TL_GREEN, TL_RED, TL_YELLOW};
use rmpv::Value;
use serde_json::{json, Value as Json};
use wasm_bindgen::prelude::*;

/// The step a world takes per tick unless `set_fixed_delta` says otherwise.
pub const DEFAULT_DELTA_SECONDS: f64 = 0.05;

/// A mini-carla world.
#[wasm_bindgen]
pub struct MiniCarla {
    world: World,
}

fn err(e: impl std::fmt::Display) -> JsError {
    JsError::new(&e.to_string())
}

fn parse(text: &str, what: &str) -> Result<Json, JsError> {
    serde_json::from_str(text).map_err(|e| err(format!("{what}: {e}")))
}

fn num(v: &Json, key: &str) -> f32 {
    v.get(key).and_then(Json::as_f64).unwrap_or(0.0) as f32
}

fn vec3(v: &Json) -> Vec3 {
    Vec3::new(num(v, "x"), num(v, "y"), num(v, "z"))
}

/// `{"location": {x, y, z}, "rotation": {pitch, yaw, roll}}`, or the flat
/// `{x, y, z, pitch, yaw, roll}`.
fn transform(v: &Json) -> Transform {
    let location = v.get("location").map(vec3).unwrap_or_else(|| vec3(v));
    let r = v.get("rotation").unwrap_or(v);
    Transform {
        location,
        rotation: Rotation {
            pitch: num(r, "pitch"),
            yaw: num(r, "yaw"),
            roll: num(r, "roll"),
        },
    }
}

fn vec3_json(v: &Vec3) -> Json {
    json!({"x": v.x, "y": v.y, "z": v.z})
}

fn light_name(state: u8) -> &'static str {
    match state {
        TL_RED => "Red",
        TL_YELLOW => "Yellow",
        TL_GREEN => "Green",
        3 => "Off",
        _ => "Unknown",
    }
}

fn light_state(name: &str) -> Result<u8, String> {
    Ok(match name {
        "Red" | "red" => TL_RED,
        "Yellow" | "yellow" => TL_YELLOW,
        "Green" | "green" => TL_GREEN,
        "Off" | "off" => 3,
        other => return Err(format!("unknown traffic light state '{other}'")),
    })
}

/// JSON to msgpack: integers stay integers, other numbers are floats.
pub fn to_msgpack(v: &Json) -> Value {
    match v {
        Json::Null => Value::Nil,
        Json::Bool(b) => Value::Boolean(*b),
        Json::Number(n) => {
            if let Some(i) = n.as_u64() {
                Value::from(i)
            } else if let Some(i) = n.as_i64() {
                Value::from(i)
            } else {
                Value::F64(n.as_f64().unwrap_or(0.0))
            }
        }
        Json::String(s) => Value::from(s.as_str()),
        Json::Array(a) => Value::Array(a.iter().map(to_msgpack).collect()),
        Json::Object(o) => Value::Map(
            o.iter()
                .map(|(k, v)| (Value::from(k.as_str()), to_msgpack(v)))
                .collect(),
        ),
    }
}

/// msgpack to JSON; binary data becomes an array of bytes.
pub fn to_json(v: &Value) -> Json {
    match v {
        Value::Nil => Json::Null,
        Value::Boolean(b) => Json::Bool(*b),
        Value::Integer(i) => i
            .as_i64()
            .map(Json::from)
            .or_else(|| i.as_u64().map(Json::from))
            .unwrap_or(Json::Null),
        Value::F32(f) => json!(*f),
        Value::F64(f) => json!(*f),
        Value::String(s) => Json::String(s.as_str().unwrap_or_default().to_string()),
        Value::Binary(b) => Json::Array(b.iter().map(|x| json!(*x)).collect()),
        Value::Array(a) => Json::Array(a.iter().map(to_json).collect()),
        Value::Map(m) => Json::Object(
            m.iter()
                .map(|(k, v)| {
                    (
                        k.as_str()
                            .map(str::to_string)
                            .unwrap_or_else(|| k.to_string()),
                        to_json(v),
                    )
                })
                .collect(),
        ),
        Value::Ext(_, b) => Json::Array(b.iter().map(|x| json!(*x)).collect()),
    }
}

impl MiniCarla {
    /// The world, for a Rust host that embeds this crate.
    pub fn world(&self) -> &World {
        &self.world
    }

    /// The world, mutable, for a Rust host that embeds this crate.
    pub fn world_mut(&mut self) -> &mut World {
        &mut self.world
    }

    /// Drops the stream messages the world queued (its snapshot every tick,
    /// sensor data): nothing subscribes to them here, and the queue would
    /// otherwise grow with every tick.
    fn drain(&mut self) {
        drop(self.world.take_outbox());
    }

    fn command(&mut self, method: &str, id: u32, args: Vec<Value>) -> Result<(), JsError> {
        rpc::actor_command(&mut self.world, method, id, &args).map_err(err)
    }
}

#[wasm_bindgen]
impl MiniCarla {
    /// A world on the built-in `GridTown`, run synchronously at
    /// [`DEFAULT_DELTA_SECONDS`]. `seed` drives the simulator's randomness
    /// (walker destinations, spawn ids).
    #[wasm_bindgen(constructor)]
    pub fn new(seed: u64) -> Result<MiniCarla, JsError> {
        let mut world = World::new(Arc::new(Streams::default()), 0, None, seed);
        world.load_map("GridTown", true).map_err(err)?;
        let mut sim = MiniCarla { world };
        sim.set_fixed_delta(DEFAULT_DELTA_SECONDS);
        sim.drain();
        Ok(sim)
    }

    /// Loads an OpenDRIVE map given as text (named `OpenDriveMap`). Every
    /// actor is removed, as on CARLA's `load_world`.
    pub fn load_opendrive(&mut self, xodr: &str) -> Result<(), JsError> {
        self.world.load_opendrive(xodr, false).map_err(err)?;
        self.world.tick();
        self.drain();
        Ok(())
    }

    /// Loads a map by name: `GridTown`, or `OpenDriveMap` again.
    pub fn load_map(&mut self, name: &str) -> Result<(), JsError> {
        self.world.load_map(name, false).map_err(err)?;
        self.world.tick();
        self.drain();
        Ok(())
    }

    /// The loaded map's name (`Carla/Maps/GridTown`, `Carla/Maps/OpenDriveMap`).
    pub fn map_name(&self) -> String {
        self.world.map_name.clone()
    }

    /// The OpenDRIVE text of the loaded map.
    pub fn opendrive(&self) -> String {
        self.world.map.xml.clone()
    }

    /// Makes every tick advance `seconds` (the world runs synchronously).
    pub fn set_fixed_delta(&mut self, seconds: f64) {
        self.world.settings.synchronous_mode = true;
        self.world.settings.fixed_delta_seconds = Some(seconds);
    }

    /// Advances the world one step; returns its frame number.
    pub fn tick(&mut self) -> u64 {
        let frame = self.world.tick();
        self.drain();
        frame
    }

    /// Simulated seconds since the map was loaded.
    pub fn elapsed_seconds(&self) -> f64 {
        self.world.elapsed
    }

    /// The blueprints, as JSON: `[{"id", "tags", "base_type", "extent": {x, y, z}}]`.
    pub fn blueprints(&self) -> String {
        let list: Vec<Json> = self
            .world
            .blueprints
            .iter()
            .map(|b| {
                json!({
                    "id": b.id,
                    "tags": b.tags,
                    "base_type": b.base_type,
                    "kind": format!("{:?}", b.kind),
                    "extent": vec3_json(&b.extent),
                })
            })
            .collect();
        Json::Array(list).to_string()
    }

    /// The map's recommended spawn points, as JSON transforms.
    pub fn spawn_points(&self) -> String {
        let list: Vec<Json> = self
            .world
            .spawn_points
            .iter()
            .map(|t| {
                json!({
                    "location": vec3_json(&t.location),
                    "rotation": {"pitch": t.rotation.pitch, "yaw": t.rotation.yaw, "roll": t.rotation.roll},
                })
            })
            .collect();
        Json::Array(list).to_string()
    }

    /// Every lane of the map as polylines, sampled every `step` metres:
    /// `[{"lane", "road", "junction", "kind", "center", "left", "right"}]`,
    /// points as `[x, y, z]` in CARLA coordinates.
    pub fn lane_outlines(&self, step: f32) -> String {
        let pts = |v: &[(f64, f64, f64)]| -> Json {
            Json::Array(v.iter().map(|p| json!([p.0, p.1, p.2])).collect())
        };
        let list: Vec<Json> = self
            .world
            .map
            .lane_outlines(step)
            .iter()
            .map(|l| {
                json!({
                    "lane": l.lane,
                    "road": l.road,
                    "junction": l.junction,
                    "kind": l.kind,
                    "center": pts(&l.center),
                    "left": pts(&l.left),
                    "right": pts(&l.right),
                })
            })
            .collect();
        Json::Array(list).to_string()
    }

    /// Spawns an actor of `blueprint` at `transform_json` (`{"location":
    /// {x, y, z}, "rotation": {pitch, yaw, roll}}` or flat); returns its id.
    /// `attributes_json` sets blueprint attributes (`{"role_name": "hero"}`),
    /// or is empty.
    pub fn spawn(
        &mut self,
        blueprint: &str,
        transform_json: &str,
        attributes_json: &str,
    ) -> Result<u32, JsError> {
        let tf = transform(&parse(transform_json, "transform")?);
        let mut desc = ActorDescription::named(blueprint);
        if !attributes_json.trim().is_empty() {
            let attrs = parse(attributes_json, "attributes")?;
            if let Some(map) = attrs.as_object() {
                for (k, v) in map {
                    let value = match v {
                        Json::String(s) => s.clone(),
                        other => other.to_string(),
                    };
                    desc.attributes.push(mini_carla::msg::AttributeValue {
                        id: k.clone(),
                        // ActorAttributeType::String
                        ty: 4,
                        value,
                    });
                }
            }
        }
        self.world.spawn(desc, tf, 0).map_err(err)
    }

    /// Destroys an actor; false if there is none (or it is a map actor).
    pub fn destroy(&mut self, id: u32) -> bool {
        self.world.destroy(id)
    }

    /// `{"throttle", "steer", "brake", "hand_brake", "reverse"}` for a vehicle.
    pub fn apply_vehicle_control(&mut self, id: u32, control_json: &str) -> Result<(), JsError> {
        let c = parse(control_json, "control")?;
        let flag = |k: &str| Value::Boolean(c.get(k).and_then(Json::as_bool).unwrap_or(false));
        let control = Value::Array(vec![
            Value::F32(num(&c, "throttle")),
            Value::F32(num(&c, "steer")),
            Value::F32(num(&c, "brake")),
            flag("hand_brake"),
            flag("reverse"),
            flag("manual_gear_shift"),
            Value::from(c.get("gear").and_then(Json::as_i64).unwrap_or(0)),
        ]);
        self.command("apply_control_to_vehicle", id, vec![control])
    }

    /// `{"direction": {x, y, z}, "speed", "jump"}` for a walker.
    pub fn apply_walker_control(&mut self, id: u32, control_json: &str) -> Result<(), JsError> {
        let c = parse(control_json, "control")?;
        let dir = c
            .get("direction")
            .map(vec3)
            .unwrap_or(Vec3::new(1.0, 0.0, 0.0));
        let control = Value::Array(vec![
            dir.to_value(),
            Value::F32(num(&c, "speed")),
            Value::Boolean(c.get("jump").and_then(Json::as_bool).unwrap_or(false)),
        ]);
        self.command("apply_control_to_walker", id, vec![control])
    }

    /// Teleports an actor (`set_transform`).
    pub fn set_transform(&mut self, id: u32, transform_json: &str) -> Result<(), JsError> {
        let tf = transform(&parse(transform_json, "transform")?);
        self.command("set_actor_transform", id, vec![tf.to_value()])
    }

    /// `set_target_velocity`, `{x, y, z}` in m/s.
    pub fn set_target_velocity(&mut self, id: u32, velocity_json: &str) -> Result<(), JsError> {
        let v = vec3(&parse(velocity_json, "velocity")?);
        self.command("set_actor_target_velocity", id, vec![v.to_value()])
    }

    /// Sets a traffic light: `Red`, `Yellow`, `Green` or `Off`.
    pub fn set_traffic_light_state(&mut self, id: u32, state: &str) -> Result<(), JsError> {
        let s = light_state(state).map_err(err)?;
        self.world.set_light_state(id, s).map_err(err)
    }

    /// Freezes (or releases) every traffic light in its current state.
    pub fn freeze_traffic_lights(&mut self, frozen: bool) -> Result<(), JsError> {
        let ok = rpc::handle(
            &mut self.world,
            "freeze_all_traffic_lights",
            &[Value::Boolean(frozen)],
        );
        ok.map(|_| ()).map_err(err)
    }

    /// Every actor's state as JSON: `[{"id", "type_id", "kind", "parent",
    /// "location", "rotation", "velocity", "speed", "extent", "box_centre",
    /// ...}]`; a vehicle adds `control`, a traffic light `state` and
    /// `group`.
    pub fn actors(&self) -> String {
        let list: Vec<Json> = self
            .world
            .actors
            .values()
            .map(|a| {
                let mut o = json!({
                    "id": a.id,
                    "type_id": a.desc.id,
                    "parent": a.parent,
                    "location": vec3_json(&a.tf.location),
                    "rotation": {"pitch": a.tf.rotation.pitch, "yaw": a.tf.rotation.yaw, "roll": a.tf.rotation.roll},
                    "velocity": vec3_json(&a.vel),
                    "acceleration": vec3_json(&a.acc),
                    "extent": vec3_json(&a.bbox.extent),
                    "box_centre": vec3_json(&a.bbox.location),
                });
                let kind = match &a.kind {
                    Kind::Spectator => "spectator",
                    Kind::Vehicle(v) => {
                        o["speed"] = json!(v.speed);
                        o["control"] = json!({
                            "throttle": v.control.throttle,
                            "steer": v.control.steer,
                            "brake": v.control.brake,
                            "hand_brake": v.control.hand_brake,
                            "reverse": v.control.reverse,
                        });
                        o["light_state"] = json!(v.light_state);
                        "vehicle"
                    }
                    Kind::Walker(w) => {
                        o["speed"] = json!(a.vel.len2d());
                        o["walker_speed"] = json!(w.control.speed);
                        "walker"
                    }
                    Kind::TrafficLight(t) => {
                        o["state"] = json!(light_name(t.state));
                        o["group"] = json!(t.group);
                        o["frozen"] = json!(t.frozen);
                        "traffic_light"
                    }
                    Kind::TrafficSign(_) => "traffic_sign",
                    Kind::Sensor(_) => "sensor",
                    Kind::WalkerController => "walker_controller",
                    Kind::Prop { .. } => "prop",
                };
                o["kind"] = json!(kind);
                o
            })
            .collect();
        Json::Array(list).to_string()
    }

    /// Calls any of the server's RPC methods by name, with its msgpack
    /// arguments as a JSON array; returns the server's response as JSON
    /// (`carla::rpc::Response` as LibCarla receives it). The low-level way to
    /// reach what the methods above do not wrap.
    pub fn call(&mut self, method: &str, args_json: &str) -> Result<String, JsError> {
        let args = parse(
            if args_json.trim().is_empty() {
                "[]"
            } else {
                args_json
            },
            "arguments",
        )?;
        let args: Vec<Value> = match args {
            Json::Array(a) => a.iter().map(to_msgpack).collect(),
            other => vec![to_msgpack(&other)],
        };
        let response = rpc::handle(&mut self.world, method, &args);
        self.drain();
        Ok(to_json(&response.map_err(err)?).to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn actor(list: &Json, id: u32) -> &Json {
        list.as_array()
            .unwrap()
            .iter()
            .find(|a| a["id"] == json!(id))
            .unwrap()
    }

    #[test]
    fn drives_a_vehicle_on_grid_town() {
        let mut sim = MiniCarla::new(1).ok().unwrap();
        assert!(sim.map_name().ends_with("GridTown"));
        let points: Json = serde_json::from_str(&sim.spawn_points()).unwrap();
        let at = points[0].to_string();
        let id = sim
            .spawn("vehicle.mini.cooper", &at, r#"{"role_name": "hero"}"#)
            .ok()
            .unwrap();
        sim.apply_vehicle_control(id, r#"{"throttle": 0.6}"#)
            .ok()
            .unwrap();
        for _ in 0..60 {
            sim.tick();
        }
        assert!((sim.elapsed_seconds() - 3.0).abs() < 0.11);
        let actors: Json = serde_json::from_str(&sim.actors()).unwrap();
        let car = actor(&actors, id);
        assert_eq!(car["kind"], "vehicle");
        assert!(car["speed"].as_f64().unwrap() > 1.0, "{car}");
        let (x0, y0) = (
            points[0]["location"]["x"].as_f64().unwrap(),
            points[0]["location"]["y"].as_f64().unwrap(),
        );
        let (x1, y1) = (
            car["location"]["x"].as_f64().unwrap(),
            car["location"]["y"].as_f64().unwrap(),
        );
        assert!((x1 - x0).hypot(y1 - y0) > 3.0);
    }

    #[test]
    fn grid_town_has_lanes_and_traffic_lights() {
        let mut sim = MiniCarla::new(1).ok().unwrap();
        let lanes: Json = serde_json::from_str(&sim.lane_outlines(2.0)).unwrap();
        let lanes = lanes.as_array().unwrap();
        assert!(lanes.iter().any(|l| l["kind"] == "Driving"));
        for l in lanes {
            let n = l["center"].as_array().unwrap().len();
            assert!(n >= 2);
            assert_eq!(l["left"].as_array().unwrap().len(), n);
        }
        let actors: Json = serde_json::from_str(&sim.actors()).unwrap();
        let light = actors
            .as_array()
            .unwrap()
            .iter()
            .find(|a| a["kind"] == "traffic_light")
            .expect("GridTown has traffic lights")
            .clone();
        let id = light["id"].as_u64().unwrap() as u32;
        sim.freeze_traffic_lights(true).ok().unwrap();
        sim.set_traffic_light_state(id, "Green").ok().unwrap();
        sim.tick();
        let actors: Json = serde_json::from_str(&sim.actors()).unwrap();
        assert_eq!(actor(&actors, id)["state"], "Green");
    }

    #[test]
    fn loads_opendrive_text_and_answers_rpc() {
        let mut sim = MiniCarla::new(1).ok().unwrap();
        let xodr = mini_carla::gridmap::generate(&Default::default());
        sim.load_opendrive(&xodr).ok().unwrap();
        assert!(sim.map_name().ends_with("OpenDriveMap"));
        let version: Json = serde_json::from_str(&sim.call("version", "[]").ok().unwrap()).unwrap();
        assert!(version.to_string().contains('.'), "{version}");
    }

    #[test]
    fn ticks_leave_no_queued_messages() {
        let mut sim = MiniCarla::new(1).ok().unwrap();
        for _ in 0..10 {
            sim.tick();
        }
        sim.call("tick_cue", "[]").ok().unwrap();
        assert!(sim.world_mut().take_outbox().is_empty());
    }

    #[test]
    fn msgpack_round_trip() {
        let j = json!({"a": [1, -2, 0.5, true, null, "s"]});
        assert_eq!(to_json(&to_msgpack(&j)), j);
    }
}
