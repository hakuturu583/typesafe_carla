//! The simulated world: actors, their kinematics on the HD map, traffic
//! lights, the bounding-box sensors and the per-frame world snapshot.

use crate::blueprints::{self, Blueprint, BpKind};
use crate::msg::*;
use crate::odr::{normalize_deg, OpenDrive};
use crate::stream::Streams;
use rmpv::Value;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::f32::consts::PI;
use std::path::PathBuf;
use std::sync::Arc;
use std::time::Instant;

pub const EPISODE_STREAM: u32 = 1;
const GRAVITY: f32 = 9.81;

// Sensor type ids: the index of the serializer in LibCarla's SensorRegistry.
const SENSOR_COLLISION: u64 = 0;
const SENSOR_GNSS: u64 = 4;
const SENSOR_IMU: u64 = 5;
const SENSOR_OBSTACLE: u64 = 7;
const SENSOR_WORLD_OBSERVER: u64 = 17;

// rpc::TrafficLightState
pub const TL_RED: u8 = 0;
pub const TL_YELLOW: u8 = 1;
pub const TL_GREEN: u8 = 2;

#[derive(Clone, Debug)]
pub struct VehicleModel {
    pub control: VehicleControl,
    pub ackermann: Option<AckermannControl>,
    pub ackermann_settings: [f32; 6],
    /// Signed speed along the heading (m/s).
    pub speed: f32,
    /// Front wheel angle (rad), positive to the right.
    pub steer: f32,
    pub accel: f32,
    pub yaw_rate: f32,
    pub wheelbase: f32,
    pub max_steer_deg: f32,
    pub mass: f32,
    pub light_state: u32,
    pub open_doors: u8,
    pub speed_limit: f32,
    pub tl_state: u8,
    pub tl_id: ActorId,
    pub has_tl: bool,
    pub physics_control: Option<Value>,
    pub wheels: u32,
}

#[derive(Clone, Debug, Default)]
pub struct Nav {
    pub target: Option<Vec3>,
    pub max_speed: f32,
}

#[derive(Clone, Debug, Default)]
pub struct WalkerModel {
    pub control: WalkerControl,
    pub nav: Option<Nav>,
}

#[derive(Clone, Debug)]
pub struct TrafficLightModel {
    pub sign_id: String,
    pub group: usize,
    pub pole_index: u32,
    pub state: u8,
    pub elapsed: f32,
    pub frozen: bool,
    pub green: f32,
    pub yellow: f32,
    pub red: f32,
    /// Its signal in the map.
    pub signal: usize,
}

#[derive(Clone, Debug)]
pub struct SensorModel {
    pub kind: BpKind,
    pub tick: f32,
    pub since_last: f32,
    pub distance: f32,
    pub hit_radius: f32,
    pub only_dynamics: bool,
}

#[derive(Clone, Debug)]
pub enum Kind {
    Spectator,
    Vehicle(Box<VehicleModel>),
    Walker(WalkerModel),
    TrafficLight(TrafficLightModel),
    TrafficSign(String),
    Sensor(SensorModel),
    WalkerController,
}

#[derive(Clone, Debug)]
pub struct Actor {
    pub id: ActorId,
    pub parent: ActorId,
    pub relative: Transform,
    pub desc: ActorDescription,
    pub bbox: BoundingBox,
    pub tags: Vec<u8>,
    pub stream: Option<u32>,
    pub spawn_frame: u64,
    pub tf: Transform,
    pub vel: Vec3,
    /// deg/s, as CARLA reports it.
    pub ang_vel: Vec3,
    pub acc: Vec3,
    pub physics: bool,
    pub collisions: bool,
    pub gravity: bool,
    pub state: u8,
    pub kind: Kind,
    pub const_vel: Option<Vec3>,
    pub const_acc: Option<Vec3>,
}

impl Actor {
    pub fn is_static(&self) -> bool {
        matches!(self.kind, Kind::TrafficLight(_) | Kind::TrafficSign(_))
    }
    pub fn is_body(&self) -> bool {
        matches!(self.kind, Kind::Vehicle(_) | Kind::Walker(_))
    }
}

#[derive(Clone, Debug, Default)]
pub struct TlGroup {
    /// Every light of the group (a junction), in pole order.
    pub members: Vec<ActorId>,
    /// Lights that turn green together (an OpenDRIVE controller), in turn.
    pub phases: Vec<Vec<ActorId>>,
    /// The controller id of each phase.
    phase_keys: Vec<Option<usize>>,
    pub current: usize,
    /// 0 green, 1 yellow, 2 all red.
    pub phase: u8,
    pub phase_time: f32,
}

pub struct World {
    pub episode_id: u64,
    pub frame: u64,
    pub elapsed: f64,
    pub start: Instant,
    pub last_tick: Instant,
    pub settings: EpisodeSettings,
    pub weather: Weather,
    pub imu_gravity: f32,
    pub map_name: String,
    pub map: OpenDrive,
    pub spawn_points: Vec<Transform>,
    pub sidewalk_points: Vec<Vec3>,
    pub blueprints: Vec<Blueprint>,
    pub actors: BTreeMap<ActorId, Actor>,
    next_id: ActorId,
    pub groups: Vec<TlGroup>,
    pub all_frozen: bool,
    pub static_version: u32,
    pub map_changed: bool,
    pub traffic_managers: HashMap<u16, (String, u16)>,
    pub custom_opendrive: Option<String>,
    pub maps_dir: Option<PathBuf>,
    pub streams: Arc<Streams>,
    pub stream_port: u16,
    pub contacts: HashSet<(ActorId, ActorId)>,
    rng: u64,
    pub publish_tf: bool,
    /// What `version` answers (LibCarla warns unless it equals its own).
    pub server_version: String,
}

fn rng_next(state: &mut u64) -> u64 {
    // xorshift64*
    let mut x = *state;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    *state = x;
    x.wrapping_mul(0x2545F4914F6CDD1D)
}

pub fn token_bytes(stream_id: u32, port: u16) -> Vec<u8> {
    // carla::streaming::detail::token_data: stream id, port, protocol (tcp),
    // address type (not set: the client uses the host it connected to).
    let mut v = Vec::with_capacity(24);
    v.extend_from_slice(&stream_id.to_le_bytes());
    v.extend_from_slice(&port.to_le_bytes());
    v.push(1);
    v.push(0);
    v.extend_from_slice(&[0u8; 16]);
    v
}

fn put_f32(buf: &mut Vec<u8>, x: f32) {
    buf.extend_from_slice(&x.to_le_bytes());
}
fn put_vec(buf: &mut Vec<u8>, v: &Vec3) {
    put_f32(buf, v.x);
    put_f32(buf, v.y);
    put_f32(buf, v.z);
}
fn put_tf(buf: &mut Vec<u8>, t: &Transform) {
    put_vec(buf, &t.location);
    put_f32(buf, t.rotation.pitch);
    put_f32(buf, t.rotation.yaw);
    put_f32(buf, t.rotation.roll);
}

/// SensorHeaderSerializer::Header.
fn sensor_header(sensor_type: u64, frame: u64, timestamp: f64, tf: &Transform) -> Vec<u8> {
    let mut buf = Vec::with_capacity(256);
    buf.extend_from_slice(&sensor_type.to_le_bytes());
    buf.extend_from_slice(&frame.to_le_bytes());
    buf.extend_from_slice(&timestamp.to_le_bytes());
    put_tf(&mut buf, tf);
    buf
}

fn yaw_of(v: &Vec3) -> f32 {
    v.y.atan2(v.x).to_degrees()
}

/// 2D oriented-box corners of an actor's bounding box.
fn obb(a: &Actor) -> ([f32; 2], [f32; 2], [f32; 2], f32, f32) {
    let c = a.tf.apply(&a.bbox.location);
    let yaw = (a.tf.rotation.yaw + a.bbox.rotation.yaw).to_radians();
    (
        [c.x, c.y],
        [yaw.cos(), yaw.sin()],
        [-yaw.sin(), yaw.cos()],
        a.bbox.extent.x,
        a.bbox.extent.y,
    )
}

fn obb_overlap(a: &Actor, b: &Actor) -> bool {
    let za = a.tf.location.z + a.bbox.location.z;
    let zb = b.tf.location.z + b.bbox.location.z;
    if (za - zb).abs() > a.bbox.extent.z + b.bbox.extent.z + 0.2 {
        return false;
    }
    let (ca, ax, ay, ea, fa) = obb(a);
    let (cb, bx, by, eb, fb) = obb(b);
    let d = [cb[0] - ca[0], cb[1] - ca[1]];
    let dot = |u: [f32; 2], v: [f32; 2]| u[0] * v[0] + u[1] * v[1];
    for axis in [ax, ay, bx, by] {
        let ra = ea * dot(ax, axis).abs() + fa * dot(ay, axis).abs();
        let rb = eb * dot(bx, axis).abs() + fb * dot(by, axis).abs();
        if dot(d, axis).abs() > ra + rb {
            return false;
        }
    }
    true
}

/// Distance along a ray (origin, unit dir) to an actor's box inflated by `r`.
fn ray_box(origin: &Vec3, dir: &Vec3, a: &Actor, r: f32) -> Option<f32> {
    let rot = Rotation {
        pitch: a.tf.rotation.pitch,
        yaw: a.tf.rotation.yaw + a.bbox.rotation.yaw,
        roll: a.tf.rotation.roll,
    };
    let center = a.tf.apply(&a.bbox.location);
    let o = rot.unrotate(&origin.sub(&center));
    let dv = rot.unrotate(dir);
    let ext = [
        a.bbox.extent.x + r,
        a.bbox.extent.y + r,
        a.bbox.extent.z + r,
    ];
    let (os, ds) = ([o.x, o.y, o.z], [dv.x, dv.y, dv.z]);
    let (mut tmin, mut tmax) = (f32::NEG_INFINITY, f32::INFINITY);
    for k in 0..3 {
        if ds[k].abs() < 1e-8 {
            if os[k].abs() > ext[k] {
                return None;
            }
        } else {
            let t1 = (-ext[k] - os[k]) / ds[k];
            let t2 = (ext[k] - os[k]) / ds[k];
            tmin = tmin.max(t1.min(t2));
            tmax = tmax.min(t1.max(t2));
        }
    }
    if tmax < tmin.max(0.0) {
        None
    } else {
        Some(tmin.max(0.0))
    }
}

impl World {
    pub fn new(
        streams: Arc<Streams>,
        stream_port: u16,
        maps_dir: Option<PathBuf>,
        seed: u64,
    ) -> World {
        World {
            episode_id: 0,
            frame: 0,
            elapsed: 0.0,
            start: Instant::now(),
            last_tick: Instant::now(),
            settings: EpisodeSettings::default(),
            weather: Weather::default(),
            imu_gravity: GRAVITY,
            map_name: String::new(),
            map: OpenDrive::default(),
            spawn_points: vec![],
            sidewalk_points: vec![],
            blueprints: blueprints::library(),
            actors: BTreeMap::new(),
            next_id: 1,
            groups: vec![],
            all_frozen: false,
            static_version: 0,
            map_changed: false,
            traffic_managers: HashMap::new(),
            custom_opendrive: None,
            maps_dir,
            streams,
            stream_port,
            contacts: HashSet::new(),
            rng: seed.max(1),
            publish_tf: false,
            server_version: crate::rpc::SERVER_VERSION.to_string(),
        }
    }

    pub fn random(&mut self) -> f32 {
        (rng_next(&mut self.rng) >> 40) as f32 / (1u64 << 24) as f32
    }

    // --- maps ---------------------------------------------------------------

    pub fn available_maps(&self) -> Vec<String> {
        let mut v = vec!["Carla/Maps/GridTown".to_string()];
        if let Some(dir) = &self.maps_dir {
            if let Ok(rd) = std::fs::read_dir(dir) {
                let mut names: Vec<String> = rd
                    .filter_map(|e| e.ok())
                    .filter_map(|e| {
                        let p = e.path();
                        if p.extension()? == "xodr" {
                            Some(format!("Carla/Maps/{}", p.file_stem()?.to_string_lossy()))
                        } else {
                            None
                        }
                    })
                    .collect();
                names.sort();
                v.extend(names);
            }
        }
        v
    }

    /// Finds the OpenDRIVE of a map name ("Town01", "Carla/Maps/Town01", a path).
    pub fn resolve_map(&self, name: &str) -> Result<(String, String), String> {
        let short = name
            .rsplit('/')
            .next()
            .unwrap_or(name)
            .trim_end_matches(".xodr")
            .to_string();
        if short == "GridTown" || short.is_empty() {
            return Ok((
                "Carla/Maps/GridTown".into(),
                crate::gridmap::generate(&Default::default()),
            ));
        }
        if short == "OpenDriveMap" {
            return match &self.custom_opendrive {
                Some(x) => Ok(("Carla/Maps/OpenDriveMap".into(), x.clone())),
                None => Err("no OpenDRIVE has been sent (generate_opendrive_world)".into()),
            };
        }
        let direct = PathBuf::from(name);
        if direct.extension().map(|e| e == "xodr").unwrap_or(false) && direct.exists() {
            let xml = std::fs::read_to_string(&direct).map_err(|e| e.to_string())?;
            return Ok((format!("Carla/Maps/{short}"), xml));
        }
        if let Some(dir) = &self.maps_dir {
            let p = dir.join(format!("{short}.xodr"));
            if p.exists() {
                let xml = std::fs::read_to_string(&p).map_err(|e| e.to_string())?;
                return Ok((format!("Carla/Maps/{short}"), xml));
            }
        }
        Err(format!(
            "map '{name}' not found (available: {})",
            self.available_maps().join(", ")
        ))
    }

    pub fn load_map(&mut self, name: &str, reset_settings: bool) -> Result<(), String> {
        let (map_name, xml) = self.resolve_map(name)?;
        let map = OpenDrive::parse(&xml)?;
        self.actors.clear();
        self.groups.clear();
        self.contacts.clear();
        self.traffic_managers.clear();
        self.map = map;
        self.map_name = map_name;
        self.episode_id = rng_next(&mut self.rng);
        if reset_settings {
            self.settings = EpisodeSettings::default();
        }
        self.spawn_points = self
            .map
            .spawn_points()
            .into_iter()
            .map(|(x, y, z, yaw)| Transform {
                location: Vec3::new(x as f32, y as f32, z as f32),
                rotation: Rotation {
                    pitch: 0.0,
                    yaw: yaw as f32,
                    roll: 0.0,
                },
            })
            .collect();
        self.sidewalk_points = self
            .map
            .sidewalk_points()
            .into_iter()
            .map(|(x, y, z)| Vec3::new(x as f32, y as f32, z as f32))
            .collect();
        // Spectator.
        let spectator = self.new_actor(
            ActorDescription {
                uid: 0,
                id: "spectator".into(),
                attributes: vec![],
            },
            Transform {
                location: Vec3::new(0.0, 0.0, 50.0),
                rotation: Rotation {
                    pitch: -45.0,
                    yaw: 0.0,
                    roll: 0.0,
                },
            },
            Kind::Spectator,
        );
        self.actors.insert(spectator.id, spectator);
        self.create_traffic_lights();
        self.static_version = (self.static_version % 0xFF_FFFF) + 1;
        self.map_changed = true;
        Ok(())
    }

    fn create_traffic_lights(&mut self) {
        let signals = self.map.signals.clone();
        let mut group_keys: Vec<String> = Vec::new();
        for (index, sig) in signals.iter().enumerate() {
            let (x, y, z) = sig.position;
            let tf = Transform {
                location: Vec3::new(x as f32, y as f32, z as f32),
                rotation: Rotation {
                    pitch: 0.0,
                    yaw: normalize_deg(sig.yaw) as f32,
                    roll: 0.0,
                },
            };
            if sig.is_traffic_light() {
                let group = match group_keys.iter().position(|k| *k == sig.group_key) {
                    Some(g) => g,
                    None => {
                        group_keys.push(sig.group_key.clone());
                        self.groups.push(TlGroup::default());
                        self.groups.len() - 1
                    }
                };
                let model = TrafficLightModel {
                    sign_id: sig.id.clone(),
                    group,
                    pole_index: self.groups[group].members.len() as u32,
                    state: TL_RED,
                    elapsed: 0.0,
                    frozen: false,
                    green: 10.0,
                    yellow: 3.0,
                    red: 2.0,
                    signal: index,
                };
                let mut actor = self.new_actor(
                    ActorDescription {
                        uid: 0,
                        id: "traffic.traffic_light".into(),
                        attributes: vec![],
                    },
                    tf,
                    Kind::TrafficLight(model),
                );
                actor.bbox = BoundingBox {
                    location: Vec3::new(0.0, 0.0, 1.75),
                    extent: Vec3::new(0.3, 0.3, 1.75),
                    rotation: Rotation::default(),
                };
                actor.tags = vec![7];
                let grp = &mut self.groups[group];
                grp.members.push(actor.id);
                match sig
                    .controller
                    .and_then(|c| grp.phase_keys.iter().position(|k| *k == Some(c)))
                {
                    Some(k) => grp.phases[k].push(actor.id),
                    None => {
                        grp.phases.push(vec![actor.id]);
                        grp.phase_keys.push(sig.controller);
                    }
                }
                self.actors.insert(actor.id, actor);
            } else {
                let id = match (sig.signal_type.as_str(), sig.value) {
                    ("206", _) => "traffic.stop".to_string(),
                    ("205", _) => "traffic.yield".to_string(),
                    ("274", Some(v)) => format!("traffic.speed_limit.{}", v as i64),
                    _ => continue,
                };
                let mut actor = self.new_actor(
                    ActorDescription {
                        uid: 0,
                        id,
                        attributes: vec![],
                    },
                    tf,
                    Kind::TrafficSign(sig.id.clone()),
                );
                actor.bbox = BoundingBox {
                    location: Vec3::new(0.0, 0.0, 1.0),
                    extent: Vec3::new(0.3, 0.3, 1.0),
                    rotation: Rotation::default(),
                };
                actor.tags = vec![8];
                self.actors.insert(actor.id, actor);
            }
        }
        for g in 0..self.groups.len() {
            self.start_group_phase(g, 0, 0);
        }
    }

    fn new_actor(&mut self, desc: ActorDescription, tf: Transform, kind: Kind) -> Actor {
        let id = self.next_id;
        self.next_id += 1;
        Actor {
            id,
            parent: 0,
            relative: Transform::default(),
            desc,
            bbox: BoundingBox::default(),
            tags: vec![],
            stream: None,
            spawn_frame: self.frame,
            tf,
            vel: Vec3::ZERO,
            ang_vel: Vec3::ZERO,
            acc: Vec3::ZERO,
            physics: true,
            collisions: true,
            gravity: true,
            state: 1,
            kind,
            const_vel: None,
            const_acc: None,
        }
    }

    // --- RPC views ----------------------------------------------------------

    pub fn actor_value(&self, a: &Actor) -> Value {
        Value::Array(vec![
            u(a.id as u64),
            u(a.parent as u64),
            a.desc.to_value(),
            a.bbox.to_value(),
            bin(&a.tags),
            bin(&a
                .stream
                .map(|s| token_bytes(s, self.stream_port))
                .unwrap_or_default()),
            u(a.spawn_frame),
        ])
    }

    pub fn static_actor_value(&self, a: &Actor) -> Value {
        let (sign_id, g, y, r, pole) = match &a.kind {
            Kind::TrafficLight(t) => (t.sign_id.clone(), t.green, t.yellow, t.red, t.pole_index),
            Kind::TrafficSign(sid) => (sid.clone(), 0.0, 0.0, 0.0, 0),
            _ => (String::new(), 0.0, 0.0, 0.0, 0),
        };
        Value::Array(vec![
            u(a.id as u64),
            a.tf.to_value(),
            s(&sign_id),
            u(a.parent as u64),
            f(g),
            f(y),
            f(r),
            u(pole as u64),
        ])
    }

    pub fn episode_token(&self) -> Vec<u8> {
        token_bytes(EPISODE_STREAM, self.stream_port)
    }

    pub fn ground_z(&self, x: f32, y: f32, z: f32) -> f32 {
        self.map.height(x as f64, y as f64, z as f64).unwrap_or(0.0) as f32
    }

    // --- spawning -----------------------------------------------------------

    pub fn spawn(
        &mut self,
        desc: ActorDescription,
        tf: Transform,
        parent: ActorId,
    ) -> Result<ActorId, String> {
        let bp = self
            .blueprints
            .iter()
            .find(|b| b.id == desc.id)
            .cloned()
            .ok_or_else(|| format!("unknown blueprint '{}'", desc.id))?;
        if parent != 0 && !self.actors.contains_key(&parent) {
            return Err(format!("parent actor {parent} not found"));
        }
        let kind = match bp.kind {
            BpKind::Rendering => {
                return Err(format!(
                    "'{}' needs a rendering pipeline, which typesafe_carla_sim does not have \
                     (supported sensors: collision, obstacle, gnss, imu, lane_invasion)",
                    desc.id
                ))
            }
            BpKind::Vehicle => {
                let wheelbase = (bp.extent.x * 2.0 * 0.62).max(0.8);
                Kind::Vehicle(Box::new(VehicleModel {
                    control: VehicleControl::default(),
                    ackermann: None,
                    ackermann_settings: [0.15, 0.0, 0.25, 0.01, 0.0, 0.01],
                    speed: 0.0,
                    steer: 0.0,
                    accel: 0.0,
                    yaw_rate: 0.0,
                    wheelbase,
                    max_steer_deg: 70.0,
                    mass: match bp.base_type {
                        "truck" | "bus" => 8000.0,
                        "motorcycle" => 250.0,
                        "bicycle" => 90.0,
                        _ => 1600.0,
                    },
                    light_state: 0,
                    open_doors: 0,
                    speed_limit: 30.0,
                    tl_state: TL_GREEN,
                    tl_id: 0,
                    has_tl: false,
                    physics_control: None,
                    wheels: bp.wheels,
                }))
            }
            BpKind::Walker => Kind::Walker(WalkerModel::default()),
            BpKind::WalkerController => Kind::WalkerController,
            k => Kind::Sensor(SensorModel {
                kind: k,
                tick: desc.attr_f32("sensor_tick").unwrap_or(0.0),
                since_last: f32::INFINITY,
                distance: desc.attr_f32("distance").unwrap_or(5.0),
                hit_radius: desc.attr_f32("hit_radius").unwrap_or(0.5),
                only_dynamics: desc
                    .attr("only_dynamics")
                    .map(|x| x == "true" || x == "True")
                    .unwrap_or(false),
            }),
        };
        let mut actor = self.new_actor(desc, tf, kind);
        actor.parent = parent;
        if parent != 0 {
            actor.relative = tf;
            actor.tf = self.actors[&parent].tf.compose(&tf);
        }
        match &actor.kind {
            Kind::Vehicle(_) => {
                actor.bbox = BoundingBox {
                    location: Vec3::new(0.0, 0.0, bp.extent.z),
                    extent: bp.extent,
                    rotation: Rotation::default(),
                };
                actor.tags = vec![bp.semantic_tag()];
            }
            Kind::Walker(_) => {
                actor.bbox = BoundingBox {
                    location: Vec3::ZERO,
                    extent: bp.extent,
                    rotation: Rotation::default(),
                };
                actor.tags = vec![12];
            }
            _ => {}
        }
        match bp.kind {
            BpKind::Collision | BpKind::Obstacle | BpKind::Gnss | BpKind::Imu => {
                actor.stream = Some(1000 + actor.id);
            }
            _ => {}
        }
        if actor.is_body() && parent == 0 {
            actor.tf.rotation.pitch = 0.0;
            actor.tf.rotation.roll = 0.0;
            self.snap_to_ground(&mut actor);
            if let Some(other) = self
                .actors
                .values()
                .find(|o| o.is_body() && o.collisions && obb_overlap(o, &actor))
            {
                return Err(format!(
                    "Spawn failed because of collision at spawn position (with actor {})",
                    other.id
                ));
            }
        }
        let id = actor.id;
        self.actors.insert(id, actor);
        Ok(id)
    }

    pub fn destroy(&mut self, id: ActorId) -> bool {
        match self.actors.get(&id) {
            Some(a) if !a.is_static() && !matches!(a.kind, Kind::Spectator) => {}
            _ => return false,
        }
        if let Some(stream) = self.actors.remove(&id).and_then(|a| a.stream) {
            self.streams.close(stream);
        }
        for a in self.actors.values_mut() {
            if a.parent == id {
                // Like UE: children stay where they are, detached.
                a.parent = 0;
                if let Kind::Sensor(_) | Kind::WalkerController = a.kind {
                    a.vel = Vec3::ZERO;
                }
            }
        }
        self.contacts.retain(|(a, b)| *a != id && *b != id);
        true
    }

    fn snap_to_ground(&self, a: &mut Actor) {
        let l = a.tf.location;
        match &a.kind {
            Kind::Vehicle(_) => {
                let Some(pos) = self.map.locate(l.x as f64, l.y as f64, l.z as f64) else {
                    return;
                };
                if pos.dist > 30.0 {
                    return;
                }
                a.tf.location.z = pos.z as f32;
                // Pitch from the road gradient along the vehicle's heading.
                let rel = (a.tf.rotation.yaw as f64 - pos.lane_yaw).to_radians();
                let slope = pos.slope * rel.cos();
                a.tf.rotation.pitch = slope.atan().to_degrees() as f32;
            }
            Kind::Walker(_) => {
                let feet = (l.z - a.bbox.extent.z) as f64;
                if let Some(z) = self.map.height(l.x as f64, l.y as f64, feet) {
                    a.tf.location.z = z as f32 + a.bbox.extent.z;
                }
            }
            _ => {}
        }
    }

    // --- traffic lights -----------------------------------------------------

    fn set_light(&mut self, id: ActorId, state: u8) {
        if let Some(Actor {
            kind: Kind::TrafficLight(t),
            ..
        }) = self.actors.get_mut(&id)
        {
            if t.state != state {
                t.state = state;
                t.elapsed = 0.0;
            }
        }
    }

    fn start_group_phase(&mut self, g: usize, current: usize, phase: u8) {
        let phases = self.groups[g].phases.clone();
        if phases.is_empty() {
            return;
        }
        let current = current % phases.len();
        self.groups[g].current = current;
        self.groups[g].phase = phase;
        self.groups[g].phase_time = 0.0;
        for (k, ids) in phases.iter().enumerate() {
            let state = if k == current && phase == 0 {
                TL_GREEN
            } else if k == current && phase == 1 {
                TL_YELLOW
            } else {
                TL_RED
            };
            for id in ids {
                self.set_light(*id, state);
            }
        }
    }

    /// Tells clients the static actors changed (they refetch them).
    pub fn bump_static_version(&mut self) {
        self.static_version = (self.static_version % 0xFF_FFFF) + 1;
    }

    pub fn reset_group(&mut self, g: usize) {
        self.start_group_phase(g, 0, 0);
    }

    fn light_times(&self, id: ActorId) -> (f32, f32, f32) {
        match self.actors.get(&id) {
            Some(Actor {
                kind: Kind::TrafficLight(t),
                ..
            }) => (t.green, t.yellow, t.red),
            _ => (10.0, 3.0, 2.0),
        }
    }

    fn update_lights(&mut self, dt: f32) {
        for a in self.actors.values_mut() {
            if let Kind::TrafficLight(t) = &mut a.kind {
                if !t.frozen && !self.all_frozen {
                    t.elapsed += dt;
                }
            }
        }
        if self.all_frozen {
            return;
        }
        for g in 0..self.groups.len() {
            let frozen = self.groups[g].members.iter().any(|id| matches!(self.actors.get(id), Some(Actor { kind: Kind::TrafficLight(t), .. }) if t.frozen));
            if frozen || self.groups[g].members.is_empty() {
                continue;
            }
            self.groups[g].phase_time += dt;
            let cur = self.groups[g].phases[self.groups[g].current][0];
            let (green, yellow, red) = self.light_times(cur);
            let limit = match self.groups[g].phase {
                0 => green,
                1 => yellow,
                _ => red,
            };
            if self.groups[g].phase_time >= limit {
                let (c, p) = (self.groups[g].current, self.groups[g].phase);
                if p < 2 {
                    self.start_group_phase(g, c, p + 1);
                } else {
                    self.start_group_phase(g, c + 1, 0);
                }
            }
        }
    }

    // --- simulation step ----------------------------------------------------

    pub fn delta_seconds(&self) -> f64 {
        match self.settings.fixed_delta_seconds {
            Some(d) => d,
            None => self.last_tick.elapsed().as_secs_f64().clamp(0.001, 0.1),
        }
    }

    /// Advances the world one frame and publishes its snapshot and sensor data.
    pub fn tick(&mut self) -> u64 {
        let dt = self.delta_seconds();
        self.last_tick = Instant::now();
        self.frame += 1;
        self.elapsed += dt;
        let dtf = dt as f32;
        self.update_lights(dtf);
        let ids: Vec<ActorId> = self.actors.keys().copied().collect();
        for id in &ids {
            let mut a = self.actors.remove(id).unwrap();
            if a.parent == 0 {
                match &a.kind {
                    Kind::Vehicle(_) => self.step_vehicle(&mut a, dtf),
                    Kind::Walker(_) => self.step_walker(&mut a, dtf),
                    _ => {}
                }
            }
            self.actors.insert(*id, a);
        }
        // Attached actors follow their parents.
        for id in &ids {
            let parent = self.actors[id].parent;
            if parent == 0 {
                continue;
            }
            if let Some(p) = self.actors.get(&parent).cloned() {
                let a = self.actors.get_mut(id).unwrap();
                a.tf = p.tf.compose(&a.relative);
                a.vel = p.vel;
                a.ang_vel = p.ang_vel;
                a.acc = p.acc;
            }
        }
        self.update_vehicle_context();
        self.collisions();
        self.run_sensors(dtf);
        let snapshot = self.snapshot(dt);
        self.streams.publish(EPISODE_STREAM, snapshot, true);
        self.map_changed = false;
        self.frame
    }

    fn step_vehicle(&self, a: &mut Actor, dt: f32) {
        let Kind::Vehicle(v) = &mut a.kind else {
            return;
        };
        if !a.physics {
            v.speed = 0.0;
            a.vel = Vec3::ZERO;
            a.acc = Vec3::ZERO;
            a.ang_vel = Vec3::ZERO;
            return;
        }
        let max_steer = v.max_steer_deg.to_radians();
        let kmh = v.speed.abs() * 3.6;
        // Like CARLA's default steering curve, less authority at speed.
        let authority = 1.0 / (1.0 + kmh / 60.0);
        let (target_steer, mut accel_cmd);
        let g_slope = GRAVITY * a.tf.rotation.pitch.to_radians().sin();
        if let Some(ack) = v.ackermann {
            target_steer = -ack.steer.clamp(-max_steer, max_steer); // Ackermann steer: positive left
            let max_acc = if ack.acceleration > 0.0 {
                ack.acceleration
            } else {
                3.0
            };
            let kp = v.ackermann_settings[0].max(0.05) * 10.0;
            accel_cmd = (kp * (ack.speed - v.speed)).clamp(-8.0, max_acc) + g_slope;
        } else {
            let c = v.control;
            target_steer = c.steer * max_steer * authority;
            let dir = if c.reverse { -1.0 } else { 1.0 };
            let vmax = if c.reverse { 8.0 } else { 55.0 };
            let throttle_acc = c.throttle * 4.0 * (1.0 - (v.speed.abs() / vmax).powi(2)).max(0.0);
            let brake = if c.hand_brake {
                1.0f32.max(c.brake)
            } else {
                c.brake
            };
            let resist = 0.15 + 0.0004 * v.speed * v.speed;
            let retard = brake * 8.0 + resist;
            accel_cmd = dir * throttle_acc;
            // Braking and resistance oppose the motion; at rest they hold.
            if v.speed.abs() > 0.05 {
                accel_cmd -= v.speed.signum() * retard;
            } else if accel_cmd.abs() <= retard + g_slope.abs() && c.throttle * 4.0 <= retard {
                accel_cmd = 0.0;
                v.speed = 0.0;
            }
            if v.speed.abs() > 0.05 || accel_cmd != 0.0 {
                accel_cmd -= g_slope;
            }
        }
        // First-order actuator lags (cf. simple_planning_simulator).
        let k_acc = (dt / 0.15).min(1.0);
        v.accel += (accel_cmd - v.accel) * k_acc;
        let steer_rate = 1.2 * dt; // rad/s
        let ds = ((target_steer - v.steer) * (dt / 0.08).min(1.0)).clamp(-steer_rate, steer_rate);
        v.steer += ds;
        let prev = v.speed;
        let mut speed = v.speed + v.accel * dt;
        let driving_dir = if v.ackermann.is_none() && v.control.reverse {
            -1.0
        } else {
            1.0
        };
        if prev != 0.0 && speed.signum() != prev.signum() && driving_dir * prev >= 0.0 {
            // Braking stops, it does not reverse.
            speed = 0.0;
            v.accel = 0.0;
        }
        if let Some(cv) = a.const_vel {
            speed = cv.x;
        }
        v.speed = speed;
        let yaw_rate = v.speed * v.steer.tan() / v.wheelbase;
        v.yaw_rate = yaw_rate;
        let yaw = a.tf.rotation.yaw.to_radians() + yaw_rate * dt * 0.5;
        a.tf.location.x += v.speed * yaw.cos() * dt;
        a.tf.location.y += v.speed * yaw.sin() * dt;
        a.tf.rotation.yaw =
            normalize_deg((a.tf.rotation.yaw.to_radians() + yaw_rate * dt).to_degrees() as f64)
                as f32;
        let old_z = a.tf.location.z;
        self.snap_to_ground(a);
        let Kind::Vehicle(v) = &a.kind else { return };
        let fwd = a.tf.rotation.forward();
        let right = Rotation {
            pitch: 0.0,
            yaw: a.tf.rotation.yaw + 90.0,
            roll: 0.0,
        }
        .forward();
        a.vel = fwd.scale(v.speed);
        a.vel.z = if dt > 0.0 {
            (a.tf.location.z - old_z) / dt
        } else {
            0.0
        };
        a.acc = fwd.scale(v.accel).add(&right.scale(v.speed * yaw_rate));
        a.ang_vel = Vec3::new(0.0, 0.0, yaw_rate.to_degrees());
    }

    fn step_walker(&mut self, a: &mut Actor, dt: f32) {
        if !a.physics {
            a.vel = Vec3::ZERO;
            return;
        }
        let default_speed = a.desc.attr_f32("speed").unwrap_or(1.3);
        let mut need_target = false;
        let (dir, speed) = {
            let Kind::Walker(w) = &mut a.kind else { return };
            if let Some(nav) = &mut w.nav {
                match nav.target {
                    Some(t) => {
                        let d = Vec3::new(t.x - a.tf.location.x, t.y - a.tf.location.y, 0.0);
                        let dist = d.len2d();
                        if dist < 0.5 {
                            need_target = true;
                            (Vec3::new(1.0, 0.0, 0.0), 0.0)
                        } else {
                            let sp = if nav.max_speed > 0.0 {
                                nav.max_speed
                            } else {
                                default_speed
                            };
                            (d.scale(1.0 / dist), sp.min(dist / dt.max(1e-3)))
                        }
                    }
                    None => {
                        need_target = true;
                        (Vec3::new(1.0, 0.0, 0.0), 0.0)
                    }
                }
            } else {
                let c = w.control;
                let len = c.direction.len2d();
                let dir = if len > 1e-6 {
                    Vec3::new(c.direction.x / len, c.direction.y / len, 0.0)
                } else {
                    Vec3::new(1.0, 0.0, 0.0)
                };
                (dir, c.speed.max(0.0))
            }
        };
        if need_target {
            let t = self.random_sidewalk_point();
            if let Kind::Walker(w) = &mut a.kind {
                if let Some(nav) = &mut w.nav {
                    nav.target = t;
                }
            }
        }
        let speed = a.const_vel.map(|v| v.len2d()).unwrap_or(speed);
        a.tf.location.x += dir.x * speed * dt;
        a.tf.location.y += dir.y * speed * dt;
        if speed > 0.01 {
            a.tf.rotation.yaw = yaw_of(&dir);
        }
        self.snap_to_ground(a);
        a.vel = dir.scale(speed);
        a.acc = Vec3::ZERO;
        a.ang_vel = Vec3::ZERO;
    }

    pub fn random_sidewalk_point(&mut self) -> Option<Vec3> {
        if self.sidewalk_points.is_empty() {
            if self.spawn_points.is_empty() {
                return None;
            }
            let k =
                (self.random() * self.spawn_points.len() as f32) as usize % self.spawn_points.len();
            return Some(self.spawn_points[k].location);
        }
        let k = (self.random() * self.sidewalk_points.len() as f32) as usize
            % self.sidewalk_points.len();
        Some(self.sidewalk_points[k])
    }

    /// Speed limit and traffic light of each vehicle.
    fn update_vehicle_context(&mut self) {
        let mut lights: Vec<(ActorId, u8, usize)> = Vec::new();
        for a in self.actors.values() {
            if let Kind::TrafficLight(t) = &a.kind {
                lights.push((a.id, t.state, t.signal));
            }
        }
        let mut updates = Vec::new();
        for a in self.actors.values() {
            let Kind::Vehicle(_) = &a.kind else { continue };
            let l = a.tf.location;
            let pos = self.map.locate(l.x as f64, l.y as f64, l.z as f64);
            let mut limit = None;
            let mut tl = None;
            if let Some(p) = pos.as_ref().filter(|p| p.dist < 1.0) {
                limit = p.speed_limit_kmh;
                let front = a.bbox.extent.x as f64;
                for (id, state, signal) in &lights {
                    if let Some(d) = self.map.distance_to_signal(p, &self.map.signals[*signal]) {
                        if (-1.0..=5.0).contains(&(d - front)) {
                            tl = Some((*id, *state));
                            break;
                        }
                    }
                }
            }
            updates.push((a.id, limit, tl));
        }
        for (id, limit, tl) in updates {
            if let Some(Actor {
                kind: Kind::Vehicle(v),
                ..
            }) = self.actors.get_mut(&id)
            {
                if let Some(l) = limit {
                    v.speed_limit = l as f32;
                }
                match tl {
                    Some((tid, st)) => {
                        v.has_tl = true;
                        v.tl_id = tid;
                        v.tl_state = st;
                    }
                    None => {
                        v.has_tl = false;
                        v.tl_id = 0;
                        v.tl_state = TL_GREEN;
                    }
                }
            }
        }
    }

    fn collisions(&mut self) {
        let bodies: Vec<&Actor> = self
            .actors
            .values()
            .filter(|a| a.is_body() && a.collisions)
            .collect();
        let mut now = HashSet::new();
        for i in 0..bodies.len() {
            for j in (i + 1)..bodies.len() {
                if obb_overlap(bodies[i], bodies[j]) {
                    now.insert((bodies[i].id, bodies[j].id));
                }
            }
        }
        let new: Vec<(ActorId, ActorId)> = now.difference(&self.contacts).copied().collect();
        self.contacts = now;
        for (x, y) in new {
            // A crash stops the vehicles involved.
            let rel = self.actors[&x].vel.sub(&self.actors[&y].vel);
            for id in [x, y] {
                if let Some(Actor {
                    kind: Kind::Vehicle(v),
                    vel,
                    ..
                }) = self.actors.get_mut(&id)
                {
                    v.speed = 0.0;
                    v.accel = 0.0;
                    *vel = Vec3::ZERO;
                }
            }
            self.collision_event(x, y, rel);
            self.collision_event(y, x, rel.scale(-1.0));
        }
    }

    fn collision_event(&mut self, self_id: ActorId, other: ActorId, rel_vel: Vec3) {
        let mass = |a: &Actor| match &a.kind {
            Kind::Vehicle(v) => v.mass,
            _ => 80.0,
        };
        let impulse = rel_vel.scale(-mass(&self.actors[&self_id]));
        let sensors: Vec<ActorId> = self
            .actors
            .values()
            .filter(|s| {
                s.parent == self_id
                    && matches!(&s.kind, Kind::Sensor(m) if m.kind == BpKind::Collision)
            })
            .map(|s| s.id)
            .collect();
        for sid in sensors {
            let sensor = &self.actors[&sid];
            let data = Value::Array(vec![
                self.actor_value(&self.actors[&self_id]),
                self.actor_value(&self.actors[&other]),
                impulse.to_value(),
            ]);
            self.publish_sensor(sensor, SENSOR_COLLISION, &data);
        }
    }

    fn publish_sensor(&self, sensor: &Actor, sensor_type: u64, data: &Value) {
        let Some(stream) = sensor.stream else { return };
        // Measurements are kept for a late subscriber; events only go out live.
        let replay = matches!(sensor_type, SENSOR_GNSS | SENSOR_IMU);
        if !replay && !self.streams.has_subscribers(stream) {
            return;
        }
        let mut buf = sensor_header(sensor_type, self.frame, self.elapsed, &sensor.tf);
        rmpv::encode::write_value(&mut buf, data).ok();
        self.streams.publish(stream, buf, replay);
    }

    fn run_sensors(&mut self, dt: f32) {
        let ids: Vec<ActorId> = self
            .actors
            .values()
            .filter(|a| matches!(a.kind, Kind::Sensor(_)))
            .map(|a| a.id)
            .collect();
        for id in ids {
            let due = {
                let a = self.actors.get_mut(&id).unwrap();
                let Kind::Sensor(m) = &mut a.kind else {
                    continue;
                };
                m.since_last += dt;
                if m.kind == BpKind::Collision || m.kind == BpKind::LaneInvasion {
                    false
                } else if m.since_last + 1e-6 >= m.tick {
                    m.since_last = 0.0;
                    true
                } else {
                    false
                }
            };
            if !due {
                continue;
            }
            let a = &self.actors[&id];
            let Kind::Sensor(m) = &a.kind else { continue };
            match m.kind {
                BpKind::Gnss => {
                    let l = a.tf.location;
                    let (lat, lon, alt) = self.map.geolocation(l.x as f64, l.y as f64, l.z as f64);
                    self.publish_sensor(
                        a,
                        SENSOR_GNSS,
                        &Value::Array(vec![d(lat), d(lon), d(alt)]),
                    );
                }
                BpKind::Imu => {
                    let world_acc = a.acc.add(&Vec3::new(0.0, 0.0, self.imu_gravity));
                    let acc = a.tf.rotation.unrotate(&world_acc);
                    let gyro = a.tf.rotation.unrotate(&a.ang_vel.scale(PI / 180.0));
                    let compass = (a.tf.rotation.yaw.to_radians() + PI / 2.0).rem_euclid(2.0 * PI);
                    self.publish_sensor(
                        a,
                        SENSOR_IMU,
                        &Value::Array(vec![acc.to_value(), gyro.to_value(), f(compass)]),
                    );
                }
                BpKind::Obstacle => {
                    let origin = a.tf.location;
                    let dir = a.tf.rotation.forward();
                    let mut best: Option<(f32, ActorId)> = None;
                    for o in self.actors.values() {
                        if o.id == a.parent || o.id == a.id {
                            continue;
                        }
                        let dynamic = o.is_body();
                        if !dynamic && (m.only_dynamics || !o.is_static()) {
                            continue;
                        }
                        if let Some(t) = ray_box(&origin, &dir, o, m.hit_radius) {
                            if t <= m.distance && best.map(|b| t < b.0).unwrap_or(true) {
                                best = Some((t, o.id));
                            }
                        }
                    }
                    if let Some((dist, other)) = best {
                        let self_actor = if a.parent != 0 { a.parent } else { a.id };
                        let data = Value::Array(vec![
                            self.actor_value(&self.actors[&self_actor]),
                            self.actor_value(&self.actors[&other]),
                            f(dist),
                        ]);
                        self.publish_sensor(a, SENSOR_OBSTACLE, &data);
                    }
                }
                _ => {}
            }
        }
    }

    // --- world snapshot -----------------------------------------------------

    /// A whole (non-delta) episode state, as EpisodeStateSerializer lays it out.
    pub fn snapshot(&self, dt: f64) -> Vec<u8> {
        let mut buf = sensor_header(
            SENSOR_WORLD_OBSERVER,
            self.frame,
            self.elapsed,
            &Transform::default(),
        );
        buf.extend_from_slice(&self.episode_id.to_le_bytes());
        buf.extend_from_slice(&self.start.elapsed().as_secs_f64().to_le_bytes());
        put_f32(&mut buf, dt as f32);
        for _ in 0..3 {
            buf.extend_from_slice(&0i32.to_le_bytes());
        }
        let flags: u32 = if self.map_changed { 1 } else { 0 };
        buf.extend_from_slice(&(flags | (self.static_version << 8)).to_le_bytes());
        let lights: Vec<&Actor> = self
            .actors
            .values()
            .filter(|a| matches!(a.kind, Kind::TrafficLight(_)))
            .collect();
        buf.extend_from_slice(&(lights.len() as u32).to_le_bytes());
        for a in &lights {
            let Kind::TrafficLight(t) = &a.kind else {
                continue;
            };
            buf.extend_from_slice(&a.id.to_le_bytes());
            put_f32(&mut buf, t.elapsed);
            buf.push((t.frozen || self.all_frozen) as u8);
            buf.push(t.state);
        }
        for a in self.actors.values().filter(|a| !a.is_static()) {
            let start = buf.len();
            buf.extend_from_slice(&a.id.to_le_bytes());
            buf.push(a.state);
            put_tf(&mut buf, &a.tf);
            put_vec(&mut buf, &a.vel);
            put_vec(&mut buf, &a.ang_vel);
            put_vec(&mut buf, &a.acc);
            match &a.kind {
                Kind::Vehicle(v) => {
                    let c = &v.control;
                    put_f32(&mut buf, c.throttle);
                    put_f32(&mut buf, c.steer);
                    put_f32(&mut buf, c.brake);
                    buf.push(c.hand_brake as u8);
                    buf.push(c.reverse as u8);
                    buf.push(c.manual_gear_shift as u8);
                    let gear = if c.manual_gear_shift {
                        c.gear
                    } else if c.reverse {
                        -1
                    } else if v.speed.abs() > 0.01 {
                        1
                    } else {
                        0
                    };
                    buf.extend_from_slice(&gear.to_le_bytes());
                    put_f32(&mut buf, v.speed_limit);
                    buf.push(v.tl_state);
                    buf.push(v.has_tl as u8);
                    buf.extend_from_slice(&v.tl_id.to_le_bytes());
                    buf.push(v.open_doors);
                    buf.push(if v.wheels == 4 { 4 } else { 0 });
                }
                Kind::Walker(w) => {
                    put_vec(&mut buf, &w.control.direction);
                    put_f32(&mut buf, a.vel.len2d());
                    buf.push(w.control.jump as u8);
                }
                _ => {}
            }
            buf.resize(start + 119, 0);
        }
        buf
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn world() -> World {
        let mut w = World::new(Arc::new(Streams::default()), 2001, None, 7);
        w.load_map("GridTown", true).unwrap();
        w.settings.fixed_delta_seconds = Some(0.05);
        w
    }

    fn desc(id: &str) -> ActorDescription {
        ActorDescription {
            uid: 0,
            id: id.into(),
            attributes: vec![],
        }
    }

    #[test]
    fn snapshot_layout() {
        let mut w = world();
        let sp = w.spawn_points[0];
        let id = w.spawn(desc("vehicle.tesla.model3"), sp, 0).unwrap();
        w.tick();
        let snap = w.snapshot(0.05);
        let lights = w
            .actors
            .values()
            .filter(|a| matches!(a.kind, Kind::TrafficLight(_)))
            .count();
        let dynamic = w.actors.values().filter(|a| !a.is_static()).count();
        assert_eq!(snap.len(), 48 + 40 + lights * 10 + dynamic * 119);
        assert!(w.actors.contains_key(&id));
        assert!(lights > 0);
    }

    #[test]
    fn vehicle_drives_and_follows_terrain() {
        let mut w = world();
        // The road from junction (0,0) (z=0) east to (1,0) (z=2).
        let tf = Transform {
            location: Vec3::new(15.0, 1.75, 0.3),
            rotation: Rotation {
                pitch: 0.0,
                yaw: 0.0,
                roll: 0.0,
            },
        };
        let id = w.spawn(desc("vehicle.lincoln.mkz_2020"), tf, 0).unwrap();
        if let Kind::Vehicle(v) = &mut w.actors.get_mut(&id).unwrap().kind {
            v.control.throttle = 0.5;
        }
        for _ in 0..60 {
            w.tick();
        }
        let a = &w.actors[&id];
        assert!(a.tf.location.x > 20.0, "{:?}", a.tf);
        assert!((a.tf.location.y - 1.75).abs() < 0.1);
        let expected_z = (a.tf.location.x - 12.0) * 2.0 / 76.0;
        assert!(
            (a.tf.location.z - expected_z).abs() < 0.05,
            "{} vs {}",
            a.tf.location.z,
            expected_z
        );
        assert!(a.tf.rotation.pitch > 1.0);
        // Brake to a stop.
        if let Kind::Vehicle(v) = &mut w.actors.get_mut(&id).unwrap().kind {
            v.control.throttle = 0.0;
            v.control.brake = 1.0;
        }
        for _ in 0..80 {
            w.tick();
        }
        assert!(w.actors[&id].vel.len() < 0.01);
    }

    #[test]
    fn spawn_collision_and_rendering_errors() {
        let mut w = world();
        let sp = w.spawn_points[0];
        w.spawn(desc("vehicle.audi.a2"), sp, 0).unwrap();
        assert!(w
            .spawn(desc("vehicle.audi.a2"), sp, 0)
            .unwrap_err()
            .contains("collision"));
        assert!(w
            .spawn(desc("sensor.camera.rgb"), sp, 0)
            .unwrap_err()
            .contains("rendering"));
        assert!(w.spawn(desc("sensor.lidar.ray_cast"), sp, 0).is_err());
    }

    #[test]
    fn lights_cycle() {
        let mut w = world();
        let g = w.groups.iter().position(|g| g.members.len() == 4).unwrap();
        let first = w.groups[g].members[0];
        let state = |w: &World, id| match &w.actors[&id].kind {
            Kind::TrafficLight(t) => t.state,
            _ => 99,
        };
        assert_eq!(state(&w, first), TL_GREEN);
        for _ in 0..(10.0 / 0.05) as usize + 1 {
            w.tick();
        }
        assert_eq!(state(&w, first), TL_YELLOW);
        for _ in 0..(5.0 / 0.05) as usize + 2 {
            w.tick();
        }
        assert_eq!(state(&w, first), TL_RED);
        assert_eq!(state(&w, w.groups[g].members[1]), TL_GREEN);
    }

    #[test]
    fn vehicle_sees_its_traffic_light() {
        let mut w = world();
        // Approach the center junction (100,100) from the west on lane -1.
        let tf = Transform {
            location: Vec3::new(82.0, -100.0 + 1.75, 0.0),
            rotation: Rotation::default(),
        };
        let id = w.spawn(desc("vehicle.audi.a2"), tf, 0).unwrap();
        w.tick();
        let Kind::Vehicle(v) = &w.actors[&id].kind else {
            panic!()
        };
        assert!(v.has_tl, "no traffic light");
        assert!(matches!(w.actors[&v.tl_id].kind, Kind::TrafficLight(_)));
    }

    #[test]
    fn collision_sensor_and_walker_nav() {
        let mut w = world();
        let tf = Transform {
            location: Vec3::new(30.0, 1.75, 0.0),
            rotation: Rotation::default(),
        };
        let a = w.spawn(desc("vehicle.audi.a2"), tf, 0).unwrap();
        let mut tf2 = tf;
        tf2.location.x += 6.0;
        let b = w.spawn(desc("vehicle.audi.a2"), tf2, 0).unwrap();
        w.spawn(desc("sensor.other.collision"), Transform::default(), a)
            .unwrap();
        if let Kind::Vehicle(v) = &mut w.actors.get_mut(&a).unwrap().kind {
            v.control.throttle = 1.0;
        }
        for _ in 0..60 {
            w.tick();
        }
        assert!(
            w.contacts.contains(&(a, b)) || w.actors[&a].tf.location.x < w.actors[&b].tf.location.x
        );
        // Walker with server-side navigation moves.
        let wid = w
            .spawn(
                desc("walker.pedestrian.0001"),
                Transform {
                    location: Vec3::new(50.0, 4.75, 1.0),
                    rotation: Rotation::default(),
                },
                0,
            )
            .unwrap();
        if let Kind::Walker(wm) = &mut w.actors.get_mut(&wid).unwrap().kind {
            wm.nav = Some(Nav {
                target: Some(Vec3::new(60.0, 4.75, 0.0)),
                max_speed: 1.4,
            });
        }
        let x0 = w.actors[&wid].tf.location.x;
        for _ in 0..20 {
            w.tick();
        }
        assert!(w.actors[&wid].tf.location.x > x0 + 1.0);
    }
}

#[cfg(test)]
mod bench {
    use super::*;

    /// cargo test --release bench_tick -- --ignored --nocapture
    #[test]
    #[ignore]
    fn bench_tick() {
        for (nv, nw) in [(36usize, 25usize), (100, 100), (300, 200)] {
            let mut w = World::new(Arc::new(Streams::default()), 2001, None, 7);
            w.load_map("GridTown", true).unwrap();
            w.settings.fixed_delta_seconds = Some(0.05);
            let pts = w.spawn_points.clone();
            let mut spawned = 0;
            // Spread vehicles along the lanes (several per spawn point when needed).
            'outer: for k in 0..20 {
                for p in &pts {
                    let mut tf = *p;
                    let yaw = tf.rotation.yaw.to_radians();
                    tf.location.x += yaw.cos() * 6.0 * k as f32;
                    tf.location.y += yaw.sin() * 6.0 * k as f32;
                    let desc = ActorDescription {
                        uid: 0,
                        id: "vehicle.audi.a2".into(),
                        attributes: vec![],
                    };
                    if let Ok(id) = w.spawn(desc, tf, 0) {
                        if let Kind::Vehicle(v) = &mut w.actors.get_mut(&id).unwrap().kind {
                            v.control.throttle = 0.3;
                        }
                        spawned += 1;
                        if spawned == nv {
                            break 'outer;
                        }
                    }
                }
            }
            let mut walkers = 0;
            while walkers < nw {
                let p = w.random_sidewalk_point().unwrap();
                let desc = ActorDescription {
                    uid: 0,
                    id: "walker.pedestrian.0001".into(),
                    attributes: vec![],
                };
                if let Ok(id) = w.spawn(
                    desc,
                    Transform {
                        location: Vec3::new(p.x, p.y, p.z + 1.0),
                        rotation: Rotation::default(),
                    },
                    0,
                ) {
                    if let Kind::Walker(m) = &mut w.actors.get_mut(&id).unwrap().kind {
                        m.nav = Some(Nav {
                            target: None,
                            max_speed: 1.4,
                        });
                    }
                    walkers += 1;
                }
            }
            for _ in 0..20 {
                w.tick();
            }
            let n = 400;
            let t0 = Instant::now();
            for _ in 0..n {
                w.tick();
            }
            let per = t0.elapsed().as_secs_f64() / n as f64;
            println!("{spawned} vehicles, {walkers} walkers: {:.3} ms/tick -> {:.0} ticks/s, {:.0}x real time at 0.05 s steps", per * 1e3, 1.0 / per, 0.05 / per);
        }
    }
}
