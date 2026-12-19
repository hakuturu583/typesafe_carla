//! The simulated world: actors, their kinematics on the HD map, traffic
//! lights, the bounding-box sensors and the per-frame world snapshot.

use crate::blueprints::{self, Blueprint, BpKind};
use crate::clock::Instant;
use crate::msg::*;
use crate::odr::{normalize_deg, Approach, OpenDrive, RoadPos};
use crate::powertrain::{DriveState, Powertrain};
use crate::stream::{message, Message, Streams};
use rmpv::Value;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::f32::consts::PI;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

pub const EPISODE_STREAM: u32 = 1;

/// Whether the world snapshot uses the layout of CARLA 1.0 and ue5-dev
/// rather than ue58-dev's: a 36-byte header (no traffic light count, no
/// static actors version), traffic lights and signs as ActorDynamicState
/// records of their own (`TrafficLightData`, `TrafficSignData`), and a
/// vehicle's `failure_state` byte before its doors. Set by
/// `odr::set_carla_ref`.
static LEGACY_SNAPSHOT: AtomicBool = AtomicBool::new(false);

pub fn set_legacy_snapshot(legacy: bool) {
    LEGACY_SNAPSHOT.store(legacy, Ordering::Relaxed);
}

fn legacy_snapshot() -> bool {
    LEGACY_SNAPSHOT.load(Ordering::Relaxed)
}

/// `sizeof(ActorDynamicState)`, the same on every ref.
const ACTOR_STATE_SIZE: usize = 119;
const GRAVITY: f32 = 9.81;
/// CARLA steps its physics in substeps of at most 10 ms (UE's
/// `MaxSubstepDeltaTime`): five to a 50 ms tick.
const PHYSICS_SUBSTEPS: f32 = 5.0;
/// Where between a tick's start and end speed the speed that covers its
/// distance lies, for semi-implicit substeps: (n + 1) / 2n.
const SUBSTEP_WEIGHT: f32 = (PHYSICS_SUBSTEPS + 1.0) / (2.0 * PHYSICS_SUBSTEPS);
/// A pedestrian's mass (kg) in a crash.
const WALKER_MASS: f32 = 80.0;
/// How deep (m) two vehicles' boxes overlap when they collide: a CARLA
/// vehicle's mesh lies inside its box, and CARLA 1.0 reports the collision
/// (and the crash changes the velocities) on the first tick the boxes
/// overlap by about this much (NCAP runs: 0.02-0.07 m no contact yet,
/// 0.09-0.12 m contact).
const CONTACT_DEPTH: f32 = 0.08;
/// The same for a pedestrian, whose capsule lies well inside its box (0.18 m
/// no contact yet, 0.33 m contact).
const WALKER_CONTACT_DEPTH: f32 = 0.25;
/// A prop whose top is no higher than this above a body's bottom (m) does
/// not stop it: wheels roll over debris, a pedestrian steps over it (and
/// there is no collision event, as Chaos's wheel sweeps report none).
const PROP_STEP_HEIGHT: f32 = 0.15;
/// Serializer index of FWorldObserver in LibCarla's SensorRegistry.
const SENSOR_WORLD_OBSERVER: u64 = 17;
/// Green, yellow and all-red seconds of a traffic light, as CARLA's defaults.
const DEFAULT_LIGHT_TIMES: (f32, f32, f32) = (10.0, 3.0, 2.0);
/// Below this horizontal move (m) an actor keeps its ground height and pitch.
const RESNAP_DISTANCE: f32 = 0.01;
/// An actor this far (m) or more below the road surface stays where it is:
/// nothing in CARLA lifts a body through the ground, so one placed under the
/// map (where clients park actors out of the scene) remains under it.
const BURIED_DEPTH: f32 = 10.0;

// rpc::TrafficLightState
/// How long a vehicle that entered a stop sign's box reads a red light
/// (CARLA's `UStopSignComponent` gives way after 2 s).
const STOP_SIGN_HOLD: f64 = 2.0;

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
    pub wheelbase: f32,
    /// From the origin back to the rear axle (m): the origin slips sideways
    /// in a turn as a body's centre does.
    pub rear_axle: f32,
    pub max_steer_deg: f32,
    pub mass: f32,
    pub light_state: u32,
    pub open_doors: u8,
    pub speed_limit: f32,
    /// The traffic light whose trigger box the vehicle is in, and its state.
    pub traffic_light: Option<(ActorId, u8)>,
    /// The stop sign (signal index) whose box the vehicle last entered, and
    /// when (elapsed seconds): its traffic light state reads red for
    /// `STOP_SIGN_HOLD` seconds after, as CARLA's stop signs set it.
    pub stop_sign: Option<(usize, f64)>,
    pub physics_control: Option<Value>,
    pub wheels: u32,
    /// Where the vehicle was last put on the road (by `snap_to_ground`).
    pub road: Option<RoadPos>,
    /// Its blueprint's CARLA powertrain and brakes, where known; else the
    /// generic model.
    pub powertrain: Option<&'static Powertrain>,
    pub drive: DriveState,
    /// The pedals and steering the vehicle's physics act on: the control
    /// it was given, followed at Chaos's input rates (`InputRate`).
    pub inputs: Inputs,
    /// Its blueprint's id.
    pub blueprint: Option<String>,
}

/// How fast (per second) Chaos lets an input rise towards the control given
/// and fall back (`UChaosVehicleMovementComponent`'s `*InputRate` defaults,
/// which CARLA's vehicles keep): a full brake takes 0.17 s to come on and
/// 0.1 s to come off, which a CARLA client sees as a lag of two to four
/// ticks.  CARLA makes the steering curve linear (`CarlaWheeledVehicle`).
pub const THROTTLE_RATE: (f32, f32) = (6.0, 10.0);
pub const BRAKE_RATE: (f32, f32) = (6.0, 10.0);
pub const STEERING_RATE: (f32, f32) = (2.5, 5.0);
pub const HANDBRAKE_RATE: (f32, f32) = (12.0, 12.0);

/// The inputs a vehicle's physics act on (see [`THROTTLE_RATE`]).
#[derive(Clone, Copy, Debug, Default)]
pub struct Inputs {
    pub throttle: f32,
    pub brake: f32,
    pub steer: f32,
    pub hand_brake: f32,
}

/// `FVehicleInputRate::InterpInputValue`: `current` moved towards `target`
/// by at most `rise` per second while its magnitude grows (or from 0), else
/// `fall`.
pub fn interp_input(current: f32, target: f32, (rise, fall): (f32, f32), dt: f32) -> f32 {
    let delta = target - current;
    let rising = ((delta > 0.0) == (current > 0.0)) || (delta != 0.0 && current == 0.0);
    let max = dt * if rising { rise } else { fall };
    current + delta.clamp(-max, max)
}

impl Inputs {
    /// One step `dt` on towards `control`.
    pub fn follow(&mut self, control: &VehicleControl, dt: f32) {
        self.throttle = interp_input(
            self.throttle,
            control.throttle.clamp(0.0, 1.0),
            THROTTLE_RATE,
            dt,
        );
        self.brake = interp_input(self.brake, control.brake.clamp(0.0, 1.0), BRAKE_RATE, dt);
        self.steer = interp_input(
            self.steer,
            control.steer.clamp(-1.0, 1.0),
            STEERING_RATE,
            dt,
        );
        let hand = if control.hand_brake { 1.0 } else { 0.0 };
        self.hand_brake = interp_input(self.hand_brake, hand, HANDBRAKE_RATE, dt);
    }
}

#[derive(Clone, Debug, Default)]
pub struct Nav {
    pub target: Option<Vec3>,
    /// 0: the walker's own speed.
    pub max_speed: f32,
}

#[derive(Clone, Debug, Default)]
pub struct WalkerModel {
    pub control: WalkerControl,
    pub nav: Option<Nav>,
    /// The blueprint's walking speed (m/s).
    pub default_speed: f32,
}

#[derive(Clone, Debug)]
pub struct TrafficLightModel {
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
    /// The map signal it stands for.
    TrafficSign(usize),
    Sensor(SensorModel),
    WalkerController,
    /// A static prop: stays where it is put and blocks bodies. `movable`:
    /// its root's mobility is Movable (CARLA's prop blueprints, and
    /// `static.prop.mesh` with a mass), not Static (`static.prop.mesh`
    /// without one).
    Prop {
        movable: bool,
    },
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
    pub kind: Kind,
    pub const_vel: Option<Vec3>,
    pub const_acc: Option<Vec3>,
    /// Where (x, y) the actor was last put on the ground; `None` forces it.
    pub grounded_at: Option<(f32, f32)>,
}

impl Actor {
    pub fn is_static(&self) -> bool {
        matches!(self.kind, Kind::TrafficLight(_) | Kind::TrafficSign(_))
    }
    pub fn is_body(&self) -> bool {
        matches!(self.kind, Kind::Vehicle(_) | Kind::Walker(_))
    }
    pub fn is_prop(&self) -> bool {
        matches!(self.kind, Kind::Prop { .. })
    }
    /// Left out of ue58-dev's per-tick snapshot and listed by
    /// `get_static_actors` (`FWholeSnapshotBuilder::IsStaticActor`): the map's
    /// traffic lights and signs, and a prop whose root is Static, unattached.
    pub fn outside_snapshot(&self) -> bool {
        self.is_static() || (matches!(self.kind, Kind::Prop { movable: false }) && self.parent == 0)
    }
    /// Takes part in collisions: a body, or a prop.
    pub fn is_solid(&self) -> bool {
        self.is_body() || self.is_prop()
    }
    /// The name `get_actor_name` and the level queries report.
    pub fn name(&self) -> String {
        format!("{}_{}", self.desc.id, self.id)
    }
    /// The bounding box in world coordinates.
    pub fn world_bbox(&self) -> BoundingBox {
        BoundingBox {
            location: self.tf.apply(&self.bbox.location),
            extent: self.bbox.extent,
            rotation: self.tf.rotation,
        }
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
    /// Length of the last step (s); forces apply over it.
    pub last_dt: f64,
    pub settings: EpisodeSettings,
    pub weather: Weather,
    pub imu_gravity: f32,
    pub map_name: String,
    pub map: OpenDrive,
    pub spawn_points: Vec<Transform>,
    /// Where walkers go: sidewalk points (spawn points on a map without any).
    pub sidewalk_points: Vec<Vec3>,
    pub blueprints: Vec<Blueprint>,
    pub actors: BTreeMap<ActorId, Actor>,
    next_id: ActorId,
    pub groups: Vec<TlGroup>,
    /// Traffic lights' trigger boxes: (light, map signal, box).
    light_boxes: Vec<(ActorId, usize, Approach)>,
    /// Stop signs' trigger boxes: (map signal, box).
    stop_boxes: Vec<(usize, Approach)>,
    pub all_frozen: bool,
    pub static_version: u32,
    pub map_changed: bool,
    pub traffic_managers: HashMap<u16, (String, u16)>,
    pub custom_opendrive: Option<String>,
    pub maps_dir: Option<PathBuf>,
    /// Content packs known to the server, mounted or not (`content.rs`).
    pub packs: Vec<crate::content::Pack>,
    /// The static background of the current map: the point cloud map of a
    /// content pack's Autoware map (`occlusion.rs`), when it was loaded from
    /// one that has it. `sensor.other.obstacle` does not see through it.
    pub occlusion: Option<Arc<crate::occlusion::Occlusion>>,
    /// The point cloud map [`Self::occlusion`] was read from, so that
    /// reloading the map does not read it again.
    occlusion_file: Option<PathBuf>,
    /// The `.xodr` file the current map was read from, when it was served
    /// as one (a path, or `--maps-dir`'s `<Name>.xodr`), resolved.
    map_file: Option<PathBuf>,
    pub streams: Arc<Streams>,
    pub stream_port: u16,
    pub contacts: HashSet<(ActorId, ActorId)>,
    /// Stream messages produced under the world lock, sent after it (`take_outbox`).
    outbox: Vec<(u32, Message)>,
    rng: u64,
    pub publish_tf: bool,
    /// What `version` answers (LibCarla warns unless it equals its own).
    pub server_version: String,
    /// The recording `start_recorder` began, if one is going on.
    pub recorder: Option<crate::recorder::Recorder>,
    /// Where a recording named without a directory goes (CARLA's `Saved`).
    pub recorder_dir: PathBuf,
    /// What spawning a sensor that needs a renderer does.
    pub rendering_sensors: RenderingSensors,
    /// The rendering blueprints already warned about (one warning each).
    warned_rendering: HashSet<String>,
    /// The `static.prop.mesh` meshes warned about (no known box).
    warned_meshes: HashSet<String>,
}

/// What spawning a camera, LiDAR or radar does (`--rendering-sensors`,
/// `$MINI_CARLA_RENDERING_SENSORS`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum RenderingSensors {
    /// The spawn fails, as mini-carla cannot produce the sensor's data.
    #[default]
    Error,
    /// The sensor is spawned with a warning and never sends anything, so a
    /// scenario that attaches one runs on.
    Warn,
}

impl std::str::FromStr for RenderingSensors {
    type Err = String;
    fn from_str(s: &str) -> Result<Self, String> {
        match s.to_ascii_lowercase().as_str() {
            "error" => Ok(RenderingSensors::Error),
            "warn" | "warning" => Ok(RenderingSensors::Warn),
            _ => Err(format!("rendering sensors: '{s}' is not 'error' or 'warn'")),
        }
    }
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

fn pick(rng: &mut u64, points: &[Vec3]) -> Option<Vec3> {
    if points.is_empty() {
        return None;
    }
    Some(points[(rng_next(rng) % points.len() as u64) as usize])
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

/// A stream message starting with SensorHeaderSerializer::Header.
fn sensor_header(
    sensor_type: u64,
    frame: u64,
    timestamp: f64,
    tf: &Transform,
    capacity: usize,
) -> Message {
    let mut buf = message(48 + capacity);
    buf.extend_from_slice(&sensor_type.to_le_bytes());
    buf.extend_from_slice(&frame.to_le_bytes());
    buf.extend_from_slice(&timestamp.to_le_bytes());
    put_tf(&mut buf, tf);
    buf
}

fn yaw_of(v: &Vec3) -> f32 {
    v.y.atan2(v.x).to_degrees()
}

/// An actor's bounding box flattened for overlap tests: centre, axes,
/// half sizes, vertical span and bounding radius.
struct Footprint {
    id: ActorId,
    /// A prop: immovable, and passed over when no higher than
    /// `PROP_STEP_HEIGHT` above a body's bottom.
    prop: bool,
    c: [f32; 2],
    ax: [f32; 2],
    ay: [f32; 2],
    ex: f32,
    ey: f32,
    z: (f32, f32),
    r: f32,
}

impl Footprint {
    fn of(a: &Actor) -> Footprint {
        let c = a.tf.apply(&a.bbox.location);
        let (s, k) = (a.tf.rotation.yaw + a.bbox.rotation.yaw)
            .to_radians()
            .sin_cos();
        let (ex, ey, ez) = (a.bbox.extent.x, a.bbox.extent.y, a.bbox.extent.z);
        Footprint {
            id: a.id,
            prop: a.is_prop(),
            c: [c.x, c.y],
            ax: [k, s],
            ay: [-s, k],
            ex,
            ey,
            z: (c.z - ez - 0.1, c.z + ez + 0.1),
            r: (ex * ex + ey * ey).sqrt(),
        }
    }

    fn overlaps(&self, o: &Footprint) -> bool {
        self.depth(o) >= 0.0
    }

    /// Whether the pair can touch at all: not two props, and not a body
    /// over a prop low enough to drive or step over.
    fn can_touch(&self, o: &Footprint) -> bool {
        match (self.prop, o.prop) {
            (true, true) => false,
            (false, false) => true,
            (true, false) => self.z.1 - 0.1 > o.z.0 + 0.1 + PROP_STEP_HEIGHT,
            (false, true) => o.z.1 - 0.1 > self.z.0 + 0.1 + PROP_STEP_HEIGHT,
        }
    }

    /// How deep (m) the two boxes overlap in plan (negative: apart), the
    /// least overlap along any separating axis; `-inf` when their heights
    /// do not overlap.
    fn depth(&self, o: &Footprint) -> f32 {
        if self.z.1 < o.z.0 || o.z.1 < self.z.0 {
            return f32::NEG_INFINITY;
        }
        let d = [o.c[0] - self.c[0], o.c[1] - self.c[1]];
        let dot = |u: [f32; 2], v: [f32; 2]| u[0] * v[0] + u[1] * v[1];
        [self.ax, self.ay, o.ax, o.ay]
            .into_iter()
            .map(|axis| {
                let ra = self.ex * dot(self.ax, axis).abs() + self.ey * dot(self.ay, axis).abs();
                let rb = o.ex * dot(o.ax, axis).abs() + o.ey * dot(o.ay, axis).abs();
                ra + rb - dot(d, axis).abs()
            })
            .fold(f32::INFINITY, f32::min)
    }
}

/// A body's mass (kg).
fn body_mass(a: &Actor) -> f32 {
    match &a.kind {
        Kind::Vehicle(v) => v.mass,
        _ => WALKER_MASS,
    }
}

/// A CARLA world location in the map frame the point cloud map is in
/// (Autoware's: y flipped).
fn map_frame(l: &Vec3) -> [f64; 3] {
    [l.x as f64, -(l.y as f64), l.z as f64]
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
    (tmax >= tmin.max(0.0)).then_some(tmin.max(0.0))
}

/// Puts a vehicle or walker on the road surface under it (a vehicle also
/// takes the road's grade as pitch and remembers its lane). An actor that has
/// not moved keeps what it has: the map query is most of a tick's cost.
fn snap_to_ground(map: &OpenDrive, a: &mut Actor) {
    let l = a.tf.location;
    if let Some((x, y)) = a.grounded_at {
        if (l.x - x).abs() < RESNAP_DISTANCE && (l.y - y).abs() < RESNAP_DISTANCE {
            return;
        }
    }
    a.grounded_at = Some((l.x, l.y));
    let yaw = a.tf.rotation.yaw as f64;
    match &mut a.kind {
        Kind::Vehicle(v) => {
            v.road = map
                .locate(l.x as f64, l.y as f64, l.z as f64)
                .filter(|p| p.dist <= 30.0 && l.z > p.z as f32 - BURIED_DEPTH);
            if let Some(pos) = &v.road {
                a.tf.location.z = pos.z as f32;
                // Pitch from the road gradient along the vehicle's heading.
                let slope = pos.slope * (yaw - pos.lane_yaw).to_radians().cos();
                a.tf.rotation.pitch = slope.atan().to_degrees() as f32;
            }
        }
        Kind::Walker(_) => {
            let feet = (l.z - a.bbox.extent.z) as f64;
            if let Some(z) = map
                .height(l.x as f64, l.y as f64, feet)
                .filter(|z| feet as f32 > *z as f32 - BURIED_DEPTH)
            {
                a.tf.location.z = z as f32 + a.bbox.extent.z;
            }
        }
        _ => {}
    }
}

fn step_vehicle(map: &OpenDrive, a: &mut Actor, dt: f32) {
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
    // The blueprint's steering curve, less authority at speed (else a
    // generic one).
    let authority = match v.powertrain {
        Some(p) => p.steer_authority(kmh),
        None => 1.0 / (1.0 + kmh / 60.0),
    };
    let (target_steer, mut accel_cmd);
    let mut lagged = true;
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
    } else if let Some(p) = v.powertrain {
        let c = v.control;
        v.inputs.follow(&c, dt);
        let i = v.inputs;
        target_steer = i.steer * max_steer * authority;
        accel_cmd = p.step(
            &mut v.drive,
            v.mass,
            v.speed,
            i.throttle,
            i.brake,
            i.hand_brake,
            c.reverse,
            g_slope,
            dt,
        );
        lagged = false;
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
    let k_acc = if lagged { (dt / 0.15).min(1.0) } else { 1.0 };
    v.accel += (accel_cmd - v.accel) * k_acc;
    if lagged {
        let steer_rate = 1.2 * dt; // rad/s
        let ds = ((target_steer - v.steer) * (dt / 0.08).min(1.0)).clamp(-steer_rate, steer_rate);
        v.steer += ds;
    } else {
        // Chaos steers the wheels to the (rate-limited) input at once.
        v.steer = target_steer;
    }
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
    let (speed, accel) = (v.speed, v.accel);
    // Moved as CARLA's physics moves it: a tick in PHYSICS_SUBSTEPS
    // semi-implicit substeps covers the distance of a speed weighted
    // SUBSTEP_WEIGHT towards the tick's end (0.6 for 5: v0 dt - 0.6 a dt^2).
    let moving = prev + (speed - prev) * SUBSTEP_WEIGHT;
    // A kinematic bicycle about the origin, `rear_axle` ahead of the rear
    // axle: it moves at the slip angle `beta` off its heading.
    let beta = (v.rear_axle / v.wheelbase * v.steer.tan()).atan();
    let yaw_rate = speed * beta.cos() * v.steer.tan() / v.wheelbase;
    let turn_rate = moving * beta.cos() * v.steer.tan() / v.wheelbase;
    let yaw = a.tf.rotation.yaw.to_radians() + turn_rate * dt * 0.5 + beta;
    a.tf.location.x += moving * yaw.cos() * dt;
    a.tf.location.y += moving * yaw.sin() * dt;
    a.tf.rotation.yaw =
        normalize_deg((a.tf.rotation.yaw.to_radians() + turn_rate * dt).to_degrees() as f64) as f32;
    let old_z = a.tf.location.z;
    snap_to_ground(map, a);
    let fwd = a.tf.rotation.forward();
    let right = Rotation {
        pitch: 0.0,
        yaw: a.tf.rotation.yaw,
        roll: 0.0,
    }
    .right();
    a.vel = fwd
        .scale(speed * beta.cos())
        .add(&right.scale(speed * beta.sin()));
    a.vel.z = if dt > 0.0 {
        (a.tf.location.z - old_z) / dt
    } else {
        0.0
    };
    a.acc = fwd.scale(accel).add(&right.scale(speed * yaw_rate));
    a.ang_vel = Vec3::new(0.0, 0.0, yaw_rate.to_degrees());
}

fn step_walker(map: &OpenDrive, rng: &mut u64, targets: &[Vec3], a: &mut Actor, dt: f32) {
    if !a.physics {
        a.vel = Vec3::ZERO;
        return;
    }
    let Kind::Walker(w) = &mut a.kind else { return };
    let here = a.tf.location;
    let (dir, speed) = match &mut w.nav {
        Some(nav) => {
            let to = nav
                .target
                .map(|t| Vec3::new(t.x - here.x, t.y - here.y, 0.0));
            match to.filter(|d| d.len2d() >= 0.5) {
                Some(d) => {
                    let dist = d.len2d();
                    let sp = if nav.max_speed > 0.0 {
                        nav.max_speed
                    } else {
                        w.default_speed
                    };
                    (d.scale(1.0 / dist), sp.min(dist / dt.max(1e-3)))
                }
                None => {
                    // Arrived (or no destination yet): walk somewhere else.
                    nav.target = pick(rng, targets);
                    (Vec3::new(1.0, 0.0, 0.0), 0.0)
                }
            }
        }
        None => {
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
    let speed = a.const_vel.map(|v| v.len2d()).unwrap_or(speed);
    a.tf.location.x += dir.x * speed * dt;
    a.tf.location.y += dir.y * speed * dt;
    if speed > 0.01 {
        a.tf.rotation.yaw = yaw_of(&dir);
    }
    snap_to_ground(map, a);
    a.vel = dir.scale(speed);
    a.acc = Vec3::ZERO;
    a.ang_vel = Vec3::ZERO;
}

impl World {
    pub fn new(
        streams: Arc<Streams>,
        stream_port: u16,
        maps_dir: Option<PathBuf>,
        seed: u64,
    ) -> World {
        streams.open_replayed(EPISODE_STREAM);
        World {
            episode_id: 0,
            frame: 0,
            elapsed: 0.0,
            start: Instant::now(),
            last_tick: Instant::now(),
            last_dt: 0.05,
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
            light_boxes: Vec::new(),
            stop_boxes: Vec::new(),
            all_frozen: false,
            static_version: 0,
            map_changed: false,
            traffic_managers: HashMap::new(),
            custom_opendrive: None,
            maps_dir,
            packs: vec![],
            occlusion: None,
            occlusion_file: None,
            map_file: None,
            streams,
            stream_port,
            contacts: HashSet::new(),
            outbox: vec![],
            rng: seed.max(1),
            publish_tf: false,
            server_version: crate::rpc::SERVER_VERSION.to_string(),
            recorder: None,
            recorder_dir: std::env::current_dir().unwrap_or_default(),
            rendering_sensors: RenderingSensors::default(),
            warned_rendering: HashSet::new(),
            warned_meshes: HashSet::new(),
        }
    }

    /// The stream messages produced since the last call, to send once the
    /// world lock is released.
    pub fn take_outbox(&mut self) -> Vec<(u32, Message)> {
        std::mem::take(&mut self.outbox)
    }

    // --- recorder -----------------------------------------------------------

    /// `start_recorder`: records to `name` (in `recorder_dir` unless it has a
    /// directory), ending any recording going on. The file's path, or ""
    /// when it cannot be written (as CARLA answers).
    pub fn start_recorder(&mut self, name: &str, additional_data: bool) -> String {
        self.recorder = None;
        let path = crate::recorder::recorder_path(&self.recorder_dir, name);
        // The episode's map name: CARLA's `UCarlaEpisode::MapName`, no folder.
        let map = self
            .map_name
            .rsplit('/')
            .next()
            .unwrap_or_default()
            .to_string();
        match crate::recorder::Recorder::start(path, &map, additional_data, self) {
            Ok(r) => {
                let path = r.path.display().to_string();
                self.recorder = Some(r);
                path
            }
            Err(_) => String::new(),
        }
    }

    /// Hands the recording, if any, what happened.
    pub fn record(&mut self, f: impl FnOnce(&mut crate::recorder::Recorder, &World)) {
        if let Some(mut r) = self.recorder.take() {
            f(&mut r, self);
            self.recorder = Some(r);
        }
    }

    /// A traffic light's or stop sign's trigger box (the last, as CARLA's
    /// `Triggers.Top()`).
    pub fn trigger_box(&self, id: ActorId) -> Option<&Approach> {
        match &self.actors.get(&id)?.kind {
            Kind::TrafficLight(_) => self
                .light_boxes
                .iter()
                .rev()
                .find(|(light, _, _)| *light == id)
                .map(|(_, _, b)| b),
            Kind::TrafficSign(signal) => self
                .stop_boxes
                .iter()
                .rev()
                .find(|(s, _)| s == signal)
                .map(|(_, b)| b),
            _ => None,
        }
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
        for p in self.packs.iter().filter(|p| p.mounted) {
            v.extend(
                p.maps
                    .iter()
                    .map(|m| m.package.trim_start_matches('/').to_string()),
            );
        }
        v.extend(
            crate::content::TOWNS
                .iter()
                .map(|t| format!("Carla/Maps/{}", t.name)),
        );
        v.dedup();
        v
    }

    /// Mounts the pack at `path` (its folder or its `carla-pack.json`), as
    /// `client.mount_content_pack` does.
    pub fn mount_pack(&mut self, path: &str) -> Result<&crate::content::Pack, String> {
        let mut pack = crate::content::Pack::read(std::path::Path::new(path))?;
        if let Some(k) = self.packs.iter().position(|p| p.name == pack.name) {
            if self.packs[k].mounted {
                return Err(format!(
                    "a content pack named '{}' is already mounted (from {})",
                    pack.name,
                    self.packs[k].path.display()
                ));
            }
            self.packs.remove(k);
        }
        pack.mounted = true;
        self.packs.push(pack);
        Ok(self.packs.last().unwrap())
    }

    /// Unmounts the pack `name`, as `client.unmount_content_pack` does: the
    /// pack stays known (`get_content_packs`), unmounted.
    pub fn unmount_pack(&mut self, name: &str) -> Result<(), String> {
        let current = self.map_name.clone();
        let pack = self
            .packs
            .iter_mut()
            .find(|p| p.name == name)
            .ok_or_else(|| format!("no content pack named '{name}'"))?;
        if !pack.mounted {
            return Err(format!("the content pack '{name}' is not mounted"));
        }
        if let Some(m) = pack
            .maps
            .iter()
            .find(|m| m.package.trim_start_matches('/') == current)
        {
            return Err(format!(
                "the content pack '{name}' is in use: its map '{}' is the current world; load another map first",
                m.name
            ));
        }
        pack.mounted = false;
        Ok(())
    }

    /// The `.xodr` file `name` is served as: `name` itself when it is the
    /// path of one, else `--maps-dir`'s `<Name>.xodr`; `None` for the names
    /// [`Self::resolve_map`] serves itself (GridTown, OpenDriveMap), whatever
    /// file they name.
    fn served_xodr(&self, name: &str) -> Option<PathBuf> {
        let short = name
            .rsplit('/')
            .next()
            .unwrap_or(name)
            .trim_end_matches(".xodr");
        if short.is_empty() || short == "GridTown" || short == "OpenDriveMap" {
            return None;
        }
        let direct = PathBuf::from(name);
        if direct.extension().map(|e| e == "xodr").unwrap_or(false) && direct.exists() {
            return Some(direct);
        }
        let p = self.maps_dir.as_ref()?.join(format!("{short}.xodr"));
        p.exists().then_some(p)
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
        if let Some(p) = self.served_xodr(name) {
            let xml = std::fs::read_to_string(&p).map_err(|e| e.to_string())?;
            return Ok((format!("Carla/Maps/{short}"), xml));
        }
        // A mounted pack's map: by its package first, so that a qualified name
        // picks its own pack; else by short name, the pack mounted first.
        let wanted = name.trim_start_matches('/');
        let mounted = || self.packs.iter().filter(|p| p.mounted);
        let in_pack = mounted()
            .find_map(|p| {
                p.maps
                    .iter()
                    .find(|m| m.package.trim_start_matches('/') == wanted)
                    .map(|m| (p, m))
            })
            .or_else(|| {
                mounted().find_map(|p| p.maps.iter().find(|m| m.name == short).map(|m| (p, m)))
            });
        if let Some((pack, m)) = in_pack {
            let xodr = m.xodr.as_ref().ok_or_else(|| {
                format!(
                    "the map '{}' of the content pack '{}' has no OpenDRIVE",
                    m.name, pack.name
                )
            })?;
            let xml = std::fs::read_to_string(xodr).map_err(|e| {
                format!(
                    "the OpenDRIVE of the content pack '{}' ({}): {e}",
                    pack.name,
                    xodr.display()
                )
            })?;
            return Ok((m.package.trim_start_matches('/').to_string(), xml));
        }
        if let Some(town) = crate::content::town(&short) {
            let path = town.fetch()?;
            let xml =
                std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
            return Ok((format!("Carla/Maps/{short}"), xml));
        }
        Err(format!(
            "map '{name}' not found (available: {})",
            self.available_maps().join(", ")
        ))
    }

    /// Loads an OpenDRIVE map given as text, as `generate_opendrive_world`
    /// does (the map is then named `OpenDriveMap`): for a host without a file
    /// system, such as WebAssembly.
    pub fn load_opendrive(&mut self, xodr: &str, reset_settings: bool) -> Result<(), String> {
        let previous = self.custom_opendrive.replace(xodr.to_string());
        let loaded = self.load_map("OpenDriveMap", reset_settings);
        if loaded.is_err() {
            self.custom_opendrive = previous;
        }
        loaded
    }

    pub fn load_map(&mut self, name: &str, reset_settings: bool) -> Result<(), String> {
        let (map_name, xml) = self.resolve_map(name)?;
        let map = OpenDrive::parse(&xml)?;
        let map_file = self
            .served_xodr(name)
            .and_then(|p| std::fs::canonicalize(p).ok());
        // The recorder goes with the episode it records.
        self.recorder = None;
        for stream in self.actors.values().filter_map(|a| a.stream) {
            self.streams.close(stream);
        }
        self.actors.clear();
        self.groups.clear();
        self.light_boxes.clear();
        self.stop_boxes.clear();
        self.contacts.clear();
        self.traffic_managers.clear();
        self.map = map;
        self.map_name = map_name;
        self.map_file = map_file;
        self.occlusion = self.pack_occlusion();
        self.episode_id = rng_next(&mut self.rng);
        if reset_settings {
            self.settings = EpisodeSettings::default();
        }
        self.spawn_points = self
            .map
            .spawn_points()
            .into_iter()
            .map(|(x, y, z, yaw)| {
                Transform::at(Vec3::new(x as f32, y as f32, z as f32), yaw as f32)
            })
            .collect();
        self.sidewalk_points = self
            .map
            .sidewalk_points()
            .into_iter()
            .map(|(x, y, z)| Vec3::new(x as f32, y as f32, z as f32))
            .collect();
        if self.sidewalk_points.is_empty() {
            self.sidewalk_points = self.spawn_points.iter().map(|t| t.location).collect();
        }
        let mut spectator_tf = Transform::at(Vec3::new(0.0, 0.0, 50.0), 0.0);
        spectator_tf.rotation.pitch = -45.0;
        let spectator = self.new_actor(
            ActorDescription::named("spectator"),
            spectator_tf,
            Kind::Spectator,
        );
        self.actors.insert(spectator.id, spectator);
        self.create_traffic_lights();
        self.bump_static_version();
        self.map_changed = true;
        Ok(())
    }

    /// The static background of the current map, when it is a mounted
    /// pack's map whose Autoware map has a point cloud map
    /// (`PackMap::autoware`), or an `.xodr` served from a content pack's
    /// Autoware map directory (its `<Map>.xodr` beside the Lanelet2 map;
    /// [`crate::occlusion::autoware_map_at`]), in CARLA's frame; the current
    /// one's kept when it is the same file. A point cloud that cannot be read
    /// is reported, and the map loads without one.
    fn pack_occlusion(&mut self) -> Option<Arc<crate::occlusion::Occlusion>> {
        let current = self.map_name.trim_start_matches('/');
        let (name, autoware) = match self
            .packs
            .iter()
            .filter(|p| p.mounted)
            .flat_map(|p| &p.maps)
            .find(|m| m.package.trim_start_matches('/') == current)
        {
            Some(m) => (m.name.clone(), m.autoware.clone()?),
            None => {
                let file = self.map_file.as_ref()?;
                let autoware = crate::occlusion::autoware_map_at(file)?;
                (
                    current.rsplit('/').next().unwrap_or(current).to_string(),
                    autoware,
                )
            }
        };
        if !autoware.in_carla_frame() {
            eprintln!(
                "mini-carla: {name}: no static background: its Autoware map's projector is not Local"
            );
            return None;
        }
        let pcd = autoware.pointcloud.clone();
        if self.occlusion_file.as_ref() == Some(&pcd) && self.occlusion.is_some() {
            return self.occlusion.clone();
        }
        self.occlusion_file = None;
        match crate::occlusion::Occlusion::from_files(std::slice::from_ref(&pcd)) {
            Ok(o) => {
                eprintln!(
                    "mini-carla: static background of {name} from {} ({} occupied voxels)",
                    pcd.display(),
                    o.len()
                );
                self.occlusion_file = Some(pcd);
                Some(Arc::new(o))
            }
            Err(e) => {
                eprintln!("mini-carla: {name}: no static background: {e}");
                None
            }
        }
    }

    fn create_traffic_lights(&mut self) {
        let signals = std::mem::take(&mut self.map.signals);
        let mut group_keys: Vec<&str> = Vec::new();
        for (index, sig) in signals.iter().enumerate() {
            let (x, y, z) = sig.position;
            let tf = Transform::at(
                Vec3::new(x as f32, y as f32, z as f32),
                normalize_deg(sig.yaw) as f32,
            );
            if sig.is_traffic_light() {
                let group = match group_keys.iter().position(|k| *k == sig.group_key) {
                    Some(g) => g,
                    None => {
                        group_keys.push(&sig.group_key);
                        self.groups.push(TlGroup::default());
                        self.groups.len() - 1
                    }
                };
                let (green, yellow, red) = DEFAULT_LIGHT_TIMES;
                let model = TrafficLightModel {
                    group,
                    pole_index: self.groups[group].members.len() as u32,
                    state: TL_RED,
                    elapsed: 0.0,
                    frozen: false,
                    green,
                    yellow,
                    red,
                    signal: index,
                };
                let mut actor = self.new_actor(
                    ActorDescription::named("traffic.traffic_light"),
                    tf,
                    Kind::TrafficLight(model),
                );
                actor.bbox = BoundingBox {
                    location: Vec3::new(0.0, 0.0, 1.75),
                    extent: Vec3::new(0.3, 0.3, 1.75),
                    rotation: Rotation::default(),
                };
                actor.tags = vec![7];
                for a in &sig.approaches {
                    self.light_boxes.push((actor.id, index, *a));
                }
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
                if sig.signal_type == "206" {
                    for a in &sig.approaches {
                        self.stop_boxes.push((index, *a));
                    }
                }
                let id = match (sig.signal_type.as_str(), sig.value) {
                    ("206", _) => "traffic.stop".to_string(),
                    ("205", _) => "traffic.yield".to_string(),
                    ("274", Some(v)) => format!("traffic.speed_limit.{}", v as i64),
                    _ => continue,
                };
                let mut actor =
                    self.new_actor(ActorDescription::named(&id), tf, Kind::TrafficSign(index));
                actor.bbox = BoundingBox {
                    location: Vec3::new(0.0, 0.0, 1.0),
                    extent: Vec3::new(0.3, 0.3, 1.0),
                    rotation: Rotation::default(),
                };
                actor.tags = vec![8];
                self.actors.insert(actor.id, actor);
            }
        }
        self.map.signals = signals;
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
            kind,
            const_vel: None,
            const_acc: None,
            grounded_at: None,
        }
    }

    // --- typed access -------------------------------------------------------

    pub fn actor_mut(&mut self, id: ActorId) -> Result<&mut Actor, String> {
        self.actors
            .get_mut(&id)
            .ok_or_else(|| format!("unable to find actor {id}"))
    }

    pub fn vehicle_mut(&mut self, id: ActorId) -> Result<&mut VehicleModel, String> {
        match &mut self.actor_mut(id)?.kind {
            Kind::Vehicle(v) => Ok(v),
            _ => Err(format!("actor {id} is not a vehicle")),
        }
    }

    pub fn walker_mut(&mut self, id: ActorId) -> Result<&mut WalkerModel, String> {
        match &mut self.actor_mut(id)?.kind {
            Kind::Walker(m) => Ok(m),
            _ => Err(format!("actor {id} is not a walker")),
        }
    }

    pub fn light_mut(&mut self, id: ActorId) -> Result<&mut TrafficLightModel, String> {
        match &mut self.actor_mut(id)?.kind {
            Kind::TrafficLight(t) => Ok(t),
            _ => Err(format!("actor {id} is not a traffic light")),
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
        let (signal, times, pole) = match &a.kind {
            Kind::TrafficLight(t) => (Some(t.signal), (t.green, t.yellow, t.red), t.pole_index),
            Kind::TrafficSign(sig) => (Some(*sig), (0.0, 0.0, 0.0), 0),
            _ => (None, (0.0, 0.0, 0.0), 0),
        };
        let sign_id = signal
            .map(|k| self.map.signals[k].id.as_str())
            .unwrap_or("");
        Value::Array(vec![
            u(a.id as u64),
            a.tf.to_value(),
            s(sign_id),
            u(a.parent as u64),
            f(times.0),
            f(times.1),
            f(times.2),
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
            BpKind::Rendering if self.rendering_sensors == RenderingSensors::Error => {
                return Err(format!(
                    "'{}' needs a rendering pipeline, which mini-carla does not have \
                     (supported sensors: collision, obstacle, gnss, imu, lane_invasion; \
                     --rendering-sensors warn or MINI_CARLA_RENDERING_SENSORS=warn \
                     spawns it without data)",
                    desc.id
                ))
            }
            BpKind::Rendering => {
                if self.warned_rendering.insert(desc.id.clone()) {
                    eprintln!(
                        "mini-carla: warning: '{}' needs a rendering pipeline; \
                         it is spawned but sends no data",
                        desc.id
                    );
                }
                Kind::Sensor(SensorModel {
                    kind: BpKind::Rendering,
                    tick: 0.0,
                    since_last: f32::INFINITY,
                    distance: 0.0,
                    hit_radius: 0.0,
                    only_dynamics: false,
                })
            }
            BpKind::Vehicle => Kind::Vehicle(Box::new(VehicleModel::new(&bp))),
            BpKind::Walker => Kind::Walker(WalkerModel {
                default_speed: desc.attr_f32("speed").unwrap_or(1.3),
                ..Default::default()
            }),
            BpKind::WalkerController => Kind::WalkerController,
            // Spawned where asked, whatever it overlaps (CARLA's prop
            // factories spawn with AlwaysSpawn), and never moved by gravity.
            BpKind::Prop => Kind::Prop {
                movable: bp.id != blueprints::STATIC_MESH
                    || desc.attr_f32("mass").is_some_and(|m| m > 0.0),
            },
            k => Kind::Sensor(SensorModel {
                kind: k,
                tick: desc.attr_f32("sensor_tick").unwrap_or(0.0),
                since_last: f32::INFINITY,
                distance: desc.attr_f32("distance").unwrap_or(5.0),
                hit_radius: desc.attr_f32("hit_radius").unwrap_or(0.5),
                only_dynamics: desc
                    .attr("only_dynamics")
                    .map(|x| x.eq_ignore_ascii_case("true"))
                    .unwrap_or(false),
            }),
        };
        let prop_box = match kind {
            Kind::Prop { .. } => Some(self.prop_box(&bp, &desc)?),
            _ => None,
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
                    location: bp.centre,
                    extent: bp.extent,
                    rotation: Rotation::default(),
                };
                actor.tags = vec![bp.semantic_tag()];
            }
            Kind::Walker(_) => {
                actor.bbox = BoundingBox {
                    location: bp.centre,
                    extent: bp.extent,
                    rotation: Rotation::default(),
                };
                actor.tags = vec![12];
            }
            Kind::Prop { .. } => {
                let (centre, extent) = prop_box.unwrap_or((bp.centre, bp.extent));
                actor.bbox = BoundingBox {
                    location: centre,
                    extent,
                    rotation: Rotation::default(),
                };
                actor.tags = match actor.desc.attr("mesh_path") {
                    Some(mesh) => vec![blueprints::mesh_label(mesh)],
                    None => vec![bp.semantic_tag()],
                };
                actor.gravity = false;
                actor.physics = false;
            }
            _ => {}
        }
        // A rendering sensor gets a stream too, so that `listen` works; nothing
        // is ever sent on it.
        if bp.kind.sensor_type().is_some() || bp.kind == BpKind::Rendering {
            let stream = 1000 + actor.id;
            actor.stream = Some(stream);
            if bp.kind.is_measurement() {
                self.streams.open_replayed(stream);
            }
        }
        if actor.is_body() && parent == 0 {
            actor.tf.rotation.pitch = 0.0;
            actor.tf.rotation.roll = 0.0;
            snap_to_ground(&self.map, &mut actor);
            let me = Footprint::of(&actor);
            if let Some(other) = self.actors.values().find(|o| {
                let other = Footprint::of(o);
                o.is_solid() && o.collisions && other.can_touch(&me) && other.overlaps(&me)
            }) {
                return Err(format!(
                    "Spawn failed because of collision at spawn position (with actor {})",
                    other.id
                ));
            }
        }
        let id = actor.id;
        if actor.outside_snapshot() {
            self.bump_static_version();
        }
        self.actors.insert(id, actor);
        self.record(|r, w| {
            r.add_actor(w, &w.actors[&id], tf);
            if parent != 0 {
                r.attach(id, parent);
            }
        });
        Ok(id)
    }

    /// A prop's box: its blueprint's, or the box of the prop whose mesh
    /// `mesh_path` names, scaled by `scale` (`static.prop.mesh`).
    fn prop_box(
        &mut self,
        bp: &Blueprint,
        desc: &ActorDescription,
    ) -> Result<(Vec3, Vec3), String> {
        let mesh = desc.attr("mesh_path").unwrap_or("");
        if bp.id == blueprints::STATIC_MESH && mesh.is_empty() {
            // AStaticMeshFactory refuses it (InvalidDescription).
            return Err(format!("{}: empty mesh_path; spawn refused", bp.id));
        }
        let scale = desc.attr_f32("scale").filter(|k| *k > 0.0).unwrap_or(1.0);
        let (centre, extent) = match blueprints::mesh_box(&self.blueprints, mesh) {
            Some(b) => b,
            None if bp.id == blueprints::STATIC_MESH => {
                if self.warned_meshes.insert(mesh.to_string()) {
                    eprintln!(
                        "mini-carla: warning: no box known for mesh '{mesh}'; \
                         {} is a 1 m cube",
                        bp.id
                    );
                }
                (bp.centre, bp.extent)
            }
            None => (bp.centre, bp.extent),
        };
        Ok((centre.scale(scale), extent.scale(scale)))
    }

    pub fn destroy(&mut self, id: ActorId) -> bool {
        match self.actors.get(&id) {
            Some(a) if !a.is_static() && !matches!(a.kind, Kind::Spectator) => {}
            _ => return false,
        }
        self.record(|r, _| r.del_actor(id));
        let gone = self.actors.remove(&id);
        if gone.as_ref().is_some_and(|a| a.outside_snapshot()) {
            self.bump_static_version();
        }
        if let Some(stream) = gone.and_then(|a| a.stream) {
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

    // --- traffic lights -----------------------------------------------------

    /// Sets a light's state; its elapsed time restarts when the state changes.
    pub fn set_light_state(&mut self, id: ActorId, state: u8) -> Result<(), String> {
        let t = self.light_mut(id)?;
        if t.state != state {
            t.state = state;
            t.elapsed = 0.0;
        }
        Ok(())
    }

    /// Sets a light's green, yellow or red time (static-actor data: clients refetch it).
    pub fn set_light_time(&mut self, id: ActorId, color: u8, seconds: f32) -> Result<(), String> {
        let t = self.light_mut(id)?;
        match color {
            TL_GREEN => t.green = seconds,
            TL_YELLOW => t.yellow = seconds,
            _ => t.red = seconds,
        }
        self.bump_static_version();
        Ok(())
    }

    fn start_group_phase(&mut self, g: usize, current: usize, phase: u8) {
        let phases = std::mem::take(&mut self.groups[g].phases);
        if !phases.is_empty() {
            let current = current % phases.len();
            let grp = &mut self.groups[g];
            grp.current = current;
            grp.phase = phase;
            grp.phase_time = 0.0;
            for (k, ids) in phases.iter().enumerate() {
                let state = match (k == current, phase) {
                    (true, 0) => TL_GREEN,
                    (true, 1) => TL_YELLOW,
                    _ => TL_RED,
                };
                for id in ids {
                    let _ = self.set_light_state(*id, state);
                }
            }
        }
        self.groups[g].phases = phases;
    }

    /// Tells clients the static actors changed (they refetch them).
    pub fn bump_static_version(&mut self) {
        self.static_version = (self.static_version % 0xFF_FFFF) + 1;
    }

    pub fn reset_group(&mut self, g: usize) {
        self.start_group_phase(g, 0, 0);
    }

    fn update_lights(&mut self, dt: f32) {
        if self.all_frozen {
            return;
        }
        for a in self.actors.values_mut() {
            if let Kind::TrafficLight(t) = &mut a.kind {
                if !t.frozen {
                    t.elapsed += dt;
                }
            }
        }
        for g in 0..self.groups.len() {
            let light = |w: &World, id: &ActorId| match &w.actors[id].kind {
                Kind::TrafficLight(t) => Some(t.clone()),
                _ => None,
            };
            let grp = &self.groups[g];
            if grp.phases.is_empty()
                || grp
                    .members
                    .iter()
                    .any(|id| light(self, id).is_some_and(|t| t.frozen))
            {
                continue;
            }
            let Some(t) = light(self, &grp.phases[grp.current][0]) else {
                continue;
            };
            let (current, phase) = (grp.current, grp.phase);
            let limit = match phase {
                0 => t.green,
                1 => t.yellow,
                _ => t.red,
            };
            self.groups[g].phase_time += dt;
            if self.groups[g].phase_time >= limit {
                if phase < 2 {
                    self.start_group_phase(g, current, phase + 1);
                } else {
                    self.start_group_phase(g, current + 1, 0);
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

    /// How often the asynchronous main loop ticks.
    pub fn period(&self) -> f64 {
        self.settings
            .fixed_delta_seconds
            .unwrap_or(0.05)
            .clamp(0.001, 1.0)
    }

    /// Advances the world one frame; its snapshot and sensor data go to the outbox.
    pub fn tick(&mut self) -> u64 {
        let dt = self.delta_seconds();
        self.last_dt = dt;
        self.last_tick = Instant::now();
        self.frame += 1;
        self.elapsed += dt;
        let dtf = dt as f32;
        self.update_lights(dtf);
        {
            let World {
                actors,
                map,
                rng,
                sidewalk_points,
                ..
            } = self;
            for a in actors.values_mut().filter(|a| a.parent == 0) {
                match a.kind {
                    Kind::Vehicle(_) => step_vehicle(map, a, dtf),
                    Kind::Walker(_) => step_walker(map, rng, sidewalk_points, a, dtf),
                    _ => {}
                }
            }
        }
        self.follow_parents();
        self.update_vehicle_context();
        self.collisions();
        self.run_sensors(dtf);
        self.record(|r, w| {
            if let Err(e) = r.frame(w, dt) {
                eprintln!("mini-carla: recorder: {}: {e}", r.path.display());
            }
        });
        let snapshot = self.snapshot(dt);
        self.outbox.push((EPISODE_STREAM, snapshot));
        self.map_changed = false;
        self.frame
    }

    /// Attached actors move with their parents.
    fn follow_parents(&mut self) {
        let attached: Vec<(ActorId, ActorId)> = self
            .actors
            .values()
            .filter(|a| a.parent != 0)
            .map(|a| (a.id, a.parent))
            .collect();
        for (id, parent) in attached {
            let Some(p) = self.actors.get(&parent) else {
                continue;
            };
            let (tf, vel, ang_vel, acc) = (p.tf, p.vel, p.ang_vel, p.acc);
            let a = self.actors.get_mut(&id).unwrap();
            a.tf = tf.compose(&a.relative);
            a.vel = vel;
            a.ang_vel = ang_vel;
            a.acc = acc;
        }
    }

    pub fn random_sidewalk_point(&mut self) -> Option<Vec3> {
        pick(&mut self.rng, &self.sidewalk_points)
    }

    /// Speed limit, traffic light and stop sign of each vehicle: the speed
    /// limit from the lane `snap_to_ground` found it on, the signals from
    /// their trigger boxes (`OpenDrive::approaches`), as on CARLA: a vehicle
    /// whose bounding box overlaps a traffic light's box is at that light;
    /// one that enters a stop sign's box reads a red light for
    /// `STOP_SIGN_HOLD` seconds, which the Traffic Manager treats as a stop
    /// before the junction.
    fn update_vehicle_context(&mut self) {
        let now = self.elapsed;
        let mut updates = Vec::new();
        for a in self.actors.values() {
            let Kind::Vehicle(v) = &a.kind else { continue };
            let limit = v
                .road
                .as_ref()
                .filter(|p| p.dist < 1.0)
                .and_then(|p| p.speed_limit_kmh);
            let yaw = a.tf.rotation.yaw as f64;
            let (s, c) = yaw.to_radians().sin_cos();
            let (bx, by, bz) = (
                a.bbox.location.x as f64,
                a.bbox.location.y as f64,
                a.bbox.location.z as f64,
            );
            let centre = (
                a.tf.location.x as f64 + bx * c - by * s,
                a.tf.location.y as f64 + bx * s + by * c,
                a.tf.location.z as f64 + bz,
            );
            let half = (
                a.bbox.extent.x as f64,
                a.bbox.extent.y as f64,
                a.bbox.extent.z as f64,
            );
            let reach = half.0.hypot(half.1);
            let in_box = |b: &Approach| {
                (b.centre.0 - centre.0).hypot(b.centre.1 - centre.1)
                    <= reach + b.half.0.hypot(b.half.1)
                    && b.overlaps(centre, yaw, half)
            };
            let light = self.light_boxes.iter().find_map(|(light, _, b)| {
                let Kind::TrafficLight(t) = &self.actors.get(light)?.kind else {
                    return None;
                };
                in_box(b).then_some((*light, t.state))
            });
            let stop = self
                .stop_boxes
                .iter()
                .find(|(_, b)| in_box(b))
                .map(|(k, _)| k);
            let stop_sign = match (stop, v.stop_sign) {
                // Still in the box it entered: the hold runs from the entry.
                (Some(k), Some((held, at))) if *k == held => Some((held, at)),
                (Some(k), _) => Some((*k, now)),
                // Out of it: forgotten once the hold is over.
                (None, Some((_, at))) if now - at >= STOP_SIGN_HOLD => None,
                (None, held) => held,
            };
            updates.push((a.id, limit, light, stop_sign));
        }
        for (id, limit, light, stop_sign) in updates {
            if let Ok(v) = self.vehicle_mut(id) {
                if let Some(l) = limit {
                    v.speed_limit = l as f32;
                }
                v.traffic_light = light;
                v.stop_sign = stop_sign;
            }
        }
    }

    /// New contacts between bodies (sweep and prune on x, then oriented boxes).
    fn collisions(&mut self) {
        let mut bodies: Vec<Footprint> = self
            .actors
            .values()
            .filter(|a| a.is_solid() && a.collisions)
            .map(Footprint::of)
            .collect();
        bodies.sort_by(|a, b| (a.c[0] - a.r).total_cmp(&(b.c[0] - b.r)));
        let walker: HashSet<ActorId> = self
            .actors
            .values()
            .filter(|a| matches!(a.kind, Kind::Walker(_)))
            .map(|a| a.id)
            .collect();
        let mut now = HashSet::new();
        for (i, a) in bodies.iter().enumerate() {
            for b in &bodies[i + 1..] {
                if b.c[0] - b.r > a.c[0] + a.r {
                    break;
                }
                if !a.can_touch(b) {
                    continue;
                }
                let pair = (a.id.min(b.id), a.id.max(b.id));
                // Contact once the boxes overlap as deep as CARLA's meshes
                // need to touch (a pair already in contact stays so while
                // the boxes overlap at all).
                let needed = if self.contacts.contains(&pair) {
                    0.0
                } else if walker.contains(&a.id) || walker.contains(&b.id) {
                    WALKER_CONTACT_DEPTH
                } else {
                    CONTACT_DEPTH
                };
                if a.depth(b) >= needed {
                    now.insert(pair);
                }
            }
        }
        let new: Vec<(ActorId, ActorId)> = now.difference(&self.contacts).copied().collect();
        let mut touching: Vec<(ActorId, ActorId)> = now.iter().copied().collect();
        touching.sort();
        self.contacts = now;
        let rel: Vec<Vec3> = new
            .iter()
            .map(|(x, y)| self.actors[x].vel.sub(&self.actors[y].vel))
            .collect();
        for (x, y) in touching {
            self.press(x, y);
        }
        for ((x, y), rel) in new.into_iter().zip(rel) {
            self.collision_event(x, y, rel);
            self.collision_event(y, x, rel.scale(-1.0));
        }
    }

    /// Two bodies in contact that close on each other go on as a perfectly
    /// inelastic crash leaves them: the vehicles at the pair's common
    /// velocity, which momentum keeps, so one pushes the other rather than
    /// drive through it.
    fn press(&mut self, x: ActorId, y: ActorId) {
        let (ax, ay) = (&self.actors[&x], &self.actors[&y]);
        let gap = ay.tf.location.sub(&ax.tf.location);
        let closing = ay.vel.sub(&ax.vel);
        if gap.x * closing.x + gap.y * closing.y >= 0.0 {
            return;
        }
        // A prop does not move: the other body stops against it.
        let common = if ax.is_prop() || ay.is_prop() {
            Vec3::ZERO
        } else {
            let (mx, my) = (body_mass(ax), body_mass(ay));
            ax.vel
                .scale(mx)
                .add(&ay.vel.scale(my))
                .scale(1.0 / (mx + my))
        };
        for id in [x, y] {
            let a = self.actors.get_mut(&id).unwrap();
            let fwd = a.tf.rotation.forward();
            if let Kind::Vehicle(v) = &mut a.kind {
                let speed = common.x * fwd.x + common.y * fwd.y;
                v.set_speed(speed);
                v.accel = 0.0;
                a.vel = fwd.scale(speed);
            }
        }
    }

    fn collision_event(&mut self, self_id: ActorId, other: ActorId, rel_vel: Vec3) {
        let me = &self.actors[&self_id];
        // A prop takes the impulse the body that hit it gives.
        let mass = if me.is_prop() {
            body_mass(&self.actors[&other])
        } else {
            body_mass(me)
        };
        let impulse = rel_vel.scale(-mass);
        let sensors: Vec<ActorId> = self
            .actors
            .values()
            .filter(|s| {
                s.parent == self_id
                    && matches!(&s.kind, Kind::Sensor(m) if m.kind == BpKind::Collision)
            })
            .map(|s| s.id)
            .collect();
        if !sensors.is_empty() {
            self.record(|r, w| r.collision(w, self_id, other));
        }
        for sid in sensors {
            let data = Value::Array(vec![
                self.actor_value(&self.actors[&self_id]),
                self.actor_value(&self.actors[&other]),
                impulse.to_value(),
            ]);
            self.publish_sensor(sid, &data);
        }
    }

    /// Queues a sensor message, if anyone can receive it.
    fn publish_sensor(&mut self, sensor: ActorId, data: &Value) {
        let a = &self.actors[&sensor];
        let (Some(stream), Kind::Sensor(m)) = (a.stream, &a.kind) else {
            return;
        };
        let Some(sensor_type) = m.kind.sensor_type() else {
            return;
        };
        if !self.streams.wanted(stream) {
            return;
        }
        let mut buf = sensor_header(sensor_type, self.frame, self.elapsed, &a.tf, 256);
        rmpv::encode::write_value(&mut buf, data).ok();
        self.outbox.push((stream, buf));
    }

    fn run_sensors(&mut self, dt: f32) {
        let mut due = Vec::new();
        for a in self.actors.values_mut() {
            let Kind::Sensor(m) = &mut a.kind else {
                continue;
            };
            m.since_last += dt;
            if m.kind.ticks() && m.since_last + 1e-6 >= m.tick {
                m.since_last = 0.0;
                due.push(a.id);
            }
        }
        for id in due {
            let a = &self.actors[&id];
            let Kind::Sensor(m) = &a.kind else { continue };
            let data = match m.kind {
                BpKind::Gnss => {
                    let l = a.tf.location;
                    let (lat, lon, alt) = self.map.geolocation(l.x as f64, l.y as f64, l.z as f64);
                    Value::Array(vec![d(lat), d(lon), d(alt)])
                }
                BpKind::Imu => {
                    let world_acc = a.acc.add(&Vec3::new(0.0, 0.0, self.imu_gravity));
                    let acc = a.tf.rotation.unrotate(&world_acc);
                    let gyro = a.tf.rotation.unrotate(&a.ang_vel.scale(PI / 180.0));
                    let compass = (a.tf.rotation.yaw.to_radians() + PI / 2.0).rem_euclid(2.0 * PI);
                    Value::Array(vec![acc.to_value(), gyro.to_value(), f(compass)])
                }
                BpKind::Obstacle => {
                    let origin = a.tf.location;
                    let dir = a.tf.rotation.forward();
                    let reach = m.distance + m.hit_radius;
                    let mut best: Option<(f32, ActorId)> = None;
                    for o in self.actors.values() {
                        if o.id == a.parent
                            || o.id == a.id
                            || !(o.is_body()
                                || ((o.is_static() || o.is_prop()) && !m.only_dynamics))
                        {
                            continue;
                        }
                        // Cheap reject before the ray-box test.
                        let to = o.tf.location.sub(&origin);
                        if to.len() > reach + o.bbox.extent.len() + o.bbox.location.len() {
                            continue;
                        }
                        if let Some(t) = ray_box(&origin, &dir, o, m.hit_radius) {
                            if t <= m.distance && best.is_none_or(|b| t < b.0) {
                                best = Some((t, o.id));
                            }
                        }
                    }
                    let Some((dist, other)) = best else { continue };
                    // The static background, if any, hides the nearest actor
                    // -- and every one beyond it -- when it stands before it.
                    if let Some(o) = &self.occlusion {
                        let end = origin
                            .add(&dir.scale(dist + 1.0 + crate::occlusion::END_CLEARANCE_M as f32));
                        if o.first_blocked(map_frame(&origin), map_frame(&end))
                            .is_some_and(|w| w < dist as f64)
                        {
                            continue;
                        }
                    }
                    let self_actor = if a.parent != 0 { a.parent } else { a.id };
                    Value::Array(vec![
                        self.actor_value(&self.actors[&self_actor]),
                        self.actor_value(&self.actors[&other]),
                        f(dist),
                    ])
                }
                _ => continue,
            };
            self.publish_sensor(id, &data);
        }
    }

    // --- world snapshot -----------------------------------------------------

    /// A whole (non-delta) episode state, as EpisodeStateSerializer lays it out.
    pub fn snapshot(&self, dt: f64) -> Message {
        self.snapshot_as(dt, legacy_snapshot())
    }

    /// `snapshot` in ue58-dev's layout, or with `legacy` CARLA 1.0's.
    fn snapshot_as(&self, dt: f64, legacy: bool) -> Message {
        let lights: Vec<(&Actor, &TrafficLightModel)> = if legacy {
            Vec::new()
        } else {
            self.actors
                .values()
                .filter_map(|a| match &a.kind {
                    Kind::TrafficLight(t) => Some((a, t)),
                    _ => None,
                })
                .collect()
        };
        let records: Vec<&Actor> = self
            .actors
            .values()
            .filter(|a| legacy || !a.outside_snapshot())
            .collect();
        let header = if legacy { 36 } else { 40 };
        let mut buf = sensor_header(
            SENSOR_WORLD_OBSERVER,
            self.frame,
            self.elapsed,
            &Transform::default(),
            header + 10 * lights.len() + ACTOR_STATE_SIZE * records.len(),
        );
        buf.extend_from_slice(&self.episode_id.to_le_bytes());
        buf.extend_from_slice(&self.start.elapsed().as_secs_f64().to_le_bytes());
        put_f32(&mut buf, dt as f32);
        buf.extend_from_slice(&[0u8; 12]); // map origin (3 x i32)
        let flags: u32 = if self.map_changed { 1 } else { 0 };
        if legacy {
            buf.extend_from_slice(&flags.to_le_bytes());
        } else {
            buf.extend_from_slice(&(flags | (self.static_version << 8)).to_le_bytes());
            buf.extend_from_slice(&(lights.len() as u32).to_le_bytes());
        }
        for (a, t) in &lights {
            buf.extend_from_slice(&a.id.to_le_bytes());
            put_f32(&mut buf, t.elapsed);
            buf.push((t.frozen || self.all_frozen) as u8);
            buf.push(t.state);
        }
        for a in records {
            let start = buf.len();
            buf.extend_from_slice(&a.id.to_le_bytes());
            buf.push(1); // rpc::ActorState::Active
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
                    } else if v.powertrain.is_some() {
                        // The automatic gearbox's (0 while it changes).
                        v.drive.gear
                    } else if c.reverse {
                        -1
                    } else if v.speed.abs() > 0.01 {
                        1
                    } else {
                        0
                    };
                    buf.extend_from_slice(&gear.to_le_bytes());
                    put_f32(&mut buf, v.speed_limit);
                    let (light, state) = v.reported_light(self.elapsed);
                    buf.push(state);
                    buf.push(v.traffic_light.is_some() as u8);
                    buf.extend_from_slice(&light.to_le_bytes());
                    if legacy {
                        buf.push(0); // rpc::VehicleFailureState::None
                    }
                    buf.push(v.open_doors);
                    buf.push(if v.wheels == 4 { 4 } else { 0 });
                }
                Kind::Walker(w) => {
                    put_vec(&mut buf, &w.control.direction);
                    put_f32(&mut buf, a.vel.len2d());
                    buf.push(w.control.jump as u8);
                }
                Kind::TrafficLight(t) => {
                    self.put_sign_id(&mut buf, t.signal);
                    put_f32(&mut buf, t.green);
                    put_f32(&mut buf, t.yellow);
                    put_f32(&mut buf, t.red);
                    put_f32(&mut buf, t.elapsed);
                    buf.extend_from_slice(&t.pole_index.to_le_bytes());
                    buf.push((t.frozen || self.all_frozen) as u8);
                    buf.push(t.state);
                }
                Kind::TrafficSign(signal) => self.put_sign_id(&mut buf, *signal),
                _ => {}
            }
            buf.resize(start + ACTOR_STATE_SIZE, 0);
        }
        buf
    }

    /// `char sign_id[32]`: the map signal's OpenDRIVE id, NUL-padded.
    fn put_sign_id(&self, buf: &mut Vec<u8>, signal: usize) {
        let mut id = [0u8; 32];
        let src = self.map.signals[signal].id.as_bytes();
        let n = src.len().min(31);
        id[..n].copy_from_slice(&src[..n]);
        buf.extend_from_slice(&id);
    }
}

impl VehicleModel {
    pub fn new(bp: &Blueprint) -> VehicleModel {
        let powertrain = Powertrain::of(&bp.id);
        let mut v = VehicleModel {
            control: VehicleControl::default(),
            ackermann: None,
            ackermann_settings: [0.15, 0.0, 0.25, 0.01, 0.0, 0.01],
            speed: 0.0,
            steer: 0.0,
            accel: 0.0,
            wheelbase: (bp.extent.x * 2.0 * 0.62).max(0.8),
            rear_axle: (bp.extent.x * 0.62).max(0.4),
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
            traffic_light: None,
            stop_sign: None,
            physics_control: None,
            wheels: bp.wheels,
            road: None,
            powertrain,
            drive: DriveState::default(),
            inputs: Inputs::default(),
            blueprint: Some(bp.id.clone()),
        };
        if let Some(p) = powertrain {
            v.mass = p.mass;
            if p.max_steer_deg > 0.0 {
                v.max_steer_deg = p.max_steer_deg;
            }
            if p.wheelbase > 0.0 {
                v.wheelbase = p.wheelbase;
                v.rear_axle = p.rear_axle.clamp(0.0, p.wheelbase);
            }
        }
        v
    }

    /// Its blueprint's physics control on CARLA 1.0, if known.
    pub fn carla_physics(&self) -> Option<&'static serde_json::Value> {
        self.blueprint
            .as_deref()
            .and_then(|id| crate::powertrain::carla_blueprints()["vehicles"].get(id))
    }

    /// Sets the speed along the heading, as a teleport of the velocity
    /// does: the gearbox and engine follow at once.
    pub fn set_speed(&mut self, speed: f32) {
        self.speed = speed;
        if let Some(p) = self.powertrain {
            self.drive = p.state_at(speed.abs());
        }
    }

    /// The traffic light a vehicle reports and its state: the light whose
    /// box it is in, else none, red for `STOP_SIGN_HOLD` seconds after it
    /// entered a stop sign's box and green otherwise (a CARLA vehicle's
    /// default).
    pub fn reported_light(&self, elapsed: f64) -> (ActorId, u8) {
        let stopping = self
            .stop_sign
            .is_some_and(|(_, at)| elapsed - at < STOP_SIGN_HOLD);
        self.traffic_light
            .unwrap_or((0, if stopping { TL_RED } else { TL_GREEN }))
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
        assert_eq!(snap.len(), 4 + 48 + 40 + lights * 10 + dynamic * 119);
        assert!(w.actors.contains_key(&id));
        assert!(lights > 0);
    }

    #[test]
    fn inputs_follow_chaos_rates() {
        // A full brake comes off in 0.1 s, the throttle comes on at 6/s, the
        // steering at 2.5/s: CARLA's two- to four-tick lag.
        let mut i = Inputs {
            brake: 1.0,
            ..Inputs::default()
        };
        let c = VehicleControl {
            throttle: 1.0,
            steer: 0.3,
            ..VehicleControl::default()
        };
        i.follow(&c, 0.05);
        assert!((i.brake - 0.5).abs() < 1e-6);
        assert!((i.throttle - 0.3).abs() < 1e-6);
        assert!((i.steer - 0.125).abs() < 1e-6);
        i.follow(&c, 0.05);
        i.follow(&c, 0.05);
        assert_eq!(i.brake, 0.0);
        assert!((i.throttle - 0.9).abs() < 1e-5);
        assert!((i.steer - 0.3).abs() < 1e-6);
        // Back to the centre at 5/s.
        i.follow(&VehicleControl::default(), 0.05);
        assert!((i.steer - 0.05).abs() < 1e-6);
    }

    #[test]
    fn legacy_snapshot_layout() {
        let mut w = world();
        let sp = w.spawn_points[0];
        let id = w.spawn(desc("vehicle.tesla.model3"), sp, 0).unwrap();
        w.tick();
        let snap = w.snapshot_as(0.05, true);
        // Every actor is a record, static ones included, after a 36-byte header.
        assert_eq!(snap.len(), 4 + 48 + 36 + w.actors.len() * 119);
        let records = &snap[4 + 48 + 36..];
        let record = |id: ActorId| {
            records
                .chunks(119)
                .find(|r| r[..4] == id.to_le_bytes())
                .unwrap()
        };
        // VehicleData: the failure state (None) sits between the traffic
        // light id and the doors (4 of them on a car).
        let v = record(id);
        let data = 4 + 1 + 24 + 36;
        assert_eq!(v[data + 19 + 4 + 1 + 1 + 4], 0);
        assert_eq!(v[data + 19 + 4 + 1 + 1 + 4 + 2], 4);
        // TrafficLightData: the OpenDRIVE id, then green/yellow/red/elapsed.
        let (light, t) = w
            .actors
            .values()
            .find_map(|a| match &a.kind {
                Kind::TrafficLight(t) => Some((a.id, t.clone())),
                _ => None,
            })
            .unwrap();
        let l = record(light);
        let sign = w.map.signals[t.signal].id.as_bytes();
        assert_eq!(&l[data..data + sign.len()], sign);
        assert_eq!(l[data + sign.len()], 0);
        let green = f32::from_le_bytes(l[data + 32..data + 36].try_into().unwrap());
        assert_eq!(green, t.green);
        assert_eq!(l[data + 32 + 16 + 4 + 1], t.state);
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
        let id = w.spawn(desc("vehicle.lincoln.mkz"), tf, 0).unwrap();
        if let Kind::Vehicle(v) = &mut w.actors.get_mut(&id).unwrap().kind {
            v.control.throttle = 0.7;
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

    /// A blueprint's description with these attributes set.
    fn desc_with(id: &str, attrs: &[(&str, &str)]) -> ActorDescription {
        let mut d = desc(id);
        for (k, v) in attrs {
            d.attributes.push(crate::msg::AttributeValue {
                id: k.to_string(),
                ty: crate::msg::attr_type::STRING,
                value: v.to_string(),
            });
        }
        d
    }

    const CONE: &str = "static.prop.constructioncone";

    /// A construction cone on the eastbound lane of GridTown's road at y = 1.75.
    fn cone_at(w: &mut World, x: f32) -> ActorId {
        let z = w.ground_z(x, 1.75, 1.0);
        let tf = Transform {
            location: Vec3::new(x, 1.75, z),
            rotation: Rotation::default(),
        };
        w.spawn(desc(CONE), tf, 0).unwrap()
    }

    #[test]
    fn a_prop_stays_where_it_is_put_with_its_box() {
        let mut w = world();
        let tf = Transform {
            location: Vec3::new(30.0, 1.75, 0.4),
            rotation: Rotation {
                yaw: 30.0,
                ..Default::default()
            },
        };
        let id = w.spawn(desc(CONE), tf, 0).unwrap();
        for _ in 0..5 {
            w.tick();
        }
        let a = &w.actors[&id];
        // No gravity, no ground snap: where the client put it.
        assert_eq!(a.tf.location, tf.location);
        assert_eq!(a.tf.rotation.yaw, 30.0);
        // The mesh's measured box: about 0.48 m wide, 0.71 m tall.
        assert!((a.bbox.extent.x - 0.239).abs() < 0.01, "{:?}", a.bbox);
        assert!((a.bbox.location.z - a.bbox.extent.z).abs() < 0.01);
        // /Game/Carla/Static/Dynamic/...: CityObjectLabel::Dynamic.
        assert_eq!(a.tags, vec![21]);
        // An actor of the episode (snapshot), not map furniture.
        assert!(!a.is_static());
        // Props spawn whatever they overlap (AlwaysSpawn).
        assert!(w.spawn(desc(CONE), tf, 0).is_ok());
        assert!(w.destroy(id));
        assert!(!w.actors.contains_key(&id));
    }

    #[test]
    fn a_vehicle_stops_at_a_prop_and_reports_the_collision() {
        let mut w = world();
        let cone = cone_at(&mut w, 45.0);
        let tf = Transform {
            location: Vec3::new(30.0, 1.75, 0.0),
            rotation: Rotation::default(),
        };
        let car = w.spawn(desc("vehicle.ue4.audi.tt"), tf, 0).unwrap();
        if let Kind::Vehicle(v) = &mut w.actors.get_mut(&car).unwrap().kind {
            v.control.throttle = 1.0;
        }
        let mut touched = false;
        for _ in 0..100 {
            w.tick();
            touched |= w.contacts.contains(&(cone.min(car), cone.max(car)));
        }
        assert!(touched);
        let (c, k) = (&w.actors[&car], &w.actors[&cone]);
        // Held at the cone, which has not moved.
        assert!(c.tf.location.x < k.tf.location.x, "{:?}", c.tf.location);
        assert!(vehicle(&w, car).speed.abs() < 0.5);
        assert_eq!(k.tf.location.x, 45.0);
        // A vehicle cannot be spawned into a prop.
        let mut on_cone = k.tf;
        on_cone.location.z = 0.0;
        assert!(w.spawn(desc("vehicle.ue4.audi.tt"), on_cone, 0).is_err());
    }

    #[test]
    fn a_vehicle_drives_over_low_debris() {
        let mut w = world();
        let z = w.ground_z(40.0, 1.75, 1.0);
        let tile = w
            .spawn(
                desc("static.prop.brokentile01"),
                Transform {
                    location: Vec3::new(40.0, 1.75, z),
                    rotation: Rotation::default(),
                },
                0,
            )
            .unwrap();
        let tf = Transform {
            location: Vec3::new(30.0, 1.75, 0.0),
            rotation: Rotation::default(),
        };
        let car = w.spawn(desc("vehicle.ue4.audi.tt"), tf, 0).unwrap();
        if let Kind::Vehicle(v) = &mut w.actors.get_mut(&car).unwrap().kind {
            v.control.throttle = 1.0;
        }
        for _ in 0..100 {
            w.tick();
            assert!(!w.contacts.contains(&(tile.min(car), tile.max(car))));
        }
        assert!(w.actors[&car].tf.location.x > 50.0);
    }

    #[test]
    fn the_obstacle_sensor_sees_a_prop() {
        let mut w = world();
        let cone = cone_at(&mut w, 36.0);
        let tf = Transform {
            location: Vec3::new(30.0, 1.75, 0.0),
            rotation: Rotation::default(),
        };
        let car = w.spawn(desc("vehicle.ue4.audi.tt"), tf, 0).unwrap();
        let sensor = w
            .spawn(
                desc_with("sensor.other.obstacle", &[("distance", "10")]),
                Transform::at(Vec3::new(0.0, 0.0, 0.5), 0.0),
                car,
            )
            .unwrap();
        let stream = w.actors[&sensor].stream.unwrap();
        w.streams
            .subscribe_local(stream, 1, std::sync::Arc::new(|_: &[u8]| {}));
        w.tick();
        let sent = w.take_outbox();
        assert!(
            sent.iter().any(|(s, _)| *s == stream),
            "no detection of {cone}"
        );
        w.destroy(cone);
        w.tick();
        assert!(!w.take_outbox().iter().any(|(s, _)| *s == stream));
    }

    #[test]
    fn a_pack_s_autoware_point_cloud_is_the_static_background() {
        let pack = std::env::temp_dir().join(format!("mc-bg-pack-{}", std::process::id()));
        let auto = pack.join("Content/HDMaps/Grid/autoware");
        std::fs::create_dir_all(&auto).unwrap();
        std::fs::create_dir_all(pack.join("Content/Config")).unwrap();
        std::fs::write(
            pack.join("Content/Grid.xodr"),
            crate::gridmap::generate(&Default::default()),
        )
        .unwrap();
        std::fs::write(
            pack.join("carla-pack.json"),
            r#"{"name": "GridPack", "maps": [{"name": "Grid", "xodr": "Grid.xodr"}]}"#,
        )
        .unwrap();
        let mut w = world();
        w.mount_pack(pack.to_str().unwrap()).unwrap();
        // A pack without an Autoware map: no background.
        w.load_map("Grid", true).unwrap();
        assert!(w.occlusion.is_none());
        std::fs::write(
            pack.join(crate::occlusion::ASSET_FILE),
            r#"{"schema": 1, "maps": {"Grid": {"formats": {"autoware": {"type": "directory",
               "path": "Content/HDMaps/Grid/autoware"}}}}}"#,
        )
        .unwrap();
        let mut pcd = b"VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n\
                        WIDTH 64\nHEIGHT 1\nPOINTS 64\nDATA binary\n"
            .to_vec();
        for i in 0..8 {
            for k in 0..8 {
                for v in [10.0f32 + 0.25 * i as f32, 0.0, 0.25 * k as f32] {
                    pcd.extend_from_slice(&v.to_le_bytes());
                }
            }
        }
        std::fs::write(auto.join("pointcloud_map.pcd"), pcd).unwrap();
        // The pack is read when it is mounted.
        let mut w = world();
        w.mount_pack(pack.to_str().unwrap()).unwrap();
        w.load_map("Grid", true).unwrap();
        assert!(w.occlusion.is_some());
        // Reloaded, the same background: not read again.
        let first = w.occlusion.clone().unwrap();
        w.load_map("Grid", true).unwrap();
        assert!(Arc::ptr_eq(&first, w.occlusion.as_ref().unwrap()));
        // GridTown, not a pack's map: none.
        w.load_map("GridTown", true).unwrap();
        assert!(w.occlusion.is_none());

        // Not mounted: an .xodr served from the pack's Autoware map
        // directory has it too, given as a path or linked into --maps-dir.
        let xodr = auto.join("Grid.xodr");
        std::fs::copy(pack.join("Content/Grid.xodr"), &xodr).unwrap();
        let mut w = world();
        w.load_map(xodr.to_str().unwrap(), true).unwrap();
        assert!(w.occlusion.is_some());
        let served = pack.with_extension("maps");
        std::fs::create_dir_all(&served).unwrap();
        #[cfg(unix)]
        {
            std::os::unix::fs::symlink(&xodr, served.join("Served.xodr")).unwrap();
            let mut w = World::new(Arc::new(Streams::default()), 2001, Some(served.clone()), 7);
            w.load_map("Served", true).unwrap();
            assert!(w.occlusion.is_some());
            // The one beside it, outside the Autoware map directory: none.
            std::fs::copy(&xodr, served.join("Plain.xodr")).unwrap();
            w.load_map("Plain", true).unwrap();
            assert!(w.occlusion.is_none());
        }
        // A file named as a map the simulator serves itself loads that map,
        // without the background.
        let grid = auto.join("GridTown.xodr");
        std::fs::copy(&xodr, &grid).unwrap();
        let mut w = world();
        w.load_map(grid.to_str().unwrap(), true).unwrap();
        assert_eq!(w.map_name, "Carla/Maps/GridTown");
        assert!(w.occlusion.is_none());
        std::fs::remove_dir_all(&served).ok();
        std::fs::remove_dir_all(&pack).ok();
    }

    #[test]
    fn the_obstacle_sensor_does_not_see_through_the_static_background() {
        let mut w = world();
        let cone = cone_at(&mut w, 36.0);
        let tf = Transform {
            location: Vec3::new(30.0, 1.75, 0.0),
            rotation: Rotation::default(),
        };
        let car = w.spawn(desc("vehicle.ue4.audi.tt"), tf, 0).unwrap();
        let sensor = w
            .spawn(
                desc_with("sensor.other.obstacle", &[("distance", "10")]),
                Transform::at(Vec3::new(0.0, 0.0, 0.5), 0.0),
                car,
            )
            .unwrap();
        let stream = w.actors[&sensor].stream.unwrap();
        w.streams
            .subscribe_local(stream, 1, std::sync::Arc::new(|_: &[u8]| {}));
        let ground = w.ground_z(34.0, 1.75, 0.0) as f64;
        // A wall across the lane at x = 34, between the car and the cone,
        // in the map frame (y flipped), on ground around it.
        let mut points = vec![];
        for i in 0..40 {
            for j in 0..40 {
                points.push([20.0 + i as f64, -20.0 + j as f64, ground]);
            }
        }
        for j in 0..80 {
            for k in 0..16 {
                points.push([
                    34.0,
                    -1.75 - 10.0 + j as f64 * 0.25,
                    ground + k as f64 * 0.25,
                ]);
            }
        }
        w.occlusion = Some(Arc::new(crate::occlusion::Occlusion::from_points(&points)));
        w.tick();
        assert!(
            !w.take_outbox().iter().any(|(s, _)| *s == stream),
            "{cone} seen through the wall"
        );
        w.occlusion = None;
        w.tick();
        assert!(w.take_outbox().iter().any(|(s, _)| *s == stream));
    }

    #[test]
    fn a_mesh_prop_takes_a_known_mesh_s_box_scaled() {
        let mut w = world();
        let at = Transform::default();
        assert!(w.spawn(desc(blueprints::STATIC_MESH), at, 0).is_err());
        let cone_mesh =
            "/Game/Carla/Static/Dynamic/Construction/SM_ConstructionCone.SM_ConstructionCone";
        let id = w
            .spawn(
                desc_with(
                    blueprints::STATIC_MESH,
                    &[("mesh_path", cone_mesh), ("scale", "2.0")],
                ),
                at,
                0,
            )
            .unwrap();
        let cone = w.spawn(desc(CONE), at, 0).unwrap();
        let (m, c) = (&w.actors[&id].bbox, &w.actors[&cone].bbox);
        assert!((m.extent.z - 2.0 * c.extent.z).abs() < 1e-5);
        assert!((m.location.z - 2.0 * c.location.z).abs() < 1e-5);
        assert_eq!(w.actors[&id].tags, vec![21]);
        let other = w
            .spawn(
                desc_with(
                    blueprints::STATIC_MESH,
                    &[("mesh_path", "/Game/X/Static/Building/SM_A.SM_A")],
                ),
                at,
                0,
            )
            .unwrap();
        assert_eq!(
            w.actors[&other].bbox.extent,
            blueprints::UNKNOWN_MESH_EXTENT
        );
        // Its root is Static (no mass): ue58-dev leaves it out of the
        // snapshot and lists it in get_static_actors; the prop blueprints'
        // roots are Movable.
        assert!(w.actors[&id].outside_snapshot());
        assert!(!w.actors[&cone].outside_snapshot());
        let version = w.static_version;
        assert!(w.destroy(id));
        assert_ne!(w.static_version, version);
        let heavy = w
            .spawn(
                desc_with(
                    blueprints::STATIC_MESH,
                    &[("mesh_path", cone_mesh), ("mass", "20")],
                ),
                at,
                0,
            )
            .unwrap();
        assert!(!w.actors[&heavy].outside_snapshot());
    }

    #[test]
    fn spawn_collision_and_rendering_errors() {
        let mut w = world();
        let sp = w.spawn_points[0];
        w.spawn(desc("vehicle.ue4.audi.tt"), sp, 0).unwrap();
        assert!(w
            .spawn(desc("vehicle.ue4.audi.tt"), sp, 0)
            .unwrap_err()
            .contains("collision"));
        assert!(w
            .spawn(desc("sensor.camera.rgb"), sp, 0)
            .unwrap_err()
            .contains("rendering"));
        assert!(w.spawn(desc("sensor.lidar.ray_cast"), sp, 0).is_err());
    }

    #[test]
    fn rendering_sensors_spawn_silently_when_warned() {
        let mut w = world();
        w.rendering_sensors = RenderingSensors::Warn;
        let sp = w.spawn_points[0];
        let car = w.spawn(desc("vehicle.ue4.audi.tt"), sp, 0).unwrap();
        let mut ids = vec![];
        for bp in [
            "sensor.camera.rgb",
            "sensor.lidar.ray_cast",
            "sensor.other.radar",
        ] {
            let id = w.spawn(desc(bp), Transform::default(), car).unwrap();
            let stream = w.actors[&id].stream.expect("a stream to listen on");
            w.streams.open_replayed(stream);
            ids.push(id);
        }
        w.take_outbox();
        for _ in 0..10 {
            w.tick();
        }
        let streams: Vec<u32> = ids.iter().map(|i| w.actors[i].stream.unwrap()).collect();
        assert!(w.take_outbox().iter().all(|(s, _)| !streams.contains(s)));
        for id in ids {
            assert!(w.destroy(id));
        }
        assert_eq!(
            "WARN".parse::<RenderingSensors>(),
            Ok(RenderingSensors::Warn)
        );
        assert_eq!(
            "error".parse::<RenderingSensors>(),
            Ok(RenderingSensors::Error)
        );
        assert!("maybe".parse::<RenderingSensors>().is_err());
    }

    #[test]
    fn an_actor_under_the_map_stays_there() {
        let mut w = world();
        let sp = w.spawn_points[0];
        let mut below = sp;
        below.location.z -= 500.0;
        let hidden = w.spawn(desc("vehicle.ue4.audi.tt"), below, 0).unwrap();
        assert_eq!(w.actors[&hidden].tf.location.z, below.location.z);
        // It does not take the spot above it.
        w.spawn(desc("vehicle.ue4.audi.tt"), sp, 0).unwrap();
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
        let id = w.spawn(desc("vehicle.ue4.audi.tt"), tf, 0).unwrap();
        w.tick();
        let Kind::Vehicle(v) = &w.actors[&id].kind else {
            panic!()
        };
        let (light, _) = v.traffic_light.expect("no traffic light");
        assert!(matches!(w.actors[&light].kind, Kind::TrafficLight(_)));
    }

    #[test]
    fn collision_sensor_and_walker_nav() {
        let mut w = world();
        let tf = Transform {
            location: Vec3::new(30.0, 1.75, 0.0),
            rotation: Rotation::default(),
        };
        let a = w.spawn(desc("vehicle.ue4.audi.tt"), tf, 0).unwrap();
        let mut tf2 = tf;
        tf2.location.x += 6.0;
        let b = w.spawn(desc("vehicle.ue4.audi.tt"), tf2, 0).unwrap();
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
                desc("walker.pedestrian.0015"),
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

    /// An Audi A2 (front 1.86 m ahead of its centre) heading east towards
    /// the centre junction, whose west edge is at x = 88, centre at `x`.
    fn approach(w: &mut World, x: f32) -> ActorId {
        let tf = Transform {
            location: Vec3::new(x, -100.0 + 1.75, 0.0),
            rotation: Rotation::default(),
        };
        let id = w.spawn(desc("vehicle.ue4.audi.tt"), tf, 0).unwrap();
        w.tick();
        id
    }

    fn vehicle(w: &World, id: ActorId) -> &VehicleModel {
        match &w.actors[&id].kind {
            Kind::Vehicle(v) => v,
            _ => panic!("not a vehicle"),
        }
    }

    #[test]
    fn traffic_light_box_lies_before_the_junction() {
        // CARLA's box: 4.5 m to 1.5 m before the lane's end at the junction
        // (x = 88), which the car's body (x +- 1.86) overlaps from x = 81.64.
        for (x, inside) in [(70.0, false), (81.0, false), (82.0, true), (86.0, true)] {
            let mut w = world();
            let id = approach(&mut w, x);
            assert_eq!(vehicle(&w, id).traffic_light.is_some(), inside, "x = {x}");
        }
    }

    #[test]
    fn stop_sign_reads_red_for_two_seconds() {
        let dir = std::env::temp_dir().join(format!("mini-carla-test-stop-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let xodr = dir.join("StopTown.xodr");
        // GridTown with every traffic light a stop sign.
        let xml = crate::gridmap::generate(&Default::default())
            .replace("type=\"1000001\"", "type=\"206\"")
            .replace("dynamic=\"yes\"", "dynamic=\"no\"");
        std::fs::write(&xodr, xml).unwrap();
        let mut w = World::new(Arc::new(Streams::default()), 2001, None, 7);
        w.load_map(xodr.to_str().unwrap(), true).unwrap();
        w.settings.fixed_delta_seconds = Some(0.05);
        let far = approach(&mut w, 60.0);
        assert_eq!(vehicle(&w, far).reported_light(w.elapsed), (0, TL_GREEN));
        let id = approach(&mut w, 83.0);
        let v = vehicle(&w, id);
        assert!(v.traffic_light.is_none() && v.stop_sign.is_some());
        assert_eq!(v.reported_light(w.elapsed), (0, TL_RED));
        for _ in 0..(STOP_SIGN_HOLD / 0.05) as usize + 1 {
            w.tick();
        }
        assert_eq!(vehicle(&w, id).reported_light(w.elapsed), (0, TL_GREEN));
        let _ = std::fs::remove_dir_all(&dir);
    }
}

#[cfg(test)]
mod pack_tests {
    use super::*;
    use crate::content::{Pack, PackMap};

    fn pack(name: &str, xodr: &std::path::Path) -> Pack {
        Pack {
            name: name.into(),
            version: "1".into(),
            base_release: String::new(),
            path: PathBuf::from(format!("/packs/{name}")),
            mounted: true,
            maps: vec![PackMap {
                name: "Town".into(),
                package: format!("/{name}/Maps/Town"),
                xodr: Some(xodr.to_path_buf()),
                autoware: None,
            }],
        }
    }

    #[test]
    fn a_qualified_package_picks_its_pack() {
        let dir =
            std::env::temp_dir().join(format!("mini-carla-test-qualified-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let xodr = dir.join("Town.xodr");
        std::fs::write(&xodr, crate::gridmap::generate(&Default::default())).unwrap();
        let mut w = World::new(Arc::new(Streams::default()), 2001, None, 7);
        w.packs = vec![pack("First", &xodr), pack("Second", &xodr)];
        assert_eq!(
            w.resolve_map("/Second/Maps/Town").unwrap().0,
            "Second/Maps/Town"
        );
        assert_eq!(
            w.resolve_map("Second/Maps/Town").unwrap().0,
            "Second/Maps/Town"
        );
        // A short name: the pack mounted first.
        assert_eq!(w.resolve_map("Town").unwrap().0, "First/Maps/Town");
        let _ = std::fs::remove_dir_all(&dir);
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
                        id: "vehicle.ue4.audi.tt".into(),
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
                    id: "walker.pedestrian.0015".into(),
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
                w.take_outbox();
            }
            let n = 400;
            let t0 = Instant::now();
            for _ in 0..n {
                w.tick();
                // What the server sends after each tick (nobody listens here).
                for (id, msg) in w.take_outbox() {
                    w.streams.publish(id, msg);
                }
            }
            let per = t0.elapsed().as_secs_f64() / n as f64;
            println!("{spawned} vehicles, {walkers} walkers: {:.3} ms/tick -> {:.0} ticks/s, {:.0}x real time at 0.05 s steps", per * 1e3, 1.0 / per, 0.05 / per);
        }
    }
}
