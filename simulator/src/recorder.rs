//! CARLA's recorder (`ACarlaRecorder` and `CarlaRecorderQuery`, CARLA 1.0):
//! `client.start_recorder()` writes the episode, frame by frame, to a file in
//! CARLA's own format, and `show_recorder_file_info()`,
//! `show_recorder_collisions()` and `show_recorder_actors_blocked()` read
//! such a file back as CARLA's text. The files are CARLA's byte for byte in
//! layout, so CARLA's tools read mini-carla's files, and these queries read
//! files CARLA wrote.
//!
//! A file is a header (`CarlaRecorderInfo`: version 1, "CARLA_RECORDER", the
//! date, the map) and then packets: an id byte, a `u32` size and the data,
//! little endian, with no padding (every record is `#pragma pack(1)`). Each
//! frame is a `FrameStart` (id, duration, elapsed time), the frame's packets
//! in CARLA's order (`ACarlaRecorder::Write`) and a `FrameEnd`. A frame's
//! duration is written when the next frame starts, so the last one keeps -1.
//!
//! Units are Unreal's: locations, boxes and bones in centimetres, rotations
//! as `FQuat::Euler()` (roll, pitch, yaw in degrees), walker and bike speeds
//! in cm/s, and velocities in m/s and angular velocities in deg/s
//! (`AddActorKinematics`).
//!
//! What mini-carla has no counterpart for is left out: scene lights, and the
//! vehicles' physics control (`additional_data`), whose record is a raw
//! memory dump of LibCarla structs. Tyres report no rotation (as
//! `get_wheel_pitch_angle` does). The replayer is not implemented.

use crate::clock::Instant;
use crate::msg::*;
use crate::world::*;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::fs::File;
use std::io::{Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};

// CarlaRecorderPacketId
const FRAME_START: u8 = 0;
const FRAME_END: u8 = 1;
const EVENT_ADD: u8 = 2;
const EVENT_DEL: u8 = 3;
const EVENT_PARENT: u8 = 4;
const COLLISION: u8 = 5;
const POSITION: u8 = 6;
const STATE: u8 = 7;
const ANIM_VEHICLE: u8 = 8;
const ANIM_WALKER: u8 = 9;
const VEHICLE_LIGHT: u8 = 10;
const SCENE_LIGHT: u8 = 11;
const KINEMATICS: u8 = 12;
const BOUNDING_BOX: u8 = 13;
const PLATFORM_TIME: u8 = 14;
const TRAFFIC_LIGHT_TIME: u8 = 16;
const TRIGGER_VOLUME: u8 = 17;
const WALKER_BONES: u8 = 19;
const VISUAL_TIME: u8 = 20;
const ANIM_VEHICLE_WHEELS: u8 = 21;
const ANIM_BIKER: u8 = 22;
const VEHICLE_DOOR: u8 = 23;
const WEATHER: u8 = 24;

const MAGIC: &str = "CARLA_RECORDER";

// FCarlaActor::ActorType
const TYPE_OTHER: u8 = 0;
const TYPE_VEHICLE: u8 = 1;
const TYPE_WALKER: u8 = 2;
const TYPE_TRAFFIC_LIGHT: u8 = 3;
const TYPE_TRAFFIC_SIGN: u8 = 4;
const TYPE_SENSOR: u8 = 5;

/// The `FCarlaActor::ActorType` CARLA registers an actor of this kind as.
pub fn actor_type(kind: &Kind) -> u8 {
    match kind {
        Kind::Vehicle(_) => TYPE_VEHICLE,
        Kind::Walker(_) => TYPE_WALKER,
        Kind::TrafficLight(_) => TYPE_TRAFFIC_LIGHT,
        Kind::TrafficSign(_) => TYPE_TRAFFIC_SIGN,
        Kind::Sensor(_) => TYPE_SENSOR,
        Kind::Spectator | Kind::WalkerController | Kind::Prop { .. } => TYPE_OTHER,
    }
}

/// `GetRecorderFilename`: a name without a path separator (or drive colon)
/// goes in the recorder directory (CARLA's `Saved` folder).
pub fn recorder_path(dir: &Path, name: &str) -> PathBuf {
    if name.contains(['/', '\\', ':']) {
        PathBuf::from(name)
    } else {
        dir.join(name)
    }
}

// --- writing ---------------------------------------------------------------

fn put_u16(b: &mut Vec<u8>, x: u16) {
    b.extend_from_slice(&x.to_le_bytes());
}
fn put_u32(b: &mut Vec<u8>, x: u32) {
    b.extend_from_slice(&x.to_le_bytes());
}
fn put_i32(b: &mut Vec<u8>, x: i32) {
    b.extend_from_slice(&x.to_le_bytes());
}
fn put_u64(b: &mut Vec<u8>, x: u64) {
    b.extend_from_slice(&x.to_le_bytes());
}
fn put_f32(b: &mut Vec<u8>, x: f32) {
    b.extend_from_slice(&x.to_le_bytes());
}
fn put_f64(b: &mut Vec<u8>, x: f64) {
    b.extend_from_slice(&x.to_le_bytes());
}
fn put_bool(b: &mut Vec<u8>, x: bool) {
    b.push(x as u8);
}
/// `WriteFVector`: three doubles.
fn put_fvec(b: &mut Vec<u8>, v: [f64; 3]) {
    for x in v {
        put_f64(b, x);
    }
}
/// `WriteFString`: a `u16` length and the UTF-8 bytes.
fn put_str(b: &mut Vec<u8>, s: &str) {
    let bytes = &s.as_bytes()[..s.len().min(u16::MAX as usize)];
    put_u16(b, bytes.len() as u16);
    b.extend_from_slice(bytes);
}

/// A packet: its id, its size, and what `body` writes.
fn packet(b: &mut Vec<u8>, id: u8, body: impl FnOnce(&mut Vec<u8>)) {
    b.push(id);
    let at = b.len();
    put_u32(b, 0);
    body(b);
    let size = (b.len() - at - 4) as u32;
    b[at..at + 4].copy_from_slice(&size.to_le_bytes());
}

/// A packet of records: their count (`u16`) and each record.
fn records<T>(b: &mut Vec<u8>, id: u8, items: &[T], mut put: impl FnMut(&mut Vec<u8>, &T)) {
    packet(b, id, |b| {
        let n = items.len().min(u16::MAX as usize);
        put_u16(b, n as u16);
        for x in &items[..n] {
            put(b, x);
        }
    });
}

/// Metres to Unreal's centimetres.
fn cm(v: &Vec3) -> [f64; 3] {
    [v.x as f64 * 100.0, v.y as f64 * 100.0, v.z as f64 * 100.0]
}

/// An angle (degrees) as `FQuat::Euler` returns it: in (-180, 180].
fn wrap_deg(a: f32) -> f64 {
    let mut a = (a as f64) % 360.0;
    if a > 180.0 {
        a -= 360.0;
    } else if a <= -180.0 {
        a += 360.0;
    }
    // No negative zero.
    a + 0.0
}

/// `FTransform::GetRotation().Euler()`: roll, pitch, yaw.
fn euler(r: &Rotation) -> [f64; 3] {
    [wrap_deg(r.roll), wrap_deg(r.pitch), wrap_deg(r.yaw)]
}

struct EventAdd {
    id: ActorId,
    ty: u8,
    tf: Transform,
    desc: ActorDescription,
}

#[derive(Clone, Copy, PartialEq, Eq, Hash)]
struct Collision {
    id: u32,
    a: u32,
    b: u32,
    a_hero: bool,
    b_hero: bool,
}

type BoxRecord = (ActorId, [f64; 3], [f64; 3]);

/// A recording in progress (`ACarlaRecorder` while enabled).
pub struct Recorder {
    file: File,
    pub path: PathBuf,
    additional_data: bool,
    frame_id: u64,
    elapsed: f64,
    /// Where the last frame's duration goes once the next frame starts.
    pending_duration_at: Option<u64>,
    written: u64,
    first_tick: bool,
    started: Instant,
    next_collision_id: u32,
    adds: Vec<EventAdd>,
    dels: Vec<ActorId>,
    parents: Vec<(ActorId, ActorId)>,
    collisions: Vec<Collision>,
    doors: Vec<(ActorId, u8, bool)>,
    weathers: Vec<Vec<f32>>,
    boxes: Vec<BoxRecord>,
    triggers: Vec<BoxRecord>,
    light_times: Vec<(ActorId, f32, f32, f32)>,
}

impl Recorder {
    /// `ACarlaRecorder::Start`: the file's header, and every actor there is
    /// (`AddExistingActors`) to be written with the first frame.
    pub fn start(
        path: PathBuf,
        map: &str,
        additional_data: bool,
        w: &World,
    ) -> std::io::Result<Recorder> {
        let mut file = File::create(&path)?;
        let mut head = vec![];
        put_u16(&mut head, 1);
        put_str(&mut head, MAGIC);
        let date = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_secs() as i64)
            .unwrap_or(0);
        head.extend_from_slice(&date.to_le_bytes());
        put_str(&mut head, map);
        file.write_all(&head)?;
        let mut r = Recorder {
            file,
            path,
            additional_data,
            frame_id: 0,
            elapsed: 0.0,
            pending_duration_at: None,
            written: head.len() as u64,
            first_tick: true,
            started: Instant::now(),
            next_collision_id: 0,
            adds: vec![],
            dels: vec![],
            parents: vec![],
            collisions: vec![],
            doors: vec![],
            weathers: vec![],
            boxes: vec![],
            triggers: vec![],
            light_times: vec![],
        };
        for a in w.actors.values() {
            r.add_actor(w, a, a.tf);
            if let Kind::Vehicle(v) = &a.kind {
                // AddExistingDoors
                for door in 0..8u8 {
                    if v.open_doors & (1 << door) != 0 {
                        r.doors.push((a.id, door, true));
                    }
                }
            }
        }
        Ok(r)
    }

    /// `CreateRecorderEventAdd`: the actor's creation at `tf`, with (in
    /// additional data) its box, a light's times and a sign's trigger box.
    pub fn add_actor(&mut self, w: &World, a: &Actor, tf: Transform) {
        self.adds.push(EventAdd {
            id: a.id,
            ty: actor_type(&a.kind),
            tf,
            desc: a.desc.clone(),
        });
        if !self.additional_data {
            return;
        }
        if let Kind::TrafficLight(t) = &a.kind {
            self.light_times.push((a.id, t.green, t.yellow, t.red));
        }
        if a.is_static() {
            // Traffic lights are traffic signs in CARLA: their trigger box.
            if let Some(b) = w.trigger_box(a.id) {
                self.triggers.push((
                    a.id,
                    [b.centre.0 * 100.0, b.centre.1 * 100.0, b.centre.2 * 100.0],
                    [b.half.0 * 100.0, b.half.1 * 100.0, b.half.2 * 100.0],
                ));
            }
        } else {
            self.boxes
                .push((a.id, cm(&a.bbox.location), cm(&a.bbox.extent)));
        }
    }

    pub fn del_actor(&mut self, id: ActorId) {
        self.dels.push(id);
    }

    pub fn attach(&mut self, child: ActorId, parent: ActorId) {
        self.parents.push((child, parent));
    }

    pub fn door(&mut self, id: ActorId, door: u8, open: bool) {
        self.doors.push((id, door, open));
    }

    pub fn weather(&mut self, weather: &Weather) {
        self.weathers.push(weather.0.clone());
    }

    /// `AddCollision`: what a collision sensor on `a` saw it hit, once a
    /// frame for the pair.
    pub fn collision(&mut self, w: &World, a: ActorId, b: ActorId) {
        if self.collisions.iter().any(|c| c.a == a && c.b == b) {
            return;
        }
        let hero = |id: ActorId| {
            w.actors
                .get(&id)
                .is_some_and(|x| x.desc.attr("role_name") == Some("hero"))
        };
        let id = self.next_collision_id;
        self.next_collision_id += 1;
        self.collisions.push(Collision {
            id,
            a,
            b,
            a_hero: hero(a),
            b_hero: hero(b),
        });
    }

    /// `ACarlaRecorder::Ticking`: the frame that just ended (`dt` long).
    pub fn frame(&mut self, w: &World, dt: f64) -> std::io::Result<()> {
        // CarlaRecorderFrames::SetFrame
        let duration = if self.frame_id == 0 {
            self.elapsed = 0.0;
            0.0
        } else {
            self.elapsed += dt;
            dt
        };
        self.frame_id += 1;
        if self.first_tick {
            self.weather(&w.weather);
            self.first_tick = false;
        }

        let mut b = Vec::with_capacity(4096);
        packet(&mut b, FRAME_START, |b| {
            put_u64(b, self.frame_id);
            put_f64(b, -1.0);
            put_f64(b, self.elapsed);
        });
        let duration_at = self.written + 1 + 4 + 8;
        packet(&mut b, VISUAL_TIME, |b| put_f64(b, w.elapsed));

        records(&mut b, EVENT_ADD, &self.adds, |b, e| {
            put_u32(b, e.id);
            b.push(e.ty);
            put_fvec(b, cm(&e.tf.location));
            put_fvec(b, euler(&e.tf.rotation));
            put_u32(b, e.desc.uid);
            put_str(b, &e.desc.id);
            let attrs: Vec<&AttributeValue> = e
                .desc
                .attributes
                .iter()
                .filter(|x| !x.id.is_empty())
                .collect();
            put_u16(b, attrs.len() as u16);
            for x in attrs {
                b.push(x.ty);
                put_str(b, &x.id);
                put_str(b, &x.value);
            }
        });
        records(&mut b, EVENT_DEL, &self.dels, |b, id| put_u32(b, *id));
        records(&mut b, EVENT_PARENT, &self.parents, |b, (c, p)| {
            put_u32(b, *c);
            put_u32(b, *p);
        });
        records(&mut b, COLLISION, &self.collisions, |b, c| {
            put_u32(b, c.id);
            put_u32(b, c.a);
            put_u32(b, c.b);
            put_bool(b, c.a_hero);
            put_bool(b, c.b_hero);
        });
        records(&mut b, VEHICLE_DOOR, &self.doors, |b, (id, door, open)| {
            put_u32(b, *id);
            b.push(*door);
            put_bool(b, *open);
        });

        let moving: Vec<&Actor> = w
            .actors
            .values()
            .filter(|a| {
                matches!(
                    a.kind,
                    Kind::Spectator
                        | Kind::WalkerController
                        | Kind::Vehicle(_)
                        | Kind::Walker(_)
                        | Kind::Prop { .. }
                )
            })
            .collect();
        records(&mut b, POSITION, &moving, |b, a| {
            put_u32(b, a.id);
            put_fvec(b, cm(&a.tf.location));
            put_fvec(b, euler(&a.tf.rotation));
        });
        let lights: Vec<(ActorId, &TrafficLightModel)> = w
            .actors
            .values()
            .filter_map(|a| match &a.kind {
                Kind::TrafficLight(t) => Some((a.id, t)),
                _ => None,
            })
            .collect();
        records(&mut b, STATE, &lights, |b, (id, t)| {
            put_u32(b, *id);
            put_bool(b, t.frozen || w.all_frozen);
            put_f32(b, t.elapsed);
            b.push(t.state);
        });
        let vehicles: Vec<(ActorId, &VehicleModel)> = w
            .actors
            .values()
            .filter_map(|a| match &a.kind {
                Kind::Vehicle(v) => Some((a.id, v.as_ref())),
                _ => None,
            })
            .collect();
        let walkers: Vec<(&Actor, &WalkerModel)> = w
            .actors
            .values()
            .filter_map(|a| match &a.kind {
                Kind::Walker(m) => Some((a, m)),
                _ => None,
            })
            .collect();
        records(&mut b, ANIM_VEHICLE, &vehicles, |b, (id, v)| {
            put_u32(b, *id);
            put_f32(b, v.control.steer);
            put_f32(b, v.control.throttle);
            put_f32(b, v.control.brake);
            put_bool(b, v.control.hand_brake);
            put_i32(b, v.drive.gear);
        });
        records(&mut b, ANIM_WALKER, &walkers, |b, (a, m)| {
            put_u32(b, a.id);
            // FWalkerControl's speed: cm/s.
            put_f32(b, m.control.speed * 100.0);
        });
        records(&mut b, VEHICLE_LIGHT, &vehicles, |b, (id, v)| {
            put_u32(b, *id);
            put_u32(b, v.light_state);
        });
        records(&mut b, ANIM_VEHICLE_WHEELS, &vehicles, |b, (id, v)| {
            put_u32(b, *id);
            put_u32(b, v.wheels);
            for k in 0..v.wheels {
                // EVehicleWheelLocation: FL, FR, BL, BR; a bike's Front, Back.
                let front = if v.wheels == 2 { k == 0 } else { k <= 1 };
                b.push(k as u8);
                put_f32(b, if front { v.steer.to_degrees() } else { 0.0 });
                put_f32(b, 0.0);
            }
        });
        let bikes: Vec<&(ActorId, &VehicleModel)> =
            vehicles.iter().filter(|(_, v)| v.wheels == 2).collect();
        records(&mut b, ANIM_BIKER, &bikes, |b, (id, v)| {
            put_u32(b, *id);
            // Chaos's forward speed (cm/s) and engine speed over its maximum.
            put_f32(b, v.speed * 100.0);
            let max_rpm = v.powertrain.map(|p| p.max_rpm()).unwrap_or(0.0);
            put_f32(
                b,
                if max_rpm > 0.0 {
                    v.drive.rpm / max_rpm
                } else {
                    0.0
                },
            );
        });
        if !self.weathers.is_empty() {
            records(&mut b, WEATHER, &self.weathers, |b, x| {
                for k in 0..14 {
                    put_f32(b, x.get(k).copied().unwrap_or(0.0));
                }
            });
        }

        if self.additional_data {
            let bodies: Vec<&Actor> = w.actors.values().filter(|a| a.is_body()).collect();
            if !bodies.is_empty() {
                records(&mut b, KINEMATICS, &bodies, |b, a| {
                    put_u32(b, a.id);
                    put_fvec(b, [a.vel.x as f64, a.vel.y as f64, a.vel.z as f64]);
                    put_fvec(
                        b,
                        [a.ang_vel.x as f64, a.ang_vel.y as f64, a.ang_vel.z as f64],
                    );
                });
            }
            let put_box = |b: &mut Vec<u8>, (id, origin, extent): &BoxRecord| {
                put_u32(b, *id);
                put_fvec(b, *origin);
                put_fvec(b, *extent);
            };
            records(&mut b, BOUNDING_BOX, &self.boxes, put_box);
            if !self.triggers.is_empty() {
                records(&mut b, TRIGGER_VOLUME, &self.triggers, put_box);
            }
            let platform = self.started.elapsed().as_micros() as f64 / 1_000_000.0;
            packet(&mut b, PLATFORM_TIME, |b| put_f64(b, platform));
            if !self.light_times.is_empty() {
                records(
                    &mut b,
                    TRAFFIC_LIGHT_TIME,
                    &self.light_times,
                    |b, (id, g, y, r)| {
                        put_u32(b, *id);
                        put_f32(b, *g);
                        put_f32(b, *y);
                        put_f32(b, *r);
                    },
                );
            }
            records(&mut b, WALKER_BONES, &walkers, |b, (a, _)| {
                put_u32(b, a.id);
                let bones = crate::rpc::bones(a);
                put_u16(b, bones.len() as u16);
                for (name, t) in bones {
                    put_str(b, name);
                    put_fvec(b, cm(&t.location));
                    put_fvec(b, euler(&t.rotation));
                }
            });
        }
        packet(&mut b, FRAME_END, |_| {});

        if let Some(at) = self.pending_duration_at {
            self.file.seek(SeekFrom::Start(at))?;
            self.file.write_all(&duration.to_le_bytes())?;
            self.file.seek(SeekFrom::Start(self.written))?;
        }
        self.file.write_all(&b)?;
        self.pending_duration_at = Some(duration_at);
        self.written += b.len() as u64;

        self.adds.clear();
        self.dels.clear();
        self.parents.clear();
        self.collisions.clear();
        self.doors.clear();
        self.weathers.clear();
        self.boxes.clear();
        self.triggers.clear();
        self.light_times.clear();
        Ok(())
    }
}

// --- reading ---------------------------------------------------------------

/// The file read front to back as CARLA's `std::ifstream` reads it: reading
/// past the end yields zeros and stops the loops.
struct Reader {
    data: Vec<u8>,
    pos: usize,
    failed: bool,
}

impl Reader {
    fn take(&mut self, n: usize) -> &[u8] {
        static ZEROS: [u8; 8] = [0; 8];
        if self.pos + n > self.data.len() {
            self.pos = self.data.len();
            self.failed = true;
            return &ZEROS[..n.min(8)];
        }
        let s = &self.data[self.pos..self.pos + n];
        self.pos += n;
        s
    }
    fn ok(&self) -> bool {
        !self.failed
    }
    fn u8(&mut self) -> u8 {
        self.take(1)[0]
    }
    fn u16(&mut self) -> u16 {
        u16::from_le_bytes(self.take(2).try_into().unwrap())
    }
    fn u32(&mut self) -> u32 {
        u32::from_le_bytes(self.take(4).try_into().unwrap())
    }
    fn i32(&mut self) -> i32 {
        i32::from_le_bytes(self.take(4).try_into().unwrap())
    }
    fn u64(&mut self) -> u64 {
        u64::from_le_bytes(self.take(8).try_into().unwrap())
    }
    fn i64(&mut self) -> i64 {
        i64::from_le_bytes(self.take(8).try_into().unwrap())
    }
    fn f32(&mut self) -> f32 {
        f32::from_le_bytes(self.take(4).try_into().unwrap())
    }
    fn f64(&mut self) -> f64 {
        f64::from_le_bytes(self.take(8).try_into().unwrap())
    }
    fn bool(&mut self) -> bool {
        self.u8() != 0
    }
    fn fvec(&mut self) -> [f64; 3] {
        [self.f64(), self.f64(), self.f64()]
    }
    fn string(&mut self) -> String {
        let n = self.u16() as usize;
        if self.pos + n > self.data.len() {
            self.pos = self.data.len();
            self.failed = true;
            return String::new();
        }
        let s = String::from_utf8_lossy(&self.data[self.pos..self.pos + n]);
        self.pos += n;
        // FString stops at a NUL, as UTF8_TO_TCHAR of the buffer does.
        s.split('\0').next().unwrap_or("").to_string()
    }
    fn skip(&mut self, n: u32) {
        self.pos = self.pos.saturating_add(n as usize);
    }
    /// `ReadHeader`; `None` once the file is used up.
    fn header(&mut self) -> Option<(u8, u32)> {
        if self.pos >= self.data.len() || self.failed {
            return None;
        }
        let id = self.u8();
        let size = self.u32();
        if self.failed {
            return None;
        }
        Some((id, size))
    }
}

struct FrameRec {
    id: u64,
    duration: f64,
    elapsed: f64,
}

fn read_frame(r: &mut Reader) -> FrameRec {
    FrameRec {
        id: r.u64(),
        duration: r.f64(),
        elapsed: r.f64(),
    }
}

struct AddRec {
    id: u32,
    ty: u8,
    location: [f64; 3],
    desc_id: String,
    attributes: Vec<(String, String)>,
}

fn read_add(r: &mut Reader) -> AddRec {
    let id = r.u32();
    let ty = r.u8();
    let location = r.fvec();
    let _rotation = r.fvec();
    let _uid = r.u32();
    let desc_id = r.string();
    let n = r.u16();
    let mut attributes = vec![];
    for _ in 0..n {
        let _ty = r.u8();
        let k = r.string();
        let v = r.string();
        attributes.push((k, v));
    }
    AddRec {
        id,
        ty,
        location,
        desc_id,
        attributes,
    }
}

/// A double as `std::ostream` prints it by default (`%g`, 6 digits).
pub fn fmt_g(x: f64) -> String {
    if x.is_nan() {
        return if x.is_sign_negative() { "-nan" } else { "nan" }.into();
    }
    if x.is_infinite() {
        return if x < 0.0 { "-inf" } else { "inf" }.into();
    }
    if x == 0.0 {
        return if x.is_sign_negative() { "-0" } else { "0" }.into();
    }
    let sci = format!("{x:.5e}");
    let (mantissa, exp) = sci.split_once('e').unwrap();
    let exp: i32 = exp.parse().unwrap();
    if !(-4..6).contains(&exp) {
        let m = strip_zeros(mantissa);
        let sign = if exp < 0 { '-' } else { '+' };
        format!("{m}e{sign}{:02}", exp.abs())
    } else {
        strip_zeros(&format!("{x:.*}", (5 - exp) as usize))
    }
}

fn strip_zeros(s: &str) -> String {
    if s.contains('.') {
        s.trim_end_matches('0').trim_end_matches('.').to_string()
    } else {
        s.to_string()
    }
}

/// `strftime("%x %X")` of the local time, in the C locale.
fn local_date(t: i64) -> String {
    #[cfg(unix)]
    {
        #[repr(C)]
        struct Tm {
            sec: i32,
            min: i32,
            hour: i32,
            mday: i32,
            mon: i32,
            year: i32,
            wday: i32,
            yday: i32,
            isdst: i32,
            gmtoff: i64,
            zone: *const i8,
        }
        extern "C" {
            fn localtime_r(t: *const i64, tm: *mut Tm) -> *mut Tm;
        }
        let mut tm = std::mem::MaybeUninit::<Tm>::zeroed();
        // SAFETY: localtime_r fills the struct it is given and keeps no pointer to it.
        if !unsafe { localtime_r(&t, tm.as_mut_ptr()) }.is_null() {
            let tm = unsafe { tm.assume_init() };
            return format!(
                "{:02}/{:02}/{:02} {:02}:{:02}:{:02}",
                tm.mon + 1,
                tm.mday,
                tm.year % 100,
                tm.hour,
                tm.min,
                tm.sec
            );
        }
    }
    // UTC where the local time is not known.
    let days = t.div_euclid(86_400);
    let secs = t.rem_euclid(86_400);
    let (y, m, d) = civil_from_days(days);
    format!(
        "{:02}/{:02}/{:02} {:02}:{:02}:{:02}",
        m,
        d,
        y % 100,
        secs / 3600,
        secs / 60 % 60,
        secs % 60
    )
}

/// Days since 1970-01-01 to (year, month, day) (Howard Hinnant's algorithm).
fn civil_from_days(z: i64) -> (i64, i64, i64) {
    let z = z + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    (yoe + era * 400 + (m <= 2) as i64, m, d)
}

/// Opens a recording and checks its header (`CheckFileInfo`), writing the
/// header's lines to `out`; `None` when there is nothing more to read.
fn open(path: &Path, out: &mut String) -> Option<Reader> {
    let mut data = vec![];
    match File::open(path).and_then(|mut f| f.read_to_end(&mut data)) {
        Ok(_) => {}
        Err(_) => {
            out.push_str(&format!("File {} not found on server\n", path.display()));
            return None;
        }
    }
    let mut r = Reader {
        data,
        pos: 0,
        failed: false,
    };
    let version = r.u16();
    let magic = r.string();
    let date = r.i64();
    let map = r.string();
    if magic != MAGIC {
        out.push_str("File is not a CARLA recorder\n");
        return None;
    }
    out.push_str(&format!("Version: {version}\n"));
    out.push_str(&format!("Map: {map}\n"));
    out.push_str(&format!("Date: {}\n\n", local_date(date)));
    Some(r)
}

/// `carla::rpc::VehicleLightState`'s flags, in the order CARLA lists them.
const LIGHTS: [(u32, &str); 11] = [
    (1 << 0, "Position"),
    (1 << 1, "LowBeam"),
    (1 << 2, "HighBeam"),
    (1 << 3, "Brake"),
    (1 << 4, "RightBlinker"),
    (1 << 5, "LeftBlinker"),
    (1 << 6, "Reverse"),
    (1 << 8, "Interior"),
    (1 << 7, "Fog"),
    (1 << 9, "Special1"),
    (1 << 10, "Special2"),
];

/// `CarlaRecorderQuery::QueryInfo` (`show_recorder_file_info`).
pub fn query_info(path: &Path, show_all: bool) -> String {
    let mut out = String::new();
    let Some(mut r) = open(path, &mut out) else {
        return out;
    };
    let mut frame = FrameRec {
        id: 0,
        duration: 0.0,
        elapsed: 0.0,
    };
    let mut printed = false;
    fn print_frame(out: &mut String, f: &FrameRec, printed: &mut bool) {
        if !*printed {
            out.push_str(&format!("Frame {} at {} seconds\n", f.id, fmt_g(f.elapsed)));
            *printed = true;
        }
    }
    let g = fmt_g;
    let v3 = |v: [f64; 3]| format!("({}, {}, {})", g(v[0]), g(v[1]), g(v[2]));
    let mut last_id = None;
    while let Some((id, size)) = r.header() {
        last_id = Some(id);
        // A records packet: its count, and the frame line before any record.
        macro_rules! count {
            () => {{
                let n = r.u16();
                if n > 0 {
                    print_frame(&mut out, &frame, &mut printed);
                }
                n
            }};
        }
        match id {
            FRAME_START => {
                frame = read_frame(&mut r);
                printed = false;
                if show_all {
                    print_frame(&mut out, &frame, &mut printed);
                }
            }
            EVENT_ADD => {
                for _ in 0..count!() {
                    let e = read_add(&mut r);
                    out.push_str(&format!(
                        " Create {}: {} ({}) at ({}, {}, {})\n",
                        e.id,
                        e.desc_id,
                        e.ty,
                        g(e.location[0]),
                        g(e.location[1]),
                        g(e.location[2])
                    ));
                    for (k, v) in &e.attributes {
                        out.push_str(&format!("  {k} = {v}\n"));
                    }
                }
            }
            WEATHER => {
                let n = count!();
                out.push_str(&format!(" Weathers: {n}\n"));
                const NAMES: [&str; 14] = [
                    "Cloudiness",
                    "Precipitation",
                    "PrecipitationDeposits",
                    "WindIntensity",
                    "SunAzimuthAngle",
                    "SunAltitudeAngle",
                    "FogDensity",
                    "FogDistance",
                    "FogFalloff",
                    "Wetness",
                    "ScatteringIntensity",
                    "MieScatteringScale",
                    "RayleighScatteringScale",
                    "DustStorm",
                ];
                for _ in 0..n {
                    let parts: Vec<String> = NAMES
                        .iter()
                        .map(|k| format!("{k}: {}", g(r.f32() as f64)))
                        .collect();
                    out.push_str(&format!("  {}\n", parts.join(" ")));
                }
            }
            EVENT_DEL => {
                for _ in 0..count!() {
                    out.push_str(&format!(" Destroy {}\n", r.u32()));
                }
            }
            EVENT_PARENT => {
                for _ in 0..count!() {
                    let (c, p) = (r.u32(), r.u32());
                    out.push_str(&format!(" Parenting {c} with {p} (parent)\n"));
                }
            }
            COLLISION => {
                for _ in 0..count!() {
                    let (cid, a, b, ah, bh) = (r.u32(), r.u32(), r.u32(), r.bool(), r.bool());
                    out.push_str(&format!(" Collision id {cid} between {a}"));
                    if ah {
                        out.push_str(" (hero) ");
                    }
                    out.push_str(&format!(" with {b}"));
                    if bh {
                        out.push_str(" (hero) ");
                    }
                    out.push('\n');
                }
            }
            POSITION if show_all => {
                let n = count!();
                out.push_str(&format!(" Positions: {n}\n"));
                for _ in 0..n {
                    let (pid, loc, rot) = (r.u32(), r.fvec(), r.fvec());
                    out.push_str(&format!(
                        "  Id: {pid} Location: {} Rotation: {}\n",
                        v3(loc),
                        v3(rot)
                    ));
                }
            }
            STATE if show_all => {
                let n = count!();
                out.push_str(&format!(" State traffic lights: {n}\n"));
                for _ in 0..n {
                    let (lid, frozen, elapsed, state) = (r.u32(), r.bool(), r.f32(), r.u8());
                    out.push_str(&format!(
                        "  Id: {lid} state: {} frozen: {} elapsedTime: {}\n",
                        (0x30u8.wrapping_add(state)) as char,
                        frozen as u8,
                        g(elapsed as f64)
                    ));
                }
            }
            ANIM_VEHICLE if show_all => {
                let n = count!();
                out.push_str(&format!(" Vehicle animations: {n}\n"));
                for _ in 0..n {
                    let (vid, s, t, b, h, gear) =
                        (r.u32(), r.f32(), r.f32(), r.f32(), r.bool(), r.i32());
                    out.push_str(&format!(
                        "  Id: {vid} Steering: {} Throttle: {} Brake: {} Handbrake: {} Gear: {gear}\n",
                        g(s as f64),
                        g(t as f64),
                        g(b as f64),
                        h as u8
                    ));
                }
            }
            ANIM_VEHICLE_WHEELS if show_all => {
                let n = count!();
                out.push_str(&format!(" Vehicle wheel animations: {n}\n"));
                for _ in 0..n {
                    let vid = r.u32();
                    let wheels = r.u32();
                    out.push_str(&format!("  Id: {vid} Wheels: {wheels}\n"));
                    for _ in 0..wheels {
                        let (loc, s, rot) = (r.u8(), r.f32(), r.f32());
                        out.push_str(&format!(
                            "   Location: {loc} Steering: {} Tire rotation: {}\n",
                            g(s as f64),
                            g(rot as f64)
                        ));
                    }
                }
            }
            ANIM_WALKER if show_all => {
                let n = count!();
                out.push_str(&format!(" Walker animations: {n}\n"));
                for _ in 0..n {
                    let (wid, speed) = (r.u32(), r.f32());
                    out.push_str(&format!("  Id: {wid} speed: {}\n", g(speed as f64)));
                }
            }
            ANIM_BIKER if show_all => {
                let n = count!();
                out.push_str(&format!(" Biker animations: {n}\n"));
                for _ in 0..n {
                    let (bid, fwd, eng) = (r.u32(), r.f32(), r.f32());
                    out.push_str(&format!(
                        "  Id: {bid} Forward speed: {} Engine rotation: {}\n",
                        g(fwd as f64),
                        g(eng as f64)
                    ));
                }
            }
            VEHICLE_DOOR if show_all => {
                let n = count!();
                out.push_str(&format!(" Vehicle door animations: {n}\n"));
                for _ in 0..n {
                    let (vid, door, open) = (r.u32(), r.u8(), r.bool());
                    out.push_str(&format!("  Id: {vid}\n"));
                    out.push_str(if open {
                        "  Door opened: "
                    } else {
                        "  Door closed: "
                    });
                    let name = match door {
                        0 => " Front Left \n",
                        1 => " Front Right \n",
                        2 => " Rear Left \n",
                        3 => " Rear Right \n",
                        4 => " Hood \n",
                        5 => " Trunk \n",
                        6 => " All \n",
                        _ => "",
                    };
                    out.push_str(name);
                }
            }
            VEHICLE_LIGHT if show_all => {
                let n = count!();
                out.push_str(&format!(" Vehicle light animations: {n}\n"));
                for _ in 0..n {
                    let (vid, state) = (r.u32(), r.u32());
                    let on: Vec<&str> = LIGHTS
                        .iter()
                        .filter(|(bit, _)| state & bit != 0)
                        .map(|(_, name)| *name)
                        .collect();
                    let names = if on.is_empty() {
                        "None".to_string()
                    } else {
                        on.join(" ")
                    };
                    out.push_str(&format!("  Id: {vid} {names}\n"));
                }
            }
            SCENE_LIGHT if show_all => {
                let n = count!();
                out.push_str(&format!(" Scene light changes: {n}\n"));
                for _ in 0..n {
                    let lid = r.i32();
                    let intensity = r.f32();
                    let (cr, cg, cb, _ca) = (r.f32(), r.f32(), r.f32(), r.f32());
                    let on = r.bool();
                    let _ty = r.u8();
                    out.push_str(&format!(
                        "  Id: {lid} enabled: {} intensity: {} RGB_color: ({}, {}, {})\n",
                        if on { "True" } else { "False" },
                        g(intensity as f64),
                        g(cr as f64),
                        g(cg as f64),
                        g(cb as f64)
                    ));
                }
            }
            KINEMATICS if show_all => {
                let n = count!();
                out.push_str(&format!(" Dynamic actors: {n}\n"));
                for _ in 0..n {
                    let (kid, lin, ang) = (r.u32(), r.fvec(), r.fvec());
                    out.push_str(&format!(
                        "  Id: {kid} linear_velocity: {} angular_velocity: {}\n",
                        v3(lin),
                        v3(ang)
                    ));
                }
            }
            BOUNDING_BOX | TRIGGER_VOLUME if show_all => {
                let n = count!();
                let what = if id == BOUNDING_BOX {
                    "bounding boxes"
                } else {
                    "trigger volumes"
                };
                out.push_str(&format!(" Actor {what}: {n}\n"));
                for _ in 0..n {
                    let (bid, origin, ext) = (r.u32(), r.fvec(), r.fvec());
                    out.push_str(&format!(
                        "  Id: {bid} origin: {} extension: {}\n",
                        v3(origin),
                        v3(ext)
                    ));
                }
            }
            VISUAL_TIME | PLATFORM_TIME if show_all => {
                print_frame(&mut out, &frame, &mut printed);
                let t = r.f64();
                let what = if id == VISUAL_TIME {
                    "visual"
                } else {
                    "platform"
                };
                out.push_str(&format!(" Current {what} time: {}\n", g(t)));
            }
            TRAFFIC_LIGHT_TIME if show_all => {
                let n = count!();
                out.push_str(&format!(" Traffic Light time events: {n}\n"));
                for _ in 0..n {
                    let (lid, gt, yt, rt) = (r.u32(), r.f32(), r.f32(), r.f32());
                    out.push_str(&format!(
                        "  Id: {lid} green_time: {} yellow_time: {} red_time: {}\n",
                        g(gt as f64),
                        g(yt as f64),
                        g(rt as f64)
                    ));
                }
            }
            WALKER_BONES if show_all => {
                let n = count!();
                out.push_str(&format!(" Walkers Bones: {n}\n"));
                for _ in 0..n {
                    let wid = r.u32();
                    out.push_str(&format!("  Id: {wid}\n"));
                    for _ in 0..r.u16() {
                        let name = r.string();
                        let (loc, rot) = (r.fvec(), r.fvec());
                        out.push_str(&format!(
                            "     Bone: \"{name}\" relative: Loc({}, {}, {}) Rot({}, {}, {})\n",
                            g(loc[0]),
                            g(loc[1]),
                            g(loc[2]),
                            g(rot[0]),
                            g(rot[1]),
                            g(rot[2])
                        ));
                    }
                }
            }
            FRAME_END => out.push('\n'),
            // What is not shown, and the physics controls of CARLA's files.
            _ => r.skip(size),
        }
        if !r.ok() {
            break;
        }
    }
    // CARLA's loop reads one header past the end, which leaves the last
    // header's id in place: a file ending in a frame's end prints its blank
    // line twice.
    if r.ok() && last_id == Some(FRAME_END) {
        out.push('\n');
    }
    out.push_str(&format!("\nFrames: {}\n", frame.id));
    out.push_str(&format!("Duration: {} seconds\n", fmt_g(frame.elapsed)));
    out
}

/// `std::setw` padding: right aligned in `w` columns.
fn right(s: &str, w: usize) -> String {
    format!("{s:>w$}")
}
fn left(s: &str, w: usize) -> String {
    format!("{s:<w$}")
}

/// `CarlaRecorderQuery::QueryCollisions` (`show_recorder_collisions`):
/// collisions between actors of the categories given ('h' hero, 'v'
/// vehicle, 'w' walker, 't' traffic light, 'o' other, 'a' any), each listed
/// in the frame it starts.
pub fn query_collisions(path: &Path, cat1: u8, cat2: u8) -> String {
    let mut out = String::new();
    let Some(mut r) = open(path, &mut out) else {
        return out;
    };
    // Indexed by ActorType, as CARLA does: a traffic sign reads 'h' and a
    // sensor 'a'.
    const CATEGORIES: [u8; 6] = *b"ovwtha";
    let category = |ty: u8| CATEGORIES.get(ty as usize).copied().unwrap_or(b'o');
    let mut actors: HashMap<u32, (u8, String)> = HashMap::new();
    let mut old: HashSet<(u32, u32)> = HashSet::new();
    let mut new: HashSet<(u32, u32)> = HashSet::new();
    let mut frame = FrameRec {
        id: 0,
        duration: 0.0,
        elapsed: 0.0,
    };
    // The stream keeps `std::fixed` and precision 0 once a row is printed.
    let mut fixed = false;
    let mut last_added = 0u32;
    out.push_str(&format!(
        "{} {} {} {} {} {}\n",
        right("Time", 8),
        right("Types", 6),
        right("Id", 6),
        left("Actor 1", 35),
        right("Id", 6),
        left("Actor 2", 35)
    ));
    while let Some((id, size)) = r.header() {
        match id {
            FRAME_START => {
                frame = read_frame(&mut r);
                old = std::mem::take(&mut new);
            }
            EVENT_ADD => {
                for _ in 0..r.u16() {
                    let e = read_add(&mut r);
                    last_added = e.id;
                    actors.insert(e.id, (e.ty, e.desc_id));
                }
            }
            EVENT_DEL => {
                for _ in 0..r.u16() {
                    let _ = r.u32();
                    // CARLA forgets the last actor added, not the one destroyed.
                    actors.remove(&last_added);
                }
            }
            COLLISION => {
                for _ in 0..r.u16() {
                    let (_cid, a, b, ah, bh) = (r.u32(), r.u32(), r.u32(), r.bool(), r.bool());
                    let mut lookup = |x: u32| {
                        if x == u32::MAX {
                            b'o'
                        } else {
                            category(actors.entry(x).or_insert((0, String::new())).0)
                        }
                    };
                    let (t1, t2) = (lookup(a), lookup(b));
                    let matches = |cat: u8, ty: u8, hero: bool| {
                        cat == b'a' || cat == ty || (cat == b'h' && hero)
                    };
                    if matches(cat1, t1, ah) && matches(cat2, t2, bh) {
                        if !old.contains(&(a, b)) {
                            let name =
                                |x: u32| actors.get(&x).map(|e| e.1.clone()).unwrap_or_default();
                            out.push_str(&format!(
                                "{}   {} {}  {} {} {} {}\n",
                                right(&format!("{:.0}", frame.elapsed), 8),
                                t1 as char,
                                t2 as char,
                                right(&a.to_string(), 6),
                                left(&name(a), 35),
                                right(&b.to_string(), 6),
                                left(&name(b), 35)
                            ));
                            fixed = true;
                        }
                        new.insert((a, b));
                    }
                }
            }
            FRAME_END => {}
            _ => r.skip(size),
        }
        if !r.ok() {
            break;
        }
    }
    let _ = frame.duration;
    out.push_str(&format!("\nFrames: {}\n", frame.id));
    let elapsed = if fixed {
        format!("{:.0}", frame.elapsed)
    } else {
        fmt_g(frame.elapsed)
    };
    out.push_str(&format!("Duration: {elapsed} seconds\n"));
    out
}

/// `CarlaRecorderQuery::QueryBlocked` (`show_recorder_actors_blocked`):
/// actors that moved less than `min_distance` (cm) for at least `min_time`
/// seconds, longest first.
pub fn query_blocked(path: &Path, min_time: f64, min_distance: f64) -> String {
    let mut out = String::new();
    let Some(mut r) = open(path, &mut out) else {
        return out;
    };
    struct Info {
        id: String,
        last: [f64; 3],
        time: f64,
        duration: f64,
    }
    let blank = || Info {
        id: String::new(),
        last: [0.0; 3],
        time: 0.0,
        duration: 0.0,
    };
    let mut actors: BTreeMap<u32, Info> = BTreeMap::new();
    // Longest first; equal durations in the order found.
    let mut results: Vec<(f64, String)> = vec![];
    let row = |id: u32, a: &Info| {
        format!(
            "{} {} {} {}\n",
            right(&format!("{:.0}", a.time), 8),
            right(&id.to_string(), 6),
            left(&a.id, 35),
            right(&format!("{:.0}", a.duration), 10)
        )
    };
    let mut frame = FrameRec {
        id: 0,
        duration: 0.0,
        elapsed: 0.0,
    };
    let mut last_added = 0u32;
    out.push_str(&format!(
        "{} {} {} {}\n",
        right("Time", 8),
        right("Id", 6),
        left("Actor", 35),
        right("Duration", 10)
    ));
    while let Some((id, size)) = r.header() {
        match id {
            FRAME_START => frame = read_frame(&mut r),
            EVENT_ADD => {
                for _ in 0..r.u16() {
                    let e = read_add(&mut r);
                    last_added = e.id;
                    actors.insert(
                        e.id,
                        Info {
                            id: e.desc_id,
                            ..blank()
                        },
                    );
                }
            }
            EVENT_DEL => {
                for _ in 0..r.u16() {
                    let _ = r.u32();
                    // CARLA forgets the last actor added, not the one destroyed.
                    actors.remove(&last_added);
                }
            }
            POSITION => {
                for _ in 0..r.u16() {
                    let (pid, loc, _rot) = (r.u32(), r.fvec(), r.fvec());
                    let a = actors.entry(pid).or_insert_with(blank);
                    let d = ((a.last[0] - loc[0]).powi(2)
                        + (a.last[1] - loc[1]).powi(2)
                        + (a.last[2] - loc[2]).powi(2))
                    .sqrt();
                    if d < min_distance {
                        if a.duration == 0.0 {
                            a.time = frame.elapsed;
                        }
                        a.duration += frame.duration;
                    } else {
                        if a.duration >= min_time {
                            results.push((a.duration, row(pid, a)));
                        }
                        a.duration = 0.0;
                        a.last = loc;
                    }
                }
            }
            FRAME_END => {}
            _ => r.skip(size),
        }
        if !r.ok() {
            break;
        }
    }
    for (id, a) in &actors {
        if a.duration >= min_time {
            results.push((a.duration, row(*id, a)));
        }
    }
    results.sort_by(|x, y| y.0.total_cmp(&x.0));
    for (_, line) in results {
        out.push_str(&line);
    }
    out.push_str(&format!("\nFrames: {}\n", frame.id));
    out.push_str(&format!("Duration: {} seconds\n", fmt_g(frame.elapsed)));
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fmt_g_prints_as_ostream_does() {
        assert_eq!(fmt_g(0.0), "0");
        assert_eq!(fmt_g(0.05), "0.05");
        assert_eq!(fmt_g(1.0), "1");
        assert_eq!(fmt_g(-123.456789), "-123.457");
        assert_eq!(fmt_g(1234567.0), "1.23457e+06");
        assert_eq!(fmt_g(0.0001), "0.0001");
        assert_eq!(fmt_g(0.00001234), "1.234e-05");
        assert_eq!(fmt_g(999999.5), "1e+06");
        assert_eq!(fmt_g(0.1f32 as f64), "0.1");
    }

    fn world() -> World {
        let streams = std::sync::Arc::new(crate::stream::Streams::default());
        let mut w = World::new(streams, 2001, None, 7);
        w.load_map("GridTown", true).unwrap();
        w.settings.fixed_delta_seconds = Some(0.05);
        w.recorder_dir = std::env::temp_dir();
        w
    }

    fn desc(id: &str, role: &str) -> ActorDescription {
        ActorDescription {
            uid: 3,
            id: id.into(),
            attributes: vec![AttributeValue {
                id: "role_name".into(),
                ty: 3,
                value: role.into(),
            }],
        }
    }

    /// A crash recorded and read back: CARLA's packets, frames, events and
    /// collision, and the queries' text.
    #[test]
    fn records_a_crash_and_reads_it_back() {
        let mut w = world();
        let name = format!("mini-carla-recorder-{}.log", std::process::id());
        let path = w.start_recorder(&name, true);
        assert_eq!(PathBuf::from(&path), std::env::temp_dir().join(&name));
        let tf = Transform {
            location: Vec3::new(30.0, 1.75, 0.0),
            rotation: Rotation::default(),
        };
        let a = w.spawn(desc("vehicle.ue4.audi.tt", "hero"), tf, 0).unwrap();
        let mut tf2 = tf;
        tf2.location.x += 6.0;
        let b = w
            .spawn(desc("vehicle.ue4.audi.tt", "other"), tf2, 0)
            .unwrap();
        let s = w
            .spawn(
                desc("sensor.other.collision", "front"),
                Transform::default(),
                a,
            )
            .unwrap();
        if let Kind::Vehicle(v) = &mut w.actors.get_mut(&a).unwrap().kind {
            v.control.throttle = 1.0;
        }
        for _ in 0..60 {
            w.tick();
        }
        w.destroy(s);
        w.tick();
        w.recorder = None;

        let info = query_info(Path::new(&path), false);
        assert!(
            info.starts_with("Version: 1\nMap: GridTown\nDate: "),
            "{info}"
        );
        assert!(info.contains(&format!(
            " Create {a}: vehicle.ue4.audi.tt (1) at (3000, 175, "
        )));
        assert!(info.contains("  role_name = hero\n"));
        assert!(info.contains(&format!(" Parenting {s} with {a} (parent)\n")));
        assert!(info.contains(&format!(" Collision id 0 between {a} (hero)  with {b}\n")));
        assert!(info.contains(&format!(" Destroy {s}\n")));
        assert!(
            info.ends_with("\n\nFrames: 61\nDuration: 3 seconds\n"),
            "{info}"
        );

        let all = query_info(Path::new(&path), true);
        assert!(all.contains("Frame 2 at 0.05 seconds\n Current visual time: "));
        assert!(all.contains(" Vehicle animations: 2\n"));
        assert!(all.contains(&format!(
            "  Id: {a} Steering: 0 Throttle: 1 Brake: 0 Handbrake: 0 Gear: "
        )));
        assert!(all.contains(" Actor bounding boxes: "));
        assert!(all.contains(" Dynamic actors: 2\n"));

        let coll = query_collisions(Path::new(&path), b'h', b'v');
        let row = coll.lines().nth(5).unwrap();
        assert!(
            row.contains(&format!(
                "   v v  {a:>6} {:<35} {b:>6}",
                "vehicle.ue4.audi.tt"
            )),
            "{coll}"
        );
        assert!(query_collisions(Path::new(&path), b'w', b'a')
            .lines()
            .nth(5)
            .unwrap()
            .is_empty());

        // The spectator stands still all along. A frame's duration is the next
        // frame's, and the last frame's is -1, as in CARLA's files.
        let blocked = query_blocked(Path::new(&path), 1.0, 10.0);
        assert!(
            blocked.contains("       0      1 spectator                                    2\n"),
            "{blocked}"
        );
        std::fs::remove_file(&path).ok();
    }

    #[test]
    fn a_file_that_is_not_a_recording() {
        let path = std::env::temp_dir().join(format!("mini-carla-not-{}.log", std::process::id()));
        std::fs::write(&path, b"\x01\x00\x03\x00abc").unwrap();
        assert_eq!(query_info(&path, false), "File is not a CARLA recorder\n");
        std::fs::remove_file(&path).ok();
        assert!(query_info(&path, false).starts_with("File "));
    }

    #[test]
    fn civil_dates() {
        assert_eq!(civil_from_days(0), (1970, 1, 1));
        assert_eq!(civil_from_days(20_429), (2025, 12, 7));
    }

    #[test]
    fn paths_follow_get_recorder_filename() {
        let dir = Path::new("/saved");
        assert_eq!(recorder_path(dir, "a.log"), PathBuf::from("/saved/a.log"));
        assert_eq!(
            recorder_path(dir, "/tmp/a.log"),
            PathBuf::from("/tmp/a.log")
        );
        assert_eq!(recorder_path(dir, "sub/a.log"), PathBuf::from("sub/a.log"));
    }
}
