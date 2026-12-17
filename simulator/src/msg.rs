//! MessagePack encodings of the LibCarla (ue58-dev) RPC types.
//!
//! LibCarla's types are `MSGPACK_DEFINE_ARRAY` structs: each one is a
//! msgpack array of its fields in declaration order. `float` goes out as
//! float32, `double` as float64, enums as integers, `std::optional<T>` as
//! `[false]` / `[true, value]`, `std::variant<Ts...>` as `[index, value]` and
//! `std::vector<unsigned char>` / `std::array<unsigned char, N>` as `bin`.

use rmpv::Value;

pub type ActorId = u32;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Vec3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl Vec3 {
    pub const ZERO: Vec3 = Vec3 {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };
    pub fn new(x: f32, y: f32, z: f32) -> Self {
        Vec3 { x, y, z }
    }
    pub fn len(&self) -> f32 {
        self.dot(self).sqrt()
    }
    pub fn dot(&self, o: &Vec3) -> f32 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }
    pub fn len2d(&self) -> f32 {
        (self.x * self.x + self.y * self.y).sqrt()
    }
    pub fn sub(&self, o: &Vec3) -> Vec3 {
        Vec3::new(self.x - o.x, self.y - o.y, self.z - o.z)
    }
    pub fn add(&self, o: &Vec3) -> Vec3 {
        Vec3::new(self.x + o.x, self.y + o.y, self.z + o.z)
    }
    pub fn scale(&self, k: f32) -> Vec3 {
        Vec3::new(self.x * k, self.y * k, self.z * k)
    }
    pub fn to_value(&self) -> Value {
        Value::Array(vec![f(self.x), f(self.y), f(self.z)])
    }
    pub fn from_value(v: &Value) -> Result<Self, String> {
        let a = arr(v, 3)?;
        Ok(Vec3::new(as_f32(&a[0])?, as_f32(&a[1])?, as_f32(&a[2])?))
    }
}

/// Degrees, as in CARLA.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Rotation {
    pub pitch: f32,
    pub yaw: f32,
    pub roll: f32,
}

impl Rotation {
    pub fn to_value(&self) -> Value {
        Value::Array(vec![f(self.pitch), f(self.yaw), f(self.roll)])
    }
    pub fn from_value(v: &Value) -> Result<Self, String> {
        let a = arr(v, 3)?;
        Ok(Rotation {
            pitch: as_f32(&a[0])?,
            yaw: as_f32(&a[1])?,
            roll: as_f32(&a[2])?,
        })
    }
    pub fn forward(&self) -> Vec3 {
        self.rotate(&Vec3::new(1.0, 0.0, 0.0))
    }
    pub fn right(&self) -> Vec3 {
        self.rotate(&Vec3::new(0.0, 1.0, 0.0))
    }
    /// Same as carla::geom::Rotation::RotateVector (UE's rotation matrix).
    pub fn rotate(&self, v: &Vec3) -> Vec3 {
        let (cy, sy) = (self.yaw.to_radians().cos(), self.yaw.to_radians().sin());
        let (cr, sr) = (self.roll.to_radians().cos(), self.roll.to_radians().sin());
        let (cp, sp) = (self.pitch.to_radians().cos(), self.pitch.to_radians().sin());
        Vec3::new(
            v.x * (cp * cy) + v.y * (cy * sp * sr - sy * cr) + v.z * (-cy * sp * cr - sy * sr),
            v.x * (cp * sy) + v.y * (sy * sp * sr + cy * cr) + v.z * (-sy * sp * cr + cy * sr),
            v.x * sp + v.y * (-cp * sr) + v.z * (cp * cr),
        )
    }
    /// Inverse of `rotate`.
    pub fn unrotate(&self, v: &Vec3) -> Vec3 {
        let (cy, sy) = (self.yaw.to_radians().cos(), self.yaw.to_radians().sin());
        let (cr, sr) = (self.roll.to_radians().cos(), self.roll.to_radians().sin());
        let (cp, sp) = (self.pitch.to_radians().cos(), self.pitch.to_radians().sin());
        // Transpose of the matrix above.
        Vec3::new(
            v.x * (cp * cy) + v.y * (cp * sy) + v.z * sp,
            v.x * (cy * sp * sr - sy * cr) + v.y * (sy * sp * sr + cy * cr) + v.z * (-cp * sr),
            v.x * (-cy * sp * cr - sy * sr) + v.y * (-sy * sp * cr + cy * sr) + v.z * (cp * cr),
        )
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Transform {
    pub location: Vec3,
    pub rotation: Rotation,
}

impl Transform {
    pub fn at(location: Vec3, yaw: f32) -> Self {
        Transform {
            location,
            rotation: Rotation {
                pitch: 0.0,
                yaw,
                roll: 0.0,
            },
        }
    }
    pub fn to_value(&self) -> Value {
        Value::Array(vec![self.location.to_value(), self.rotation.to_value()])
    }
    pub fn from_value(v: &Value) -> Result<Self, String> {
        let a = arr(v, 2)?;
        Ok(Transform {
            location: Vec3::from_value(&a[0])?,
            rotation: Rotation::from_value(&a[1])?,
        })
    }
    pub fn apply(&self, p: &Vec3) -> Vec3 {
        self.rotation.rotate(p).add(&self.location)
    }
    pub fn compose(&self, child: &Transform) -> Transform {
        // Good enough for attachments: rotations added component-wise.
        Transform {
            location: self.apply(&child.location),
            rotation: Rotation {
                pitch: self.rotation.pitch + child.rotation.pitch,
                yaw: self.rotation.yaw + child.rotation.yaw,
                roll: self.rotation.roll + child.rotation.roll,
            },
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BoundingBox {
    pub location: Vec3,
    pub extent: Vec3,
    pub rotation: Rotation,
}

impl BoundingBox {
    pub fn to_value(&self) -> Value {
        Value::Array(vec![
            self.location.to_value(),
            self.extent.to_value(),
            self.rotation.to_value(),
        ])
    }
}

// --- helpers -----------------------------------------------------------------

pub fn f(x: f32) -> Value {
    Value::F32(x)
}
pub fn d(x: f64) -> Value {
    Value::F64(x)
}
pub fn u(x: u64) -> Value {
    Value::from(x)
}
pub fn i(x: i64) -> Value {
    Value::from(x)
}
pub fn b(x: bool) -> Value {
    Value::Boolean(x)
}
pub fn s(x: &str) -> Value {
    Value::from(x)
}
pub fn bin(x: &[u8]) -> Value {
    Value::Binary(x.to_vec())
}
pub fn list<T, F: Fn(&T) -> Value>(items: &[T], f: F) -> Value {
    Value::Array(items.iter().map(f).collect())
}
pub fn optional(v: Option<Value>) -> Value {
    match v {
        Some(v) => Value::Array(vec![b(true), v]),
        None => Value::Array(vec![b(false)]),
    }
}

pub fn arr(v: &Value, min: usize) -> Result<&Vec<Value>, String> {
    match v {
        Value::Array(a) if a.len() >= min => Ok(a),
        _ => Err(format!(
            "expected an array of at least {min} items, got {v}"
        )),
    }
}
pub fn as_f64(v: &Value) -> Result<f64, String> {
    match v {
        Value::F32(x) => Ok(*x as f64),
        Value::F64(x) => Ok(*x),
        Value::Integer(n) => n.as_f64().ok_or_else(|| "bad integer".to_string()),
        _ => Err(format!("expected a number, got {v}")),
    }
}
pub fn as_f32(v: &Value) -> Result<f32, String> {
    as_f64(v).map(|x| x as f32)
}
pub fn as_u64(v: &Value) -> Result<u64, String> {
    match v {
        Value::Integer(n) => n
            .as_u64()
            .or_else(|| n.as_i64().map(|x| x as u64))
            .ok_or_else(|| "bad integer".into()),
        Value::Boolean(x) => Ok(*x as u64),
        _ => Err(format!("expected an integer, got {v}")),
    }
}
pub fn as_i64(v: &Value) -> Result<i64, String> {
    match v {
        Value::Integer(n) => n.as_i64().ok_or_else(|| "bad integer".into()),
        _ => Err(format!("expected an integer, got {v}")),
    }
}
pub fn as_bool(v: &Value) -> Result<bool, String> {
    match v {
        Value::Boolean(x) => Ok(*x),
        Value::Integer(n) => Ok(n.as_u64() != Some(0)),
        _ => Err(format!("expected a bool, got {v}")),
    }
}
pub fn as_str(v: &Value) -> Result<String, String> {
    match v {
        Value::String(x) => Ok(x.as_str().unwrap_or("").to_string()),
        Value::Binary(x) => Ok(String::from_utf8_lossy(x).to_string()),
        _ => Err(format!("expected a string, got {v}")),
    }
}
pub fn as_opt(v: &Value) -> Result<Option<&Value>, String> {
    let a = arr(v, 1)?;
    if as_bool(&a[0])? && a.len() >= 2 {
        Ok(Some(&a[1]))
    } else {
        Ok(None)
    }
}

// --- CARLA value types -------------------------------------------------------

pub mod attr_type {
    pub const BOOL: u8 = 0;
    pub const INT: u8 = 1;
    pub const FLOAT: u8 = 2;
    pub const STRING: u8 = 3;
    pub const RGB: u8 = 4;
}

#[derive(Clone, Debug)]
pub struct AttributeValue {
    pub id: String,
    pub ty: u8,
    pub value: String,
}

impl AttributeValue {
    pub fn to_value(&self) -> Value {
        Value::Array(vec![s(&self.id), u(self.ty as u64), s(&self.value)])
    }
    pub fn from_value(v: &Value) -> Result<Self, String> {
        let a = arr(v, 3)?;
        Ok(AttributeValue {
            id: as_str(&a[0])?,
            ty: as_u64(&a[1])? as u8,
            value: as_str(&a[2])?,
        })
    }
}

#[derive(Clone, Debug, Default)]
pub struct ActorDescription {
    pub uid: u32,
    pub id: String,
    pub attributes: Vec<AttributeValue>,
}

impl ActorDescription {
    /// A description with no attributes (map actors, tests).
    pub fn named(id: &str) -> Self {
        ActorDescription {
            uid: 0,
            id: id.to_string(),
            attributes: vec![],
        }
    }
    pub fn to_value(&self) -> Value {
        Value::Array(vec![
            u(self.uid as u64),
            s(&self.id),
            list(&self.attributes, |a| a.to_value()),
        ])
    }
    pub fn from_value(v: &Value) -> Result<Self, String> {
        let a = arr(v, 3)?;
        let attrs = arr(&a[2], 0)?
            .iter()
            .map(AttributeValue::from_value)
            .collect::<Result<_, _>>()?;
        Ok(ActorDescription {
            uid: as_u64(&a[0])? as u32,
            id: as_str(&a[1])?,
            attributes: attrs,
        })
    }
    pub fn attr(&self, id: &str) -> Option<&str> {
        self.attributes
            .iter()
            .find(|a| a.id == id)
            .map(|a| a.value.as_str())
    }
    pub fn attr_f32(&self, id: &str) -> Option<f32> {
        self.attr(id).and_then(|x| x.trim().parse().ok())
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct VehicleControl {
    pub throttle: f32,
    pub steer: f32,
    pub brake: f32,
    pub hand_brake: bool,
    pub reverse: bool,
    pub manual_gear_shift: bool,
    pub gear: i32,
}

impl VehicleControl {
    pub fn from_value(v: &Value) -> Result<Self, String> {
        let a = arr(v, 7)?;
        Ok(VehicleControl {
            throttle: as_f32(&a[0])?.clamp(0.0, 1.0),
            steer: as_f32(&a[1])?.clamp(-1.0, 1.0),
            brake: as_f32(&a[2])?.clamp(0.0, 1.0),
            hand_brake: as_bool(&a[3])?,
            reverse: as_bool(&a[4])?,
            manual_gear_shift: as_bool(&a[5])?,
            gear: as_i64(&a[6])? as i32,
        })
    }
}

#[derive(Clone, Copy, Debug, Default)]
#[allow(dead_code)] // steer_speed and jerk: no steering/jerk limits are modelled
pub struct AckermannControl {
    pub steer: f32,
    pub steer_speed: f32,
    pub speed: f32,
    pub acceleration: f32,
    pub jerk: f32,
}

impl AckermannControl {
    pub fn from_value(v: &Value) -> Result<Self, String> {
        let a = arr(v, 5)?;
        Ok(AckermannControl {
            steer: as_f32(&a[0])?,
            steer_speed: as_f32(&a[1])?,
            speed: as_f32(&a[2])?,
            acceleration: as_f32(&a[3])?,
            jerk: as_f32(&a[4])?,
        })
    }
}

#[derive(Clone, Copy, Debug)]
pub struct WalkerControl {
    pub direction: Vec3,
    pub speed: f32,
    pub jump: bool,
}

impl Default for WalkerControl {
    fn default() -> Self {
        WalkerControl {
            direction: Vec3::new(1.0, 0.0, 0.0),
            speed: 0.0,
            jump: false,
        }
    }
}

impl WalkerControl {
    pub fn from_value(v: &Value) -> Result<Self, String> {
        let a = arr(v, 3)?;
        Ok(WalkerControl {
            direction: Vec3::from_value(&a[0])?,
            speed: as_f32(&a[1])?,
            jump: as_bool(&a[2])?,
        })
    }
}

#[derive(Clone, Debug)]
pub struct EpisodeSettings {
    pub synchronous_mode: bool,
    pub no_rendering_mode: bool,
    pub fixed_delta_seconds: Option<f64>,
    pub substepping: bool,
    pub max_substep_delta_time: f64,
    pub max_substeps: i64,
    pub max_culling_distance: f32,
    pub deterministic_ragdolls: bool,
    pub tile_stream_distance: f32,
    pub actor_active_distance: f32,
    pub spectator_as_ego: bool,
    pub adjust_signs_height_to_ground: bool,
    pub deterministic_collisions: bool,
}

impl Default for EpisodeSettings {
    fn default() -> Self {
        EpisodeSettings {
            synchronous_mode: false,
            no_rendering_mode: true,
            fixed_delta_seconds: None,
            substepping: true,
            max_substep_delta_time: 0.01,
            max_substeps: 10,
            max_culling_distance: 0.0,
            deterministic_ragdolls: true,
            tile_stream_distance: 3000.0,
            actor_active_distance: 2000.0,
            spectator_as_ego: true,
            adjust_signs_height_to_ground: false,
            deterministic_collisions: false,
        }
    }
}

impl EpisodeSettings {
    pub fn to_value(&self) -> Value {
        Value::Array(vec![
            b(self.synchronous_mode),
            b(self.no_rendering_mode),
            optional(self.fixed_delta_seconds.map(d)),
            b(self.substepping),
            d(self.max_substep_delta_time),
            i(self.max_substeps),
            f(self.max_culling_distance),
            b(self.deterministic_ragdolls),
            f(self.tile_stream_distance),
            f(self.actor_active_distance),
            b(self.spectator_as_ego),
            b(self.adjust_signs_height_to_ground),
            b(self.deterministic_collisions),
        ])
    }
    pub fn from_value(v: &Value) -> Result<Self, String> {
        let a = arr(v, 11)?;
        let def = EpisodeSettings::default();
        let opt_bool =
            |k: usize, dflt: bool| a.get(k).map(as_bool).transpose().map(|x| x.unwrap_or(dflt));
        Ok(EpisodeSettings {
            synchronous_mode: as_bool(&a[0])?,
            // Nothing is rendered either way; keep what the client asked for.
            no_rendering_mode: as_bool(&a[1])?,
            fixed_delta_seconds: as_opt(&a[2])?.map(as_f64).transpose()?.filter(|x| *x > 0.0),
            substepping: as_bool(&a[3])?,
            max_substep_delta_time: as_f64(&a[4])?,
            max_substeps: as_i64(&a[5])?,
            max_culling_distance: as_f32(&a[6])?,
            deterministic_ragdolls: as_bool(&a[7])?,
            tile_stream_distance: as_f32(&a[8])?,
            actor_active_distance: as_f32(&a[9])?,
            spectator_as_ego: as_bool(&a[10])?,
            adjust_signs_height_to_ground: opt_bool(11, def.adjust_signs_height_to_ground)?,
            deterministic_collisions: opt_bool(12, def.deterministic_collisions)?,
        })
    }
}

/// `carla::rpc::WeatherParameters` (14 floats).
#[derive(Clone, Debug)]
pub struct Weather(pub Vec<f32>);

impl Default for Weather {
    fn default() -> Self {
        // ClearNoon
        Weather(vec![
            5.0, 0.0, 0.0, 10.0, -1.0, 45.0, 2.0, 0.75, 0.1, 0.0, 1.0, 0.03, 0.0331, 0.0,
        ])
    }
}

impl Weather {
    pub fn to_value(&self) -> Value {
        list(&self.0, |x| f(*x))
    }
    pub fn from_value(v: &Value) -> Result<Self, String> {
        let a = arr(v, 1)?;
        let mut w = Weather::default();
        for (k, x) in a.iter().enumerate().take(w.0.len()) {
            w.0[k] = as_f32(x)?;
        }
        Ok(w)
    }
}

/// `carla::rpc::Response<T>`: `[[1, value]]`, or `[[0, [message]]]` on error.
pub fn response_ok(v: Value) -> Value {
    Value::Array(vec![Value::Array(vec![u(1), v])])
}
pub fn response_err(msg: &str) -> Value {
    Value::Array(vec![Value::Array(vec![u(0), Value::Array(vec![s(msg)])])])
}
/// `carla::rpc::Response<void>`: `[[false]]` on success.
pub fn response_void_ok() -> Value {
    Value::Array(vec![optional(None)])
}
pub fn response_void_err(msg: &str) -> Value {
    Value::Array(vec![optional(Some(Value::Array(vec![s(msg)])))])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rotate_roundtrip() {
        let r = Rotation {
            pitch: 10.0,
            yaw: 33.0,
            roll: -5.0,
        };
        let v = Vec3::new(1.0, 2.0, 3.0);
        let w = r.unrotate(&r.rotate(&v));
        assert!((w.x - v.x).abs() < 1e-4 && (w.y - v.y).abs() < 1e-4 && (w.z - v.z).abs() < 1e-4);
        let fwd = Rotation {
            pitch: 0.0,
            yaw: 90.0,
            roll: 0.0,
        }
        .rotate(&Vec3::new(1.0, 0.0, 0.0));
        assert!((fwd.y - 1.0).abs() < 1e-5);
    }

    #[test]
    fn settings_roundtrip() {
        let st = EpisodeSettings {
            synchronous_mode: true,
            fixed_delta_seconds: Some(0.05),
            ..Default::default()
        };
        let back = EpisodeSettings::from_value(&st.to_value()).unwrap();
        assert!(back.synchronous_mode);
        assert_eq!(back.fixed_delta_seconds, Some(0.05));
    }
}
