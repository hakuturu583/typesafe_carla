//! The blueprint library served by `get_actor_definitions`.

use crate::msg::{attr_type as at, b, list, s, u, Vec3};
use rmpv::Value;

#[derive(Clone, Debug)]
pub struct AttrDef {
    pub id: &'static str,
    pub ty: u8,
    pub value: String,
    pub recommended: Vec<String>,
    pub modifiable: bool,
}

impl AttrDef {
    fn to_value(&self) -> Value {
        Value::Array(vec![
            s(self.id),
            u(self.ty as u64),
            s(&self.value),
            list(&self.recommended, |x| s(x)),
            b(self.modifiable),
            b(false),
        ])
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BpKind {
    Vehicle,
    Walker,
    WalkerController,
    Collision,
    Obstacle,
    Gnss,
    Imu,
    LaneInvasion,
    /// Needs a renderer (cameras, lidars, radar): spawning it fails.
    Rendering,
}

impl BpKind {
    /// The sensor's serializer index in LibCarla's SensorRegistry, for the
    /// sensors that stream data from the server.
    pub fn sensor_type(self) -> Option<u64> {
        match self {
            BpKind::Collision => Some(0),
            BpKind::Gnss => Some(4),
            BpKind::Imu => Some(5),
            BpKind::Obstacle => Some(7),
            _ => None,
        }
    }
    /// Measurements (sent every sensor tick, the latest replayed to a late
    /// subscriber), as opposed to events (sent when they happen, live only).
    pub fn is_measurement(self) -> bool {
        matches!(self, BpKind::Gnss | BpKind::Imu)
    }
    /// Sends something every sensor tick (measurements and the obstacle
    /// detector); collisions come from the collision pass.
    pub fn ticks(self) -> bool {
        matches!(self, BpKind::Gnss | BpKind::Imu | BpKind::Obstacle)
    }
}

#[derive(Clone, Debug)]
pub struct Blueprint {
    pub id: String,
    pub tags: String,
    pub kind: BpKind,
    pub extent: Vec3,
    pub wheels: u32,
    pub base_type: &'static str,
    pub attrs: Vec<AttrDef>,
}

impl Blueprint {
    pub fn to_value(&self, uid: u32) -> Value {
        Value::Array(vec![
            u(uid as u64),
            s(&self.id),
            s(&self.tags),
            list(&self.attrs, |a| a.to_value()),
        ])
    }
    /// Semantic tag (CityObjectLabel) of the actor.
    pub fn semantic_tag(&self) -> u8 {
        match self.kind {
            BpKind::Vehicle => match self.base_type {
                "truck" => 15,
                "bus" => 16,
                "motorcycle" => 18,
                "bicycle" => 19,
                _ => 14,
            },
            BpKind::Walker => 12,
            _ => 0,
        }
    }
}

fn a(id: &'static str, ty: u8, value: &str, modifiable: bool) -> AttrDef {
    AttrDef {
        id,
        ty,
        value: value.to_string(),
        recommended: vec![],
        modifiable,
    }
}

fn rec(id: &'static str, ty: u8, values: &[&str]) -> AttrDef {
    AttrDef {
        id,
        ty,
        value: values[0].to_string(),
        recommended: values.iter().map(|x| x.to_string()).collect(),
        modifiable: true,
    }
}

const VEHICLES: &[(&str, f32, f32, f32, u32, &str, &str)] = &[
    // id, extent x, y, z, wheels, base_type, special_type
    ("vehicle.audi.a2", 1.86, 0.90, 0.77, 4, "car", ""),
    ("vehicle.audi.etron", 2.43, 1.04, 0.82, 4, "car", "electric"),
    ("vehicle.audi.tt", 2.09, 1.00, 0.69, 4, "car", ""),
    ("vehicle.bmw.grandtourer", 2.31, 1.12, 0.84, 4, "car", ""),
    ("vehicle.chevrolet.impala", 2.68, 1.01, 0.70, 4, "car", ""),
    ("vehicle.citroen.c3", 1.99, 0.93, 0.81, 4, "car", ""),
    (
        "vehicle.jeep.wrangler_rubicon",
        1.93,
        0.95,
        0.94,
        4,
        "car",
        "",
    ),
    ("vehicle.lincoln.mkz", 2.44, 1.06, 0.76, 4, "car", ""),
    ("vehicle.mercedes.coupe", 2.51, 1.08, 0.83, 4, "car", ""),
    ("vehicle.mini.cooper_s", 1.91, 0.96, 0.74, 4, "car", ""),
    ("vehicle.nissan.micra", 1.82, 0.93, 0.77, 4, "car", ""),
    ("vehicle.seat.leon", 2.10, 0.92, 0.74, 4, "car", ""),
    ("vehicle.dodge.charger_2020", 2.50, 1.05, 0.77, 4, "car", ""),
    (
        "vehicle.dodge.charger_police_2020",
        2.50,
        1.05,
        0.80,
        4,
        "car",
        "emergency",
    ),
    (
        "vehicle.ford.ambulance",
        3.18,
        1.19,
        1.20,
        4,
        "van",
        "emergency",
    ),
    ("vehicle.ford.crown", 2.68, 0.90, 0.80, 4, "car", ""),
    ("vehicle.lincoln.mkz_2020", 2.44, 1.06, 0.76, 4, "car", ""),
    (
        "vehicle.mercedes.coupe_2020",
        2.34,
        1.00,
        0.73,
        4,
        "car",
        "",
    ),
    ("vehicle.mini.cooper_s_2021", 2.27, 1.03, 0.92, 4, "car", ""),
    ("vehicle.nissan.patrol_2021", 2.78, 1.07, 1.04, 4, "car", ""),
    (
        "vehicle.tesla.model3",
        2.40,
        1.08,
        0.74,
        4,
        "car",
        "electric",
    ),
    (
        "vehicle.toyota.prius",
        2.26,
        1.00,
        0.76,
        4,
        "car",
        "electric",
    ),
    (
        "vehicle.carlamotors.carlacola",
        2.60,
        1.30,
        1.28,
        4,
        "truck",
        "",
    ),
    (
        "vehicle.carlamotors.european_hgv",
        4.70,
        1.40,
        1.90,
        4,
        "truck",
        "",
    ),
    (
        "vehicle.carlamotors.firetruck",
        4.23,
        1.40,
        1.95,
        4,
        "truck",
        "emergency",
    ),
    (
        "vehicle.mitsubishi.fusorosa",
        5.14,
        1.46,
        1.85,
        4,
        "bus",
        "",
    ),
    ("vehicle.volkswagen.t2_2021", 2.20, 0.89, 1.02, 4, "van", ""),
    (
        "vehicle.harley-davidson.low_rider",
        1.18,
        0.38,
        0.64,
        2,
        "motorcycle",
        "",
    ),
    ("vehicle.yamaha.yzf", 1.10, 0.43, 0.63, 2, "motorcycle", ""),
    ("vehicle.bh.crossbike", 0.74, 0.43, 0.54, 2, "bicycle", ""),
    (
        "vehicle.diamondback.century",
        0.82,
        0.19,
        0.54,
        2,
        "bicycle",
        "",
    ),
];

pub fn library() -> Vec<Blueprint> {
    let mut out = Vec::new();
    let colors = [
        "255,255,255",
        "0,0,0",
        "200,30,30",
        "30,30,200",
        "120,120,120",
    ];
    for &(id, ex, ey, ez, wheels, base, special) in VEHICLES {
        let generation = if id.contains("2020") || id.contains("2021") {
            "2"
        } else {
            "1"
        };
        out.push(Blueprint {
            id: id.to_string(),
            tags: id.replace("vehicle.", "").replace('.', ","),
            kind: BpKind::Vehicle,
            extent: Vec3::new(ex, ey, ez),
            wheels,
            base_type: base,
            attrs: vec![
                rec(
                    "role_name",
                    at::STRING,
                    &["autopilot", "scenario", "ego_vehicle"],
                ),
                rec("color", at::RGB, &colors),
                a("number_of_wheels", at::INT, &wheels.to_string(), false),
                a("generation", at::INT, generation, false),
                a("base_type", at::STRING, base, false),
                a("special_type", at::STRING, special, false),
                a("has_lights", at::BOOL, "true", false),
                a("has_dynamic_doors", at::BOOL, "false", false),
                a("object_type", at::STRING, "", false),
                rec("sticky_control", at::BOOL, &["true", "false"]),
                rec("terramechanics", at::BOOL, &["false", "true"]),
            ],
        });
    }
    for k in 1..=14 {
        let id = format!("walker.pedestrian.{k:04}");
        let child = k >= 13;
        let (r, h) = if child {
            (0.17, 0.62)
        } else {
            (0.20 + (k % 3) as f32 * 0.02, 0.93)
        };
        out.push(Blueprint {
            id: id.clone(),
            tags: format!("walker,pedestrian,{k:04}"),
            kind: BpKind::Walker,
            extent: Vec3::new(r, r, h),
            wheels: 0,
            base_type: "pedestrian",
            attrs: vec![
                rec("role_name", at::STRING, &["pedestrian"]),
                rec("is_invincible", at::BOOL, &["true", "false"]),
                rec("speed", at::FLOAT, &["1.3", "2.6"]),
                a("generation", at::INT, "2", false),
                a(
                    "gender",
                    at::STRING,
                    if k % 2 == 0 { "female" } else { "male" },
                    false,
                ),
                a(
                    "age",
                    at::STRING,
                    if child { "child" } else { "adult" },
                    false,
                ),
                a("can_use_wheelchair", at::BOOL, "false", false),
                rec("use_wheelchair", at::BOOL, &["false"]),
            ],
        });
    }
    out.push(Blueprint {
        id: "controller.ai.walker".into(),
        tags: "controller,ai,walker".into(),
        kind: BpKind::WalkerController,
        extent: Vec3::ZERO,
        wheels: 0,
        base_type: "",
        attrs: vec![rec("role_name", at::STRING, &["walker_controller"])],
    });
    let sensor = |id: &str, kind: BpKind, extra: Vec<AttrDef>| {
        let mut attrs = vec![
            rec("role_name", at::STRING, &["front"]),
            a("sensor_tick", at::FLOAT, "0.0", true),
        ];
        attrs.extend(extra);
        Blueprint {
            id: id.to_string(),
            tags: id.replace("sensor.", "").replace('.', ","),
            kind,
            extent: Vec3::ZERO,
            wheels: 0,
            base_type: "",
            attrs,
        }
    };
    out.push(sensor("sensor.other.collision", BpKind::Collision, vec![]));
    out.push(sensor(
        "sensor.other.lane_invasion",
        BpKind::LaneInvasion,
        vec![],
    ));
    out.push(sensor(
        "sensor.other.obstacle",
        BpKind::Obstacle,
        vec![
            a("distance", at::FLOAT, "5", true),
            a("hit_radius", at::FLOAT, "0.5", true),
            a("only_dynamics", at::BOOL, "false", true),
            a("debug_linetrace", at::BOOL, "false", true),
        ],
    ));
    let noise = |names: &[&'static str]| {
        names
            .iter()
            .map(|n| a(n, at::FLOAT, "0.0", true))
            .collect::<Vec<_>>()
    };
    let mut gnss = noise(&[
        "noise_alt_bias",
        "noise_alt_stddev",
        "noise_lat_bias",
        "noise_lat_stddev",
        "noise_lon_bias",
        "noise_lon_stddev",
    ]);
    gnss.push(a("noise_seed", at::INT, "0", true));
    out.push(sensor("sensor.other.gnss", BpKind::Gnss, gnss));
    let mut imu = noise(&[
        "noise_accel_stddev_x",
        "noise_accel_stddev_y",
        "noise_accel_stddev_z",
        "noise_gyro_bias_x",
        "noise_gyro_bias_y",
        "noise_gyro_bias_z",
        "noise_gyro_stddev_x",
        "noise_gyro_stddev_y",
        "noise_gyro_stddev_z",
    ]);
    imu.push(a("noise_seed", at::INT, "0", true));
    out.push(sensor("sensor.other.imu", BpKind::Imu, imu));
    let camera_attrs = || {
        vec![
            a("image_size_x", at::INT, "800", true),
            a("image_size_y", at::INT, "600", true),
            a("fov", at::FLOAT, "90.0", true),
        ]
    };
    for id in [
        "sensor.camera.rgb",
        "sensor.camera.depth",
        "sensor.camera.semantic_segmentation",
        "sensor.camera.instance_segmentation",
        "sensor.camera.normals",
        "sensor.camera.optical_flow",
        "sensor.camera.dvs",
    ] {
        out.push(sensor(id, BpKind::Rendering, camera_attrs()));
    }
    for id in [
        "sensor.lidar.ray_cast",
        "sensor.lidar.ray_cast_semantic",
        "sensor.other.radar",
    ] {
        out.push(sensor(
            id,
            BpKind::Rendering,
            vec![
                a("range", at::FLOAT, "100.0", true),
                a("channels", at::INT, "32", true),
                a("points_per_second", at::INT, "56000", true),
                a("rotation_frequency", at::FLOAT, "10.0", true),
                a("horizontal_fov", at::FLOAT, "30.0", true),
                a("vertical_fov", at::FLOAT, "30.0", true),
            ],
        ));
    }
    out
}
