//! The blueprint library served by `get_actor_definitions`.

use crate::msg::{attr_type as at, b, list, s, u, Vec3};
use crate::powertrain::carla_blueprints;
use rmpv::Value;
use std::sync::atomic::{AtomicBool, Ordering};

/// Whether the library keeps the CARLA 0.9.x names beside CARLA UE5's own
/// (`--legacy-blueprints`). Without them it is CARLA 1.0's: clients that
/// pick a blueprint by its attributes (the first adult pedestrian, the
/// vehicle nearest a size) pick what they would on CARLA.
static LEGACY: AtomicBool = AtomicBool::new(false);

pub fn set_legacy(legacy: bool) {
    LEGACY.store(legacy, Ordering::Relaxed);
}

#[derive(Clone, Debug)]
pub struct AttrDef {
    pub id: String,
    pub ty: u8,
    pub value: String,
    pub recommended: Vec<String>,
    pub modifiable: bool,
}

impl AttrDef {
    fn to_value(&self) -> Value {
        Value::Array(vec![
            s(&self.id),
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
    /// A static prop (`static.prop.*`): a box that stays where it is put.
    Prop,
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
    /// The box's centre relative to the actor (m).
    pub centre: Vec3,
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
            BpKind::Prop => self
                .attrs
                .iter()
                .find(|a| a.id == "mesh_path")
                .map_or(0, |a| mesh_label(&a.value)),
            _ => 0,
        }
    }
}

fn a(id: &str, ty: u8, value: &str, modifiable: bool) -> AttrDef {
    AttrDef {
        id: id.to_string(),
        ty,
        value: value.to_string(),
        recommended: vec![],
        modifiable,
    }
}

fn rec(id: &str, ty: u8, values: &[&str]) -> AttrDef {
    AttrDef {
        id: id.to_string(),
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

/// The CARLA UE5 library's own vehicles (ue58-dev, CARLA 1.0; its
/// `Docs/bp_library.md`), beside the 0.9.x names above, which UE5 clients
/// still ask for: id, extent x, y, z (borrowed from the 0.9.x model of each),
/// wheels, base_type, special_type, generation.
/// id, extent x, y, z, wheels, base_type, special_type, generation.
type Ue5Vehicle = (
    &'static str,
    f32,
    f32,
    f32,
    u32,
    &'static str,
    &'static str,
    &'static str,
);

const UE5_VEHICLES: &[Ue5Vehicle] = &[
    (
        "vehicle.ambulance.ford",
        3.18,
        1.19,
        1.20,
        4,
        "truck",
        "emergency",
        "3",
    ),
    (
        "vehicle.carlacola.actors",
        2.60,
        1.30,
        1.28,
        4,
        "truck",
        "",
        "3",
    ),
    ("vehicle.dodge.charger", 2.50, 1.05, 0.77, 4, "car", "", "3"),
    (
        "vehicle.dodgecop.charger",
        2.50,
        1.05,
        0.80,
        4,
        "car",
        "emergency",
        "3",
    ),
    (
        "vehicle.firetruck.actors",
        4.23,
        1.40,
        1.95,
        4,
        "truck",
        "emergency",
        "3",
    ),
    (
        "vehicle.fuso.mitsubishi",
        5.14,
        1.46,
        1.85,
        4,
        "bus",
        "",
        "3",
    ),
    (
        "vehicle.gazelle.omafiets",
        0.92,
        0.16,
        0.54,
        2,
        "bicycle",
        "",
        "1",
    ),
    (
        "vehicle.kawasaki.ninja",
        1.02,
        0.40,
        0.63,
        2,
        "motorcycle",
        "",
        "1",
    ),
    ("vehicle.kia.niro", 2.25, 1.00, 0.80, 4, "car", "", "3"),
    ("vehicle.mini.cooper", 2.27, 1.03, 0.92, 4, "car", "", "3"),
    ("vehicle.nissan.patrol", 2.78, 1.07, 1.04, 4, "car", "", "3"),
    (
        "vehicle.sprinter.mercedes",
        2.96,
        1.00,
        1.28,
        4,
        "van",
        "",
        "3",
    ),
    ("vehicle.taxi.ford", 2.68, 0.94, 0.79, 4, "car", "taxi", "3"),
    ("vehicle.ue4.audi.tt", 2.09, 1.00, 0.69, 4, "car", "", "2"),
    (
        "vehicle.ue4.chevrolet.impala",
        2.68,
        1.01,
        0.70,
        4,
        "car",
        "",
        "2",
    ),
    (
        "vehicle.ue4.ford.crown",
        2.68,
        0.90,
        0.80,
        4,
        "car",
        "",
        "2",
    ),
    (
        "vehicle.ue4.ford.mustang",
        2.36,
        0.95,
        0.65,
        4,
        "car",
        "",
        "2",
    ),
    (
        "vehicle.ue4.mercedes.ccc",
        2.51,
        1.08,
        0.83,
        4,
        "car",
        "",
        "2",
    ),
    (
        "vehicle.vespa.zx125",
        0.90,
        0.43,
        0.62,
        2,
        "motorcycle",
        "",
        "1",
    ),
];

/// The CARLA UE5 library's pedestrians (0015-0052, no 0044): number, gender,
/// age, can_use_wheelchair.
const UE5_WALKERS: &[(u32, &str, &str, bool)] = &[
    (15, "female", "adult", true),
    (16, "female", "adult", true),
    (17, "female", "adult", false),
    (18, "female", "adult", false),
    (19, "female", "adult", false),
    (20, "female", "adult", false),
    (21, "female", "adult", false),
    (22, "female", "adult", false),
    (23, "female", "adult", false),
    (24, "female", "adult", false),
    (25, "male", "adult", true),
    (26, "male", "adult", true),
    (27, "male", "adult", false),
    (28, "male", "adult", true),
    (29, "male", "adult", true),
    (30, "male", "adult", false),
    (31, "male", "adult", false),
    (32, "female", "adult", false),
    (33, "female", "adult", false),
    (34, "male", "adult", false),
    (35, "male", "adult", false),
    (36, "male", "adult", false),
    (37, "male", "adult", false),
    (38, "male", "adult", false),
    (39, "female", "adult", false),
    (40, "female", "adult", false),
    (41, "female", "adult", false),
    (42, "female", "adult", false),
    (43, "female", "adult", false),
    (45, "male", "adult", false),
    (46, "male", "adult", false),
    (47, "male", "adult", false),
    (48, "male", "adult", false),
    (49, "female", "child", false),
    (50, "male", "child", false),
    (51, "female", "child", false),
    (52, "male", "child", false),
];

pub fn library() -> Vec<Blueprint> {
    library_with(LEGACY.load(Ordering::Relaxed))
}

/// The library, with the CARLA 0.9.x names or not.
fn library_with(legacy: bool) -> Vec<Blueprint> {
    let mut out = Vec::new();
    let colors = [
        "255,255,255",
        "0,0,0",
        "200,30,30",
        "30,30,200",
        "120,120,120",
    ];
    let old = VEHICLES
        .iter()
        .map(|&(id, ex, ey, ez, wheels, base, special)| {
            let generation = if id.contains("2020") || id.contains("2021") {
                "2"
            } else {
                "1"
            };
            (id, ex, ey, ez, wheels, base, special, generation)
        });
    for (id, ex, ey, ez, wheels, base, special, generation) in
        old.chain(UE5_VEHICLES.iter().copied())
    {
        out.push(Blueprint {
            id: id.to_string(),
            tags: id.replace("vehicle.", "").replace('.', ","),
            kind: BpKind::Vehicle,
            extent: Vec3::new(ex, ey, ez),
            centre: Vec3::new(0.0, 0.0, ez),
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
    let old = (1..=14u32).map(|k| {
        let gender = if k % 2 == 0 { "female" } else { "male" };
        (k, gender, if k >= 13 { "child" } else { "adult" }, false)
    });
    for (k, gender, age, wheelchair) in old.chain(UE5_WALKERS.iter().copied()) {
        let id = format!("walker.pedestrian.{k:04}");
        let child = age == "child";
        let speeds: &[&str] = if k <= 14 {
            &["1.3", "2.6"]
        } else if child {
            &["0.0", "1.1", "2.0"]
        } else {
            &["0.0", "1.7", "4.0"]
        };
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
            centre: Vec3::ZERO,
            wheels: 0,
            base_type: "pedestrian",
            attrs: vec![
                rec("role_name", at::STRING, &["pedestrian"]),
                rec("is_invincible", at::BOOL, &["true", "false"]),
                rec("speed", at::FLOAT, speeds),
                a("generation", at::INT, "2", false),
                a("gender", at::STRING, gender, false),
                a("age", at::STRING, age, false),
                a(
                    "can_use_wheelchair",
                    at::BOOL,
                    if wheelchair { "true" } else { "false" },
                    false,
                ),
                rec(
                    "use_wheelchair",
                    at::BOOL,
                    if wheelchair {
                        &["false", "true"]
                    } else {
                        &["false"]
                    },
                ),
            ],
        });
    }
    out.push(Blueprint {
        id: "controller.ai.walker".into(),
        tags: "controller,ai,walker".into(),
        kind: BpKind::WalkerController,
        extent: Vec3::ZERO,
        centre: Vec3::ZERO,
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
            centre: Vec3::ZERO,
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
    let noise = |names: &[&str]| {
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
    carla_boxes(&mut out);
    props(&mut out);
    if !legacy {
        out.retain(|bp| match bp.kind {
            BpKind::Vehicle | BpKind::Walker => is_carla_ue5(&bp.id),
            _ => true,
        });
    }
    out
}

/// Whether CARLA 1.0's library has a blueprint of this id.
fn is_carla_ue5(id: &str) -> bool {
    let data = carla_blueprints();
    data["vehicles"].get(id).is_some() || data["walkers"].get(id).is_some()
}

/// Gives the vehicles and pedestrians CARLA 1.0 has the boxes it reports.
fn carla_boxes(out: &mut [Blueprint]) {
    let data = carla_blueprints();
    let v3 = |j: &serde_json::Value| -> Option<Vec3> {
        let a = j.as_array()?;
        Some(Vec3::new(
            a.first()?.as_f64()? as f32,
            a.get(1)?.as_f64()? as f32,
            a.get(2)?.as_f64()? as f32,
        ))
    };
    for bp in out {
        let entry = match bp.kind {
            BpKind::Vehicle => data["vehicles"].get(&bp.id),
            BpKind::Walker => data["walkers"].get(&bp.id),
            _ => None,
        };
        let Some(entry) = entry else { continue };
        if let (Some(extent), Some(centre)) = (v3(&entry["extent"]), v3(&entry["centre"])) {
            bp.extent = extent;
            bp.centre = centre;
        }
    }
}

/// The generic mesh prop (`AStaticMeshFactory`): any mesh, by `mesh_path`.
pub const STATIC_MESH: &str = "static.prop.mesh";

/// The box of a mesh nobody measured (`static.prop.mesh` with a mesh that is
/// no prop's): a 1 m cube standing on the actor's origin.
pub const UNKNOWN_MESH_EXTENT: Vec3 = Vec3 {
    x: 0.5,
    y: 0.5,
    z: 0.5,
};

/// The attributes CARLA gives every actor definition (`FillIdAndTags`):
/// the role name and the ROS 2 names.
fn common_attrs(id: &str, roles: &[&str]) -> Vec<AttrDef> {
    vec![
        rec("role_name", at::STRING, roles),
        rec("ros_name", at::STRING, &[id]),
        rec("ros_topic_name", at::STRING, &[id]),
        rec("ros_frame_id", at::STRING, &[""]),
    ]
}

/// CARLA's props (`APropActorFactory`, from the content's
/// `Config/PropParameters.json`; `data/carla-1.0-blueprints.json`'s `props`,
/// written by `tools/carla_props_from_content.py` with each mesh's bounds),
/// as `UActorBlueprintFunctionLibrary::MakePropDefinition` defines them, and
/// `static.prop.mesh` (`AStaticMeshFactory`).
fn props(out: &mut Vec<Blueprint>) {
    let data = carla_blueprints();
    let Some(props) = data["props"].as_object() else {
        return;
    };
    let v3 = |j: &serde_json::Value| -> Vec3 {
        let k = |i: usize| j[i].as_f64().unwrap_or(0.0) as f32;
        Vec3::new(k(0), k(1), k(2))
    };
    let text = |j: &serde_json::Value| j.as_str().unwrap_or("").to_string();
    for (id, p) in props {
        let mesh = text(&p["mesh_path"]);
        let mut attrs = common_attrs(id, &["prop"]);
        attrs.extend([
            rec("mesh_path", at::STRING, &[&mesh]),
            a("size", at::STRING, &text(&p["size"]), false),
            a("base_type", at::STRING, &text(&p["base_type"]), false),
            a("subtype", at::STRING, &text(&p["subtype"]), false),
        ]);
        out.push(Blueprint {
            id: id.clone(),
            tags: id.replace('.', ","),
            kind: BpKind::Prop,
            extent: v3(&p["extent"]),
            centre: v3(&p["centre"]),
            wheels: 0,
            base_type: "",
            attrs,
        });
    }
    let mut attrs = common_attrs(STATIC_MESH, &["default"]);
    attrs.extend([
        rec("mesh_path", at::STRING, &[""]),
        // CARLA recommends "" (no mass: no physics) and "1.0f"; these are
        // the same as numbers a client can read.
        rec("mass", at::FLOAT, &["0.0"]),
        rec("scale", at::FLOAT, &["1.0"]),
    ]);
    out.push(Blueprint {
        id: STATIC_MESH.into(),
        tags: "static,prop,mesh".into(),
        kind: BpKind::Prop,
        extent: UNKNOWN_MESH_EXTENT,
        centre: Vec3::new(0.0, 0.0, UNKNOWN_MESH_EXTENT.z),
        wheels: 0,
        base_type: "",
        attrs,
    });
}

/// The box (centre, extent) of the prop whose mesh this is, if any.
pub fn mesh_box(library: &[Blueprint], mesh_path: &str) -> Option<(Vec3, Vec3)> {
    library
        .iter()
        .filter(|b| b.kind == BpKind::Prop && b.id != STATIC_MESH)
        .find(|b| {
            b.attrs
                .iter()
                .any(|a| a.id == "mesh_path" && a.value == mesh_path)
        })
        .map(|b| (b.centre, b.extent))
}

/// `ATagger::GetLabelByFolderName`: the CityObjectLabel a content folder names.
fn folder_label(folder: &str) -> u8 {
    match folder {
        "Road" => 1,
        "SideWalk" => 2,
        "Building" => 3,
        "Wall" => 4,
        "Fence" => 5,
        "Pole" => 6,
        "TrafficLight" => 7,
        "TrafficSign" => 8,
        "Vegetation" | "Bush" => 9,
        "Terrain" => 10,
        "Sky" => 11,
        "Pedestrian" => 12,
        "Rider" => 13,
        "Car" => 14,
        "Truck" => 15,
        "Bus" => 16,
        "Train" => 17,
        "Motorcycle" => 18,
        "Bicycle" => 19,
        "Static" => 20,
        "Dynamic" => 21,
        "Other" => 22,
        "Water" => 23,
        "RoadLine" => 24,
        "Ground" => 25,
        "Bridge" => 26,
        "RailTrack" => 27,
        "GuardRail" => 28,
        "Rock" | "Stone" => 29,
        _ => 0,
    }
}

/// `ATagger::GetLabelByPath` (ue58-dev): a mesh's semantic tag from its
/// folder, `/Game/Carla/Static/<Label>/...` (the folder after the first
/// `Static` of a content pack's), else the labelled folder nearest the asset.
pub fn mesh_label(path: &str) -> u8 {
    let parts: Vec<&str> = path.split('/').collect();
    if !path.starts_with("/Game/") {
        if let Some(k) = parts.iter().skip(1).position(|p| *p == "Static") {
            if let Some(label) = parts.get(k + 2).map(|f| folder_label(f)) {
                if label != 0 {
                    return label;
                }
            }
        }
    }
    let primary = if path.contains("UE5UseOnly") { 5 } else { 4 };
    let label = parts.get(primary).map_or(0, |f| folder_label(f));
    if label != 0 {
        return label;
    }
    parts
        .iter()
        .rev()
        .skip(1)
        .map(|f| folder_label(f))
        .find(|l| *l != 0)
        .unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn library_is_carla_1_0s() {
        let lib = library_with(false);
        let find = |id: &str| lib.iter().find(|b| b.id == id);
        let vehicles = lib.iter().filter(|b| b.kind == BpKind::Vehicle).count();
        let walkers = lib.iter().filter(|b| b.kind == BpKind::Walker).count();
        assert_eq!((vehicles, walkers), (25, 37));
        assert!(find("vehicle.mini.cooper_s").is_none());
        assert!(find("walker.pedestrian.0001").is_none());
        // CARLA 1.0's box.
        let bike = find("vehicle.gazelle.omafiets").unwrap();
        assert_eq!((bike.extent.y, bike.centre.z), (0.33, 0.895));
    }

    #[test]
    fn library_has_carla_s_props() {
        let lib = library_with(false);
        let props: Vec<&Blueprint> = lib.iter().filter(|b| b.kind == BpKind::Prop).collect();
        // ue58-dev's Docs/bp_library.md: 82 from PropParameters.json, and
        // static.prop.mesh.
        assert_eq!(props.len(), 83);
        assert!(props.iter().all(|b| b.id.starts_with("static.prop.")));
        let cone = props
            .iter()
            .find(|b| b.id == "static.prop.constructioncone")
            .unwrap();
        let attr = |b: &Blueprint, id: &str| {
            b.attrs
                .iter()
                .find(|a| a.id == id)
                .map(|a| (a.value.clone(), a.modifiable))
        };
        assert_eq!(attr(cone, "role_name"), Some(("prop".into(), true)));
        assert_eq!(attr(cone, "size"), Some(("small".into(), false)));
        assert_eq!(attr(cone, "base_type"), Some(("road".into(), false)));
        assert_eq!(attr(cone, "subtype"), Some(("cones".into(), false)));
        assert_eq!(
            attr(cone, "ros_name"),
            Some(("static.prop.constructioncone".into(), true))
        );
        assert_eq!(
            attr(cone, "mesh_path").unwrap().0,
            "/Game/Carla/Static/Dynamic/Construction/SM_ConstructionCone.SM_ConstructionCone"
        );
        assert_eq!(cone.tags, "static,prop,constructioncone");
        assert_eq!(cone.semantic_tag(), 21);
        // The mesh's bounds (cm in the content, m here).
        assert!((cone.extent.z - 0.3559).abs() < 1e-4);
        for b in &props {
            assert!(
                b.extent.x > 0.0 && b.extent.y > 0.0 && b.extent.z > 0.0,
                "{}",
                b.id
            );
        }
        let mesh = props.iter().find(|b| b.id == STATIC_MESH).unwrap();
        assert_eq!(attr(mesh, "mesh_path"), Some((String::new(), true)));
        assert_eq!(attr(mesh, "scale"), Some(("1.0".into(), true)));
        assert_eq!(attr(mesh, "role_name"), Some(("default".into(), true)));
    }

    #[test]
    fn a_mesh_s_label_is_its_folder_s() {
        assert_eq!(
            mesh_label("/Game/Carla/Static/Dynamic/Construction/SM_Cone.SM_Cone"),
            21
        );
        assert_eq!(mesh_label("/Game/Carla/Static/Static/SM_Atm.SM_Atm"), 20);
        assert_eq!(
            mesh_label("/Game/Carla/Static/Other/SM_DirtDebris01.SM_DirtDebris01"),
            22
        );
        assert_eq!(
            mesh_label("/Game/Carla/Static/Building/SpecialBuildings/Kiosk/SM_Kiosk01.SM_Kiosk01"),
            3
        );
        // A content pack's: the folder after its first Static.
        assert_eq!(mesh_label("/MyPack/Static/Vegetation/SM_Tree.SM_Tree"), 9);
        // Else the labelled folder nearest the asset.
        assert_eq!(mesh_label("/Plugin/Things/Pole/SM_P.SM_P"), 6);
        assert_eq!(mesh_label("/Game/Elsewhere/SM_X.SM_X"), 0);
    }

    #[test]
    fn legacy_library_has_the_ue5_blueprints_beside_the_0_9_ones() {
        let lib = library_with(true);
        let find = |id: &str| lib.iter().find(|b| b.id == id);
        for id in [
            "vehicle.mini.cooper",
            "vehicle.mini.cooper_s",
            "vehicle.taxi.ford",
            "walker.pedestrian.0001",
            "walker.pedestrian.0015",
            "walker.pedestrian.0052",
        ] {
            assert!(find(id).is_some(), "{id}");
        }
        assert!(find("walker.pedestrian.0044").is_none());
        let mut ids: Vec<&str> = lib.iter().map(|b| b.id.as_str()).collect();
        ids.sort();
        let n = ids.len();
        ids.dedup();
        assert_eq!(ids.len(), n, "duplicate blueprint ids");
    }
}
