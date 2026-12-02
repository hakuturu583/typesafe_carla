//! Generates the built-in map: an OpenDRIVE grid town of `nx` x `ny`
//! junctions with two-way roads (one driving lane per direction plus
//! sidewalks), connecting roads for every turn, traffic lights at T and X
//! junctions and a gently varying elevation (junctions sit at different
//! heights, roads ramp between them).

use std::f64::consts::PI;
use std::fmt::Write;

const LANE_W: f64 = 3.5;
const WALK_W: f64 = 2.0;

pub struct GridSpec {
    pub nx: usize,
    pub ny: usize,
    pub spacing: f64,
    pub junction_half: f64,
}

impl Default for GridSpec {
    fn default() -> Self {
        GridSpec {
            nx: 3,
            ny: 3,
            spacing: 100.0,
            junction_half: 12.0,
        }
    }
}

struct Arm {
    angle: f64,
    road: usize,
    junction_at_end: bool,
}

fn junction_z(i: usize, j: usize) -> f64 {
    [0.0, 2.0, 4.0][(i + 2 * j) % 3]
}

fn lanes_xml(with_left: bool, sidewalks: bool) -> String {
    let w = |id: i32, ty: &str, width: f64| {
        let mark = if ty == "driving" {
            "<roadMark sOffset=\"0\" type=\"solid\" weight=\"standard\" color=\"standard\" width=\"0.15\"/>"
        } else {
            ""
        };
        format!("<lane id=\"{id}\" type=\"{ty}\" level=\"false\"><link/><width sOffset=\"0\" a=\"{width}\" b=\"0\" c=\"0\" d=\"0\"/>{mark}</lane>")
    };
    let mut s = String::from("<lanes><laneSection s=\"0\">");
    if with_left {
        s += "<left>";
        if sidewalks {
            s += &w(2, "sidewalk", WALK_W);
        }
        s += &w(1, "driving", LANE_W);
        s += "</left>";
    }
    s += "<center><lane id=\"0\" type=\"none\" level=\"false\"><link/><roadMark sOffset=\"0\" type=\"broken\" weight=\"standard\" color=\"standard\" width=\"0.15\"/></lane></center><right>";
    s += &w(-1, "driving", LANE_W);
    if sidewalks {
        s += &w(-2, "sidewalk", WALK_W);
    }
    s += "</right></laneSection></lanes>";
    s
}

pub fn generate(spec: &GridSpec) -> String {
    let (l, jh) = (spec.spacing, spec.junction_half);
    let center = |i: usize, j: usize| (i as f64 * l, j as f64 * l);
    let jid = |i: usize, j: usize| 100 + j * spec.nx + i;
    let mut roads = String::new();
    let mut arms: Vec<Vec<Arm>> = (0..spec.nx * spec.ny).map(|_| Vec::new()).collect();
    let mut next_road = 1usize;
    let mut junction_signals: Vec<Vec<usize>> = vec![Vec::new(); spec.nx * spec.ny];
    let mut signal_id = 1usize;
    let len = l - 2.0 * jh;
    let road_xml = |id: usize,
                    x: f64,
                    y: f64,
                    hdg: f64,
                    pred: usize,
                    succ: usize,
                    z0: f64,
                    z1: f64,
                    signals: &str,
                    objects: &str| {
        format!(
            "<road name=\"Road {id}\" length=\"{len}\" id=\"{id}\" junction=\"-1\">\
<link><predecessor elementType=\"junction\" elementId=\"{pred}\"/><successor elementType=\"junction\" elementId=\"{succ}\"/></link>\
<type s=\"0\" type=\"town\" country=\"DE\"><speed max=\"30\" unit=\"km/h\"/></type>\
<planView><geometry s=\"0\" x=\"{x}\" y=\"{y}\" hdg=\"{hdg}\" length=\"{len}\"><line/></geometry></planView>\
<elevationProfile><elevation s=\"0\" a=\"{z0}\" b=\"{b}\" c=\"0\" d=\"0\"/></elevationProfile>\
<lateralProfile/>{lanes}<objects>{objects}</objects><signals>{signals}</signals></road>\n",
            b = (z1 - z0) / len,
            lanes = lanes_xml(true, true)
        )
    };
    let signal_xml = |id: usize, s: f64, start: bool| {
        let (t, ori, lane) = if start {
            (LANE_W + WALK_W + 0.5, "-", 1)
        } else {
            (-(LANE_W + WALK_W + 0.5), "+", -1)
        };
        format!(
            "<signal s=\"{s}\" t=\"{t}\" id=\"{id}\" name=\"Signal_3Light_Post01\" dynamic=\"yes\" orientation=\"{ori}\" zOffset=\"0\" \
country=\"OpenDRIVE\" type=\"1000001\" subtype=\"-1\" value=\"-1\" height=\"3.5\" width=\"0.5\" hOffset=\"0\" pitch=\"0\" roll=\"0\">\
<validity fromLane=\"{lane}\" toLane=\"{lane}\"/></signal>"
        )
    };
    let arm_count = |i: usize, j: usize| {
        (i > 0) as usize
            + (i + 1 < spec.nx) as usize
            + (j > 0) as usize
            + (j + 1 < spec.ny) as usize
    };
    // Horizontal roads (west -> east) and vertical roads (south -> north).
    for j in 0..spec.ny {
        for i in 0..spec.nx {
            let (cx, cy) = center(i, j);
            for (dir, ok) in [(0usize, i + 1 < spec.nx), (1usize, j + 1 < spec.ny)] {
                if !ok {
                    continue;
                }
                let (ni, nj) = if dir == 0 { (i + 1, j) } else { (i, j + 1) };
                let id = next_road;
                next_road += 1;
                let (x, y, hdg) = if dir == 0 {
                    (cx + jh, cy, 0.0)
                } else {
                    (cx, cy + jh, PI / 2.0)
                };
                let mut sig = String::new();
                if arm_count(i, j) >= 3 {
                    sig += &signal_xml(signal_id, 0.0, true);
                    junction_signals[j * spec.nx + i].push(signal_id);
                    signal_id += 1;
                }
                if arm_count(ni, nj) >= 3 {
                    sig += &signal_xml(signal_id, len, false);
                    junction_signals[nj * spec.nx + ni].push(signal_id);
                    signal_id += 1;
                }
                // A crosswalk across the road at each end.
                let half = LANE_W + WALK_W;
                let objects: String = [(2.5, 0), (len - 2.5, 1)]
                    .iter()
                    .map(|(s, k)| {
                        format!(
                            "<object type=\"crosswalk\" name=\"crosswalk\" id=\"{cw}\" s=\"{s}\" t=\"0\" zOffset=\"0\" hdg=\"0\" pitch=\"0\" roll=\"0\" \
orientation=\"none\" length=\"3\" width=\"{w}\" height=\"0\"><outline>\
<cornerLocal u=\"-1.5\" v=\"{n}\" z=\"0\" height=\"0\"/><cornerLocal u=\"1.5\" v=\"{n}\" z=\"0\" height=\"0\"/>\
<cornerLocal u=\"1.5\" v=\"{half}\" z=\"0\" height=\"0\"/><cornerLocal u=\"-1.5\" v=\"{half}\" z=\"0\" height=\"0\"/>\
<cornerLocal u=\"-1.5\" v=\"{n}\" z=\"0\" height=\"0\"/></outline></object>",
                            cw = 10000 + id * 2 + k,
                            w = 2.0 * half,
                            n = -half,
                        )
                    })
                    .collect();
                roads += &road_xml(
                    id,
                    x,
                    y,
                    hdg,
                    jid(i, j),
                    jid(ni, nj),
                    junction_z(i, j),
                    junction_z(ni, nj),
                    &sig,
                    &objects,
                );
                let a0 = if dir == 0 { 0.0 } else { PI / 2.0 };
                arms[j * spec.nx + i].push(Arm {
                    angle: a0,
                    road: id,
                    junction_at_end: false,
                });
                arms[nj * spec.nx + ni].push(Arm {
                    angle: a0 + PI,
                    road: id,
                    junction_at_end: true,
                });
            }
        }
    }
    // Junctions and their connecting roads.
    let mut junctions = String::new();
    let mut controllers = String::new();
    let mut next_conn = 1000usize;
    for j in 0..spec.ny {
        for i in 0..spec.nx {
            let (cx, cy) = center(i, j);
            let z = junction_z(i, j);
            let id = jid(i, j);
            let list = &arms[j * spec.nx + i];
            let mut conns = String::new();
            let mut cid = 0;
            for a in list {
                for b in list {
                    if std::ptr::eq(a, b) {
                        continue;
                    }
                    let rid = next_conn;
                    next_conn += 1;
                    let h0 = a.angle + PI;
                    let (x0, y0) = (cx + jh * a.angle.cos(), cy + jh * a.angle.sin());
                    let mut turn = b.angle - h0;
                    while turn > PI {
                        turn -= 2.0 * PI;
                    }
                    while turn < -PI {
                        turn += 2.0 * PI;
                    }
                    let (geom, length) = if turn.abs() < 0.1 {
                        ("<line/>".to_string(), 2.0 * jh)
                    } else {
                        let k = turn.signum() / jh;
                        (format!("<arc curvature=\"{k}\"/>"), jh * PI / 2.0)
                    };
                    let in_lane = if a.junction_at_end { -1 } else { 1 };
                    let out_lane = if b.junction_at_end { 1 } else { -1 };
                    let a_cp = if a.junction_at_end { "end" } else { "start" };
                    let b_cp = if b.junction_at_end { "end" } else { "start" };
                    let lanes = lanes_xml(false, false).replace(
                        "<lane id=\"-1\" type=\"driving\" level=\"false\"><link/>",
                        &format!("<lane id=\"-1\" type=\"driving\" level=\"false\"><link><predecessor id=\"{in_lane}\"/><successor id=\"{out_lane}\"/></link>"),
                    );
                    let _ = write!(
                        roads,
                        "<road name=\"Road {rid}\" length=\"{length}\" id=\"{rid}\" junction=\"{id}\">\
<link><predecessor elementType=\"road\" elementId=\"{ra}\" contactPoint=\"{a_cp}\"/><successor elementType=\"road\" elementId=\"{rb}\" contactPoint=\"{b_cp}\"/></link>\
<type s=\"0\" type=\"town\" country=\"DE\"><speed max=\"30\" unit=\"km/h\"/></type>\
<planView><geometry s=\"0\" x=\"{x0}\" y=\"{y0}\" hdg=\"{h0}\" length=\"{length}\">{geom}</geometry></planView>\
<elevationProfile><elevation s=\"0\" a=\"{z}\" b=\"0\" c=\"0\" d=\"0\"/></elevationProfile><lateralProfile/>{lanes}<objects/><signals/></road>\n",
                        ra = a.road,
                        rb = b.road,
                    );
                    let _ = write!(
                        conns,
                        "<connection id=\"{cid}\" incomingRoad=\"{ra}\" connectingRoad=\"{rid}\" contactPoint=\"start\"><laneLink from=\"{in_lane}\" to=\"-1\"/></connection>",
                        ra = a.road
                    );
                    cid += 1;
                }
            }
            // One controller per signal (each approach is a phase of its
            // own, as in CARLA's towns); the junction lists them all.
            let mut ctrl_ref = String::new();
            for (k, s) in junction_signals[j * spec.nx + i].iter().enumerate() {
                let cid = id * 10 + k;
                let _ = writeln!(controllers, "<controller id=\"{cid}\" name=\"Controller {cid}\" sequence=\"{k}\"><control signalId=\"{s}\" type=\"0\"/></controller>");
                ctrl_ref += &format!("<controller id=\"{cid}\" type=\"0\" sequence=\"{k}\"/>");
            }
            let _ = writeln!(
                junctions,
                "<junction id=\"{id}\" name=\"Junction {id}\">{conns}{ctrl_ref}</junction>"
            );
        }
    }
    format!(
        "<?xml version=\"1.0\" standalone=\"yes\"?>\n<OpenDRIVE>\n<header revMajor=\"1\" revMinor=\"4\" name=\"GridTown\" version=\"1\" \
north=\"{n}\" south=\"{s}\" east=\"{e}\" west=\"{w}\" vendor=\"typesafe_carla_sim\">\
<geoReference><![CDATA[+proj=tmerc +lat_0=49.0 +lon_0=8.0 +k=1 +x_0=0 +y_0=0 +datum=WGS84 +units=m +no_defs]]></geoReference></header>\n{roads}{controllers}{junctions}</OpenDRIVE>\n",
        n = (spec.ny - 1) as f64 * l + 20.0,
        s = -20.0,
        e = (spec.nx - 1) as f64 * l + 20.0,
        w = -20.0,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::odr::OpenDrive;

    #[test]
    fn grid_is_consistent() {
        let xml = generate(&GridSpec::default());
        let od = OpenDrive::parse(&xml).unwrap();
        // 12 arm roads; connecting roads: 4 corners x2, 4 edges x6, center x12.
        assert_eq!(od.road_count(), 12 + 4 * 2 + 4 * 6 + 12);
        // Traffic lights at the 5 non-corner junctions: 4*3 + 4 = 16, each
        // controlling one lane, grouped by junction.
        let lights: Vec<_> = od.signals.iter().filter(|s| s.is_traffic_light()).collect();
        assert_eq!(lights.len(), 16);
        assert!(lights
            .iter()
            .all(|s| s.lanes.len() == 1 && s.group_key.starts_with('j') && s.controller.is_some()));
        let mut keys: Vec<_> = lights.iter().map(|s| s.group_key.clone()).collect();
        keys.sort();
        keys.dedup();
        assert_eq!(keys.len(), 5);
        // Heights come from the elevation profile: road 1 ramps 0 -> 2 m.
        let p = od.locate(50.0, 1.75, 1.0).unwrap();
        assert!((p.z - 1.0).abs() < 0.01, "{}", p.z);
        assert!(p.dist < 1e-3 && !p.in_junction);
        assert!((p.slope - 2.0 / 76.0).abs() < 1e-3);
        // Junction connecting lanes are continuous with the arms: a vehicle
        // driving through the center junction always finds its lane.
        for k in 0..=40 {
            let x = 80.0 + k as f64;
            let q = od.locate(x, -100.0 + 1.75, 0.0).unwrap();
            assert!(q.dist < 0.05, "x={x}: {}", q.dist);
        }
        assert_eq!(od.spawn_points().len(), 24 * 3); // s = 6, 36, 66 on each 76 m lane
    }
}
