//! The HD map, read with the `xodr` crate (a pure-Rust OpenDRIVE importer:
//! lanes, lane graph, signals, speed limits and the road surface with its
//! elevation, superelevation and lane heights).
//!
//! This module only adapts it to what the simulator asks: where a point is on
//! the road (lane, height, gradient, direction), spawn points, sidewalks,
//! traffic lights and signs. The client builds its own map from the same file
//! (`get_map_data`).
//!
//! `xodr` works in the OpenDRIVE frame (right-handed, z up); CARLA's is
//! left-handed: y and yaw are negated here, at the boundary.

use std::collections::HashMap;
use xodr::{LaneType, Point, RoadNetwork, RoadPosition, SpeedLimit};

fn to_odr(x: f64, y: f64, z: f64) -> Point {
    Point::new(x as f32, -y as f32, z as f32)
}

fn from_odr(p: Point) -> (f64, f64, f64) {
    (p.x as f64, -p.y as f64, p.z as f64)
}

/// CARLA yaw (degrees) of an OpenDRIVE-frame direction.
fn carla_yaw(dx: f32, dy: f32) -> f64 {
    -(dy as f64).atan2(dx as f64).to_degrees()
}

/// Where a point is on the drivable network.
#[derive(Clone, Debug)]
pub struct RoadPos {
    /// xodr lane index.
    pub lane: usize,
    /// Arc length along the lane's (stored) centerline.
    pub lane_s: f32,
    /// Road surface height under the point.
    pub z: f64,
    /// Height gradient along the lane's direction of travel.
    pub slope: f64,
    /// CARLA yaw (degrees) of the lane's direction of travel.
    pub lane_yaw: f64,
    /// Distance from the point to the lane (0 inside it).
    pub dist: f64,
    pub speed_limit_kmh: Option<f64>,
}

#[derive(Clone, Debug)]
pub struct Signal {
    /// The OpenDRIVE `<signal id>` (CARLA's sign id).
    pub id: String,
    /// CARLA location of the board's foot and the yaw it faces.
    pub position: (f64, f64, f64),
    pub yaw: f64,
    pub dynamic: bool,
    pub signal_type: String,
    pub value: Option<f64>,
    /// Where vehicles meet it: a lane and the point on it (`approaches`).
    pub approaches: Vec<Approach>,
    /// Signals with the same key are one group (a junction)...
    pub group_key: String,
    /// ...and, within it, those of one controller turn green together.
    pub controller: Option<usize>,
}

/// Where a signal takes effect on one lane: CARLA places its trigger box
/// just before `stop_s` (see `OpenDrive::approaches`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Approach {
    /// xodr lane index.
    pub lane: usize,
    /// Arc length along the lane's (stored) centerline.
    pub stop_s: f32,
}

impl Signal {
    pub fn is_traffic_light(&self) -> bool {
        self.dynamic && self.signal_type == "1000001"
    }
}

pub struct OpenDrive {
    pub xml: String,
    net: RoadNetwork,
    pub signals: Vec<Signal>,
    pub lat0: f64,
    pub lon0: f64,
}

impl Default for OpenDrive {
    fn default() -> Self {
        OpenDrive {
            xml: String::new(),
            net: RoadNetwork::default(),
            signals: vec![],
            lat0: 0.0,
            lon0: 0.0,
        }
    }
}

impl OpenDrive {
    pub fn parse(xml: &str) -> Result<OpenDrive, String> {
        let (net, prov) =
            xodr::load_str_with_provenance(xml).map_err(|e| format!("invalid OpenDRIVE: {e}"))?;
        let mut od = OpenDrive {
            xml: xml.to_string(),
            net,
            signals: vec![],
            lat0: 0.0,
            lon0: 0.0,
        };
        if let Some(proj) = &od.net.geo_reference().proj {
            for tok in proj.split_whitespace() {
                if let Some(v) = tok.strip_prefix("+lat_0=") {
                    od.lat0 = v.parse().unwrap_or(0.0);
                }
                if let Some(v) = tok.strip_prefix("+lon_0=") {
                    od.lon0 = v.parse().unwrap_or(0.0);
                }
            }
        }
        let ids: HashMap<usize, String> = prov
            .signals
            .iter()
            .map(|p| (p.signal.0, p.od_id.clone()))
            .collect();
        let mut signals = Vec::new();
        for sig in od.net.signals() {
            let lanes: Vec<usize> = sig.lanes.iter().map(|l| l.0).collect();
            let group_key = od.group_key(&lanes, &ids.get(&sig.id.0).cloned().unwrap_or_default());
            let approaches = od.approaches(&lanes, &sig.applies_at);
            signals.push(Signal {
                id: ids
                    .get(&sig.id.0)
                    .cloned()
                    .unwrap_or_else(|| sig.id.0.to_string()),
                position: from_odr(sig.position),
                yaw: -(sig.heading as f64).to_degrees(),
                dynamic: sig.dynamic,
                signal_type: sig.kind.clone(),
                value: sig.value,
                approaches,
                group_key,
                controller: sig.controllers.first().map(|c| c.0),
            });
        }
        od.signals = signals;
        Ok(od)
    }

    pub fn road_count(&self) -> usize {
        self.net.roads().len()
    }

    fn junction_of_lane(&self, lane: usize) -> Option<String> {
        let rl = self.net.road_lane(xodr::LaneId(lane))?;
        self.net.road(rl.road)?.junction().map(|j| j.to_string())
    }

    /// The junction a signal's lanes lead into, else the signal itself.
    fn group_key(&self, lanes: &[usize], fallback: &str) -> String {
        for &l in lanes {
            if let Some(j) = self.junction_of_lane(l) {
                return format!("j{j}");
            }
            if let Some(lane) = self.net.lane(xodr::LaneId(l)) {
                for succ in &lane.successors {
                    if let Some(j) = self.junction_of_lane(succ.0) {
                        return format!("j{j}");
                    }
                }
            }
        }
        format!("s{fallback}")
    }

    /// Where a signal on `lanes`, applying at `points`, takes effect, as CARLA
    /// places its trigger boxes (`UTrafficLightComponent::InitializeSign`,
    /// `UStopSignComponent::InitializeSign`): on each lane at the signal's
    /// point, except that a signal inside a junction takes effect at the end
    /// of the one lane leading into it, so that vehicles meet it before the
    /// junction rather than in it.
    fn approaches(&self, lanes: &[usize], points: &[Point]) -> Vec<Approach> {
        let mut out: Vec<Approach> = Vec::new();
        for &l in lanes {
            let Some(lane) = self.net.lane(xodr::LaneId(l)) else {
                continue;
            };
            let Some(at) = points
                .iter()
                .map(|p| lane.center.project(*p))
                .filter(|pr| pr.offset.abs() < 8.0)
                .min_by(|a, b| a.offset.abs().total_cmp(&b.offset.abs()))
            else {
                continue;
            };
            let mut a = Approach {
                lane: l,
                stop_s: at.s,
            };
            if self.junction_of_lane(l).is_some() && lane.predecessors.len() == 1 {
                let p = lane.predecessors[0].0;
                if self.junction_of_lane(p).is_none() {
                    if let Some(pl) = self.net.lane(xodr::LaneId(p)) {
                        let end = match pl.direction {
                            xodr::Direction::Backward => 0.0,
                            _ => pl.center.length(),
                        };
                        a = Approach {
                            lane: p,
                            stop_s: end,
                        };
                    }
                }
            }
            if !out
                .iter()
                .any(|o| o.lane == a.lane && (o.stop_s - a.stop_s).abs() < 0.5)
            {
                out.push(a);
            }
        }
        out
    }

    fn lane_slope(&self, lane: &xodr::Lane, s: f32) -> f64 {
        let len = lane.center.length();
        let (a, b) = ((s - 0.5).max(0.0), (s + 0.5).min(len));
        if b - a < 1e-3 {
            return 0.0;
        }
        let g = ((lane.center.point_at(b).z - lane.center.point_at(a).z) / (b - a)) as f64;
        if lane.direction == xodr::Direction::Backward {
            -g
        } else {
            g
        }
    }

    fn travel_yaw(lane: &xodr::Lane, heading: xodr::Vector) -> f64 {
        let yaw = carla_yaw(heading.x, heading.y);
        if lane.direction == xodr::Direction::Backward {
            yaw + 180.0
        } else {
            yaw
        }
    }

    /// The drivable lane at a CARLA point (`z` picks between stacked roads).
    pub fn locate(&self, x: f64, y: f64, z: f64) -> Option<RoadPos> {
        let p = to_odr(x, y, z);
        let (id, proj) = self.net.nearest_lane(p)?;
        let lane = self.net.lane(id)?;
        let sample = lane.sample_at(proj.s);
        let half = lane.width_at(proj.s) * 0.5;
        let lateral = (proj.offset.abs() - half).max(0.0);
        let along = if proj.s <= 0.0 || proj.s >= lane.center.length() {
            (proj.point - p).length()
        } else {
            0.0
        };
        let speed = self.net.speed_limit_at(id, proj.s).and_then(|l| match l {
            SpeedLimit::Max(ms) => Some(ms as f64 * 3.6),
            SpeedLimit::Unlimited => None,
        });
        Some(RoadPos {
            lane: id.0,
            lane_s: proj.s,
            // Inside the lane, its banked surface through the centerline;
            // elsewhere the full road-surface query (several times dearer).
            z: if lateral == 0.0 {
                (sample.point.z + proj.offset * sample.bank.tan()) as f64
            } else {
                self.surface_z(p).unwrap_or(sample.point.z as f64)
            },
            slope: self.lane_slope(lane, proj.s),
            lane_yaw: Self::travel_yaw(lane, sample.heading),
            dist: (lateral.max(along)) as f64,
            speed_limit_kmh: speed,
        })
    }

    /// Road surface height (any lane, sidewalks included) under a CARLA
    /// point; `None` off the roads.
    pub fn height(&self, x: f64, y: f64, z: f64) -> Option<f64> {
        let p = to_odr(x, y, z);
        // Beyond the outermost lane: the nearest driving surface.
        self.surface_z(p)
            .or_else(|| self.net.sample_near(p).map(|s| s.point.z as f64))
    }

    /// Height of the road surface (any lane) under `p`, if `p` is over a road.
    fn surface_z(&self, p: Point) -> Option<f64> {
        let at: RoadPosition = self.net.road_position(p)?;
        let q = self.net.road_point(at)?;
        (((q.x - p.x).powi(2) + (q.y - p.y).powi(2)).sqrt() <= 1.0).then_some(q.z as f64)
    }

    /// Recommended spawn points: (x, y, z, yaw) in CARLA's frame, on the
    /// driving lanes outside junctions, every 30 m.
    pub fn spawn_points(&self) -> Vec<(f64, f64, f64, f64)> {
        let mut out = Vec::new();
        for lane in self.net.driving_lanes() {
            if self.junction_of_lane(lane.id.0).is_some() || lane.kind != LaneType::Driving {
                continue;
            }
            let len = lane.center.length();
            let mut s = 6.0;
            while s < len - 6.0 {
                let smp = lane.sample_at(s);
                let (x, y, z) = from_odr(smp.point);
                out.push((x, y, z + 0.3, Self::travel_yaw(lane, smp.heading)));
                s += 30.0;
            }
        }
        out.iter_mut().for_each(|p| p.3 = normalize_deg(p.3));
        out
    }

    /// Points along the sidewalks (CARLA frame), every 5 m.
    pub fn sidewalk_points(&self) -> Vec<(f64, f64, f64)> {
        let mut out = Vec::new();
        for lane in self.net.lanes() {
            if lane.kind != LaneType::Sidewalk || self.junction_of_lane(lane.id.0).is_some() {
                continue;
            }
            let len = lane.center.length();
            let mut s = 2.0;
            while s < len - 2.0 {
                out.push(from_odr(lane.center.point_at(s)));
                s += 5.0;
            }
        }
        out
    }

    /// How far ahead (m, along the lane's direction of travel) the vehicle at
    /// `pos` is from where `sig` takes effect on its lane, if it applies.
    /// Distance along the lane of travel from `pos` to where `sig` takes
    /// effect on that lane (`approaches`): positive ahead, negative behind.
    pub fn distance_to_signal(&self, pos: &RoadPos, sig: &Signal) -> Option<f64> {
        let lane = self.net.lane(xodr::LaneId(pos.lane))?;
        sig.approaches
            .iter()
            .filter(|a| a.lane == pos.lane)
            .map(|a| {
                let d = (a.stop_s - pos.lane_s) as f64;
                if lane.direction == xodr::Direction::Backward {
                    -d
                } else {
                    d
                }
            })
            .min_by(|a, b| a.abs().total_cmp(&b.abs()))
    }

    /// Geolocation of a CARLA point (spherical transverse Mercator around the
    /// map's lat_0 / lon_0, as LibCarla's default GeoProjection).
    pub fn geolocation(&self, x: f64, y: f64, z: f64) -> (f64, f64, f64) {
        let a = 6378137.0;
        let lat0 = self.lat0.to_radians();
        let lon0 = self.lon0.to_radians();
        let (xe, yn) = (x, -y);
        let phi1 = (a * lat0 + yn) / a;
        let d = xe / a;
        let t = phi1.tan().powi(2);
        let lat = phi1
            - phi1.tan()
                * (d * d / 2.0 - (5.0 + 3.0 * t) * d.powi(4) / 24.0
                    + (61.0 + 90.0 * t + 45.0 * t * t) * d.powi(6) / 720.0);
        let mut lon = lon0
            + (d - (1.0 + 2.0 * t) * d.powi(3) / 6.0
                + (5.0 + 28.0 * t + 24.0 * t * t) * d.powi(5) / 120.0)
                / phi1.cos();
        lon = lon.sin().atan2(lon.cos());
        (lat.to_degrees(), lon.to_degrees(), z)
    }
}

pub fn normalize_deg(a: f64) -> f64 {
    let mut a = a.rem_euclid(360.0);
    if a > 180.0 {
        a -= 360.0;
    }
    a
}

#[cfg(test)]
mod tests {
    use super::*;

    const XODR: &str = r#"<?xml version="1.0"?>
<OpenDRIVE><header revMajor="1" revMinor="4"><geoReference><![CDATA[+proj=tmerc +lat_0=49 +lon_0=8]]></geoReference></header>
<road id="1" length="100" junction="-1">
 <type s="0" type="town"><speed max="50" unit="km/h"/></type>
 <planView><geometry s="0" x="0" y="0" hdg="0" length="50"><line/></geometry>
 <geometry s="50" x="50" y="0" hdg="0" length="50"><arc curvature="0.01"/></geometry></planView>
 <elevationProfile><elevation s="0" a="1" b="0.1" c="0" d="0"/></elevationProfile>
 <lanes><laneSection s="0"><left><lane id="1" type="driving"><width sOffset="0" a="3.5" b="0" c="0" d="0"/></lane></left>
 <center><lane id="0" type="none"/></center>
 <right><lane id="-1" type="driving"><width sOffset="0" a="3.5" b="0" c="0" d="0"/></lane>
 <lane id="-2" type="sidewalk"><width sOffset="0" a="2" b="0" c="0" d="0"/></lane></right></laneSection></lanes>
</road></OpenDRIVE>"#;

    #[test]
    fn locate_on_line() {
        let od = OpenDrive::parse(XODR).unwrap();
        // CARLA y = -OpenDRIVE y: 1.75 m right of the reference line.
        let p = od.locate(20.0, 1.75, 3.0).unwrap();
        assert!((p.z - 3.0).abs() < 1e-3, "{}", p.z);
        assert!((p.slope - 0.1).abs() < 1e-3);
        assert!(p.lane_yaw.abs() < 1e-3);
        assert!(p.dist < 1e-3);
        assert!((p.speed_limit_kmh.unwrap() - 50.0).abs() < 1e-3);
        // The left lane runs the other way, downhill.
        let q = od.locate(20.0, -1.75, 3.0).unwrap();
        assert!(
            (normalize_deg(q.lane_yaw) - 180.0).abs() < 1e-3
                || (normalize_deg(q.lane_yaw) + 180.0).abs() < 1e-3
        );
        assert!((q.slope + 0.1).abs() < 1e-3);
        // Sidewalk height.
        assert!((od.height(20.0, 4.5, 3.0).unwrap() - 3.0).abs() < 1e-3);
        assert_eq!(od.lat0, 49.0);
    }

    #[test]
    fn locate_on_arc() {
        let od = OpenDrive::parse(XODR).unwrap();
        let k: f64 = 0.01;
        let h = k * 30.0;
        let (x, y) = (50.0 + h.sin() / k, -(h.cos() - 1.0) / k);
        // On the reference line: between the two lanes.
        let p = od.locate(x, -y, 9.0).unwrap();
        assert!((p.z - 9.0).abs() < 0.05, "{}", p.z);
    }

    #[test]
    fn banked_lane_height_matches_surface() {
        // A road banked 5% (raised to the left), both lanes driven.
        let xodr = XODR.replace("<lanes>", "<lateralProfile><superelevation s=\"0\" a=\"0.05\" b=\"0\" c=\"0\" d=\"0\"/></lateralProfile><lanes>");
        let od = OpenDrive::parse(&xodr).unwrap();
        for y in [0.5, 1.75, 3.0, -0.5, -1.75, -3.0] {
            let fast = od.locate(20.0, y, 3.0).unwrap().z;
            let full = od.surface_z(to_odr(20.0, y, 3.0)).unwrap();
            assert!((fast - full).abs() < 0.01, "y={y}: {fast} vs {full}");
        }
    }

    #[test]
    fn spawn_points_exist() {
        let od = OpenDrive::parse(XODR).unwrap();
        assert!(!od.spawn_points().is_empty());
        assert!(!od.sidewalk_points().is_empty());
    }

    #[test]
    fn geolocation_origin() {
        let od = OpenDrive::parse(XODR).unwrap();
        let (lat, lon, _) = od.geolocation(0.0, 0.0, 0.0);
        assert!((lat - 49.0).abs() < 1e-9 && (lon - 8.0).abs() < 1e-9);
        let (lat2, _, _) = od.geolocation(0.0, -1000.0, 0.0); // north
        assert!(lat2 > lat);
    }
}
