//! A map's geolocation, as CARLA's GNSS sensor reads it: the `<geoReference>`
//! PROJ string and the `<header><offset>`, parsed and projected as LibCarla
//! does (`GeoReferenceParser`, `geom::GeoProjection`), per CARLA ref.
//!
//! ue5-dev, ue58-dev and 1.0 read the projection (`tmerc`, `utm`, `merc`,
//! `lcc`), its parameters (`+k`, not `+k_0`; `+x_0`, `+y_0`, ...) and its
//! ellipsoid, and project ellipsoidally (Snyder's series). They differ in the
//! handedness of the location they project: ue58-dev and 1.0 negate CARLA's
//! y (towards the south) into the projection's northing; ue5-dev does not, so
//! its latitudes grow southwards. 1.0 negates it once more before a UTM
//! `<offset>`, which negates it itself. 0.10.0 reads only `+lat_0` and
//! `+lon_0` and adds metres on a Mercator scaled at that latitude.

use std::sync::atomic::{AtomicU8, Ordering};

/// How a CARLA ref turns a location into a geolocation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// 0.10.0: `GeoLocation::Transform` around `+lat_0` / `+lon_0`.
    Legacy,
    /// ue5-dev: `GeoProjection`, CARLA's y taken as the northing.
    Ue5Dev,
    /// ue58-dev: `GeoProjection`, CARLA's y negated.
    Ue58Dev,
    /// 1.0: as ue58-dev, but y negated again before a UTM offset.
    Carla10,
}

impl Mode {
    pub fn of(carla_ref: &str) -> Option<Mode> {
        match carla_ref {
            "0.10.0" => Some(Mode::Legacy),
            "ue5-dev" => Some(Mode::Ue5Dev),
            "ue58-dev" => Some(Mode::Ue58Dev),
            "1.0" => Some(Mode::Carla10),
            _ => None,
        }
    }

    fn code(self) -> u8 {
        match self {
            Mode::Legacy => 0,
            Mode::Ue5Dev => 1,
            Mode::Ue58Dev => 2,
            Mode::Carla10 => 3,
        }
    }

    fn from_code(code: u8) -> Mode {
        match code {
            0 => Mode::Legacy,
            1 => Mode::Ue5Dev,
            2 => Mode::Ue58Dev,
            _ => Mode::Carla10,
        }
    }
}

/// The ref maps loaded from now on follow (`odr::DEFAULT_CARLA_REF`,
/// ue58-dev, unless told otherwise).
static MODE: AtomicU8 = AtomicU8::new(2);

pub fn set_mode(mode: Mode) {
    MODE.store(mode.code(), Ordering::Relaxed);
}

pub fn mode() -> Mode {
    Mode::from_code(MODE.load(Ordering::Relaxed))
}

/// `geom::Ellipsoid`: semi-major axis and inverse flattening.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ellipsoid {
    pub a: f64,
    pub f_inv: f64,
}

impl Ellipsoid {
    const WGS84: Ellipsoid = Ellipsoid {
        a: 6378137.0,
        f_inv: 298.257223563,
    };

    fn named(name: &str) -> Option<Ellipsoid> {
        let (a, f_inv) = match name {
            "wgs84" => (6378137.0, 298.257223563),
            "grs80" => (6378137.0, 298.257222101),
            "intl" => (6378388.0, 297.0),
            "bessel" => (6377397.155, 299.1528128),
            "clrk66" => (6378206.4, 294.9786982138),
            "airy" => (6377563.396, 299.3249646),
            "wgs72" => (6378135.0, 298.26),
            "wgs66" => (6378145.0, 298.25),
            "sphere" => (6370997.0, f64::INFINITY),
            _ => return None,
        };
        Some(Ellipsoid { a, f_inv })
    }

    fn f(&self) -> f64 {
        1.0 / self.f_inv
    }

    fn e2(&self) -> f64 {
        self.f() * (2.0 - self.f())
    }

    fn ep2(&self) -> f64 {
        self.e2() / (1.0 - self.e2())
    }
}

/// `geom::OffsetTransform`, from the header's `<offset>`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Offset {
    x: f64,
    y: f64,
    z: f64,
    cos_h: f64,
    sin_h: f64,
}

impl Offset {
    pub fn new(x: f64, y: f64, z: f64, hdg: f64) -> Offset {
        Offset {
            x,
            y,
            z,
            cos_h: (-hdg).cos(),
            sin_h: (-hdg).sin(),
        }
    }

    /// `ApplyTransformation`: takes a left-handed (CARLA) location.
    fn apply(&self, (x, y, z): (f64, f64, f64)) -> (f64, f64, f64) {
        let tx = x + self.x;
        let ty = -y + self.y;
        (
            (tx * self.cos_h - ty * self.sin_h) as f32 as f64,
            (tx * self.sin_h + ty * self.cos_h) as f32 as f64,
            (z + self.z) as f32 as f64,
        )
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Projection {
    TransverseMercator {
        lat_0: f64,
        lon_0: f64,
        k: f64,
        x_0: f64,
        y_0: f64,
        ellps: Ellipsoid,
    },
    UniversalTransverseMercator {
        zone: i64,
        north: bool,
        ellps: Ellipsoid,
        offset: Option<Offset>,
    },
    WebMercator {
        ellps: Ellipsoid,
    },
    LambertConformalConic {
        lat_0: f64,
        lat_1: f64,
        lat_2: f64,
        lon_0: f64,
        x_0: f64,
        y_0: f64,
        ellps: Ellipsoid,
    },
    /// 0.10.0's: metres added to `+lat_0` / `+lon_0` on a scaled Mercator.
    Legacy {
        lat_0: f64,
        lon_0: f64,
    },
}

/// A map's geolocation: its projection, and the ref's handedness.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GeoReference {
    pub projection: Projection,
    mode: Mode,
}

impl Default for GeoReference {
    fn default() -> Self {
        GeoReference::parse(None, None, Mode::Carla10)
    }
}

/// `ParseProjectionParameters`: every `+key` or `+key=value`, the value
/// running to a blank or a `+` unless quoted (quotes kept).
fn parameters(proj: &str) -> Vec<(String, String)> {
    let b = proj.as_bytes();
    let mut out: Vec<(String, String)> = Vec::new();
    let mut i = 0;
    while i < b.len() {
        if b[i] != b'+' {
            i += 1;
            continue;
        }
        let start = i + 1;
        let mut j = start;
        while j < b.len() && (b[j].is_ascii_alphanumeric() || b[j] == b'_') {
            j += 1;
        }
        if j == start {
            i += 1;
            continue;
        }
        let key = proj[start..j].to_string();
        let mut value = String::new();
        if j + 1 < b.len() && b[j] == b'=' {
            let v = j + 1;
            let end = if b[v] == b'"' || b[v] == b'\'' {
                match b[v + 1..].iter().position(|&c| c == b[v]) {
                    Some(p) => v + 1 + p + 1,
                    None => v,
                }
            } else {
                let mut e = v;
                while e < b.len() && !matches!(b[e], b' ' | b'\t' | b'\r' | b'\n' | b'+') {
                    e += 1;
                }
                e
            };
            if end > v {
                value = proj[v..end].to_string();
                j = end;
            }
        }
        // A later repetition wins, as in the map LibCarla fills.
        out.retain(|(k, _)| *k != key);
        out.push((key, value));
        i = j;
    }
    out
}

/// `std::stod`: the longest leading number (after blanks), or `None`.
fn stod(s: &str) -> Option<f64> {
    let s = s.trim_start();
    (1..=s.len())
        .rev()
        .filter(|&n| s.is_char_boundary(n))
        .find_map(|n| s[..n].parse::<f64>().ok())
}

struct Params(Vec<(String, String)>);

impl Params {
    fn get(&self, key: &str) -> Option<&str> {
        self.0
            .iter()
            .find(|(k, _)| k == key)
            .map(|(_, v)| v.as_str())
    }

    fn number(&self, key: &str) -> Option<f64> {
        self.get(key).and_then(stod)
    }

    /// Sets `out` when `key` is given, as `TryGetParameter`.
    fn set(&self, out: &mut f64, key: &str) -> bool {
        match self.number(key) {
            Some(v) => {
                *out = v;
                true
            }
            None => false,
        }
    }

    /// `CreateEllipsoid`: `+ellps` or `+datum` by name, then `+a`, `+b`,
    /// `+f`, `+rf`; WGS84 if none of them is given.
    fn ellipsoid(&self) -> Ellipsoid {
        let mut e = Ellipsoid {
            a: 6378137.0,
            f_inv: f64::INFINITY,
        };
        let mut initialized = false;
        if let Some(name) = self.get("ellps").or_else(|| self.get("datum")) {
            if let Some(named) = Ellipsoid::named(&name.to_lowercase()) {
                e = named;
                initialized = true;
            }
        }
        initialized |= self.set(&mut e.a, "a");
        if let Some(b) = self.number("b") {
            initialized = true;
            e.f_inv = 1.0 / (1.0 - b / e.a);
        }
        if let Some(f) = self.number("f") {
            initialized = true;
            e.f_inv = 1.0 / f;
        }
        initialized |= self.set(&mut e.f_inv, "rf");
        if initialized {
            e
        } else {
            Ellipsoid::WGS84
        }
    }
}

impl GeoReference {
    /// The geolocation of a map with this `<geoReference>` and `<offset>`
    /// (`x`, `y`, `z`, `hdg`), as `mode`'s ref reads it.
    pub fn parse(proj: Option<&str>, offset: Option<Offset>, mode: Mode) -> GeoReference {
        let proj = proj.unwrap_or("");
        if mode == Mode::Legacy {
            return GeoReference {
                projection: legacy(proj),
                mode,
            };
        }
        let p = Params(parameters(proj));
        let ellps = p.ellipsoid();
        let tmerc = |p: &Params| {
            let (mut lat_0, mut lon_0, mut k, mut x_0, mut y_0) = (0.0, 0.0, 1.0, 0.0, 0.0);
            p.set(&mut lat_0, "lat_0");
            p.set(&mut lon_0, "lon_0");
            p.set(&mut k, "k");
            p.set(&mut x_0, "x_0");
            p.set(&mut y_0, "y_0");
            Projection::TransverseMercator {
                lat_0,
                lon_0,
                k,
                x_0,
                y_0,
                ellps,
            }
        };
        let projection = match p.get("proj") {
            Some("utm") => Projection::UniversalTransverseMercator {
                // stoll: the leading whole number.
                zone: p.number("zone").map_or(31, |z| z.trunc() as i64),
                north: p.get("south").is_none(),
                ellps,
                offset,
            },
            Some("merc") => Projection::WebMercator { ellps },
            Some("lcc") => {
                let (mut lat_0, mut lat_1, mut lat_2, mut lon_0, mut x_0, mut y_0) =
                    (0.0, -5.0, 5.0, 0.0, 0.0, 0.0);
                p.set(&mut lon_0, "lon_0");
                p.set(&mut lat_0, "lat_0");
                p.set(&mut lat_1, "lat_1");
                p.set(&mut lat_2, "lat_2");
                p.set(&mut x_0, "x_0");
                p.set(&mut y_0, "y_0");
                Projection::LambertConformalConic {
                    lat_0,
                    lat_1,
                    lat_2,
                    lon_0,
                    x_0,
                    y_0,
                    ellps,
                }
            }
            Some("tmerc") => tmerc(&p),
            // No projection, or one LibCarla lacks: the default transverse
            // Mercator, around (0, 0), on the ellipsoid given.
            _ => tmerc(&Params(vec![])),
        };
        GeoReference { projection, mode }
    }

    /// The geolocation (latitude, longitude, altitude) of a CARLA location,
    /// as the GNSS sensor reports it before its noise.
    pub fn geolocation(&self, x: f64, y: f64, z: f64) -> (f64, f64, f64) {
        if let Projection::Legacy { lat_0, lon_0 } = self.projection {
            return legacy_transform(lat_0, lon_0, x, y, z);
        }
        // `SwapHandedness`, before the projection.
        let swapped = self.mode != Mode::Ue5Dev;
        let loc = (x, if swapped { -y } else { y }, z);
        match self.projection {
            Projection::TransverseMercator {
                lat_0,
                lon_0,
                k,
                x_0,
                y_0,
                ellps,
            } => {
                let lat_0 = lat_0.to_radians();
                let x = (loc.0 - x_0) / k;
                let y = (loc.1 - y_0) / k;
                let m = meridional_arc(&ellps, lat_0) + y;
                tm_inverse(&ellps, lon_0.to_radians(), m, x, loc.2)
            }
            Projection::UniversalTransverseMercator {
                zone,
                north,
                ellps,
                offset,
            } => {
                let loc = match offset {
                    // `ApplyTransformation` takes CARLA's y: ue5-dev passes
                    // it as is, ue58-dev negates it back, 1.0 does not.
                    Some(o) => o.apply(match self.mode {
                        Mode::Carla10 => loc,
                        _ => (x, y, z),
                    }),
                    None => loc,
                };
                let k = 0.9996;
                let x = (loc.0 - 500000.0) / k;
                let y_0 = if north { 0.0 } else { 10000000.0 };
                let y = (loc.1 - y_0) / k;
                let lon_0 = ((6 * zone - 183) as f64).to_radians();
                tm_inverse(&ellps, lon_0, y, x, loc.2)
            }
            Projection::WebMercator { ellps } => {
                let lon = loc.0 / ellps.a;
                let lat = 2.0 * (loc.1 / ellps.a).exp().atan() - std::f64::consts::FRAC_PI_2;
                (lat.to_degrees(), lon.to_degrees(), loc.2)
            }
            Projection::LambertConformalConic {
                lat_0,
                lat_1,
                lat_2,
                lon_0,
                x_0,
                y_0,
                ellps,
            } => lcc_inverse(
                &ellps,
                [lat_0, lat_1, lat_2, lon_0].map(f64::to_radians),
                loc.0 - x_0,
                loc.1 - y_0,
                loc.2,
            ),
            Projection::Legacy { .. } => unreachable!(),
        }
    }
}

/// `TransformToGeoLocation*`'s meridional arc to 6th order.
fn meridional_arc(e: &Ellipsoid, phi: f64) -> f64 {
    let e2 = e.e2();
    let (e4, e6) = (e2 * e2, e2 * e2 * e2);
    e.a * ((1.0 - e2 / 4.0 - 3.0 * e4 / 64.0 - 5.0 * e6 / 256.0) * phi
        - (3.0 * e2 / 8.0 + 3.0 * e4 / 32.0 + 45.0 * e6 / 1024.0) * (2.0 * phi).sin()
        + (15.0 * e4 / 256.0 + 45.0 * e6 / 1024.0) * (4.0 * phi).sin()
        - (35.0 * e6 / 3072.0) * (6.0 * phi).sin())
}

/// Snyder's transverse Mercator inverse to 6th order, from the meridional
/// distance `m` and the easting `x` (both unscaled, off the false origin).
fn tm_inverse(e: &Ellipsoid, lon_0: f64, m: f64, x: f64, z: f64) -> (f64, f64, f64) {
    let a = e.a;
    let e2 = e.e2();
    let ep2 = e.ep2();
    let (e4, e6) = (e2 * e2, e2 * e2 * e2);
    let mu = m / (a * (1.0 - e2 / 4.0 - 3.0 * e4 / 64.0 - 5.0 * e6 / 256.0));
    let e1 = (1.0 - (1.0 - e2).sqrt()) / (1.0 + (1.0 - e2).sqrt());
    let (e1_2, e1_3, e1_4) = (e1 * e1, e1 * e1 * e1, e1 * e1 * e1 * e1);
    let phi1 = mu
        + (3.0 * e1 / 2.0 - 27.0 * e1_3 / 32.0) * (2.0 * mu).sin()
        + (21.0 * e1_2 / 16.0 - 55.0 * e1_4 / 32.0) * (4.0 * mu).sin()
        + (151.0 * e1_3 / 96.0) * (6.0 * mu).sin()
        + (1097.0 * e1_4 / 512.0) * (8.0 * mu).sin();
    let (sin1, cos1, tan1) = (phi1.sin(), phi1.cos(), phi1.tan());
    let n = a / (1.0 - e2 * sin1 * sin1).sqrt();
    let r = a * (1.0 - e2) / (1.0 - e2 * sin1 * sin1).powf(1.5);
    let t = tan1 * tan1;
    let c = ep2 * cos1 * cos1;
    let d = x / n;
    let lat = phi1
        - (n * tan1 / r)
            * ((d * d) / 2.0
                - (5.0 + 3.0 * t + 10.0 * c - 4.0 * c * c - 9.0 * ep2) * d.powi(4) / 24.0
                + (61.0 + 90.0 * t + 298.0 * c + 45.0 * t * t - 252.0 * ep2 - 3.0 * c * c)
                    * d.powi(6)
                    / 720.0);
    let mut lon = lon_0
        + (d - (1.0 + 2.0 * t + c) * d.powi(3) / 6.0
            + (5.0 - 2.0 * c + 28.0 * t + 3.0 * c * c + 8.0 * ep2 + 24.0 * t * t) * d.powi(5)
                / 120.0)
            / cos1;
    lon = lon.sin().atan2(lon.cos());
    (lat.to_degrees(), lon.to_degrees(), z)
}

/// `TransformToGeoLocationLambertConformalConic`; angles in radians, `x` and
/// `y` off the false origin.
fn lcc_inverse(
    e: &Ellipsoid,
    [lat_0, lat_1, lat_2, lon_0]: [f64; 4],
    x: f64,
    y: f64,
    z: f64,
) -> (f64, f64, f64) {
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};
    let a = e.a;
    let e2 = e.e2();
    let ec = e2.sqrt();
    let m = |phi: f64| phi.cos() / (1.0 - e2 * phi.sin() * phi.sin()).sqrt();
    let t_of = |phi: f64| {
        (FRAC_PI_4 - phi / 2.0).tan()
            / ((1.0 - ec * phi.sin()) / (1.0 + ec * phi.sin())).powf(ec / 2.0)
    };
    let (m1, m2) = (m(lat_1), m(lat_2));
    let (t0, t1, t2) = (t_of(lat_0), t_of(lat_1), t_of(lat_2));
    let n = (m1.ln() - m2.ln()) / (t1.ln() - t2.ln());
    let f = m1 / (n * t1.powf(n));
    let rho0 = a * f * t0.powf(n);
    let sgn = if n >= 0.0 { 1.0 } else { -1.0 };
    let yy = rho0 - y;
    let rho = sgn * x.hypot(yy);
    let theta = (sgn * x).atan2(sgn * yy);
    let t = (rho / (a * f)).powf(1.0 / n);
    let mut lat = FRAC_PI_2 - 2.0 * t.atan();
    for _ in 0..10 {
        let next = FRAC_PI_2
            - 2.0 * (t * ((1.0 - ec * lat.sin()) / (1.0 + ec * lat.sin())).powf(0.5 * ec)).atan();
        if (next - lat).abs() < 1e-12 {
            lat = next;
            break;
        }
        lat = next;
    }
    let mut lon = lon_0 + theta / n;
    lon = lon.sin().atan2(lon.cos());
    (lat.to_degrees(), lon.to_degrees(), z)
}

/// 0.10.0's `ParseGeoReference`: `+lat_0=` and `+lon_0=` among the
/// blank-separated words, (42, 2) when either is missing.
fn legacy(proj: &str) -> Projection {
    let (mut lat_0, mut lon_0) = (f64::NAN, f64::NAN);
    for word in proj.split(' ') {
        let kv: Vec<&str> = word.split('=').collect();
        if kv.len() != 2 {
            continue;
        }
        match kv[0] {
            "+lat_0" => lat_0 = stod(kv[1]).unwrap_or(f64::NAN),
            "+lon_0" => lon_0 = stod(kv[1]).unwrap_or(f64::NAN),
            _ => {}
        }
    }
    if lat_0.is_nan() || lon_0.is_nan() {
        (lat_0, lon_0) = (42.0, 2.0);
    }
    Projection::Legacy { lat_0, lon_0 }
}

/// 0.10.0's `GeoLocation::Transform`: CARLA's x east and -y north, in metres
/// on a Mercator scaled by the cosine of the reference latitude.
fn legacy_transform(lat_0: f64, lon_0: f64, x: f64, y: f64, z: f64) -> (f64, f64, f64) {
    const R: f64 = 6378137.0;
    let scale = lat_0.to_radians().cos();
    let mx = scale * lon_0.to_radians() * R + x;
    let my = scale * R * ((90.0 + lat_0) * std::f64::consts::PI / 360.0).tan().ln() - y;
    let lon = mx * 180.0 / (std::f64::consts::PI * R * scale);
    let lat = 360.0 * (my / (R * scale)).exp().atan() / std::f64::consts::PI - 90.0;
    (lat, lon, z)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The Nishi-Shinjuku map's geoReference (autoware_carla_scenario's
    /// fixture): an MGRS grid square as a UTM zone 54 transverse Mercator.
    const NISHISHINJUKU: &str = "+proj=tmerc +lat_0=0 +lon_0=141 +k=0.9996 \
        +x_0=118344.27 +y_0=-3950137.43 +datum=WGS84 +units=m +no_defs";

    #[test]
    fn the_scale_factor_is_read_from_k_alone() {
        let k = GeoReference::parse(Some(NISHISHINJUKU), None, Mode::Ue58Dev);
        let Projection::TransverseMercator {
            k: scale, x_0, y_0, ..
        } = k.projection
        else {
            panic!("{:?}", k.projection)
        };
        assert_eq!((scale, x_0, y_0), (0.9996, 118344.27, -3950137.43));
        let k_0 = NISHISHINJUKU.replace("+k=", "+k_0=");
        let k_0 = GeoReference::parse(Some(&k_0), None, Mode::Ue58Dev);
        let Projection::TransverseMercator { k: scale, .. } = k_0.projection else {
            panic!()
        };
        assert_eq!(scale, 1.0);
    }

    /// Within 1e-6 degrees (10 cm) of pyproj's, for points within a few
    /// kilometres.
    fn near(got: (f64, f64, f64), lat: f64, lon: f64) {
        assert!(
            (got.0 - lat).abs() < 1e-6 && (got.1 - lon).abs() < 1e-6,
            "{got:?} vs {lat} {lon}"
        );
    }

    #[test]
    fn an_mgrs_frame_projects_as_pyproj_does() {
        // CARLA (0, 0) is UTM 54N (381655.73, 3950137.43).
        let g = GeoReference::parse(Some(NISHISHINJUKU), None, Mode::Ue58Dev);
        near(
            g.geolocation(0.0, 0.0, 0.0),
            35.68804845207003,
            139.69209391670495,
        );
        assert_eq!(g.geolocation(0.0, 0.0, 3.0).2, 3.0);
        // 1 km north is CARLA y -1000.
        near(
            g.geolocation(0.0, -1000.0, 0.0),
            35.69706250236094,
            139.6919467193925,
        );
        near(
            g.geolocation(2345.0, -1234.0, 0.0),
            35.69945065337497,
            139.71782624442682,
        );
    }

    #[test]
    fn ue5_dev_takes_carla_y_as_the_northing() {
        let ue58 = GeoReference::parse(Some(NISHISHINJUKU), None, Mode::Ue58Dev);
        let ue5 = GeoReference::parse(Some(NISHISHINJUKU), None, Mode::Ue5Dev);
        let (lat58, lon58, _) = ue58.geolocation(120.0, -340.0, 0.0);
        let (lat5, lon5, _) = ue5.geolocation(120.0, 340.0, 0.0);
        assert!((lat58 - lat5).abs() < 1e-12 && (lon58 - lon5).abs() < 1e-12);
        let carla10 = GeoReference::parse(Some(NISHISHINJUKU), None, Mode::Carla10);
        assert_eq!(
            carla10.geolocation(120.0, -340.0, 0.0),
            ue58.geolocation(120.0, -340.0, 0.0)
        );
    }

    #[test]
    fn the_projection_inverts_libcarlas_forward_series() {
        // LibCarla's GeoLocationToTransformTransverseMercator, as ported here
        // for the test: projecting the geolocation back gives the location.
        let g = GeoReference::parse(Some(NISHISHINJUKU), None, Mode::Ue58Dev);
        let Projection::TransverseMercator {
            lat_0,
            lon_0,
            k,
            x_0,
            y_0,
            ellps,
        } = g.projection
        else {
            panic!()
        };
        let (x, y) = (2345.0, -1234.0);
        let (lat, lon, _) = g.geolocation(x, y, 0.0);
        let (lat, lon, lat_0) = (lat.to_radians(), lon.to_radians(), lat_0.to_radians());
        let dlon = (lon - lon_0.to_radians())
            .sin()
            .atan2((lon - lon_0.to_radians()).cos());
        let (e2, ep2) = (ellps.e2(), ellps.ep2());
        let n = ellps.a / (1.0 - e2 * lat.sin().powi(2)).sqrt();
        let t = lat.tan().powi(2);
        let c = ep2 * lat.cos().powi(2);
        let a = lat.cos() * dlon;
        let fx = x_0
            + k * n
                * (a + (1.0 - t + c) * a.powi(3) / 6.0
                    + (5.0 - 18.0 * t + t * t + 72.0 * c - 58.0 * ep2) * a.powi(5) / 120.0);
        let fy = y_0
            + k * ((meridional_arc(&ellps, lat) - meridional_arc(&ellps, lat_0))
                + n * lat.tan()
                    * (a * a / 2.0
                        + (5.0 - t + 9.0 * c + 4.0 * c * c) * a.powi(4) / 24.0
                        + (61.0 - 58.0 * t + t * t + 600.0 * c - 330.0 * ep2) * a.powi(6) / 720.0));
        assert!((fx - x).abs() < 0.01 && (fy + y).abs() < 0.01, "{fx} {fy}");
    }

    #[test]
    fn utm_with_an_offset_differs_in_1_0() {
        let proj = "+proj=utm +zone=54 +datum=WGS84";
        let offset = Some(Offset::new(381655.73, 3950137.43, 0.0, 0.0));
        let ue58 = GeoReference::parse(Some(proj), offset, Mode::Ue58Dev);
        let ue5 = GeoReference::parse(Some(proj), offset, Mode::Ue5Dev);
        let carla10 = GeoReference::parse(Some(proj), offset, Mode::Carla10);
        // ue58-dev and ue5-dev hand the offset CARLA's y, which it negates:
        // the same point as the tmerc frame above.
        let (lat, lon, _) = ue58.geolocation(0.0, -1000.0, 0.0);
        assert_eq!(ue5.geolocation(0.0, -1000.0, 0.0), (lat, lon, 0.0));
        near((lat, lon, 0.0), 35.69706250236094, 139.6919467193925);
        // 1.0 negates it first, so its latitude runs the other way.
        let (lat10, _, _) = carla10.geolocation(0.0, -1000.0, 0.0);
        assert!(lat10 < 35.688, "{lat10}");
    }

    #[test]
    fn a_map_without_a_projection_is_a_transverse_mercator_at_the_origin() {
        let g = GeoReference::parse(None, None, Mode::Carla10);
        let (lat, lon, _) = g.geolocation(0.0, 0.0, 0.0);
        assert!(lat.abs() < 1e-12 && lon.abs() < 1e-12);
        let (_, east, _) = g.geolocation(111_319.49, 0.0, 0.0);
        assert!((east - 1.0).abs() < 1e-3, "{east}");
    }

    #[test]
    fn parameters_are_read_as_libcarla_reads_them() {
        let p = parameters("+proj=tmerc +lat_0=49 +no_defs +towgs84=0,0,0 +title='a b' +k=1+x_0=5");
        let get = |k: &str| p.iter().find(|(key, _)| key == k).map(|(_, v)| v.as_str());
        assert_eq!(get("proj"), Some("tmerc"));
        assert_eq!(get("lat_0"), Some("49"));
        assert_eq!(get("no_defs"), Some(""));
        assert_eq!(get("towgs84"), Some("0,0,0"));
        assert_eq!(get("title"), Some("'a b'"));
        // A value ends at a `+`.
        assert_eq!((get("k"), get("x_0")), (Some("1"), Some("5")));
        let e = Params(parameters("+ellps=Bessel")).ellipsoid();
        assert_eq!(e, Ellipsoid::named("bessel").unwrap());
        assert_eq!(Params(vec![]).ellipsoid(), Ellipsoid::WGS84);
    }

    #[test]
    fn legacy_reads_lat_0_and_lon_0_on_a_scaled_mercator() {
        let g = GeoReference::parse(Some("+proj=tmerc +lat_0=49 +lon_0=8"), None, Mode::Legacy);
        let (lat, lon, alt) = g.geolocation(0.0, 0.0, 1.5);
        assert!((lat - 49.0).abs() < 1e-9 && (lon - 8.0).abs() < 1e-9 && alt == 1.5);
        assert!(g.geolocation(0.0, -1000.0, 0.0).0 > 49.0);
        let none = GeoReference::parse(Some("+proj=tmerc"), None, Mode::Legacy);
        assert_eq!(
            none.projection,
            Projection::Legacy {
                lat_0: 42.0,
                lon_0: 2.0
            }
        );
    }
}
