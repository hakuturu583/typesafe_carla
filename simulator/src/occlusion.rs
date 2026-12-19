//! The static background of a map, from its point cloud map: what hides one
//! road user from another.
//!
//! A CARLA content pack built for Autoware carries, beside its level, the
//! map's Autoware map directory -- the Lanelet2 map, `map_projector_info.yaml`
//! and the point cloud map `pointcloud_map.pcd` -- and lists it in
//! `Content/Config/roadgen_asset.json` (the `autoware` format of the map;
//! [`autoware_maps`], read into `content::PackMap::autoware`). The point cloud is the static background --
//! buildings, walls, hedges, trees, poles -- in the map's frame, CARLA's world
//! frame with y flipped (Autoware's, right-handed: `y_map = -y_carla`).
//!
//! [`Occlusion`] holds it as occupied voxels and answers whether the
//! straight line between two points crosses one ([`Occlusion::visible`]):
//!
//! * the ground is the lowest point of each [`GROUND_CELL_M`] cell;
//! * a point between [`OBSTACLE_MIN_HEIGHT_M`] and [`OBSTACLE_MAX_HEIGHT_M`]
//!   above it occupies its [`VOXEL_M`] voxel: the road surface, kerbs and low
//!   verges do not block a line of sight, and neither do tree crowns and eaves
//!   above it;
//! * voxels are grouped by the cells they stand on, touching cells (sides or
//!   corners) in one group, and a group whose box is under
//!   [`OCCLUDER_MIN_SIZE_M`] on its longer side is dropped: poles, posts,
//!   hydrants, sign boxes and tree trunks hide no car;
//! * a line of sight is sampled every half voxel, but for
//!   [`END_CLEARANCE_M`] next to either end (the voxels of the observer's and
//!   the target's own surroundings).
//!
//! The simulator's `sensor.other.obstacle` does not see through it (`world`),
//! and autoware_carla_scenario reads it through the Python binding
//! (`mini_carla._native.Occlusion`) for a route search's sight distances.
//! Both read only a content pack's Autoware point cloud map.

use std::collections::{HashMap, HashSet};
use std::io::{BufRead, BufReader, Read};
use std::path::{Path, PathBuf};

/// Edge of a voxel (m).
pub const VOXEL_M: f64 = 0.5;
/// How high above the ground a point must be to block a line of sight (m).
pub const OBSTACLE_MIN_HEIGHT_M: f64 = 0.5;
/// How high above the ground a point may be and still block one (m).
pub const OBSTACLE_MAX_HEIGHT_M: f64 = 3.0;
/// The smallest occluder: the longer side of the box around a group of
/// touching occupied cells (m).
pub const OCCLUDER_MIN_SIZE_M: f64 = 2.0;
/// Edge of the cells the ground height is taken over (m).
pub const GROUND_CELL_M: f64 = 4.0;
/// The part of a line of sight next to either end not tested (m).
pub const END_CLEARANCE_M: f64 = 1.0;

/// The pack's asset file: which of a map's formats is where.
pub const ASSET_FILE: &str = "Content/Config/roadgen_asset.json";

type Cell = (i64, i64);
type Voxel = (i64, i64, i64);

/// The static background as occupied voxels (see the module docs).
#[derive(Clone, Debug, Default)]
pub struct Occlusion {
    ground: HashMap<Cell, f64>,
    voxels: HashSet<Voxel>,
}

fn cell_of(x: f64, y: f64, edge: f64) -> Cell {
    ((x / edge).floor() as i64, (y / edge).floor() as i64)
}

impl Occlusion {
    /// The occlusion of a point cloud given as `[x, y, z]` points.
    pub fn from_points(points: &[[f64; 3]]) -> Occlusion {
        let mut ground: HashMap<Cell, f64> = HashMap::new();
        for p in points {
            let g = ground
                .entry(cell_of(p[0], p[1], GROUND_CELL_M))
                .or_insert(f64::INFINITY);
            if p[2] < *g {
                *g = p[2];
            }
        }
        let mut band: HashSet<Voxel> = HashSet::new();
        for p in points {
            let g = ground[&cell_of(p[0], p[1], GROUND_CELL_M)];
            let h = p[2] - g;
            if (OBSTACLE_MIN_HEIGHT_M..=OBSTACLE_MAX_HEIGHT_M).contains(&h) {
                band.insert((
                    (p[0] / VOXEL_M).floor() as i64,
                    (p[1] / VOXEL_M).floor() as i64,
                    (p[2] / VOXEL_M).floor() as i64,
                ));
            }
        }
        let large = large_cells(
            band.iter().map(|v| (v.0, v.1)).collect(),
            OCCLUDER_MIN_SIZE_M / VOXEL_M,
        );
        let voxels = band
            .into_iter()
            .filter(|v| large.contains(&(v.0, v.1)))
            .collect();
        Occlusion { ground, voxels }
    }

    /// The occlusion of the point cloud map read from `paths` ([`read_pcd`]).
    pub fn from_files(paths: &[PathBuf]) -> Result<Occlusion, String> {
        let mut points = vec![];
        for p in paths {
            points.extend(read_pcd(p)?);
        }
        Ok(Occlusion::from_points(&points))
    }

    /// How many voxels are occupied.
    pub fn len(&self) -> usize {
        self.voxels.len()
    }

    pub fn is_empty(&self) -> bool {
        self.voxels.is_empty()
    }

    /// The ground under `(x, y)`: the lowest point of its cell, if it has any.
    pub fn ground_at(&self, x: f64, y: f64) -> Option<f64> {
        self.ground.get(&cell_of(x, y, GROUND_CELL_M)).copied()
    }

    /// How far from `from` towards `to` the line between them first crosses
    /// an occupied voxel, if it does (the ends' [`END_CLEARANCE_M`] apart).
    pub fn first_blocked(&self, from: [f64; 3], to: [f64; 3]) -> Option<f64> {
        if self.voxels.is_empty() {
            return None;
        }
        let d = [to[0] - from[0], to[1] - from[1], to[2] - from[2]];
        let length = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        if length <= 2.0 * END_CLEARANCE_M {
            return None;
        }
        let step = VOXEL_M / 2.0;
        let steps = (length / step).ceil() as usize;
        for i in 0..=steps {
            let along = length * i as f64 / steps as f64;
            if along <= END_CLEARANCE_M || along >= length - END_CLEARANCE_M {
                continue;
            }
            let f = along / length;
            let v = (
                ((from[0] + f * d[0]) / VOXEL_M).floor() as i64,
                ((from[1] + f * d[1]) / VOXEL_M).floor() as i64,
                ((from[2] + f * d[2]) / VOXEL_M).floor() as i64,
            );
            if self.voxels.contains(&v) {
                return Some(along);
            }
        }
        None
    }

    /// Whether `to` is seen from `from`: no occupied voxel lies on the line
    /// between them.
    pub fn visible(&self, from: [f64; 3], to: [f64; 3]) -> bool {
        self.first_blocked(from, to).is_none()
    }
}

/// The cells of `cells` in a group of touching cells (sides or corners)
/// whose box has a side of `size` cells or more.
fn large_cells(cells: HashSet<Cell>, size: f64) -> HashSet<Cell> {
    let list: Vec<Cell> = cells.iter().copied().collect();
    let index: HashMap<Cell, usize> = list.iter().enumerate().map(|(i, c)| (*c, i)).collect();
    let mut parent: Vec<usize> = (0..list.len()).collect();
    fn root(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    for (i, c) in list.iter().enumerate() {
        for (di, dj) in [(1, 0), (0, 1), (1, 1), (1, -1)] {
            if let Some(&j) = index.get(&(c.0 + di, c.1 + dj)) {
                let (a, b) = (root(&mut parent, i), root(&mut parent, j));
                if a != b {
                    parent[a] = b;
                }
            }
        }
    }
    let mut boxes: HashMap<usize, (i64, i64, i64, i64)> = HashMap::new();
    for (i, c) in list.iter().enumerate() {
        let r = root(&mut parent, i);
        let b = boxes.entry(r).or_insert((c.0, c.0, c.1, c.1));
        b.0 = b.0.min(c.0);
        b.1 = b.1.max(c.0);
        b.2 = b.2.min(c.1);
        b.3 = b.3.max(c.1);
    }
    list.iter()
        .enumerate()
        .filter(|(i, _)| {
            let b = boxes[&root(&mut parent, *i)];
            ((b.1 - b.0).max(b.3 - b.2) + 1) as f64 >= size
        })
        .map(|(_, c)| *c)
        .collect()
}

// --- PCD files ----------------------------------------------------------------

const LFS_POINTER: &[u8] = b"version https://git-lfs";

/// The `x y z` of every finite point of the PCD file `path`. `DATA ascii`
/// and `DATA binary` are read; `binary_compressed` and a Git LFS pointer in
/// place of the file are refused.
pub fn read_pcd(path: &Path) -> Result<Vec<[f64; 3]>, String> {
    let file = std::fs::File::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut r = BufReader::new(file);
    if r.fill_buf()
        .map(|b| b.starts_with(LFS_POINTER))
        .unwrap_or(false)
    {
        return Err(format!(
            "{} is a Git LFS pointer, not the point cloud: fetch it (git lfs pull)",
            path.display()
        ));
    }
    let (mut fields, mut sizes, mut types, mut counts) = (vec![], vec![], vec![], vec![]);
    let mut points = 0usize;
    let data;
    loop {
        let mut line = String::new();
        if r.read_line(&mut line)
            .map_err(|e| format!("{}: {e}", path.display()))?
            == 0
        {
            return Err(format!("{}: no DATA line; not a PCD file", path.display()));
        }
        let mut words = line.split_whitespace();
        let Some(key) = words.next() else { continue };
        if key.starts_with('#') {
            continue;
        }
        let values: Vec<String> = words.map(str::to_string).collect();
        match key.to_ascii_uppercase().as_str() {
            "FIELDS" => fields = values,
            "SIZE" => sizes = values.iter().map(|v| v.parse().unwrap_or(0)).collect(),
            "TYPE" => types = values.iter().map(|v| v.to_ascii_uppercase()).collect(),
            "COUNT" => counts = values.iter().map(|v| v.parse().unwrap_or(1)).collect(),
            "POINTS" => points = values.first().and_then(|v| v.parse().ok()).unwrap_or(0),
            "DATA" => {
                data = values
                    .first()
                    .cloned()
                    .unwrap_or_default()
                    .to_ascii_lowercase();
                break;
            }
            _ => {}
        }
    }
    if counts.is_empty() {
        counts = vec![1usize; fields.len()];
    }
    if fields.len() != sizes.len() || fields.len() != types.len() || fields.len() != counts.len() {
        return Err(format!(
            "{}: FIELDS, SIZE, TYPE and COUNT disagree",
            path.display()
        ));
    }
    let column = |axis: &str| -> Result<usize, String> {
        let k = fields
            .iter()
            .position(|f| f == axis)
            .ok_or_else(|| format!("{}: no {axis} field", path.display()))?;
        Ok(counts[..k].iter().sum())
    };
    let xyz = [column("x")?, column("y")?, column("z")?];
    let mut out = Vec::with_capacity(points);
    match data.as_str() {
        "ascii" => {
            for line in r.lines() {
                let line = line.map_err(|e| format!("{}: {e}", path.display()))?;
                let v: Vec<f64> = line
                    .split_whitespace()
                    .map(|w| w.parse().unwrap_or(f64::NAN))
                    .collect();
                if v.is_empty() {
                    continue;
                }
                let p = xyz.map(|c| v.get(c).copied().unwrap_or(f64::NAN));
                if p.iter().all(|c| c.is_finite()) {
                    out.push(p);
                }
            }
        }
        "binary" => {
            // Each column's byte offset, and the reader of x, y and z.
            let mut offsets = vec![];
            let mut row = 0usize;
            let mut kinds = vec![];
            for k in 0..fields.len() {
                for _ in 0..counts[k] {
                    offsets.push(row);
                    kinds.push((types[k].as_str(), sizes[k]));
                    row += sizes[k];
                }
            }
            let mut readers = [binary_reader("F", 4).unwrap(); 3];
            for (reader, c) in readers.iter_mut().zip(xyz) {
                let (t, size) = kinds[c];
                *reader = binary_reader(t, size).ok_or_else(|| {
                    format!("{}: TYPE {t} SIZE {size} is not read", path.display())
                })?;
            }
            let mut body = vec![0u8; row * points];
            r.read_exact(&mut body)
                .map_err(|e| format!("{}: {e} (POINTS {points})", path.display()))?;
            for i in 0..points {
                let at = i * row;
                let p = [0, 1, 2].map(|a| readers[a](&body[at + offsets[xyz[a]]..]));
                if p.iter().all(|c| c.is_finite()) {
                    out.push(p);
                }
            }
        }
        other => {
            return Err(format!(
                "{}: DATA {other} is not read (ascii or binary); convert it with \
                 pcl_convert_pcd_ascii_binary",
                path.display()
            ))
        }
    }
    Ok(out)
}

/// How to read a binary PCD value of `TYPE` `t` and `SIZE` `size`
/// (little-endian), or `None` for one that is not read.
fn binary_reader(t: &str, size: usize) -> Option<fn(&[u8]) -> f64> {
    Some(match (t, size) {
        ("F", 4) => |b| f32::from_le_bytes(b[..4].try_into().unwrap()) as f64,
        ("F", 8) => |b| f64::from_le_bytes(b[..8].try_into().unwrap()),
        ("I", 1) => |b| b[0] as i8 as f64,
        ("U", 1) => |b| b[0] as f64,
        ("I", 2) => |b| i16::from_le_bytes(b[..2].try_into().unwrap()) as f64,
        ("U", 2) => |b| u16::from_le_bytes(b[..2].try_into().unwrap()) as f64,
        ("I", 4) => |b| i32::from_le_bytes(b[..4].try_into().unwrap()) as f64,
        ("U", 4) => |b| u32::from_le_bytes(b[..4].try_into().unwrap()) as f64,
        _ => return None,
    })
}

// --- where a pack keeps its point cloud map -------------------------------------

/// A content pack map's Autoware map directory, with a point cloud map.
#[derive(Clone, Debug, PartialEq)]
pub struct AutowareMap {
    /// The directory: Lanelet2 map, `map_projector_info.yaml`, point cloud.
    pub dir: PathBuf,
    /// Its point cloud map, which exists.
    pub pointcloud: PathBuf,
}

impl AutowareMap {
    /// Whether the map's frame is CARLA's with y flipped, as the simulator
    /// reads it: a `Local` projector (`map_projector_info.yaml`), or none
    /// named. Any other (MGRS, UTM, ...) puts the map off by its projector's
    /// offset, which the simulator does not know.
    pub fn in_carla_frame(&self) -> bool {
        let Ok(text) = std::fs::read_to_string(self.dir.join("map_projector_info.yaml")) else {
            return true;
        };
        text.lines()
            .filter_map(|l| l.trim().strip_prefix("projector_type:"))
            .all(|v| v.trim().trim_matches(['"', '\'']) == "Local")
    }
}

/// The Autoware maps with a point cloud map of the content pack at
/// `pack_dir`, by short map name: the `autoware` formats of its
/// [`ASSET_FILE`] (none without one).
pub fn autoware_maps(pack_dir: &Path) -> Vec<(String, AutowareMap)> {
    let Some(maps) = std::fs::read_to_string(pack_dir.join(ASSET_FILE))
        .ok()
        .and_then(|t| serde_json::from_str::<serde_json::Value>(&t).ok())
        .and_then(|j| j.get("maps")?.as_object().cloned())
    else {
        return vec![];
    };
    maps.iter()
        .filter_map(|(name, entry)| Some((name.clone(), autoware_entry(pack_dir, entry)?)))
        .collect()
}

/// The point cloud map of a map's `autoware` format in the asset file.
fn autoware_entry(pack_dir: &Path, entry: &serde_json::Value) -> Option<AutowareMap> {
    let autoware = entry.get("formats")?.get("autoware")?;
    let dir = pack_dir.join(autoware.get("path")?.as_str()?);
    let files = autoware.get("files");
    let named = files
        .and_then(|f| f.get("pointcloud_map"))
        .and_then(|p| p.as_str())
        .map(|p| {
            // A path relative to the pack folder, or to the Autoware folder.
            let in_pack = pack_dir.join(p);
            if in_pack.is_file() {
                in_pack
            } else {
                dir.join(p)
            }
        })
        .unwrap_or_else(|| dir.join("pointcloud_map.pcd"));
    named.is_file().then_some(AutowareMap {
        dir,
        pointcloud: named,
    })
}

/// The point cloud map of the Autoware map directory that `path` (the
/// directory, or a file in it such as its `lanelet2_map.osm`) is
/// ([`autoware_map_at`]). `None` for anything else: a map that is not a
/// content pack's Autoware map has no static background.
pub fn autoware_pointcloud(path: &Path) -> Option<PathBuf> {
    autoware_map_at(path).map(|m| m.pointcloud)
}

/// The Autoware map directory that `path` (the directory, or a file in it)
/// is, with a point cloud map: found by walking up to the content pack
/// holding it (its `carla-pack.json`) and looking the directory up among the
/// `autoware` formats of the pack's [`ASSET_FILE`]. A file that is a link is
/// taken where it sits; resolve it first to look where it points.
pub fn autoware_map_at(path: &Path) -> Option<AutowareMap> {
    // The directory, resolved -- not a file in it, which may be a link to a
    // file elsewhere.
    let dir = if path.is_dir() {
        std::fs::canonicalize(path).ok()?
    } else {
        std::fs::canonicalize(path.parent()?).ok()?
    };
    let mut pack = dir.parent();
    while let Some(p) = pack {
        if p.join(crate::content::MANIFEST).is_file() {
            return autoware_maps(p)
                .into_iter()
                .find(|(_, m)| std::fs::canonicalize(&m.dir).ok().as_deref() == Some(dir.as_path()))
                .map(|(_, m)| m);
        }
        pack = p.parent();
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ground(half: f64) -> Vec<[f64; 3]> {
        let mut v = vec![];
        let mut x = -half;
        while x <= half {
            let mut y = -half;
            while y <= half {
                v.push([x, y, 0.0]);
                y += 1.0;
            }
            x += 1.0;
        }
        v
    }

    fn wall(a: (f64, f64), b: (f64, f64), height: f64) -> Vec<[f64; 3]> {
        let length = ((b.0 - a.0).powi(2) + (b.1 - a.1).powi(2)).sqrt();
        let mut v = vec![];
        let mut s = 0.0;
        while s <= length + 1e-9 {
            let mut z = 0.0;
            while z <= height + 1e-9 {
                let f = if length > 0.0 { s / length } else { 0.0 };
                v.push([a.0 + f * (b.0 - a.0), a.1 + f * (b.1 - a.1), z]);
                z += 0.25;
            }
            s += 0.25;
        }
        v
    }

    #[test]
    fn a_wall_hides_what_is_behind_it() {
        let mut points = ground(30.0);
        points.extend(wall((5.0, -10.0), (5.0, 10.0), 4.0));
        let o = Occlusion::from_points(&points);
        assert!(!o.visible([0.0, 0.0, 1.2], [10.0, 0.0, 1.3]));
        assert!(o.visible([0.0, 0.0, 1.2], [-10.0, 0.0, 1.3]));
        let hit = o.first_blocked([0.0, 0.0, 1.2], [10.0, 0.0, 1.3]).unwrap();
        assert!((4.5..=5.5).contains(&hit), "{hit}");
    }

    #[test]
    fn a_pole_a_low_wall_and_a_high_canopy_hide_nothing() {
        let mut points = ground(30.0);
        points.extend(wall((5.0, 0.0), (5.2, 0.0), 8.0)); // pole
        points.extend(wall((5.0, 3.0), (5.0, 20.0), 0.4)); // low wall
                                                           // A canopy 4-6 m up, 10 m wide.
        for x in 0..20 {
            for y in 0..20 {
                points.push([
                    -15.0 + x as f64 * 0.5,
                    -5.0 + y as f64 * 0.5,
                    4.0 + (x % 4) as f64 * 0.5,
                ]);
            }
        }
        let o = Occlusion::from_points(&points);
        assert!(o.visible([0.0, 0.0, 1.2], [10.0, 0.0, 1.3]));
        assert!(o.visible([0.0, 5.0, 1.2], [10.0, 5.0, 1.3]));
        assert!(o.visible([0.0, 0.0, 1.2], [-20.0, 0.0, 1.3]));
        assert_eq!(o.ground_at(1.0, 1.0), Some(0.0));
    }

    #[test]
    fn reads_ascii_and_binary_pcd() {
        let dir = std::env::temp_dir().join(format!("mc-occl-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let header = |data: &str| {
            format!(
                "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n\
                 COUNT 1 1 1 1\nWIDTH 2\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 2\nDATA {data}\n"
            )
        };
        let ascii = dir.join("a.pcd");
        std::fs::write(&ascii, header("ascii") + "1 2 3 9\n-4.5 5.25 0.5 9\n").unwrap();
        let binary = dir.join("b.pcd");
        let mut bytes = header("binary").into_bytes();
        for v in [1.0f32, 2.0, 3.0, 9.0, -4.5, 5.25, 0.5, 9.0] {
            bytes.extend_from_slice(&v.to_le_bytes());
        }
        std::fs::write(&binary, bytes).unwrap();
        let want = vec![[1.0, 2.0, 3.0], [-4.5, 5.25, 0.5]];
        assert_eq!(read_pcd(&ascii).unwrap(), want);
        assert_eq!(read_pcd(&binary).unwrap(), want);
        let compressed = dir.join("c.pcd");
        std::fs::write(&compressed, header("binary_compressed")).unwrap();
        assert!(read_pcd(&compressed)
            .unwrap_err()
            .contains("binary_compressed"));
        let pointer = dir.join("d.pcd");
        std::fs::write(&pointer, "version https://git-lfs.github.com/spec/v1\n").unwrap();
        assert!(read_pcd(&pointer).unwrap_err().contains("LFS"));
        std::fs::remove_dir_all(&dir).ok();
    }

    #[test]
    fn finds_a_pack_s_autoware_point_cloud() {
        let pack = std::env::temp_dir().join(format!("mc-occl-pack-{}", std::process::id()));
        let auto = pack.join("Content/HDMaps/Town/autoware");
        std::fs::create_dir_all(&auto).unwrap();
        std::fs::create_dir_all(pack.join("Content/Config")).unwrap();
        std::fs::write(pack.join("carla-pack.json"), r#"{"name": "TownPack"}"#).unwrap();
        // The Lanelet2 map a link to a file outside the pack, as an unpacked
        // pack may hold it: the folder it is in counts, not where it points.
        let outside = pack.with_extension("osm");
        std::fs::write(&outside, "").unwrap();
        #[cfg(unix)]
        std::os::unix::fs::symlink(&outside, auto.join("lanelet2_map.osm")).unwrap();
        #[cfg(not(unix))]
        std::fs::write(auto.join("lanelet2_map.osm"), "").unwrap();
        assert!(autoware_maps(&pack).is_empty());
        assert_eq!(autoware_pointcloud(&auto.join("lanelet2_map.osm")), None);
        std::fs::write(
            pack.join(ASSET_FILE),
            r#"{"schema": 1, "maps": {"Town": {"formats": {"autoware": {"type": "directory",
               "path": "Content/HDMaps/Town/autoware",
               "files": {"pointcloud_map": "Content/HDMaps/Town/autoware/pointcloud_map.pcd"}}}}}}"#,
        )
        .unwrap();
        // Listed, but not there.
        assert!(autoware_maps(&pack).is_empty());
        std::fs::write(auto.join("pointcloud_map.pcd"), "").unwrap();
        let pcd = std::fs::canonicalize(auto.join("pointcloud_map.pcd")).unwrap();
        let maps = autoware_maps(&pack);
        assert_eq!(maps.len(), 1);
        assert_eq!(maps[0].0, "Town");
        assert_eq!(std::fs::canonicalize(&maps[0].1.pointcloud).unwrap(), pcd);
        // No projector info, or a Local one: CARLA's frame; MGRS is not.
        assert!(maps[0].1.in_carla_frame());
        let info = auto.join("map_projector_info.yaml");
        std::fs::write(&info, "projector_type: Local\n").unwrap();
        assert!(maps[0].1.in_carla_frame());
        std::fs::write(&info, "projector_type: MGRS\nvertical_datum: WGS84\n").unwrap();
        assert!(!maps[0].1.in_carla_frame());
        let found = autoware_pointcloud(&auto.join("lanelet2_map.osm")).unwrap();
        assert_eq!(std::fs::canonicalize(found).unwrap(), pcd);
        // A directory of the pack that is not the Autoware map: none.
        assert_eq!(autoware_pointcloud(&pack.join("Content/Config")), None);
        std::fs::remove_dir_all(&pack).ok();
        std::fs::remove_file(&outside).ok();
    }
}
