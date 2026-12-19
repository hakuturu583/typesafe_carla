//! Where maps come from besides GridTown and plain `.xodr` files:
//!
//! - **CARLA's towns.** Their OpenDRIVE is not in carla-simulator/carla but in
//!   its content repository (Bitbucket `carla-simulator/carla-content`, Git
//!   LFS). `TOWNS` pins one commit of it; a town is downloaded once, checked
//!   against its SHA-256 and kept in the cache (`cache_dir`).
//! - **Content packs** (CARLA ue58-dev `Docs/content_authoring_packs.md`): a
//!   folder holding `carla-pack.json`, whose `maps` name each map's package and
//!   its OpenDRIVE (relative to the pack's `Content/`). mini-carla runs the
//!   OpenDRIVE alone; the cooked containers are not read.

use rmpv::Value;
#[cfg(feature = "fetch")]
use sha2::{Digest, Sha256};
#[cfg(feature = "fetch")]
use std::io::{Read, Write};
use std::path::{Path, PathBuf};

/// The carla-content commit the town catalog is pinned to (branch
/// `ue58-dev-carla`).
pub const CARLA_CONTENT_COMMIT: &str = "24f9c49b55cdd4984199db185e1483bf856551e1";
const CARLA_CONTENT_URL: &str = "https://bitbucket.org/carla-simulator/carla-content/raw";

/// Overrides the base URL a town's path is appended to.
pub const URL_ENV: &str = "MINI_CARLA_CARLA_CONTENT_URL";
/// The cache directory (default `$XDG_CACHE_HOME/mini-carla`, `~/.cache/mini-carla`).
pub const CACHE_ENV: &str = "MINI_CARLA_CACHE_DIR";
/// `1` (or `true`, `yes`): never download; a town must be in the cache.
pub const OFFLINE_ENV: &str = "MINI_CARLA_OFFLINE";

pub struct Town {
    pub name: &'static str,
    /// Path in carla-content (checked out as CARLA's `Unreal/CarlaUnreal/Content/Carla/`).
    pub path: &'static str,
    pub sha256: &'static str,
    pub size: u64,
}

macro_rules! town {
    ($name:literal, $path:literal, $sha:literal, $size:literal) => {
        Town {
            name: $name,
            path: $path,
            sha256: $sha,
            size: $size,
        }
    };
}

/// CARLA's towns at `CARLA_CONTENT_COMMIT`.
#[rustfmt::skip]
pub const TOWNS: &[Town] = &[
    town!("Town01_Opt", "Maps/OpenDrive/Town01_Opt.xodr", "97a7f6ac67812567e5c8ee0599cd823b23f80f30f3f97c502212e38b72e2b709", 973108),
    town!("Town02_Opt", "Maps/OpenDrive/Town02_Opt.xodr", "953c05f17def231239ffcadba3307628a82d0d335b67b4e29c3098f7aed1dd7d", 915949),
    town!("Town03_Opt", "Maps/OpenDrive/Town03_Opt.xodr", "abf177bcd9b66cfefb7ac4919f6456815f1384f4229f1343c8a6a90bbb7713c9", 4589872),
    town!("Town04_Opt", "Maps/OpenDrive/Town04_Opt.xodr", "4dddd1560ab7812b0e89cd4a523d8b6f2b93947eafb496d9eeb83cc772116c85", 3403393),
    town!("Town05_Opt", "Maps/OpenDrive/Town05_Opt.xodr", "7edc53b0be840e177598da7a4ed9571146d7b2595ce280d154c90f92e8a48851", 4651162),
    town!("Town06_Opt", "Maps/OpenDrive/Town06_Opt.xodr", "a90b613175fa837fdc128ddfaf5ddad25797b128fdbd8cd945974bc21a60496e", 3004885),
    town!("Town07_Opt", "Maps/OpenDrive/Town07_Opt.xodr", "be730652769e993e27f748ba5793dba9e49d299205146a7a8db0bcd17af877bf", 2229151),
    town!("Town10HD_Opt", "Maps/OpenDrive/Town10HD_Opt.xodr", "5d883b799f634030af92be1e9d79d107845540ba04338e8c60e095be1aef7be7", 1857682),
    town!("Town_C", "Maps/OpenDrive/Town_C.xodr", "9fce74c6fcce8a303ef2bb7662965ee68660dc9856d69b33f5a74be8260fb07e", 4295726),
    town!("Mine_01", "Maps/OpenDrive/Mine_01.xodr", "1e165bf403293d8901f0b0842e1f227ddf64ad01ee4150fdbeb0c75523b04996", 121828),
    town!("Town11", "Maps/Town11/OpenDrive/Town11.xodr", "52ffa8412425b87394afa6a37bf0b688c0584a24df6ae88fea53866acb91e222", 23267947),
    town!("Town12", "Maps/Town12/OpenDrive/Town12.xodr", "f98c73781417021cd0e9821bad3fecd69a192b837ade0b9aed12be3cfe69d32e", 71359825),
    town!("Town13", "Maps/Town13/OpenDrive/Town13.xodr", "b25629e2524f9968d84dddbb77d9d7b7069bd52c06b8785ace972f4f9048f530", 89428700),
    town!("Town15", "Maps/Town15/OpenDrive/Town15.xodr", "4e0b0a75124548a64aefdf831d4940eb82718f229408ef49a839db2c9951a342", 7922152),
];

pub fn town(name: &str) -> Option<&'static Town> {
    TOWNS.iter().find(|t| t.name == name)
}

fn env_flag(name: &str) -> bool {
    matches!(
        std::env::var(name)
            .unwrap_or_default()
            .to_ascii_lowercase()
            .as_str(),
        "1" | "true" | "yes" | "on"
    )
}

pub fn cache_dir() -> PathBuf {
    if let Some(d) = std::env::var_os(CACHE_ENV).filter(|d| !d.is_empty()) {
        return PathBuf::from(d);
    }
    if let Some(d) = std::env::var_os("XDG_CACHE_HOME").filter(|d| !d.is_empty()) {
        return PathBuf::from(d).join("mini-carla");
    }
    let home = std::env::var_os("HOME")
        .map(PathBuf::from)
        .unwrap_or_else(std::env::temp_dir);
    home.join(".cache").join("mini-carla")
}

impl Town {
    /// Where the town is cached.
    pub fn cache_path(&self) -> PathBuf {
        cache_dir()
            .join("carla-maps")
            .join(CARLA_CONTENT_COMMIT)
            .join(format!("{}.xodr", self.name))
    }

    pub fn url(&self) -> String {
        match std::env::var(URL_ENV) {
            Ok(base) if !base.is_empty() => format!("{}/{}", base.trim_end_matches('/'), self.path),
            _ => format!("{CARLA_CONTENT_URL}/{CARLA_CONTENT_COMMIT}/{}", self.path),
        }
    }

    /// The town's OpenDRIVE file: the cached one, else downloaded (unless
    /// `MINI_CARLA_OFFLINE` is set) and verified.
    pub fn fetch(&self) -> Result<PathBuf, String> {
        let path = self.cache_path();
        if std::fs::metadata(&path)
            .map(|m| m.len() == self.size)
            .unwrap_or(false)
        {
            return Ok(path);
        }
        if env_flag(OFFLINE_ENV) {
            return Err(format!(
                "the OpenDRIVE of {} is not in the cache ({}) and {OFFLINE_ENV} forbids downloading it; \
                 run `mini-carla --fetch-carla-maps {}` once online",
                self.name,
                path.display(),
                self.name
            ));
        }
        let url = self.url();
        eprintln!(
            "mini-carla: downloading {} ({:.1} MB) from {url}",
            self.name,
            self.size as f64 / 1e6
        );
        download(&url, &path, self.sha256).map_err(|e| {
            format!(
                "cannot download the OpenDRIVE of {} from {url}: {e}",
                self.name
            )
        })?;
        Ok(path)
    }
}

/// Without the `fetch` feature (a build for WebAssembly) nothing is downloaded.
#[cfg(not(feature = "fetch"))]
fn download(url: &str, _dest: &Path, _sha256: &str) -> Result<(), String> {
    Err(format!(
        "{url}: mini-carla was built without the `fetch` feature, so it cannot download maps"
    ))
}

/// Downloads `url` into `dest` through a temporary file, which becomes
/// `dest` only when its SHA-256 is `sha256`.
#[cfg(feature = "fetch")]
fn download(url: &str, dest: &Path, sha256: &str) -> Result<(), String> {
    let dir = dest.parent().ok_or("no parent directory")?;
    std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let resp = ureq::AgentBuilder::new()
        .try_proxy_from_env(true)
        .timeout_connect(std::time::Duration::from_secs(30))
        .timeout_read(std::time::Duration::from_secs(120))
        .build()
        .get(url)
        .call()
        .map_err(|e| e.to_string())?;
    let tmp = dir.join(format!(
        ".{}.{}.part",
        dest.file_name().unwrap_or_default().to_string_lossy(),
        std::process::id()
    ));
    let result = (|| {
        let mut file =
            std::fs::File::create(&tmp).map_err(|e| format!("{}: {e}", tmp.display()))?;
        let mut reader = resp.into_reader();
        let mut hasher = Sha256::new();
        let mut buf = vec![0u8; 1 << 16];
        loop {
            let n = reader.read(&mut buf).map_err(|e| e.to_string())?;
            if n == 0 {
                break;
            }
            hasher.update(&buf[..n]);
            file.write_all(&buf[..n]).map_err(|e| e.to_string())?;
        }
        file.sync_all().map_err(|e| e.to_string())?;
        let got = hex(&hasher.finalize());
        if got != sha256 {
            return Err(format!("SHA-256 mismatch: expected {sha256}, got {got}"));
        }
        std::fs::rename(&tmp, dest).map_err(|e| format!("{}: {e}", dest.display()))
    })();
    if result.is_err() {
        let _ = std::fs::remove_file(&tmp);
    }
    result
}

#[cfg(feature = "fetch")]
fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

// --- content packs --------------------------------------------------------------

pub const MANIFEST: &str = "carla-pack.json";
/// Directories (separated by `;`) whose pack subfolders are mounted at start,
/// as CARLA reads them.
pub const PACKS_ENV: &str = "CARLA_PACKS";

#[derive(Clone, Debug)]
pub struct PackMap {
    /// The short map name (`load_world` takes it).
    pub name: String,
    /// The map's Unreal package, `/<Pack>/Maps/<Map>` unless the manifest says.
    pub package: String,
    /// The map's OpenDRIVE file, if the manifest names one.
    pub xodr: Option<PathBuf>,
    /// The map's Autoware map with its point cloud map, if the pack's
    /// `roadgen_asset.json` lists one (`occlusion::autoware_maps`).
    pub autoware: Option<crate::occlusion::AutowareMap>,
}

#[derive(Clone, Debug)]
pub struct Pack {
    pub name: String,
    pub version: String,
    pub base_release: String,
    /// The pack's folder.
    pub path: PathBuf,
    pub mounted: bool,
    pub maps: Vec<PackMap>,
}

fn json_str(v: &serde_json::Value, key: &str) -> String {
    v.get(key)
        .and_then(|x| x.as_str())
        .unwrap_or_default()
        .to_string()
}

impl Pack {
    /// Reads the pack at `path`: its folder or its `carla-pack.json`.
    pub fn read(path: &Path) -> Result<Pack, String> {
        let (dir, manifest) = if path.file_name().map(|n| n == MANIFEST).unwrap_or(false) {
            (
                path.parent().unwrap_or(Path::new(".")).to_path_buf(),
                path.to_path_buf(),
            )
        } else {
            (path.to_path_buf(), path.join(MANIFEST))
        };
        if !manifest.is_file() {
            return Err(format!(
                "'{}' holds no content pack (no {MANIFEST})",
                path.display()
            ));
        }
        let text = std::fs::read_to_string(&manifest)
            .map_err(|e| format!("{}: {e}", manifest.display()))?;
        let json: serde_json::Value = serde_json::from_str(&text)
            .map_err(|e| format!("{}: invalid manifest: {e}", manifest.display()))?;
        let name = json_str(&json, "name");
        if name.is_empty() || !name.chars().all(|c| c.is_ascii_alphanumeric() || c == '_') {
            return Err(format!(
                "{}: invalid pack name '{name}'",
                manifest.display()
            ));
        }
        let mut autoware = crate::occlusion::autoware_maps(&dir);
        let mut maps = vec![];
        for m in json
            .get("maps")
            .and_then(|m| m.as_array())
            .into_iter()
            .flatten()
        {
            let map_name = json_str(m, "name");
            if map_name.is_empty() {
                return Err(format!("{}: a map has no name", manifest.display()));
            }
            let package = match json_str(m, "package") {
                p if p.is_empty() => format!("/{name}/Maps/{map_name}"),
                p => p,
            };
            let xodr = match json_str(m, "xodr") {
                x if x.is_empty() => None,
                x => Some(dir.join("Content").join(x)),
            };
            let autoware = autoware
                .iter()
                .position(|(n, _)| *n == map_name)
                .map(|i| autoware.swap_remove(i).1);
            maps.push(PackMap {
                name: map_name,
                package,
                xodr,
                autoware,
            });
        }
        let dir = std::fs::canonicalize(&dir).unwrap_or(dir);
        Ok(Pack {
            name,
            version: json_str(&json, "version"),
            base_release: json_str(&json, "base_release"),
            path: dir,
            mounted: false,
            maps,
        })
    }

    /// LibCarla's `rpc::ContentPackInfo`: name, version, base_release, path,
    /// mounted, maps (short names).
    pub fn to_value(&self) -> Value {
        Value::Array(vec![
            Value::from(self.name.as_str()),
            Value::from(self.version.as_str()),
            Value::from(self.base_release.as_str()),
            Value::from(self.path.to_string_lossy().as_ref()),
            Value::from(self.mounted),
            Value::Array(
                self.maps
                    .iter()
                    .map(|m| Value::from(m.name.as_str()))
                    .collect(),
            ),
        ])
    }
}

/// The packs in the subfolders of each directory, as CARLA scans
/// `-carla-packs` and `$CARLA_PACKS` at start. A folder that is not a valid
/// pack is reported and skipped, as on CARLA, and so is a second pack of a
/// name already found (pack names are unique on a server); the same folder
/// reached twice (a directory listed twice) is skipped silently.
pub fn scan(dirs: &[PathBuf]) -> Vec<Pack> {
    let mut packs: Vec<Pack> = vec![];
    for dir in dirs {
        let Ok(rd) = std::fs::read_dir(dir) else {
            eprintln!("mini-carla: content packs: cannot read '{}'", dir.display());
            continue;
        };
        let mut subdirs: Vec<PathBuf> = rd
            .filter_map(|e| e.ok().map(|e| e.path()))
            .filter(|p| p.join(MANIFEST).is_file())
            .collect();
        subdirs.sort();
        for sub in subdirs {
            match Pack::read(&sub) {
                Ok(p) => match packs.iter().find(|q| q.name == p.name) {
                    Some(q) if q.path == p.path => {}
                    Some(q) => eprintln!(
                        "mini-carla: content packs: '{}' not mounted: a content pack named '{}' \
                         is already mounted (from {})",
                        sub.display(),
                        p.name,
                        q.path.display()
                    ),
                    None => packs.push(p),
                },
                Err(e) => eprintln!(
                    "mini-carla: content packs: '{}' not mounted: {e}",
                    sub.display()
                ),
            }
        }
    }
    packs
}

/// `;`-separated directories (`-carla-packs=`, `$CARLA_PACKS`).
pub fn split_dirs(s: &str) -> Vec<PathBuf> {
    s.split(';')
        .map(str::trim)
        .filter(|d| !d.is_empty())
        .map(PathBuf::from)
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn temp_dir(tag: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("mini-carla-test-{tag}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    #[test]
    fn catalog_is_consistent() {
        for t in TOWNS {
            assert_eq!(t.sha256.len(), 64, "{}", t.name);
            assert!(t.path.ends_with(&format!("/{}.xodr", t.name)), "{}", t.name);
            assert!(t.size > 0);
        }
        assert!(town("Town10HD_Opt").is_some());
        assert!(town("Town99").is_none());
    }

    #[test]
    fn reads_a_pack() {
        let root = temp_dir("pack");
        let dir = root.join("NewPack");
        std::fs::create_dir_all(dir.join("Content/Maps/OpenDrive")).unwrap();
        std::fs::write(
            dir.join(MANIFEST),
            r#"{"name": "NewPack", "version": "1.2.0", "base_release": "carla-1.0",
                "maps": [{"name": "Town", "xodr": "Maps/OpenDrive/Town.xodr"},
                         {"name": "Other", "package": "/Game/Carla/Maps/Other"}]}"#,
        )
        .unwrap();
        std::fs::create_dir_all(root.join("NotAPack")).unwrap();
        let packs = scan(std::slice::from_ref(&root));
        assert_eq!(packs.len(), 1);
        let p = &packs[0];
        assert_eq!((p.name.as_str(), p.version.as_str()), ("NewPack", "1.2.0"));
        assert_eq!(p.maps[0].package, "/NewPack/Maps/Town");
        assert!(p.maps[0]
            .xodr
            .as_ref()
            .unwrap()
            .ends_with("Content/Maps/OpenDrive/Town.xodr"));
        assert_eq!(p.maps[1].package, "/Game/Carla/Maps/Other");
        assert!(p.maps[1].xodr.is_none());
        // Its manifest names it too.
        assert_eq!(Pack::read(&dir.join(MANIFEST)).unwrap().path, p.path);
        assert!(Pack::read(&root)
            .unwrap_err()
            .contains("no carla-pack.json"));
        // The same directory twice, and another pack of the same name: one pack.
        let other = root.join("more");
        std::fs::create_dir_all(other.join("NewPackCopy")).unwrap();
        std::fs::write(
            other.join("NewPackCopy").join(MANIFEST),
            r#"{"name": "NewPack", "version": "2.0.0"}"#,
        )
        .unwrap();
        let packs = scan(&[root.clone(), root.clone(), other]);
        assert_eq!(packs.len(), 1);
        assert_eq!(packs[0].version, "1.2.0");
        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn offline_town_not_cached_is_an_error() {
        // Only this test sets the variables, in a scratch cache.
        let root = temp_dir("offline");
        std::env::set_var(CACHE_ENV, &root);
        std::env::set_var(OFFLINE_ENV, "1");
        let e = town("Mine_01").unwrap().fetch().unwrap_err();
        assert!(e.contains(OFFLINE_ENV), "{e}");
        std::env::remove_var(OFFLINE_ENV);
        std::env::remove_var(CACHE_ENV);
        let _ = std::fs::remove_dir_all(&root);
    }

    /// Downloads the smallest town (needs the network).
    #[test]
    #[ignore]
    fn downloads_a_town() {
        let root = temp_dir("download");
        std::env::set_var(CACHE_ENV, &root);
        let p = town("Mine_01").unwrap().fetch().unwrap();
        assert_eq!(std::fs::metadata(&p).unwrap().len(), 121828);
        crate::odr::OpenDrive::parse(&std::fs::read_to_string(&p).unwrap()).unwrap();
        std::env::remove_var(CACHE_ENV);
        let _ = std::fs::remove_dir_all(&root);
    }
}
