//! The `mini-carla` command line: what the executable (`src/main.rs`) and
//! the Python extension's `mini_carla._native.serve` run.
//!
//! mini-carla: a CARLA-compatible traffic simulator without a
//! renderer. It speaks LibCarla's (ue58-dev) RPC and streaming protocols, so
//! typesafe_carla (and other LibCarla clients of that branch) connect to it
//! as to a CARLA server. Actors move kinematically on the OpenDRIVE map's
//! surface; sensors that need rendering are refused at spawn time.

use crate::{blueprints, content, gridmap, odr, rpc, stream, world};

use std::net::TcpListener;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

struct Args {
    host: String,
    port: u16,
    map: String,
    maps_dir: Option<PathBuf>,
    packs_dirs: Vec<PathBuf>,
    fetch_carla_maps: Option<Vec<String>>,
    sync: bool,
    fixed_delta: Option<f64>,
    seed: u64,
    verbose: bool,
    dump_map: Option<PathBuf>,
    server_version: Option<String>,
    carla_ref: Option<String>,
    legacy_blueprints: bool,
    recorder_dir: Option<PathBuf>,
    rendering_sensors: Option<String>,
}

const USAGE: &str = "usage: mini-carla [--host HOST] [--port 2000] [--map GridTown|NAME|FILE.xodr]
                          [--maps-dir DIR] [--packs-dir DIR[;DIR...]] [--sync]
                          [--fixed-delta SECONDS] [--seed N] [--verbose]
                          [--dump-map FILE.xodr] [--server-version STRING]
                          [--carla-ref 1.0|ue5-dev|ue58-dev|0.10.0]
                          [--legacy-blueprints] [--recorder-dir DIR]
                          [--rendering-sensors error|warn]
       mini-carla --fetch-carla-maps [TOWN...]

A CARLA (LibCarla ue58-dev protocol) compatible traffic simulator without
rendering. RPC on --port, sensor/world streams on --port + 1.

Maps: GridTown (built in), a .xodr file, DIR/NAME.xodr of --maps-dir, the
maps of mounted content packs (the pack folders inside --packs-dir and
$CARLA_PACKS, or client.mount_content_pack(folder)), and CARLA's towns
(Town01_Opt ... Town15), whose OpenDRIVE is downloaded from carla-content once
and cached ($MINI_CARLA_CACHE_DIR, default ~/.cache/mini-carla;
MINI_CARLA_OFFLINE=1 forbids downloading). --fetch-carla-maps downloads the
given towns (all without names) and exits.

--carla-ref (default $TYPESAFE_CARLA_CARLA_REF, else ue58-dev) picks the CARLA
release whose behaviour is followed where they differ: where a signal's
trigger box goes on a left-hand-traffic lane, and how the GNSS sensor
projects a location (the handedness of y; 0.10.0's Mercator), and the world
snapshot's layout (1.0 and ue5-dev: lights and signs as actor records).

The blueprint library is CARLA 1.0's vehicles and pedestrians, with the
boxes CARLA reports; --legacy-blueprints adds the CARLA 0.9.x names.
client.start_recorder() writes CARLA's recorder files (into --recorder-dir,
default the working directory, for a name without a directory), which
show_recorder_file_info/_collisions/_actors_blocked read; no replayer.

Cameras, LiDARs and radars need a renderer. --rendering-sensors (default
$MINI_CARLA_RENDERING_SENSORS, else error) picks what spawning one does:
error fails the spawn, warn spawns it with a warning and it sends no data.";

/// The arguments, or `None` after printing the usage (`--help`).
fn parse_args(argv: Vec<String>) -> Result<Option<Args>, String> {
    let mut a = Args {
        host: "0.0.0.0".into(),
        port: 2000,
        map: "GridTown".into(),
        maps_dir: None,
        packs_dirs: vec![],
        fetch_carla_maps: None,
        sync: false,
        fixed_delta: None,
        seed: 1,
        verbose: false,
        dump_map: None,
        server_version: None,
        carla_ref: None,
        legacy_blueprints: false,
        recorder_dir: None,
        rendering_sensors: None,
    };
    let mut it = argv.into_iter();
    while let Some(k) = it.next() {
        let mut val = |name: &str| it.next().ok_or_else(|| format!("{name} needs a value"));
        match k.as_str() {
            "--host" => a.host = val("--host")?,
            "--port" | "-p" => {
                a.port = val("--port")?.parse().map_err(|e| format!("--port: {e}"))?
            }
            "--map" => a.map = val("--map")?,
            "--maps-dir" => a.maps_dir = Some(PathBuf::from(val("--maps-dir")?)),
            "--packs-dir" => a
                .packs_dirs
                .extend(content::split_dirs(&val("--packs-dir")?)),
            "--fetch-carla-maps" => {
                a.fetch_carla_maps = Some(it.by_ref().collect());
            }
            "--sync" => a.sync = true,
            "--fixed-delta" => {
                a.fixed_delta = Some(
                    val("--fixed-delta")?
                        .parse()
                        .map_err(|e| format!("--fixed-delta: {e}"))?,
                )
            }
            "--seed" => a.seed = val("--seed")?.parse().map_err(|e| format!("--seed: {e}"))?,
            "--verbose" | "-v" => a.verbose = true,
            "--dump-map" => a.dump_map = Some(PathBuf::from(val("--dump-map")?)),
            "--server-version" => a.server_version = Some(val("--server-version")?),
            "--carla-ref" => a.carla_ref = Some(val("--carla-ref")?),
            "--legacy-blueprints" => a.legacy_blueprints = true,
            "--recorder-dir" => a.recorder_dir = Some(PathBuf::from(val("--recorder-dir")?)),
            "--rendering-sensors" => a.rendering_sensors = Some(val("--rendering-sensors")?),
            "--help" | "-h" => {
                println!("{USAGE}");
                return Ok(None);
            }
            other => return Err(format!("unknown argument '{other}'\n{USAGE}")),
        }
    }
    Ok(Some(a))
}

/// `--fetch-carla-maps`: downloads the towns (all of them without names).
fn fetch_carla_maps(names: &[String]) -> i32 {
    let towns: Vec<&content::Town> = if names.is_empty() {
        content::TOWNS.iter().collect()
    } else {
        let mut v = vec![];
        for n in names {
            match content::town(n) {
                Some(t) => v.push(t),
                None => {
                    let all: Vec<&str> = content::TOWNS.iter().map(|t| t.name).collect();
                    eprintln!("unknown CARLA town '{n}' (known: {})", all.join(", "));
                    return 2;
                }
            }
        }
        v
    };
    let mut status = 0;
    for t in towns {
        match t.fetch() {
            Ok(p) => println!("{} {}", t.name, p.display()),
            Err(e) => {
                eprintln!("{e}");
                status = 1;
            }
        }
    }
    status
}

/// Runs the simulator with the command line `argv` (without the program
/// name), as the `mini-carla` executable does: serves until the process is
/// stopped, or returns the exit status of a command that ends (`--help`,
/// `--fetch-carla-maps`, `--dump-map`) or of an error.
pub fn main(argv: Vec<String>) -> i32 {
    let args = match parse_args(argv) {
        Ok(Some(a)) => a,
        Ok(None) => return 0,
        Err(e) => {
            eprintln!("{e}");
            return 2;
        }
    };
    if let Some(names) = &args.fetch_carla_maps {
        return fetch_carla_maps(names);
    }
    if let Some(path) = &args.dump_map {
        let xml = gridmap::generate(&Default::default());
        if let Err(e) = std::fs::write(path, xml) {
            eprintln!("cannot write {}: {e}", path.display());
            return 1;
        }
        return 0;
    }
    let stream_port = args.port.wrapping_add(1);
    let rpc_listener = match TcpListener::bind((args.host.as_str(), args.port)) {
        Ok(l) => l,
        Err(e) => {
            eprintln!("cannot listen on {}:{}: {e}", args.host, args.port);
            return 1;
        }
    };
    let stream_listener = match TcpListener::bind((args.host.as_str(), stream_port)) {
        Ok(l) => l,
        Err(e) => {
            eprintln!("cannot listen on {}:{stream_port}: {e}", args.host);
            return 1;
        }
    };
    let streams = Arc::new(stream::Streams::default());
    blueprints::set_legacy(args.legacy_blueprints);
    let mut w = world::World::new(
        streams.clone(),
        stream_port,
        args.maps_dir.clone(),
        args.seed,
    );
    let mut packs_dirs = args.packs_dirs.clone();
    packs_dirs.extend(content::split_dirs(
        &std::env::var(content::PACKS_ENV).unwrap_or_default(),
    ));
    if let Some(dir) = &args.recorder_dir {
        w.recorder_dir = dir.clone();
    }
    let rendering = args
        .rendering_sensors
        .clone()
        .or_else(|| std::env::var("MINI_CARLA_RENDERING_SENSORS").ok())
        .filter(|r| !r.is_empty());
    if let Some(r) = rendering {
        w.rendering_sensors = match r.parse() {
            Ok(r) => r,
            Err(e) => {
                eprintln!("{e}");
                return 2;
            }
        };
    }
    w.packs = content::scan(&packs_dirs);
    for p in &mut w.packs {
        p.mounted = true;
        eprintln!(
            "mini-carla: content pack {} {} mounted from {} (maps: {})",
            p.name,
            p.version,
            p.path.display(),
            p.maps
                .iter()
                .map(|m| m.name.as_str())
                .collect::<Vec<_>>()
                .join(", ")
        );
    }
    let carla_ref = args
        .carla_ref
        .clone()
        .or_else(|| std::env::var("TYPESAFE_CARLA_CARLA_REF").ok())
        .filter(|r| !r.is_empty())
        .unwrap_or_else(|| odr::DEFAULT_CARLA_REF.to_string());
    if let Err(e) = odr::set_carla_ref(&carla_ref) {
        eprintln!("{e}");
        return 2;
    }
    if let Err(e) = w.load_map(&args.map, true) {
        eprintln!("{e}");
        return 1;
    }
    if let Some(v) = &args.server_version {
        w.server_version = v.clone();
    }
    w.settings.synchronous_mode = args.sync;
    w.settings.fixed_delta_seconds = args.fixed_delta;
    eprintln!(
        "mini-carla {}: map {} ({} roads, {} traffic lights, {} spawn points); RPC {}:{}, streaming {}",
        env!("CARGO_PKG_VERSION"),
        w.map_name,
        w.map.road_count(),
        w.groups.iter().map(|g| g.members.len()).sum::<usize>(),
        w.spawn_points.len(),
        args.host,
        args.port,
        stream_port
    );
    w.tick();
    rpc::publish(&streams, w.take_outbox());
    let world: rpc::Shared = Arc::new(Mutex::new(w));
    {
        let streams = streams.clone();
        std::thread::spawn(move || streams.serve(stream_listener));
    }
    {
        let world = world.clone();
        let verbose = args.verbose;
        std::thread::spawn(move || rpc::serve(world, rpc_listener, verbose));
    }
    // Asynchronous mode: tick in (simulated) real time.
    let mut next = Instant::now();
    loop {
        let (period, outbox) = {
            let mut w = world.lock().unwrap();
            if w.settings.synchronous_mode {
                (None, vec![])
            } else {
                w.tick();
                (Some(Duration::from_secs_f64(w.period())), w.take_outbox())
            }
        };
        rpc::publish(&streams, outbox);
        match period {
            Some(p) => {
                next += p;
                let now = Instant::now();
                if next > now {
                    std::thread::sleep(next - now);
                } else {
                    next = now;
                }
            }
            None => {
                std::thread::sleep(Duration::from_millis(5));
                next = Instant::now();
            }
        }
    }
}
