//! typesafe-carla-sim: a CARLA-compatible traffic simulator without a
//! renderer. It speaks LibCarla's (ue58-dev) RPC and streaming protocols, so
//! typesafe_carla (and other LibCarla clients of that branch) connect to it
//! as to a CARLA server. Actors move kinematically on the OpenDRIVE map's
//! surface; sensors that need rendering are refused at spawn time.

mod blueprints;
mod gridmap;
mod msg;
mod odr;
mod rpc;
mod stream;
mod world;

use std::net::TcpListener;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

struct Args {
    host: String,
    port: u16,
    map: String,
    maps_dir: Option<PathBuf>,
    sync: bool,
    fixed_delta: Option<f64>,
    seed: u64,
    verbose: bool,
    dump_map: Option<PathBuf>,
    server_version: Option<String>,
}

const USAGE: &str =
    "usage: typesafe-carla-sim [--host HOST] [--port 2000] [--map GridTown|NAME|FILE.xodr]
                          [--maps-dir DIR] [--sync] [--fixed-delta SECONDS] [--seed N]
                          [--verbose] [--dump-map FILE.xodr] [--server-version STRING]

A CARLA (LibCarla ue58-dev protocol) compatible traffic simulator without
rendering. RPC on --port, sensor/world streams on --port + 1.";

fn parse_args() -> Result<Args, String> {
    let mut a = Args {
        host: "0.0.0.0".into(),
        port: 2000,
        map: "GridTown".into(),
        maps_dir: None,
        sync: false,
        fixed_delta: None,
        seed: 1,
        verbose: false,
        dump_map: None,
        server_version: None,
    };
    let mut it = std::env::args().skip(1);
    while let Some(k) = it.next() {
        let mut val = |name: &str| it.next().ok_or_else(|| format!("{name} needs a value"));
        match k.as_str() {
            "--host" => a.host = val("--host")?,
            "--port" | "-p" => {
                a.port = val("--port")?.parse().map_err(|e| format!("--port: {e}"))?
            }
            "--map" => a.map = val("--map")?,
            "--maps-dir" => a.maps_dir = Some(PathBuf::from(val("--maps-dir")?)),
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
            "--help" | "-h" => {
                println!("{USAGE}");
                std::process::exit(0);
            }
            other => return Err(format!("unknown argument '{other}'\n{USAGE}")),
        }
    }
    Ok(a)
}

fn main() {
    let args = match parse_args() {
        Ok(a) => a,
        Err(e) => {
            eprintln!("{e}");
            std::process::exit(2);
        }
    };
    if let Some(path) = &args.dump_map {
        let xml = gridmap::generate(&Default::default());
        if let Err(e) = std::fs::write(path, xml) {
            eprintln!("cannot write {}: {e}", path.display());
            std::process::exit(1);
        }
        return;
    }
    let stream_port = args.port.wrapping_add(1);
    let rpc_listener = TcpListener::bind((args.host.as_str(), args.port)).unwrap_or_else(|e| {
        eprintln!("cannot listen on {}:{}: {e}", args.host, args.port);
        std::process::exit(1);
    });
    let stream_listener =
        TcpListener::bind((args.host.as_str(), stream_port)).unwrap_or_else(|e| {
            eprintln!("cannot listen on {}:{stream_port}: {e}", args.host);
            std::process::exit(1);
        });
    let streams = Arc::new(stream::Streams::default());
    let mut w = world::World::new(
        streams.clone(),
        stream_port,
        args.maps_dir.clone(),
        args.seed,
    );
    if let Err(e) = w.load_map(&args.map, true) {
        eprintln!("{e}");
        std::process::exit(1);
    }
    if let Some(v) = &args.server_version {
        w.server_version = v.clone();
    }
    w.settings.synchronous_mode = args.sync;
    w.settings.fixed_delta_seconds = args.fixed_delta;
    eprintln!(
        "typesafe-carla-sim {}: map {} ({} roads, {} traffic lights, {} spawn points); RPC {}:{}, streaming {}",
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
