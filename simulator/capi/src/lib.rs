//! mini-carla in-process: the server a LibCarla client reaches without a
//! socket.
//!
//! typesafe_carla's WebAssembly build (`pyodide/`) links LibCarla's client
//! and this crate into one module. Its transport (`pyodide/transport/`)
//! hands each msgpack-rpc message LibCarla would have written to the socket
//! to [`mc_inproc_call`], which runs it through the same
//! `mini_carla::rpc::dispatch` the TCP server runs, and subscribes LibCarla's
//! streams with [`mc_inproc_subscribe`] (`mini_carla::stream::Streams`'s
//! in-process sinks). The bytes on both seams are the wire protocol's.
//!
//! A server is keyed by the port a client connects to, and made on first
//! use: the default world is the executable's (`mini-carla --sync
//! --fixed-delta 0.05`, GridTown, CARLA ref [`DEFAULT_CARLA_REF`]), synchronous because
//! nothing ticks a world in real time without threads. [`mc_inproc_start`]
//! makes one with other settings first.
//!
//! [`mc_inproc_serve_map`] is what a launcher calls in place of spawning the
//! executable: it offers an OpenDRIVE file as a named map (as `--maps-dir`
//! does) and loads it. The server it serves from is also the one a client of
//! any port without a server of its own reaches, until [`mc_inproc_stop`].
//!
//! # Safety
//!
//! Every function takes pointers from C: `server` is one `mc_inproc_server`
//! or `mc_inproc_server_for_stream` returned and not yet given to
//! `mc_inproc_server_release` (each returned pointer holds the world alive
//! until it is released once), buffers are valid for their
//! lengths, strings are NUL-terminated, and `*out` buffers are freed once
//! with `mc_inproc_free`.
#![allow(clippy::missing_safety_doc)]

use std::collections::HashMap;
use std::ffi::{c_char, c_void, CStr};
use std::sync::{Arc, Mutex, OnceLock};

use mini_carla::rpc::{self, Shared};
use mini_carla::stream::Streams;
use mini_carla::world::World;

#[derive(Default)]
struct Registry {
    by_port: HashMap<u16, Shared>,
    /// The port whose server `mc_inproc_serve_map` serves: a client of a port
    /// without a server reaches it.
    served: Option<u16>,
}

fn servers() -> &'static Mutex<Registry> {
    static S: OnceLock<Mutex<Registry>> = OnceLock::new();
    S.get_or_init(Default::default)
}

/// The CARLA ref a server started without one lays out its world for: the
/// one the client linked with it speaks, set at build time
/// (`MINI_CARLA_INPROC_REF`, `pyodide/build.sh --carla-ref`), else
/// mini-carla's own default (`odr::DEFAULT_CARLA_REF`, ue58-dev).
pub const DEFAULT_CARLA_REF: &str = match option_env!("MINI_CARLA_INPROC_REF") {
    Some(r) => r,
    None => mini_carla::odr::DEFAULT_CARLA_REF,
};

fn start(
    port: u16,
    map: &str,
    seed: u64,
    carla_ref: &str,
    fixed_delta: f64,
) -> Result<Shared, String> {
    mini_carla::odr::set_carla_ref(carla_ref)?;
    let streams = Arc::new(Streams::default());
    let mut w = World::new(streams.clone(), port.wrapping_add(1), None, seed);
    w.load_map(map, true)?;
    w.settings.synchronous_mode = true;
    w.settings.fixed_delta_seconds = Some(fixed_delta);
    w.tick();
    rpc::publish(&streams, w.take_outbox());
    let world: Shared = Arc::new(Mutex::new(w));
    servers()
        .lock()
        .unwrap()
        .by_port
        .insert(port, world.clone());
    Ok(world)
}

unsafe fn cstr(p: *const c_char, default: &str) -> &str {
    if p.is_null() {
        default
    } else {
        CStr::from_ptr(p).to_str().unwrap_or(default)
    }
}

fn give(bytes: Vec<u8>, out: *mut *mut u8, out_len: *mut usize) {
    let b = bytes.into_boxed_slice();
    unsafe {
        *out_len = b.len();
        *out = Box::into_raw(b) as *mut u8;
    }
}

/// Starts (or restarts) the server for `port`. NULL arguments take the
/// defaults. Returns 0, or -1 with the message in `*err` (free with
/// `mc_inproc_free`).
#[no_mangle]
pub unsafe extern "C" fn mc_inproc_start(
    port: u16,
    map: *const c_char,
    seed: u64,
    carla_ref: *const c_char,
    fixed_delta: f64,
    err: *mut *mut u8,
    err_len: *mut usize,
) -> i32 {
    let delta = if fixed_delta > 0.0 { fixed_delta } else { 0.05 };
    match start(
        port,
        cstr(map, "GridTown"),
        seed,
        cstr(carla_ref, DEFAULT_CARLA_REF),
        delta,
    ) {
        Ok(_) => 0,
        Err(e) => {
            give(e.into_bytes(), err, err_len);
            -1
        }
    }
}

/// The server for `port`: the one started for it, else the one
/// `mc_inproc_serve_map` serves (`port` then reaches it until
/// `mc_inproc_stop`), else one started with the defaults. NULL if starting it
/// failed.
#[no_mangle]
pub extern "C" fn mc_inproc_server(port: u16) -> *const c_void {
    let existing = {
        let mut reg = servers().lock().unwrap();
        match reg.by_port.get(&port) {
            Some(w) => Some(w.clone()),
            None => {
                let served = reg.served.and_then(|p| reg.by_port.get(&p).cloned());
                if let Some(w) = &served {
                    reg.by_port.insert(port, w.clone());
                }
                served
            }
        }
    };
    let world = match existing {
        Some(w) => w,
        None => match start(port, "GridTown", 1, DEFAULT_CARLA_REF, 0.05) {
            Ok(w) => w,
            Err(e) => {
                eprintln!("mini-carla in-process: {e}");
                return std::ptr::null();
            }
        },
    };
    Arc::into_raw(world) as *const c_void
}

/// The server whose streams are on `stream_port` (a stream token's port),
/// or NULL.
#[no_mangle]
pub extern "C" fn mc_inproc_server_for_stream(stream_port: u16) -> *const c_void {
    let servers = servers().lock().unwrap();
    for world in servers.by_port.values() {
        if world.lock().unwrap().stream_port == stream_port {
            return Arc::into_raw(world.clone()) as *const c_void;
        }
    }
    std::ptr::null()
}

/// Releases a server `mc_inproc_server` or `mc_inproc_server_for_stream`
/// returned (NULL is ignored). A world `mc_inproc_stop` forgot is freed once
/// every pointer to it is released.
#[no_mangle]
pub unsafe extern "C" fn mc_inproc_server_release(server: *const c_void) {
    if !server.is_null() {
        Arc::decrement_strong_count(server as *const Mutex<World>);
    }
}

unsafe fn world_of(server: *const c_void) -> Shared {
    let w = server as *const Mutex<World>;
    Arc::increment_strong_count(w);
    Arc::from_raw(w)
}

/// Handles one msgpack-rpc message (`req`, `len` bytes). Returns 0 with the
/// response's bytes in `*out`, 1 for a notification (no response), or -1
/// with an error message in `*out`. Free `*out` with `mc_inproc_free`.
#[no_mangle]
pub unsafe extern "C" fn mc_inproc_call(
    server: *const c_void,
    req: *const u8,
    len: usize,
    out: *mut *mut u8,
    out_len: *mut usize,
) -> i32 {
    let world = world_of(server);
    let mut bytes = std::slice::from_raw_parts(req, len);
    let result = rmpv::decode::read_value(&mut bytes)
        .map_err(|e| e.to_string())
        .and_then(|msg| rpc::dispatch(&world, msg, false));
    match result {
        Ok(Some(resp)) => {
            let mut buf = Vec::new();
            rmpv::encode::write_value(&mut buf, &resp).expect("encoding into a Vec");
            give(buf, out, out_len);
            0
        }
        Ok(None) => 1,
        Err(e) => {
            give(e.into_bytes(), out, out_len);
            -1
        }
    }
}

/// What a client waiting for the next tick (`wait_for_tick`) sees when no
/// other thread can run: in asynchronous mode the server ticks once (as the
/// executable's real-time loop would during the wait) and publishes the
/// frame; in synchronous mode only a client's `tick` advances the world, and
/// none can while the caller waits. Returns 1 if the world ticked, 0 if it
/// is synchronous.
#[no_mangle]
pub unsafe extern "C" fn mc_inproc_await_tick(server: *const c_void) -> i32 {
    let world = world_of(server);
    let mut w = world.lock().unwrap();
    if w.settings.synchronous_mode {
        return 0;
    }
    w.tick();
    let outbox = w.take_outbox();
    let streams = w.streams.clone();
    drop(w);
    rpc::publish(&streams, outbox);
    1
}

#[no_mangle]
pub unsafe extern "C" fn mc_inproc_free(p: *mut u8, len: usize) {
    if !p.is_null() {
        drop(Box::from_raw(std::ptr::slice_from_raw_parts_mut(p, len)));
    }
}

type Callback = unsafe extern "C" fn(ctx: *mut c_void, data: *const u8, len: usize);

struct Sink {
    cb: Callback,
    ctx: usize,
}

/// Subscribes `cb(ctx, payload, len)` to stream `stream` under `key`. It
/// runs for each message the server publishes on the stream, after the
/// call that produced it released the world (inside `mc_inproc_call`), and
/// at once with the stream's last message if the stream replays.
#[no_mangle]
pub unsafe extern "C" fn mc_inproc_subscribe(
    server: *const c_void,
    stream: u32,
    key: u64,
    cb: Callback,
    ctx: *mut c_void,
) {
    let world = world_of(server);
    let streams = world.lock().unwrap().streams.clone();
    let sink = Sink {
        cb,
        ctx: ctx as usize,
    };
    streams.subscribe_local(
        stream,
        key,
        Arc::new(move |data: &[u8]| unsafe {
            (sink.cb)(sink.ctx as *mut c_void, data.as_ptr(), data.len())
        }),
    );
}

#[no_mangle]
pub unsafe extern "C" fn mc_inproc_unsubscribe(server: *const c_void, stream: u32, key: u64) {
    let world = world_of(server);
    let streams = world.lock().unwrap().streams.clone();
    streams.unsubscribe_local(stream, key);
}

/// The directory a served map is written to, as `<name>.xodr` (the server's
/// `--maps-dir`): on the process's file system (Emscripten's in Pyodide).
fn maps_dir(port: u16) -> std::path::PathBuf {
    std::env::temp_dir().join(format!("mini-carla-inproc-{port}"))
}

fn serve_map(port: u16, name: &str, xodr_path: &str) -> Result<(), String> {
    let short = name
        .rsplit('/')
        .next()
        .unwrap_or(name)
        .trim_end_matches(".xodr");
    if short.is_empty() {
        return Err(format!("serve_map: no map name in {name:?}"));
    }
    let xml =
        std::fs::read_to_string(xodr_path).map_err(|e| format!("serve_map: {xodr_path}: {e}"))?;
    let existing = servers().lock().unwrap().by_port.get(&port).cloned();
    let world = match existing {
        Some(w) => w,
        None => start(port, "GridTown", 1, DEFAULT_CARLA_REF, 0.05)?,
    };
    let dir = maps_dir(port);
    std::fs::create_dir_all(&dir).map_err(|e| format!("serve_map: {}: {e}", dir.display()))?;
    let file = dir.join(format!("{short}.xodr"));
    std::fs::write(&file, xml).map_err(|e| format!("serve_map: {}: {e}", file.display()))?;
    {
        let mut w = world.lock().unwrap();
        w.maps_dir = Some(dir);
        // The settings stay (synchronous, as `start` made them).
        w.load_map(short, false)?;
        w.tick();
        let outbox = w.take_outbox();
        let streams = w.streams.clone();
        drop(w);
        rpc::publish(&streams, outbox);
    }
    servers().lock().unwrap().served = Some(port);
    Ok(())
}

/// Offers the OpenDRIVE file `xodr_path` as the map `name` (its short name:
/// `load_world(name)` loads it) on the server for `port`, started with the
/// defaults if there is none, and loads it. Calling it again replaces the
/// map. Until `mc_inproc_stop(port)`, a client of any port without a server
/// of its own reaches this one. Returns 0, or -1 with the message in `*err`
/// (free with `mc_inproc_free`).
#[no_mangle]
pub unsafe extern "C" fn mc_inproc_serve_map(
    port: u16,
    name: *const c_char,
    xodr_path: *const c_char,
    err: *mut *mut u8,
    err_len: *mut usize,
) -> i32 {
    match serve_map(port, cstr(name, ""), cstr(xodr_path, "")) {
        Ok(()) => 0,
        Err(e) => {
            give(e.into_bytes(), err, err_len);
            -1
        }
    }
}

/// Stops the server for `port`: it is forgotten under every port that
/// reaches it, and freed once every server pointer to it is released
/// (`mc_inproc_server_release`). Returns 0, or 1 if there
/// was none (stopping twice is not an error).
#[no_mangle]
pub extern "C" fn mc_inproc_stop(port: u16) -> i32 {
    let mut reg = servers().lock().unwrap();
    let Some(world) = reg.by_port.remove(&port) else {
        return 1;
    };
    reg.by_port.retain(|_, w| !Arc::ptr_eq(w, &world));
    if reg.served == Some(port) || reg.served.is_some_and(|p| !reg.by_port.contains_key(&p)) {
        reg.served = None;
    }
    drop(reg);
    let _ = std::fs::remove_dir_all(maps_dir(port));
    0
}

#[cfg(test)]
mod tests {
    use super::*;

    // The registry is process-wide: tests that use it run one at a time.
    fn serial() -> std::sync::MutexGuard<'static, ()> {
        static LOCK: Mutex<()> = Mutex::new(());
        LOCK.lock().unwrap_or_else(|e| e.into_inner())
    }

    fn map_name(server: *const c_void) -> String {
        let w = unsafe { world_of(server) };
        let name = w.lock().unwrap().map_name.clone();
        name
    }

    fn write_xodr(dir: &std::path::Path, file: &str) -> String {
        std::fs::create_dir_all(dir).unwrap();
        let p = dir.join(file);
        std::fs::write(&p, mini_carla::gridmap::generate(&Default::default())).unwrap();
        p.to_string_lossy().into_owned()
    }

    #[test]
    fn serve_map_replace_stop() {
        let _serial = serial();
        let dir = std::env::temp_dir().join(format!("mc-capi-test-{}", std::process::id()));
        let a = write_xodr(&dir, "a.xodr");
        let b = write_xodr(&dir, "b.xodr");
        let port = 42000;
        assert_eq!(serve_map(port, "Carla/Maps/Alpha", &a), Ok(()));
        let s = mc_inproc_server(port);
        assert!(!s.is_null());
        assert_eq!(map_name(s), "Carla/Maps/Alpha");
        assert!(world_of_available(s).contains(&"Carla/Maps/Alpha".to_string()));
        // Another port without a server reaches the served one.
        let other = mc_inproc_server(42010);
        assert_eq!(map_name(other), "Carla/Maps/Alpha");
        unsafe {
            assert!(Arc::ptr_eq(&world_of(s), &world_of(other)));
        }
        // Serving again replaces the map; the world stays synchronous.
        assert_eq!(serve_map(port, "Beta", &b), Ok(()));
        assert_eq!(map_name(mc_inproc_server(port)), "Carla/Maps/Beta");
        unsafe {
            assert!(world_of(s).lock().unwrap().settings.synchronous_mode);
        }
        assert!(serve_map(port, "Gamma", "/nonexistent/x.xodr")
            .unwrap_err()
            .contains("/nonexistent/x.xodr"));
        assert_eq!(map_name(mc_inproc_server(port)), "Carla/Maps/Beta");
        // Stop is idempotent; afterwards a client gets a fresh default world.
        assert_eq!(mc_inproc_stop(port), 0);
        assert_eq!(mc_inproc_stop(port), 1);
        assert!(servers().lock().unwrap().served.is_none());
        assert!(!servers().lock().unwrap().by_port.contains_key(&42010));
        assert_eq!(map_name(mc_inproc_server(port)), "Carla/Maps/GridTown");
        assert_eq!(mc_inproc_stop(port), 0);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn await_tick_ticks_only_an_asynchronous_world() {
        let _serial = serial();
        let port = 42100;
        let s = mc_inproc_server(port);
        let frame = || unsafe { world_of(s).lock().unwrap().frame };
        let before = frame();
        assert_eq!(unsafe { mc_inproc_await_tick(s) }, 0);
        assert_eq!(frame(), before);
        unsafe { world_of(s).lock().unwrap().settings.synchronous_mode = false };
        assert_eq!(unsafe { mc_inproc_await_tick(s) }, 1);
        assert_eq!(frame(), before + 1);
        assert_eq!(mc_inproc_stop(port), 0);
    }

    #[test]
    fn a_stopped_world_is_freed_once_its_pointers_are_released() {
        let _serial = serial();
        let port = 42200;
        let s = mc_inproc_server(port);
        let stream_port = unsafe { world_of(s).lock().unwrap().stream_port };
        let t = mc_inproc_server_for_stream(stream_port);
        assert_eq!(s, t);
        let weak = Arc::downgrade(&unsafe { world_of(s) });
        assert_eq!(mc_inproc_stop(port), 0);
        unsafe { mc_inproc_server_release(s) };
        assert!(
            weak.upgrade().is_some(),
            "the stream's pointer still holds it"
        );
        unsafe { mc_inproc_server_release(t) };
        assert!(weak.upgrade().is_none());
        unsafe { mc_inproc_server_release(std::ptr::null()) };
    }

    fn world_of_available(server: *const c_void) -> Vec<String> {
        let w = unsafe { world_of(server) };
        let maps = w.lock().unwrap().available_maps();
        maps
    }
}
