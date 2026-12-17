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
//! --fixed-delta 0.05`, GridTown, CARLA ref 1.0), synchronous because
//! nothing ticks a world in real time without threads. [`mc_inproc_start`]
//! makes one with other settings first.
//!
//! # Safety
//!
//! Every function takes pointers from C: `server` is one `mc_inproc_server`
//! or `mc_inproc_server_for_stream` returned, buffers are valid for their
//! lengths, strings are NUL-terminated, and `*out` buffers are freed once
//! with `mc_inproc_free`.
#![allow(clippy::missing_safety_doc)]

use std::collections::HashMap;
use std::ffi::{c_char, c_void, CStr};
use std::sync::{Arc, Mutex, OnceLock};

use mini_carla::rpc::{self, Shared};
use mini_carla::stream::Streams;
use mini_carla::world::World;

fn servers() -> &'static Mutex<HashMap<u16, Shared>> {
    static S: OnceLock<Mutex<HashMap<u16, Shared>>> = OnceLock::new();
    S.get_or_init(Default::default)
}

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
    servers().lock().unwrap().insert(port, world.clone());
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
        cstr(carla_ref, "1.0"),
        delta,
    ) {
        Ok(_) => 0,
        Err(e) => {
            give(e.into_bytes(), err, err_len);
            -1
        }
    }
}

/// The server for `port`, started with the defaults if there is none.
/// NULL if starting it failed.
#[no_mangle]
pub extern "C" fn mc_inproc_server(port: u16) -> *const c_void {
    let existing = servers().lock().unwrap().get(&port).cloned();
    let world = match existing {
        Some(w) => w,
        None => match start(port, "GridTown", 1, "1.0", 0.05) {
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
    for world in servers.values() {
        if world.lock().unwrap().stream_port == stream_port {
            return Arc::into_raw(world.clone()) as *const c_void;
        }
    }
    std::ptr::null()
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn await_tick_ticks_only_an_asynchronous_world() {
        let port = 42100;
        let s = mc_inproc_server(port);
        let frame = || unsafe { world_of(s).lock().unwrap().frame };
        let before = frame();
        assert_eq!(unsafe { mc_inproc_await_tick(s) }, 0);
        assert_eq!(frame(), before);
        unsafe { world_of(s).lock().unwrap().settings.synchronous_mode = false };
        assert_eq!(unsafe { mc_inproc_await_tick(s) }, 1);
        assert_eq!(frame(), before + 1);
    }
}
