//! LibCarla's streaming protocol (carla::streaming::detail::tcp): the client
//! connects, sends its 4-byte stream id, then reads messages framed as a
//! little-endian u32 size followed by the bytes.

//!
//! A subscriber is a TCP connection (the server) or an in-process sink (a
//! client linked into the same process, e.g. typesafe_carla's WebAssembly
//! build, `capi/`): both get the same messages, published by the same code.

use std::collections::{HashMap, HashSet};
use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::{Arc, Mutex};
use std::time::Duration;

/// An in-process subscriber: gets each message's payload (without the size
/// prefix, as LibCarla's streaming client hands it on). Called after the
/// streams' lock is released, so it may subscribe, unsubscribe or make RPCs.
pub type LocalSink = Arc<dyn Fn(&[u8]) + Send + Sync>;

/// A message ready to send: 4 bytes reserved for the size, then the payload
/// (see `message`). Built once, written as is to every subscriber.
pub type Message = Vec<u8>;

/// A new message buffer with the size prefix reserved.
pub fn message(capacity: usize) -> Message {
    let mut m = Vec::with_capacity(capacity + 4);
    m.extend_from_slice(&[0u8; 4]);
    m
}

#[derive(Default)]
struct Inner {
    subscribers: HashMap<u32, Vec<TcpStream>>,
    /// In-process subscribers, by stream, with the key they unsubscribe with.
    local: HashMap<u32, Vec<(u64, LocalSink)>>,
    /// Streams whose last message a late subscriber gets at once, so a
    /// client that connects after a synchronous tick still gets that frame
    /// (the world snapshot, GNSS/IMU), as it would have had it connected in
    /// time. Event streams (collisions) are not replayed.
    replay: HashSet<u32>,
    last: HashMap<u32, Arc<Message>>,
}

#[derive(Default)]
pub struct Streams {
    inner: Mutex<Inner>,
}

impl Streams {
    /// Declares a stream whose latest message is replayed to late subscribers.
    pub fn open_replayed(&self, id: u32) {
        self.inner.lock().unwrap().replay.insert(id);
    }

    /// Whether publishing on `id` reaches anyone (now or by replay).
    pub fn wanted(&self, id: u32) -> bool {
        let inner = self.inner.lock().unwrap();
        inner.replay.contains(&id)
            || inner.subscribers.get(&id).is_some_and(|v| !v.is_empty())
            || inner.local.get(&id).is_some_and(|v| !v.is_empty())
    }

    pub fn publish(&self, id: u32, mut msg: Message) {
        let size = (msg.len() - 4) as u32;
        msg[..4].copy_from_slice(&size.to_le_bytes());
        // One lock: a subscriber that `add` registers either gets this
        // message by replay or below, never neither.
        let local: Vec<LocalSink> = {
            let mut inner = self.inner.lock().unwrap();
            if let Some(list) = inner.subscribers.get_mut(&id) {
                list.retain_mut(|s| s.write_all(&msg).is_ok());
            }
            let local = inner
                .local
                .get(&id)
                .map(|v| v.iter().map(|(_, f)| f.clone()).collect())
                .unwrap_or_default();
            if inner.replay.contains(&id) {
                inner.last.insert(id, Arc::new(msg.clone()));
            }
            local
        };
        for sink in local {
            sink(&msg[4..]);
        }
    }

    /// Subscribes an in-process sink to stream `id` under `key` (unique per
    /// subscription, for `unsubscribe_local`). Like a TCP subscriber that
    /// connects late, it gets the stream's last message at once if the
    /// stream replays.
    pub fn subscribe_local(&self, id: u32, key: u64, sink: LocalSink) {
        let last = {
            let mut inner = self.inner.lock().unwrap();
            inner.local.entry(id).or_default().push((key, sink.clone()));
            inner.last.get(&id).cloned()
        };
        if let Some(msg) = last {
            sink(&msg[4..]);
        }
    }

    pub fn unsubscribe_local(&self, id: u32, key: u64) {
        let mut inner = self.inner.lock().unwrap();
        if let Some(v) = inner.local.get_mut(&id) {
            v.retain(|(k, _)| *k != key);
        }
    }

    /// Forgets a stream (its actor is gone) and disconnects its subscribers.
    pub fn close(&self, id: u32) {
        let mut inner = self.inner.lock().unwrap();
        inner.subscribers.remove(&id);
        inner.local.remove(&id);
        inner.replay.remove(&id);
        inner.last.remove(&id);
    }

    fn add(&self, id: u32, mut stream: TcpStream) {
        let mut inner = self.inner.lock().unwrap();
        if let Some(msg) = inner.last.get(&id) {
            if stream.write_all(msg).is_err() {
                return;
            }
        }
        inner.subscribers.entry(id).or_default().push(stream);
    }

    pub fn serve(self: Arc<Self>, listener: TcpListener) {
        for conn in listener.incoming() {
            let Ok(mut conn) = conn else { continue };
            let streams = self.clone();
            std::thread::spawn(move || {
                conn.set_nodelay(true).ok();
                conn.set_read_timeout(Some(Duration::from_secs(10))).ok();
                let mut id = [0u8; 4];
                if conn.read_exact(&mut id).is_err() {
                    return;
                }
                conn.set_read_timeout(None).ok();
                conn.set_write_timeout(Some(Duration::from_secs(2))).ok();
                streams.add(u32::from_le_bytes(id), conn);
            });
        }
    }
}
