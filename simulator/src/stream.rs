//! LibCarla's streaming protocol (carla::streaming::detail::tcp): the client
//! connects, sends its 4-byte stream id, then reads messages framed as a
//! little-endian u32 size followed by the bytes.

use std::collections::HashMap;
use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::{Arc, Mutex};
use std::time::Duration;

#[derive(Default)]
pub struct Streams {
    subscribers: Mutex<HashMap<u32, Vec<TcpStream>>>,
    /// Last message of each replayable stream, sent to a late subscriber at
    /// once: a client that connects after a synchronous tick still gets that
    /// frame (the world snapshot, GNSS/IMU), as it would have had it
    /// connected in time. Event streams (collisions) are not replayed.
    last: Mutex<HashMap<u32, Arc<Vec<u8>>>>,
}

fn frame(data: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(data.len() + 4);
    out.extend_from_slice(&(data.len() as u32).to_le_bytes());
    out.extend_from_slice(data);
    out
}

impl Streams {
    pub fn has_subscribers(&self, id: u32) -> bool {
        self.subscribers
            .lock()
            .unwrap()
            .get(&id)
            .map(|v| !v.is_empty())
            .unwrap_or(false)
    }

    pub fn publish(&self, id: u32, data: Vec<u8>, replay: bool) {
        let framed = frame(&data);
        // Hold the subscriber lock first so `add` sees either this message as
        // the last one or the subscriber gets it below, never neither.
        let mut subs = self.subscribers.lock().unwrap();
        if replay {
            self.last.lock().unwrap().insert(id, Arc::new(data));
        }
        if let Some(list) = subs.get_mut(&id) {
            list.retain_mut(|s| s.write_all(&framed).is_ok());
        }
    }

    pub fn close(&self, id: u32) {
        let mut subs = self.subscribers.lock().unwrap();
        subs.remove(&id);
        self.last.lock().unwrap().remove(&id);
    }

    fn add(&self, id: u32, mut stream: TcpStream) {
        let mut subs = self.subscribers.lock().unwrap();
        let last = self.last.lock().unwrap().get(&id).cloned();
        if let Some(msg) = last {
            if stream.write_all(&frame(&msg)).is_err() {
                return;
            }
        }
        subs.entry(id).or_default().push(stream);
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
