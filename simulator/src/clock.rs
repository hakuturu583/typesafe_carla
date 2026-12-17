//! The wall clock the simulator reads: `std::time::Instant` natively.
//!
//! `wasm32-unknown-unknown` has no clock (`Instant::now()` panics there), so
//! on that target it is a clock that never advances. The simulation does not
//! depend on it: a host on WebAssembly runs the world synchronously with
//! `fixed_delta_seconds`, and only the wall-clock fields a CARLA client reads
//! (the snapshot's platform timestamp, the recorder's) read zero.

#[cfg(not(target_arch = "wasm32"))]
pub use std::time::Instant;

/// A clock that never advances (`wasm32-unknown-unknown` has none).
#[cfg(target_arch = "wasm32")]
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Instant;

#[cfg(target_arch = "wasm32")]
impl Instant {
    pub fn now() -> Instant {
        Instant
    }

    pub fn elapsed(&self) -> std::time::Duration {
        std::time::Duration::ZERO
    }
}
