//! mini-carla's simulator as a library: the world (actors, kinematic vehicle
//! and walker models, traffic lights), the OpenDRIVE reader and the CARLA
//! blueprint library, without the server around them.
//!
//! The `mini-carla` executable (`src/main.rs`) serves this world over
//! LibCarla's RPC and streaming protocols. Another host can drive it
//! directly: `mini-carla-wasm` (`wasm/`) runs it in a browser.
//!
//! Features:
//!
//! - `fetch` (default): download CARLA's town OpenDRIVE from CARLA's content
//!   repository on first use (`content::Town::fetch`). Without it a town that
//!   is not already cached is an error; turn it off to build for
//!   `wasm32-unknown-unknown`, where the TLS stack does not build.
//!
//! The library builds for `wasm32-unknown-unknown` with
//! `--no-default-features`. There the network and file system calls fail at
//! run time rather than at build time, and the wall clock does not advance
//! (`clock`): drive the world synchronously, with `fixed_delta_seconds`, and
//! give it its map as text (`World::load_opendrive`).

pub mod blueprints;
#[cfg(not(target_arch = "wasm32"))]
pub mod cli;
pub mod clock;
pub mod content;
pub mod geo;
pub mod gridmap;
pub mod msg;
pub mod occlusion;
pub mod odr;
pub mod powertrain;
pub mod recorder;
pub mod rpc;
pub mod stream;
pub mod world;
