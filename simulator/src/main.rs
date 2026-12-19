//! mini-carla: a CARLA-compatible traffic simulator without a
//! renderer. It speaks LibCarla's (ue58-dev) RPC and streaming protocols, so
//! typesafe_carla (and other LibCarla clients of that branch) connect to it
//! as to a CARLA server. Actors move kinematically on the OpenDRIVE map's
//! surface; sensors that need rendering are refused at spawn time.

fn main() {
    std::process::exit(mini_carla::cli::main(std::env::args().skip(1).collect()));
}
