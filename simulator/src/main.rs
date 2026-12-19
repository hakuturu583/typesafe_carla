//! The `mini-carla` executable: [`mini_carla::cli`].

fn main() {
    std::process::exit(mini_carla::cli::main(std::env::args().skip(1).collect()));
}
