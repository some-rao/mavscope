//! MavScope - a MAVLink telemetry decoder and terminal ground station.
//!
//! This file is the process entry point. Phase 0 establishes the crate
//! skeleton and a version banner only; the argument parser, the UDP link, the
//! frame decoder and the dashboard are added in later phases so that each step
//! stays a small, reviewable diff.

/// Crate version, resolved from `Cargo.toml` at compile time.
///
/// Reading it from the manifest rather than hard-coding a string means the
/// banner can never drift away from the version Cargo actually built.
const VERSION: &str = env!("CARGO_PKG_VERSION");

fn main() {
    println!("mavscope {VERSION}");
}
