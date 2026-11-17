//! MavScope command-line entry point.
//!
//! This file stays deliberately thin: it parses arguments, starts a Tokio
//! runtime, and hands off to [`mavscope::link`]. Everything worth testing lives
//! in the library.

use std::io;
use std::net::SocketAddr;
use std::process::ExitCode;

use clap::{Parser, Subcommand};

use mavscope::link::{self, LiveConfig, MockConfig};
use mavscope::state::LinkStats;

/// MAVLink telemetry decoder and terminal ground station.
#[derive(Debug, Parser)]
#[command(name = "mavscope", version, about, long_about = None)]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Debug, Subcommand)]
enum Command {
    /// Receive MAVLink frames over UDP and print one line per frame.
    Live {
        /// UDP port to listen on, on the loopback interface.
        #[arg(long, default_value_t = 14550)]
        port: u16,
        /// Also print a hex dump for every frame.
        #[arg(long)]
        hexdump: bool,
        /// Stop after this many valid frames; 0 runs until Ctrl-C.
        #[arg(long, default_value_t = 0)]
        max_frames: u64,
        /// Stop after this many datagrams, valid or not; 0 runs until Ctrl-C.
        #[arg(long, default_value_t = 0)]
        max_datagrams: u64,
    },
    /// Emit synthetic MAVLink frames, so the decoder can run without SITL.
    Mock {
        /// UDP port to send to on the loopback interface.
        #[arg(long, default_value_t = 14550)]
        port: u16,
        /// Number of frames to send; 0 runs until interrupted.
        #[arg(long, default_value_t = 0)]
        frames: u64,
        /// Frames per second.
        #[arg(long, default_value_t = 10.0)]
        rate: f64,
    },
}

fn main() -> ExitCode {
    let cli = Cli::parse();

    // The runtime is built by hand rather than with `#[tokio::main]` so that a
    // failure to start it is reported as a normal error instead of a panic.
    let runtime = match tokio::runtime::Builder::new_multi_thread()
        .enable_all()
        .build()
    {
        Ok(runtime) => runtime,
        Err(err) => {
            eprintln!("mavscope: cannot start the async runtime: {err}");
            return ExitCode::FAILURE;
        }
    };

    match runtime.block_on(run(cli)) {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("mavscope: {err}");
            ExitCode::FAILURE
        }
    }
}

async fn run(cli: Cli) -> io::Result<()> {
    match cli.command {
        Command::Live {
            port,
            hexdump,
            max_frames,
            max_datagrams,
        } => {
            let stats = link::run_live(
                port,
                LiveConfig {
                    hexdump,
                    max_frames,
                    max_datagrams,
                },
            )
            .await?;
            print_summary(&stats);
            Ok(())
        }
        Command::Mock { port, frames, rate } => {
            let target = SocketAddr::from(([127, 0, 0, 1], port));
            let sent = link::run_mock(MockConfig {
                target,
                frames,
                rate_hz: rate,
            })
            .await?;
            println!("mavscope: mock sender finished, {sent} frame(s) sent to {target}");
            Ok(())
        }
    }
}

/// Print the end-of-session counters.
fn print_summary(stats: &LinkStats) {
    println!("\n--- link summary ---");
    println!("  datagrams received : {}", stats.datagrams);
    println!("  frames decoded     : {}", stats.frames);
    println!("  checksum errors    : {}", stats.crc_errors);
    println!("  unknown message id : {}", stats.unknown_msgid);
    println!("  bad magic          : {}", stats.bad_magic);
    println!("  unsupported version: {}", stats.bad_version);
    println!("  truncated          : {}", stats.truncated);
}
