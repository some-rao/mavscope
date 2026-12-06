//! MavScope command-line entry point.
//!
//! This file stays deliberately thin: it parses arguments, starts a Tokio
//! runtime, and hands off to [`mavscope::link`]. Everything worth testing lives
//! in the library.

use std::io;
use std::net::SocketAddr;
use std::path::PathBuf;
use std::process::ExitCode;
use std::time::SystemTime;

use clap::{Parser, Subcommand};

use mavscope::link::{self, LiveConfig, MockConfig};
use mavscope::log::{self, ReplayConfig};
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
    /// Receive MAVLink frames over UDP, decode them, and report the flight state.
    Live {
        /// UDP port to listen on, on the loopback interface.
        #[arg(long, default_value_t = 14550)]
        port: u16,
        /// Also print a hex dump for every frame (ignored with --snapshot).
        #[arg(long)]
        hexdump: bool,
        /// Show the decoded flight state once per second instead of one line
        /// per frame.
        #[arg(long)]
        snapshot: bool,
        /// Stop after this many valid frames; 0 runs until Ctrl-C.
        #[arg(long, default_value_t = 0)]
        max_frames: u64,
        /// Stop after this many datagrams, valid or not; 0 runs until Ctrl-C.
        #[arg(long, default_value_t = 0)]
        max_datagrams: u64,
        /// Write every decoded frame to a JSONL log for later replay.
        #[arg(long, value_name = "FILE")]
        log: Option<PathBuf>,
    },
    /// Replay a JSONL capture through the decoder at its original rate.
    Replay {
        /// The JSONL log written by `live --log`.
        #[arg(value_name = "FILE")]
        path: PathBuf,
        /// Playback speed: 1 = original rate, 2 = twice as fast, 0 = no delay.
        #[arg(long, default_value_t = 1.0)]
        speed: f64,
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
            snapshot,
            max_frames,
            max_datagrams,
            log,
        } => {
            let session = link::run_live(
                port,
                LiveConfig {
                    hexdump,
                    snapshot,
                    quiet: false,
                    log,
                    max_frames,
                    max_datagrams,
                },
            )
            .await?;

            // Printing the final state unconditionally makes a bounded run such
            // as `live --max-frames 7` self-explanatory: the last thing on screen
            // is what the vehicle was saying when the capture stopped.
            println!();
            print!("{}", session.snapshot(SystemTime::now()));
            print_summary(&session.link);
            Ok(())
        }
        Command::Replay { path, speed } => {
            let session = log::run_replay(
                &path,
                ReplayConfig {
                    speed,
                    quiet: false,
                },
            )
            .await?;

            // The same closing block as a live run: replay is only trustworthy
            // if it ends in the same state a live capture would have.
            println!();
            print!("{}", session.snapshot(SystemTime::now()));
            print_summary(&session.link);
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
    println!("  payload errors     : {}", stats.decode_errors);
    println!("  unknown message id : {}", stats.unknown_msgid);
    println!("  bad magic          : {}", stats.bad_magic);
    println!("  unsupported version: {}", stats.bad_version);
    println!("  truncated          : {}", stats.truncated);
}
