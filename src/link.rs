//! UDP transport for MAVLink over the loopback interface.
//!
//! # Why UDP
//!
//! Telemetry is a live stream where the newest value matters more than every
//! value. If a packet is lost, the correct response is to move on to the next
//! one, not to stall the feed waiting for a retransmission - by the time a
//! retransmission arrived the aircraft would have moved. UDP gives exactly that
//! behaviour, which is why MAVLink uses it for local and networked links.
//!
//! # Why loopback only
//!
//! The listener binds `127.0.0.1`, not `0.0.0.0`. A decoder that accepts packets
//! from the whole network is an unnecessary attack surface: MAVLink has no
//! authentication by default, so anyone who can reach the port can inject
//! plausible telemetry. Binding to loopback is the secure default; a future
//! phase can add an explicit `--bind` flag for genuine remote use.
//!
//! # Mock sender
//!
//! [`run_mock`] emits syntactically valid MAVLink v2 frames with zeroed
//! payloads. It exists so that development and testing never depend on ArduPilot
//! SITL being installed. Because it uses the same [`crate::frames`] module that
//! the receiver parses with, it also acts as a round-trip check on that code -
//! though a passing round-trip proves internal consistency, not conformance with
//! ArduPilot. Conformance is what SITL (or a real autopilot) demonstrates.

use std::io;
use std::net::SocketAddr;
use std::time::Duration;

use tokio::net::UdpSocket;

use crate::frames::{self, FrameError, ParsedFrame};
use crate::state::LinkStats;

/// Receive buffer size. A MAVLink v2 frame is at most 280 bytes, but some
/// autopilots batch several frames into one datagram, so the buffer is
/// deliberately generous.
const MAX_DATAGRAM: usize = 4096;

/// Message cycle used by the mock sender: `(message id, payload length)`.
///
/// The payload lengths are the `MIN_LEN` values from the official generated
/// MAVLink C headers - the v1-compatible core length of each message, which is
/// always legal to transmit.
const MOCK_CYCLE: [(u32, usize); 7] = [
    (0, 9),    // HEARTBEAT
    (1, 31),   // SYS_STATUS
    (24, 30),  // GPS_RAW_INT
    (30, 28),  // ATTITUDE
    (33, 28),  // GLOBAL_POSITION_INT
    (74, 20),  // VFR_HUD
    (147, 36), // BATTERY_STATUS
];

/// Settings for the receive loop.
#[derive(Debug, Clone, Copy, Default)]
pub struct LiveConfig {
    /// Print a hex dump beneath each frame summary.
    pub hexdump: bool,
    /// Stop after this many valid frames. Zero means run until Ctrl-C.
    pub max_frames: u64,
    /// Stop after this many datagrams, valid or not. Zero means run until
    /// Ctrl-C. This bound is what lets a corrupted-packet test terminate
    /// deterministically instead of waiting for a timeout.
    pub max_datagrams: u64,
}

/// Settings for the mock sender.
#[derive(Debug, Clone, Copy)]
pub struct MockConfig {
    /// Destination address for the generated frames.
    pub target: SocketAddr,
    /// How many frames to send. Zero means run until interrupted.
    pub frames: u64,
    /// Frames per second. Zero means "as fast as possible", which is what the
    /// integration test uses.
    pub rate_hz: f64,
}

/// Bind the listener and run the receive loop.
///
/// Returns the counters collected during the session so the caller can print a
/// summary or assert on them.
pub async fn run_live(port: u16, cfg: LiveConfig) -> io::Result<LinkStats> {
    let address = SocketAddr::from(([127, 0, 0, 1], port));
    let socket = UdpSocket::bind(address).await?;
    println!("mavscope: listening on udp://{address}");
    serve(socket, cfg).await
}

/// Receive and report frames on an already-bound socket.
///
/// Separated from [`run_live`] so tests can bind an ephemeral port (`:0`), learn
/// the port the OS chose, and point the mock sender at it - which keeps the test
/// suite from colliding with a real SITL instance on 14550.
pub async fn serve(socket: UdpSocket, cfg: LiveConfig) -> io::Result<LinkStats> {
    let mut stats = LinkStats::default();
    let mut buf = vec![0u8; MAX_DATAGRAM];

    // Registered once and reused. Re-creating the future inside the loop would
    // re-register the handler on every iteration.
    let mut interrupt = std::pin::pin!(tokio::signal::ctrl_c());

    loop {
        tokio::select! {
            _ = &mut interrupt => {
                println!("\nmavscope: interrupted");
                break;
            }
            received = socket.recv_from(&mut buf) => {
                let (len, _peer) = received?;
                stats.datagrams += 1;
                process_datagram(&buf[..len], &cfg, &mut stats);

                if stats.datagrams % 100 == 0 {
                    println!("  -- {}", stats.ticker());
                }
                if cfg.max_frames > 0 && stats.frames >= cfg.max_frames {
                    break;
                }
                if cfg.max_datagrams > 0 && stats.datagrams >= cfg.max_datagrams {
                    break;
                }
            }
        }
    }

    Ok(stats)
}

/// Parse every frame contained in one datagram and update the counters.
///
/// A datagram may hold more than one frame, so this walks forward by the length
/// each parsed frame reported.
fn process_datagram(datagram: &[u8], cfg: &LiveConfig, stats: &mut LinkStats) {
    let mut offset = 0usize;
    while offset < datagram.len() {
        let remaining = &datagram[offset..];
        match frames::parse_frame(remaining) {
            Ok(frame) => {
                stats.frames += 1;
                let raw = &remaining[..frame.frame_len];
                print_frame(&frame, raw, cfg.hexdump, stats.frames);
                offset += frame.frame_len;
            }
            Err(err) => {
                classify(&err, stats);
                eprintln!("  ! {err}");
                // A bad frame tells us nothing about where the next one begins,
                // so we stop inspecting this datagram instead of guessing. A
                // resynchronising byte scanner is a later refinement, not
                // something to fake here.
                break;
            }
        }
    }
}

/// Attribute a parse failure to exactly one counter.
///
/// Keeping this total (every error maps somewhere) is what makes
/// [`LinkStats::accounted_for`] reconcile with the datagram count.
fn classify(err: &FrameError, stats: &mut LinkStats) {
    match err {
        FrameError::BadChecksum { .. } => stats.crc_errors += 1,
        FrameError::UnknownMessageId { .. } => stats.unknown_msgid += 1,
        FrameError::BadMagic { .. } => stats.bad_magic += 1,
        FrameError::UnsupportedVersion { .. } => stats.bad_version += 1,
        FrameError::TooShort { .. } => stats.truncated += 1,
    }
}

/// Print the one-line summary for a good frame.
fn print_frame(frame: &ParsedFrame<'_>, raw: &[u8], hexdump: bool, ordinal: u64) {
    let name = frames::message_name(frame.msgid).unwrap_or("UNKNOWN");
    let signed = if frame.signed { " signed" } else { "" };
    println!(
        "[{ordinal:06}] {name:<22} msgid={:<3} len={:<3} seq={:<3} sys={} comp={} crc=0x{:04X}{signed}",
        frame.msgid,
        frame.payload.len(),
        frame.seq,
        frame.sysid,
        frame.compid,
        frame.checksum,
    );
    if hexdump {
        print!("{}", format_hexdump(raw));
    }
}

/// Render bytes as a classic 16-byte-per-line hex dump.
///
/// Printing the raw bytes next to the decoded summary is how you build trust in
/// a decoder: you can read the magic byte, the length, and the message ID off
/// the dump and check them against the summary by eye.
fn format_hexdump(bytes: &[u8]) -> String {
    let mut out = String::new();
    for (line, chunk) in bytes.chunks(16).enumerate() {
        out.push_str(&format!("      {:04X}  ", line * 16));
        for byte in chunk {
            out.push_str(&format!("{byte:02X} "));
        }
        // Pad short lines so the ASCII column stays aligned.
        for _ in chunk.len()..16 {
            out.push_str("   ");
        }
        out.push_str(" |");
        for byte in chunk {
            let printable = (0x20..0x7F).contains(byte);
            out.push(if printable { *byte as char } else { '.' });
        }
        out.push_str("|\n");
    }
    out
}

/// Send synthetic MAVLink frames until the requested count is reached.
///
/// Returns how many frames were actually sent.
pub async fn run_mock(cfg: MockConfig) -> io::Result<u64> {
    // Bind an ephemeral local port; the socket only needs to send.
    let socket = UdpSocket::bind("127.0.0.1:0").await?;
    println!(
        "mavscope: mock sender -> {} at {} frame(s)/s",
        cfg.target,
        if cfg.rate_hz > 0.0 {
            format!("{:.1}", cfg.rate_hz)
        } else {
            "unthrottled".to_string()
        }
    );

    let period = if cfg.rate_hz > 0.0 {
        Some(Duration::from_secs_f64(1.0 / cfg.rate_hz))
    } else {
        None
    };

    let mut sent: u64 = 0;
    let mut seq: u8 = 0;
    let mut index: usize = 0;

    loop {
        if cfg.frames > 0 && sent >= cfg.frames {
            break;
        }

        let (msgid, payload_len) = MOCK_CYCLE[index % MOCK_CYCLE.len()];
        let payload = vec![0u8; payload_len];
        let frame = frames::build_frame(seq, 1, 1, msgid, &payload).ok_or_else(|| {
            io::Error::new(
                io::ErrorKind::InvalidData,
                format!("cannot build a frame for message id {msgid}"),
            )
        })?;

        socket.send_to(&frame, cfg.target).await?;
        sent += 1;
        seq = seq.wrapping_add(1);
        index += 1;

        if let Some(period) = period {
            tokio::time::sleep(period).await;
        }
    }

    Ok(sent)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn quiet() -> LiveConfig {
        LiveConfig::default()
    }

    #[test]
    fn a_valid_frame_is_counted_and_printed() {
        let raw = frames::build_frame(1, 1, 1, 0, &[0u8; 9]).unwrap();
        let mut stats = LinkStats::default();
        process_datagram(&raw, &quiet(), &mut stats);
        assert_eq!(stats.frames, 1);
        assert_eq!(stats.accounted_for(), 1);
    }

    #[test]
    fn two_frames_in_one_datagram_are_both_parsed() {
        let mut raw = frames::build_frame(1, 1, 1, 0, &[0u8; 9]).unwrap();
        raw.extend_from_slice(&frames::build_frame(2, 1, 1, 30, &[0u8; 28]).unwrap());
        let mut stats = LinkStats::default();
        process_datagram(&raw, &quiet(), &mut stats);
        assert_eq!(stats.frames, 2);
    }

    #[test]
    fn a_flipped_payload_byte_is_counted_as_a_checksum_error() {
        let mut raw = frames::build_frame(1, 1, 1, 0, &[0u8; 9]).unwrap();
        raw[12] ^= 0xFF;
        let mut stats = LinkStats::default();
        process_datagram(&raw, &quiet(), &mut stats);
        assert_eq!(stats.frames, 0);
        assert_eq!(stats.crc_errors, 1);
    }

    #[test]
    fn junk_is_counted_as_bad_magic() {
        let mut stats = LinkStats::default();
        process_datagram(&[0xDE, 0xAD, 0xBE, 0xEF], &quiet(), &mut stats);
        assert_eq!(stats.bad_magic, 1);
    }

    #[test]
    fn an_unknown_message_id_is_counted_separately() {
        let bytes = [
            0xFD, 0x02, 0x00, 0x00, 0x07, 0x01, 0x01, 0x0F, 0x27, 0x00, 0x00, 0x00, 0x00, 0x00,
        ];
        let mut stats = LinkStats::default();
        process_datagram(&bytes, &quiet(), &mut stats);
        assert_eq!(stats.unknown_msgid, 1);
    }

    #[test]
    fn hexdump_renders_two_lines_for_a_heartbeat() {
        let raw = frames::build_frame(42, 1, 1, 0, &[0u8; 9]).unwrap();
        let dump = format_hexdump(&raw);
        assert_eq!(dump.lines().count(), 2);
        assert!(dump.contains("FD"));
    }
}
