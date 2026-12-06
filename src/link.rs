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
//! # Two output modes
//!
//! * **Per-frame** (default): one header line per frame, plus a second line with
//!   the decoded value. Good for understanding the wire traffic.
//! * **Snapshot** (`--snapshot`): a one-second refresh of the current flight
//!   state. Good for watching the vehicle instead of the packets.
//!
//! # Mock sender
//!
//! [`run_mock`] emits syntactically valid MAVLink v2 frames carrying an armed
//! quadcopter in `LOITER`. It exists so that development and testing never
//! depend on ArduPilot SITL being installed. Because it encodes payloads with the
//! same `mavlink` crate that the receiver decodes them with, it also acts as a
//! round-trip check on that code - though a passing round-trip proves internal
//! consistency, not conformance with ArduPilot. Conformance is what SITL (or a
//! real autopilot) demonstrates.

use std::io;
use std::net::SocketAddr;
use std::path::PathBuf;
use std::time::{Duration, SystemTime};

use mavlink::dialects::common::{
    GpsFixType, MavAutopilot, MavBatteryFunction, MavBatteryType, MavMessage, MavModeFlag,
    MavState, MavSysStatusSensor, MavType, ATTITUDE_DATA, BATTERY_STATUS_DATA,
    GLOBAL_POSITION_INT_DATA, GPS_RAW_INT_DATA, HEARTBEAT_DATA, SYS_STATUS_DATA, VFR_HUD_DATA,
};
use mavlink::{MavlinkVersion, Message};
use tokio::net::UdpSocket;

use crate::alerts::{AlertConfig, AlertEngine, AlertKind};
use crate::frames::{self, FrameError, ParsedFrame};
use crate::log::JsonlLogger;
use crate::messages::{self, Decoded};
use crate::state::{Session, TelemetryState};

/// Receive buffer size. A MAVLink v2 frame is at most 280 bytes, but some
/// autopilots batch several frames into one datagram, so the buffer is
/// deliberately generous.
const MAX_DATAGRAM: usize = 4096;

/// How often `--snapshot` redraws the flight state.
const SNAPSHOT_PERIOD: Duration = Duration::from_secs(1);

/// Settings for the receive loop.
///
/// Not `Copy` since Phase 5: the optional log path owns a `PathBuf`.
#[derive(Debug, Clone, Default)]
pub struct LiveConfig {
    /// Print a hex dump beneath each frame summary.
    pub hexdump: bool,
    /// Print the decoded flight state once per second instead of one line per
    /// frame. The two modes are mutually exclusive on purpose: mixing them turns
    /// the dashboard into a scrolling log.
    pub snapshot: bool,
    /// Suppress progress output on stdout and per-frame diagnostics on stderr.
    ///
    /// The desktop app sets this for two reasons: nobody is looking at a console,
    /// and the window is fed the same session through [`serve_with`]'s observer.
    /// A ground station that opens a console window and scrolls parse errors is
    /// worse than one that keeps the same information in its status bar. Errors
    /// that stop the app entirely are still reported through Tauri's commands.
    pub quiet: bool,
    /// Write every decoded frame to this JSONL log, if set.
    ///
    /// The log stores whole frames, not decoded fields, so replay can feed them
    /// back through the same decoder - see [`crate::log`]. The desktop app
    /// leaves this `None`; logging and replay are terminal features.
    pub log: Option<PathBuf>,
    /// Thresholds for the Phase 6 alerts.
    ///
    /// Carried here so `live` and `replay` can share one rule set while the
    /// desktop app simply keeps the defaults.
    pub alerts: AlertConfig,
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

/// Bind the listener socket without starting to receive.
///
/// Split out so a caller can report "port already in use" as an immediate
/// failure rather than as an error swallowed by a background task. The desktop
/// app binds here, then hands the socket to [`serve_with`].
pub async fn open_live(port: u16) -> io::Result<UdpSocket> {
    let address = SocketAddr::from(([127, 0, 0, 1], port));
    UdpSocket::bind(address).await
}

/// Bind the listener and run the receive loop.
///
/// Returns the session - link counters plus the decoded flight state - so the
/// caller can print a summary or assert on it.
pub async fn run_live(port: u16, cfg: LiveConfig) -> io::Result<Session> {
    run_live_with(port, cfg, |_| {}).await
}

/// [`run_live`], plus an observer called after every datagram.
///
/// The callback receives the session *after* the datagram has been parsed and
/// decoded, so everything it sees is complete and consistent. It runs on the
/// receive loop's thread, so it must be cheap - the desktop app throttles its
/// event emission inside the callback rather than doing work here.
pub async fn run_live_with<F>(port: u16, cfg: LiveConfig, on_update: F) -> io::Result<Session>
where
    F: FnMut(&Session),
{
    let address = SocketAddr::from(([127, 0, 0, 1], port));
    let socket = UdpSocket::bind(address).await?;
    if !cfg.quiet {
        println!("mavscope: listening on udp://{address}");
        if let Some(path) = &cfg.log {
            println!("mavscope: logging decoded frames to {}", path.display());
        }
    }
    serve_with(socket, cfg, on_update).await
}

/// Receive, decode and report frames on an already-bound socket.
///
/// Separated from [`run_live`] so tests can bind an ephemeral port (`:0`), learn
/// the port the OS chose, and point the mock sender at it - which keeps the test
/// suite from colliding with a real SITL instance on 14550.
pub async fn serve(socket: UdpSocket, cfg: LiveConfig) -> io::Result<Session> {
    serve_with(socket, cfg, |_| {}).await
}

/// [`serve`], plus an observer called after every datagram.
///
/// This is the single receive loop. The terminal mode passes a no-op observer
/// and prints; the desktop app passes one that pushes state to the window. Both
/// therefore exercise exactly the same parsing, decoding and counting code.
pub async fn serve_with<F>(
    socket: UdpSocket,
    cfg: LiveConfig,
    mut on_update: F,
) -> io::Result<Session>
where
    F: FnMut(&Session),
{
    let mut session = Session::default();
    session.alerts.config = cfg.alerts;
    let mut alert_engine = AlertEngine::new();
    let mut buf = vec![0u8; MAX_DATAGRAM];

    // The log file is opened here, before the first datagram, so "cannot create
    // the log" is an immediate command failure rather than a surprise after a
    // capture has already started.
    let mut logger = match cfg.log.as_deref() {
        Some(path) => Some(JsonlLogger::create(path)?),
        None => None,
    };

    // Registered once and reused. Re-creating the future inside the loop would
    // re-register the handler on every iteration.
    let mut interrupt = std::pin::pin!(tokio::signal::ctrl_c());

    // The ticker for `--snapshot`. `interval` fires immediately, so the first
    // block is printed before any data arrives - deliberately, because that is
    // the best demonstration of the `--` placeholders.
    let mut ticks = tokio::time::interval(SNAPSHOT_PERIOD);
    // If the machine stalls (debugger, laptop sleep) we want one refresh, not a
    // burst of catch-up redraws.
    ticks.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);

    loop {
        tokio::select! {
            _ = &mut interrupt => {
                if !cfg.quiet {
                    println!("\nmavscope: interrupted");
                }
                break;
            }
            // The ticker runs even without `--snapshot`: link silence is judged
            // by the clock, not by arriving packets, so a silent link must
            // still be evaluated while nothing is received. The snapshot, when
            // asked for, is just the visible half of the same tick.
            _ = ticks.tick() => {
                let now = SystemTime::now();
                let link_age = session.telemetry.newest_age(now);
                let raised = alert_engine.evaluate(&mut session, link_age, now);
                if !cfg.quiet && !cfg.snapshot {
                    print_alerts(&session, &raised);
                }
                if cfg.snapshot && !cfg.quiet {
                    print!("{}", session.snapshot(now));
                }
            }
            received = socket.recv_from(&mut buf) => {
                let (len, _peer) = received?;
                session.link.datagrams += 1;
                process_datagram(&buf[..len], &cfg, &mut session, logger.as_mut());

                // New data clears conditions and can raise others; evaluating
                // here keeps the window's alert list in step with the values it
                // arrives with.
                let now = SystemTime::now();
                let link_age = session.telemetry.newest_age(now);
                let raised = alert_engine.evaluate(&mut session, link_age, now);
                if !cfg.quiet && !cfg.snapshot {
                    print_alerts(&session, &raised);
                }

                // Notify only after the datagram has been fully parsed and
                // decoded, so an observer can never see a half-updated session.
                // This single line is why the terminal mode and the desktop
                // window cannot drift apart: both are looking at the same state.
                on_update(&session);

                if !cfg.quiet && !cfg.snapshot && session.link.datagrams % 100 == 0 {
                    println!("  -- {}", session.link.ticker());
                }
                if cfg.max_frames > 0 && session.link.frames >= cfg.max_frames {
                    break;
                }
                if cfg.max_datagrams > 0 && session.link.datagrams >= cfg.max_datagrams {
                    break;
                }
            }
        }
    }

    Ok(session)
}

/// Parse every frame contained in one datagram, decode it, and update counters.
///
/// A datagram may hold more than one frame, so this walks forward by the length
/// each parsed frame reported.
///
/// `logger` is the optional JSONL sink. Only frames whose payload decoded are
/// logged: replay exists to reproduce the decoded state, and a payload that
/// fails here would fail identically there. Kept `pub(crate)` so
/// [`crate::log::run_replay`] can push logged frames through this exact path
/// instead of growing a second decoder.
pub(crate) fn process_datagram(
    datagram: &[u8],
    cfg: &LiveConfig,
    session: &mut Session,
    mut logger: Option<&mut JsonlLogger>,
) {
    let mut offset = 0usize;
    while offset < datagram.len() {
        let remaining = &datagram[offset..];
        match frames::parse_frame(remaining) {
            Ok(frame) => {
                session.link.frames += 1;
                let ordinal = session.link.frames;

                // The frame is already known to be intact; the only thing left
                // that can fail is interpreting the payload.
                match messages::decode(frame.msgid, frame.payload, &mut session.telemetry) {
                    Ok(decoded) => {
                        // A failed write must not kill the receiver: a ground
                        // station that stops showing telemetry because the disk
                        // filled is worse than one that says so and carries on.
                        // The error is reported once and logging is dropped.
                        let write = logger.as_deref_mut().map(|log| {
                            log.write_frame(
                                SystemTime::now(),
                                frame.msgid,
                                &remaining[..frame.frame_len],
                            )
                        });
                        if let Some(Err(err)) = write {
                            eprintln!("  ! cannot write the log: {err}");
                            logger = None;
                        }

                        if !cfg.quiet && !cfg.snapshot {
                            print_frame(&frame, ordinal, Some(decoded), &session.telemetry);
                        }
                    }
                    Err(err) => {
                        session.link.decode_errors += 1;
                        if !cfg.quiet && !cfg.snapshot {
                            print_frame(&frame, ordinal, None, &session.telemetry);
                        }
                        // A payload error is useful in the CLI, which is
                        // reading frames one by one. In the desktop app the
                        // same information is in the status bar, and printing
                        // it would spam a console nobody asked for.
                        if !cfg.quiet {
                            eprintln!("  ! {err}");
                        }
                    }
                }

                if cfg.hexdump && !cfg.quiet && !cfg.snapshot {
                    print!("{}", format_hexdump(&remaining[..frame.frame_len]));
                }
                offset += frame.frame_len;
            }
            Err(err) => {
                classify(&err, &mut session.link);
                // Unknown message ids are normal on a real link: an autopilot
                // streams dozens of types this decoder does not track. They are
                // counted and shown in the status bar; only the CLI prints them.
                if !cfg.quiet {
                    eprintln!("  ! {err}");
                }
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
/// [`crate::state::LinkStats::accounted_for`] reconcile with the datagram count.
fn classify(err: &FrameError, stats: &mut crate::state::LinkStats) {
    match err {
        FrameError::BadChecksum { .. } => stats.crc_errors += 1,
        FrameError::UnknownMessageId { .. } => stats.unknown_msgid += 1,
        FrameError::BadMagic { .. } => stats.bad_magic += 1,
        FrameError::UnsupportedVersion { .. } => stats.bad_version += 1,
        FrameError::TooShort { .. } => stats.truncated += 1,
    }
}

/// Print each newly raised alert as one event line.
///
/// Only the transition is printed, not the ongoing condition: repeating it
/// every second would bury the telemetry it warns about. The snapshot and the
/// window show the active set continuously instead.
pub(crate) fn print_alerts(session: &Session, raised: &[AlertKind]) {
    for kind in raised {
        if let Some(alert) = session.alerts.get(*kind) {
            println!("  ! ALERT {}: {}", kind.label(), alert.detail);
        }
    }
}

/// Print the header line for a frame, and the decoded detail beneath it.
fn print_frame(
    frame: &ParsedFrame<'_>,
    ordinal: u64,
    decoded: Option<Decoded>,
    telemetry: &TelemetryState,
) {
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
    if let Some(decoded) = decoded {
        println!("           -> {}", decoded.detail(telemetry));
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

/// One lap of synthetic telemetry: seven messages describing an armed
/// quadcopter hovering in `LOITER`.
///
/// The values are a **pure function of the lap number**, so lap zero is exactly
/// the documented baseline and can be asserted in a test. Later laps add a
/// gentle bank and a slow climb, which is what makes a live demo look alive
/// rather than frozen. Nothing is driven by the wall clock, so a test run and a
/// demo run see the same sequence.
fn mock_lap(lap: u64) -> Vec<(u32, Vec<u8>)> {
    // 0.35 radians per lap: roughly one full roll oscillation every 18 laps.
    let phase = lap as f32 * 0.35;
    let roll = 0.1 + 0.25 * phase.sin();
    let pitch = -0.05 + 0.10 * (phase * 0.7).sin();
    let relative_alt_m = 12.0 + 3.0 * (phase * 0.5).sin();

    // The sensors a healthy Copter reports as present, enabled and healthy.
    let sensors = MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_3D_GYRO
        | MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_3D_ACCEL
        | MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_3D_MAG
        | MavSysStatusSensor::MAV_SYS_STATUS_SENSOR_GPS;

    let messages = vec![
        // HEARTBEAT (id 0): ArduCopter, quadrotor, armed, mode 5 = LOITER.
        MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            custom_mode: 5,
            mavtype: MavType::MAV_TYPE_QUADROTOR,
            autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            base_mode: MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED,
            system_status: MavState::MAV_STATE_ACTIVE,
            mavlink_version: 3,
        }),
        // SYS_STATUS (id 1): 25 % CPU load, 12.3 V, 8.1 A, 75 % remaining,
        // 0.12 % packet loss.
        MavMessage::SYS_STATUS(SYS_STATUS_DATA {
            onboard_control_sensors_present: sensors,
            onboard_control_sensors_enabled: sensors,
            onboard_control_sensors_health: sensors,
            load: 250,
            voltage_battery: 12_300,
            current_battery: 810,
            drop_rate_comm: 12,
            errors_comm: 0,
            errors_count1: 0,
            errors_count2: 0,
            errors_count3: 0,
            errors_count4: 0,
            battery_remaining: 75,
        }),
        // GPS_RAW_INT (id 24): 3D fix, 11 satellites, HDOP 1.2, Bengaluru.
        MavMessage::GPS_RAW_INT(GPS_RAW_INT_DATA {
            time_usec: 0,
            lat: 129_716_000,
            lon: 775_946_000,
            alt: 920_000,
            eph: 120,
            epv: 150,
            vel: 0,
            cog: 0,
            fix_type: GpsFixType::GPS_FIX_TYPE_3D_FIX,
            satellites_visible: 11,
        }),
        // ATTITUDE (id 30): radians, as MAVLink defines them.
        MavMessage::ATTITUDE(ATTITUDE_DATA {
            time_boot_ms: 0,
            roll,
            pitch,
            yaw: 3.0,
            rollspeed: 0.0,
            pitchspeed: 0.0,
            yawspeed: 0.0,
        }),
        // GLOBAL_POSITION_INT (id 33): same position, plus height above home.
        MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
            time_boot_ms: 0,
            lat: 129_716_000,
            lon: 775_946_000,
            alt: 920_000,
            relative_alt: (relative_alt_m * 1000.0) as i32,
            vx: 0,
            vy: 0,
            vz: 0,
            hdg: 9000,
        }),
        // VFR_HUD (id 74): already in metres, metres per second, percent.
        MavMessage::VFR_HUD(VFR_HUD_DATA {
            airspeed: 12.0,
            groundspeed: 11.5,
            alt: 920.0,
            climb: 0.3,
            heading: 90,
            throttle: 55,
        }),
        // BATTERY_STATUS (id 147): three 4.1 V cells, 8.1 A, 75 %.
        MavMessage::BATTERY_STATUS(BATTERY_STATUS_DATA {
            current_consumed: 1200,
            energy_consumed: 0,
            temperature: 250,
            voltages: [
                4100,
                4100,
                4100,
                u16::MAX,
                u16::MAX,
                u16::MAX,
                u16::MAX,
                u16::MAX,
                u16::MAX,
                u16::MAX,
            ],
            current_battery: 810,
            id: 0,
            battery_function: MavBatteryFunction::MAV_BATTERY_FUNCTION_ALL,
            mavtype: MavBatteryType::MAV_BATTERY_TYPE_LIPO,
            battery_remaining: 75,
        }),
    ];

    // `ser` writes the bare payload, with MAVLink 2 trailing-zero trimming
    // already applied, so `frames::build_frame` can add the envelope directly.
    messages
        .into_iter()
        .map(|message| {
            let mut buf = [0u8; 280];
            let len = message.ser(MavlinkVersion::V2, &mut buf);
            (message.message_id(), buf[..len].to_vec())
        })
        .collect()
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
    let mut lap: u64 = 0;

    'laps: loop {
        for (msgid, payload) in mock_lap(lap) {
            if cfg.frames > 0 && sent >= cfg.frames {
                break 'laps;
            }
            let frame = frames::build_frame(seq, 1, 1, msgid, &payload).ok_or_else(|| {
                io::Error::new(
                    io::ErrorKind::InvalidData,
                    format!("cannot build a frame for message id {msgid}"),
                )
            })?;

            socket.send_to(&frame, cfg.target).await?;
            sent += 1;
            // MAVLink sequence numbers tell the receiver which frames it missed,
            // so they must advance on every frame, not every lap.
            seq = seq.wrapping_add(1);

            if let Some(period) = period {
                tokio::time::sleep(period).await;
            }
        }
        lap += 1;
    }

    Ok(sent)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn quiet() -> LiveConfig {
        LiveConfig::default()
    }

    fn assert_close(actual: f64, expected: f64) {
        assert!(
            (actual - expected).abs() < 1e-3,
            "expected {expected}, got {actual}"
        );
    }

    #[test]
    fn a_valid_frame_is_counted_and_decoded() {
        let raw = frames::build_frame(1, 1, 1, 0, &[0u8; 9]).unwrap();
        let mut session = Session::default();
        process_datagram(&raw, &quiet(), &mut session, None);
        assert_eq!(session.link.frames, 1);
        assert_eq!(session.link.accounted_for(), 1);
        // A zeroed HEARTBEAT is still a decodable HEARTBEAT: vehicle type 0,
        // autopilot 0 and mode 0 are all defined values.
        assert_eq!(session.telemetry.counts.heartbeat, 1);
    }

    #[test]
    fn two_frames_in_one_datagram_are_both_parsed() {
        let mut raw = frames::build_frame(1, 1, 1, 0, &[0u8; 9]).unwrap();
        raw.extend_from_slice(&frames::build_frame(2, 1, 1, 30, &[0u8; 28]).unwrap());
        let mut session = Session::default();
        process_datagram(&raw, &quiet(), &mut session, None);
        assert_eq!(session.link.frames, 2);
        assert_eq!(session.telemetry.counts.heartbeat, 1);
        assert_eq!(session.telemetry.counts.attitude, 1);
    }

    #[test]
    fn a_flipped_payload_byte_is_counted_as_a_checksum_error() {
        let mut raw = frames::build_frame(1, 1, 1, 0, &[0u8; 9]).unwrap();
        raw[12] ^= 0xFF;
        let mut session = Session::default();
        process_datagram(&raw, &quiet(), &mut session, None);
        assert_eq!(session.link.frames, 0);
        assert_eq!(session.link.crc_errors, 1);
        assert_eq!(session.telemetry.counts.heartbeat, 0);
    }

    #[test]
    fn junk_is_counted_as_bad_magic() {
        let mut session = Session::default();
        process_datagram(&[0xDE, 0xAD, 0xBE, 0xEF], &quiet(), &mut session, None);
        assert_eq!(session.link.bad_magic, 1);
    }

    #[test]
    fn an_unknown_message_id_is_counted_separately() {
        let bytes = [
            0xFD, 0x02, 0x00, 0x00, 0x07, 0x01, 0x01, 0x0F, 0x27, 0x00, 0x00, 0x00, 0x00, 0x00,
        ];
        let mut session = Session::default();
        process_datagram(&bytes, &quiet(), &mut session, None);
        assert_eq!(session.link.unknown_msgid, 1);
    }

    #[test]
    fn a_payload_that_cannot_decode_is_counted_without_breaking_the_link() {
        // A structurally valid HEARTBEAT whose `mavtype` byte is 200 - a value
        // the common dialect does not define. The frame must still count as a
        // frame, and the failure must land in its own counter.
        let mut payload = vec![0u8; 9];
        payload[4] = 200;
        let raw = frames::build_frame(1, 1, 1, 0, &payload).unwrap();
        let mut session = Session::default();
        process_datagram(&raw, &quiet(), &mut session, None);

        assert_eq!(session.link.frames, 1);
        assert_eq!(session.link.decode_errors, 1);
        assert_eq!(session.link.accounted_for(), 1, "no double counting");
    }

    #[tokio::test]
    async fn the_observer_sees_every_datagram_in_order() {
        // This is the desktop app's data path: the same loop, with a callback
        // instead of a print. It must fire once per datagram and always after
        // the decode, never before.
        let socket = UdpSocket::bind("127.0.0.1:0").await.expect("bind");
        let target = socket.local_addr().expect("local address");
        let sender = UdpSocket::bind("127.0.0.1:0").await.expect("bind sender");

        let first = frames::build_frame(1, 1, 1, 0, &[0u8; 9]).expect("heartbeat frame");
        let second = frames::build_frame(2, 1, 1, 30, &[0u8; 28]).expect("attitude frame");
        sender.send_to(&first, target).await.expect("send");
        sender.send_to(&second, target).await.expect("send");

        let mut seen = 0u64;
        let mut counts_seen = Vec::new();
        let session = tokio::time::timeout(
            Duration::from_secs(5),
            serve_with(
                socket,
                LiveConfig {
                    quiet: true,
                    max_datagrams: 2,
                    ..LiveConfig::default()
                },
                |session| {
                    seen += 1;
                    counts_seen.push(session.telemetry.counts.tracked_total());
                },
            ),
        )
        .await
        .expect("the receiver must not hang")
        .expect("the receive loop must not fail");

        assert_eq!(seen, 2, "one callback per datagram");
        assert_eq!(
            counts_seen,
            vec![1, 2],
            "each callback sees the message it just decoded"
        );
        assert_eq!(session.link.datagrams, 2);
        assert_eq!(session.telemetry.counts.heartbeat, 1);
        assert_eq!(session.telemetry.counts.attitude, 1);
    }

    #[test]
    fn mock_lap_zero_decodes_to_the_documented_values() {
        let mut session = Session::default();
        for (msgid, payload) in mock_lap(0) {
            let raw = frames::build_frame(0, 1, 1, msgid, &payload).expect("mock payload");
            process_datagram(&raw, &quiet(), &mut session, None);
        }

        assert_eq!(session.link.frames, 7);
        assert_eq!(session.link.decode_errors, 0);
        assert_eq!(session.telemetry.counts.tracked_total(), 7);

        let beat = &session
            .telemetry
            .heartbeat
            .as_ref()
            .expect("heartbeat")
            .value;
        assert!(beat.armed);
        assert_eq!(beat.mode, "LOITER");
        assert_eq!(beat.vehicle_type, "QUADROTOR");

        let gps = &session.telemetry.gps.as_ref().expect("gps").value;
        assert_close(gps.lat_deg, 12.9716);
        assert_close(gps.lon_deg, 77.5946);
        assert_close(gps.alt_m, 920.0);
        assert_eq!(gps.satellites, 11);

        let att = &session.telemetry.attitude.as_ref().expect("attitude").value;
        assert_close(att.roll_deg, 5.729_578);
        assert_close(att.pitch_deg, -2.864_789);

        let pos = &session
            .telemetry
            .global_position
            .as_ref()
            .expect("position")
            .value;
        assert_close(pos.relative_alt_m, 12.0);
        assert_close(pos.heading_deg.expect("heading"), 90.0);

        let hud = &session.telemetry.vfr_hud.as_ref().expect("hud").value;
        assert_close(hud.airspeed_ms, 12.0);
        assert_close(hud.climb_ms, 0.3);
        assert_close(hud.throttle_pct, 55.0);

        let battery = session.telemetry.battery_view().expect("battery");
        assert_close(battery.voltage_v.expect("voltage"), 12.3);
        assert_close(battery.current_a.expect("current"), 8.1);
        assert_close(battery.remaining_pct.expect("remaining"), 75.0);
    }

    #[test]
    fn every_mock_lap_is_encodable_and_parsable() {
        // The mock must never emit a frame the receiver cannot handle, including
        // on laps where the bank and climb are non-zero.
        for lap in 0..40 {
            let mut session = Session::default();
            for (msgid, payload) in mock_lap(lap) {
                let raw =
                    frames::build_frame(0, 1, 1, msgid, &payload).expect("mock payload builds");
                process_datagram(&raw, &quiet(), &mut session, None);
            }
            assert_eq!(session.link.decode_errors, 0, "lap {lap}");
            assert_eq!(session.link.frames, 7, "lap {lap}");
        }
    }

    #[test]
    fn hexdump_renders_two_lines_for_a_heartbeat() {
        let raw = frames::build_frame(42, 1, 1, 0, &[0u8; 9]).unwrap();
        let dump = format_hexdump(&raw);
        assert_eq!(dump.lines().count(), 2);
        assert!(dump.contains("FD"));
    }
}
