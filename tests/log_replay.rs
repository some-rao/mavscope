//! End-to-end: a live capture written to JSONL replays into the same state.
//!
//! This is the Phase 5 equivalent of `live_capture.rs`: instead of proving that
//! frames arrive, it proves that what was captured can be replayed through the
//! same decoder and comes back with identical counters and values. That is the
//! whole point of logging whole frames rather than decoded fields - there is no
//! second state-building path to drift.

use std::path::PathBuf;
use std::time::Duration;

use tokio::net::UdpSocket;

use mavscope::alerts::{AlertConfig, AlertKind};
use mavscope::link::{self, LiveConfig, MockConfig};
use mavscope::log::{self, ReplayConfig};

/// How long any single pass is allowed to take before the test declares itself
/// hung. Generous for a loaded machine, short enough that a real deadlock fails
/// fast.
const GUARD: Duration = Duration::from_secs(10);

/// A unique log path per test process.
fn temp_log(name: &str) -> PathBuf {
    std::env::temp_dir().join(format!("mavscope-it-{name}-{}.jsonl", std::process::id()))
}

#[tokio::test]
async fn a_live_capture_replays_into_the_same_session() {
    // Three complete mock laps: 21 frames, so every message type appears.
    const FRAMES: u64 = 21;
    let path = temp_log("live-replay");

    let socket = UdpSocket::bind("127.0.0.1:0")
        .await
        .expect("bind an ephemeral port");
    let target = socket.local_addr().expect("local address");

    let sender = tokio::spawn(async move {
        link::run_mock(MockConfig {
            target,
            frames: FRAMES,
            rate_hz: 0.0, // unthrottled: the test must not depend on wall time
        })
        .await
    });

    let live = tokio::time::timeout(
        GUARD,
        link::serve(
            socket,
            LiveConfig {
                quiet: true,
                log: Some(path.clone()),
                max_frames: FRAMES,
                ..LiveConfig::default()
            },
        ),
    )
    .await
    .expect("the receiver must not hang")
    .expect("the receive loop must not fail");

    sender
        .await
        .expect("sender task must not panic")
        .expect("sender must not fail");

    // `speed: 0` replays with no waiting, so the test is deterministic.
    let replayed = tokio::time::timeout(
        GUARD,
        log::run_replay(
            &path,
            ReplayConfig {
                speed: 0.0,
                quiet: true,
                ..ReplayConfig::default()
            },
        ),
    )
    .await
    .expect("replay must not hang")
    .expect("replay must not fail");

    let records = std::fs::read_to_string(&path)
        .expect("the log must exist")
        .lines()
        .count();
    let _ = std::fs::remove_file(&path);

    assert_eq!(records, FRAMES as usize, "one record per decoded frame");
    assert_eq!(replayed.link.datagrams, live.link.datagrams);
    assert_eq!(replayed.link.frames, live.link.frames);
    assert_eq!(replayed.link.decode_errors, 0);
    assert_eq!(
        replayed.telemetry.counts, live.telemetry.counts,
        "replay must rebuild every per-message counter"
    );
    assert_eq!(
        replayed.telemetry.cross_checks, live.telemetry.cross_checks,
        "the hand-parser cross-check runs again on replay"
    );
    assert_eq!(replayed.telemetry.cross_check_failures, 0);

    // Values, not just counters: the last heartbeat in the log must still say
    // what the live session heard.
    let beat = &replayed.telemetry.heartbeat.expect("heartbeat").value;
    assert_eq!(beat.mode, "LOITER");
    assert!(beat.armed);
    let gps = &replayed.telemetry.gps.expect("gps").value;
    assert!((gps.lat_deg - 12.9716).abs() < 1e-6);
    assert_eq!(gps.satellites, 11);
}

#[tokio::test]
async fn replay_raises_alerts_offline_with_the_configured_rules() {
    const FRAMES: u64 = 7;
    let path = temp_log("replay-alerts");

    let socket = UdpSocket::bind("127.0.0.1:0")
        .await
        .expect("bind an ephemeral port");
    let target = socket.local_addr().expect("local address");
    let sender = tokio::spawn(async move {
        link::run_mock(MockConfig {
            target,
            frames: FRAMES,
            rate_hz: 0.0,
        })
        .await
    });

    tokio::time::timeout(
        GUARD,
        link::serve(
            socket,
            LiveConfig {
                quiet: true,
                log: Some(path.clone()),
                max_frames: FRAMES,
                ..LiveConfig::default()
            },
        ),
    )
    .await
    .expect("the receiver must not hang")
    .expect("the receive loop must not fail");
    sender
        .await
        .expect("sender task must not panic")
        .expect("sender must not fail");

    // The mock reports 75 % battery, so an 80 % limit must raise the alert.
    // This is the Phase 6 promise in practice: alerts are testable offline by
    // replaying a capture, with no drone and no waiting on wall time.
    let replayed = log::run_replay(
        &path,
        ReplayConfig {
            speed: 0.0,
            quiet: true,
            alerts: AlertConfig {
                battery_low_pct: 80.0,
                ..AlertConfig::default()
            },
        },
    )
    .await
    .expect("replay must not fail");
    let _ = std::fs::remove_file(&path);

    assert!(replayed.alerts.is_active(AlertKind::LowBattery));
    assert!(!replayed.alerts.is_active(AlertKind::GpsLoss));
    assert!(!replayed.alerts.is_active(AlertKind::Geofence));
}
