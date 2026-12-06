//! End-to-end tests: the mock sender feeds the real receiver.
//!
//! These are the tests the phase brief asks for - "run mock sender + listener,
//! confirm packets arrive and the counts match", and "assert that known values
//! arrive in the decoded state". They deliberately go through a real UDP socket
//! rather than calling the parsing functions directly, so they also exercise
//! socket binding, the receive loop, the frame walker and the decoder.
//!
//! The listener binds port 0, which asks the operating system for a free
//! ephemeral port. That keeps these tests from fighting a real SITL instance (or
//! a developer's other terminal) for port 14550.

use std::time::Duration;

use tokio::net::UdpSocket;

use mavscope::frames;
use mavscope::link::{self, LiveConfig, MockConfig};

/// How long any single receive pass is allowed to take before the test declares
/// itself hung. Generous enough for a loaded CI machine, short enough that a
/// genuine deadlock fails fast.
const GUARD: Duration = Duration::from_secs(10);

#[tokio::test]
async fn mock_stream_arrives_intact_and_decodes() {
    const FRAMES: u64 = 40;

    let socket = UdpSocket::bind("127.0.0.1:0")
        .await
        .expect("bind an ephemeral port");
    let target = socket.local_addr().expect("local address");
    assert_ne!(target.port(), 0, "the OS must have assigned a real port");

    let sender = tokio::spawn(async move {
        link::run_mock(MockConfig {
            target,
            frames: FRAMES,
            rate_hz: 0.0, // unthrottled: the test must not depend on wall time
        })
        .await
    });

    let session = tokio::time::timeout(
        GUARD,
        link::serve(
            socket,
            LiveConfig {
                hexdump: false,
                snapshot: false,
                quiet: false,
                log: None,
                alerts: Default::default(),
                max_frames: FRAMES,
                max_datagrams: 0,
            },
        ),
    )
    .await
    .expect("the receiver must not hang")
    .expect("the receive loop must not fail");

    let sent = sender
        .await
        .expect("sender task must not panic")
        .expect("sender must not fail");

    let stats = session.link;
    assert_eq!(sent, FRAMES, "the mock must report what it actually sent");
    assert_eq!(stats.frames, FRAMES, "every frame must be decoded");
    assert_eq!(
        stats.crc_errors, 0,
        "self-built frames must checksum cleanly"
    );
    assert_eq!(stats.bad_magic, 0, "no frame may be rejected on its magic");
    assert_eq!(stats.bad_version, 0);
    assert_eq!(stats.truncated, 0);
    assert_eq!(stats.unknown_msgid, 0, "the mock only uses known messages");
    assert_eq!(stats.decode_errors, 0, "every mock payload must decode");

    // The counters must also agree that the payloads were interpreted, not just
    // framed. 40 frames is five complete laps of seven messages, plus five.
    let counts = session.telemetry.counts;
    assert_eq!(
        counts.tracked_total(),
        FRAMES,
        "all frames were tracked types"
    );
    assert_eq!(counts.heartbeat, 6);
    assert_eq!(counts.attitude, 6);

    // Values that never change in the mock profile: these prove the scale
    // factors and enum translation, not just "something arrived".
    let beat = &session
        .telemetry
        .heartbeat
        .as_ref()
        .expect("heartbeat decoded")
        .value;
    assert!(beat.armed, "the mock reports the safety-armed bit");
    assert_eq!(beat.mode, "LOITER", "custom_mode 5 on ArduCopter");
    assert_eq!(beat.vehicle_type, "QUADROTOR");

    let gps = &session.telemetry.gps.as_ref().expect("gps decoded").value;
    assert!((gps.lat_deg - 12.9716).abs() < 1e-6);
    assert!((gps.lon_deg - 77.5946).abs() < 1e-6);
    assert_eq!(gps.satellites, 11);
    assert_eq!(gps.fix, "3D_FIX");

    // The snapshot must render a populated box, not placeholders.
    let rendered = session.snapshot(std::time::SystemTime::now());
    assert!(rendered.contains("mode      LOITER"), "{rendered}");
    assert!(rendered.contains("sats 11"), "{rendered}");
    assert!(!rendered.contains("| mode      --"), "{rendered}");
}

#[tokio::test]
async fn corruption_over_the_wire_is_counted_not_panicked() {
    // Two datagrams: one valid frame, one with a single flipped payload byte.
    // The receiver must decode the first, classify the second, and survive.
    let good = frames::build_frame(1, 1, 1, 0, &[0u8; 9]).expect("heartbeat frame");
    let mut bad = good.clone();
    bad[12] ^= 0xFF; // a payload byte, well inside the checksummed region

    let socket = UdpSocket::bind("127.0.0.1:0").await.expect("bind");
    let target = socket.local_addr().expect("local address");

    let sender = UdpSocket::bind("127.0.0.1:0").await.expect("bind sender");
    sender
        .send_to(&good, target)
        .await
        .expect("send good frame");
    sender
        .send_to(&bad, target)
        .await
        .expect("send corrupted frame");

    // `max_datagrams: 2` makes the loop stop after both datagrams have been
    // seen, so the counters are complete and the assertion is exact.
    let session = tokio::time::timeout(
        GUARD,
        link::serve(
            socket,
            LiveConfig {
                hexdump: false,
                snapshot: false,
                quiet: false,
                log: None,
                alerts: Default::default(),
                max_frames: 0,
                max_datagrams: 2,
            },
        ),
    )
    .await
    .expect("the receiver must not hang")
    .expect("the receive loop must not fail");

    let stats = session.link;
    assert_eq!(stats.datagrams, 2);
    assert_eq!(stats.frames, 1, "only the intact frame is a decoded frame");
    assert_eq!(
        stats.crc_errors, 1,
        "the flipped byte must fail the checksum"
    );
    assert_eq!(
        stats.accounted_for(),
        stats.datagrams,
        "every datagram must be accounted for exactly once"
    );
}

#[tokio::test]
async fn snapshot_mode_still_receives_and_decodes() {
    // `--snapshot` only changes what is printed. It must not change what is
    // received, so the counters must match the per-frame mode exactly.
    const FRAMES: u64 = 14;

    let socket = UdpSocket::bind("127.0.0.1:0").await.expect("bind");
    let target = socket.local_addr().expect("local address");

    let sender = tokio::spawn(async move {
        link::run_mock(MockConfig {
            target,
            frames: FRAMES,
            rate_hz: 0.0,
        })
        .await
    });

    let session = tokio::time::timeout(
        GUARD,
        link::serve(
            socket,
            LiveConfig {
                hexdump: false,
                snapshot: true,
                quiet: false,
                log: None,
                alerts: Default::default(),
                max_frames: FRAMES,
                max_datagrams: 0,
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

    assert_eq!(session.link.frames, FRAMES);
    assert_eq!(session.link.decode_errors, 0);
    assert_eq!(session.telemetry.counts.tracked_total(), FRAMES);
    assert_eq!(session.telemetry.counts.heartbeat, 2);
}
