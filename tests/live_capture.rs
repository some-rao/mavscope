//! End-to-end test: the mock sender feeds the real receiver.
//!
//! This is the test the phase brief asks for - "run mock sender + listener,
//! confirm packets arrive and the counts match". It deliberately goes through a
//! real UDP socket rather than calling the parsing functions directly, so it
//! also exercises socket binding, the receive loop, and the frame walker.
//!
//! The listener binds port 0, which asks the operating system for a free
//! ephemeral port. That keeps this test from fighting a real SITL instance (or a
//! developer's other terminal) for port 14550.

use std::time::Duration;

use tokio::net::UdpSocket;

use mavscope::frames;
use mavscope::link::{self, LiveConfig, MockConfig};

/// How long any single receive pass is allowed to take before the test declares
/// itself hung. Generous enough for a loaded CI machine, short enough that a
/// genuine deadlock fails fast.
const GUARD: Duration = Duration::from_secs(10);

#[tokio::test]
async fn mock_stream_arrives_intact() {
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

    let stats = tokio::time::timeout(
        GUARD,
        link::serve(
            socket,
            LiveConfig {
                hexdump: false,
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

    assert_eq!(sent, FRAMES, "the mock must report what it actually sent");
    assert_eq!(stats.frames, FRAMES, "every frame must be decoded");
    assert_eq!(stats.crc_errors, 0, "self-built frames must checksum cleanly");
    assert_eq!(stats.bad_magic, 0, "no frame may be rejected on its magic");
    assert_eq!(stats.bad_version, 0);
    assert_eq!(stats.truncated, 0);
    assert_eq!(stats.unknown_msgid, 0, "the mock only uses known messages");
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
    sender.send_to(&good, target).await.expect("send good frame");
    sender.send_to(&bad, target).await.expect("send corrupted frame");

    // `max_datagrams: 2` makes the loop stop after both datagrams have been
    // seen, so the counters are complete and the assertion is exact.
    let stats = tokio::time::timeout(
        GUARD,
        link::serve(
            socket,
            LiveConfig {
                hexdump: false,
                max_frames: 0,
                max_datagrams: 2,
            },
        ),
    )
    .await
    .expect("the receiver must not hang")
    .expect("the receive loop must not fail");

    assert_eq!(stats.datagrams, 2);
    assert_eq!(stats.frames, 1, "only the intact frame is a decoded frame");
    assert_eq!(stats.crc_errors, 1, "the flipped byte must fail the checksum");
    assert_eq!(
        stats.accounted_for(),
        stats.datagrams,
        "every datagram must be accounted for exactly once"
    );
}
