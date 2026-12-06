//! Byte-vector fixtures for the hand-written payload parser.
//!
//! # Why the bytes are written out literally
//!
//! Every other test in this repository builds its payload with the `mavlink`
//! crate's encoder. That proves a round trip, which is useful, but it cannot
//! prove the *layout*: an encoder and a decoder that share a wrong offset would
//! still agree with each other. The fixtures here are written by hand from the
//! documented field table in [`mavscope::messages::manual`], so they encode the
//! specification rather than the implementation.
//!
//! Each vector is a complete payload, ready to be handed to
//! [`mavscope::messages::decode`] or wrapped in an envelope by
//! [`mavscope::frames::build_frame`].

use mavscope::frames;
use mavscope::messages::{self, manual, Decoded};
use mavscope::state::{LinkStats, Session, TelemetryState};

/// `HEARTBEAT` (message id 0), nine bytes.
///
/// An armed ArduCopter quadrotor in LOITER:
/// `custom_mode = 5`, `type = 2` (quadrotor), `autopilot = 3` (ArduPilot),
/// `base_mode = 0x80` (safety armed and nothing else),
/// `system_status = 4` (active), `mavlink_version = 3`.
const HEARTBEAT: [u8; manual::HEARTBEAT_LEN] =
    [0x05, 0x00, 0x00, 0x00, 0x02, 0x03, 0x80, 0x04, 0x03];

/// `GPS_RAW_INT` (message id 24), thirty core bytes.
///
/// A 3D fix over Bengaluru at 920 m with 11 satellites and HDOP 1.2:
/// `time_usec = 0`, `lat = 129716000` (12.9716 degrees),
/// `lon = 775946000` (77.5946 degrees), `alt = 920000` mm, `eph = 120`,
/// `epv = 0`, `vel = 0`, `cog = 0`, `fix_type = 3` (3D), sats `= 11`.
const GPS_RAW_INT: [u8; manual::GPS_RAW_INT_LEN] = [
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // time_usec
    0x20, 0x4F, 0xBB, 0x07, // lat, degrees * 1e7
    0x10, 0xFF, 0x3F, 0x2E, // lon, degrees * 1e7
    0xC0, 0x09, 0x0E, 0x00, // alt, millimetres
    0x78, 0x00, // eph, HDOP * 100
    0x00, 0x00, // epv
    0x00, 0x00, // vel
    0x00, 0x00, // cog
    0x03, // fix_type: 3D fix
    0x0B, // satellites_visible: 11
];

/// A southern-hemisphere, below-sea-level position, to prove every coordinate
/// is read as a **signed** integer.
///
/// Cape Town at 33.8686 S, Rio de Janeiro at 43.1729 W, and an altitude of
/// -5 m: `lat = -338686000`, `lon = -431729000`, `alt = -5000` mm. All three
/// are two's complement little-endian, which is where a hand-written parser is
/// most likely to slip by using `u32` or `u16`.
const GPS_SOUTHERN: [u8; manual::GPS_RAW_INT_LEN] = [
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // time_usec
    0xD0, 0x0F, 0xD0, 0xEB, // lat = -338686000
    0x98, 0x56, 0x44, 0xE6, // lon = -431729000
    0x78, 0xEC, 0xFF, 0xFF, // alt = -5000 mm
    0x60, 0x00, // eph = 96, HDOP 0.96
    0x00, 0x00, // epv
    0x00, 0x00, // vel
    0x00, 0x00, // cog
    0x03, // fix_type: 3D fix
    0x09, // satellites_visible: 9
];

/// Compare two floating-point values with a tolerance.
///
/// Degrees are stored as integers divided by 1e7, so an exact comparison would
/// fail on the last bit even for a correct conversion.
fn assert_close(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() < 1e-6,
        "expected {expected}, got {actual}"
    );
}

#[test]
fn heartbeat_bytes_land_in_the_documented_fields() {
    let beat = manual::parse_heartbeat(&HEARTBEAT);

    assert_eq!(beat.custom_mode, 5, "offset 0..4, little-endian");
    assert_eq!(beat.vehicle_type, 2, "offset 4");
    assert_eq!(beat.autopilot, 3, "offset 5");
    assert_eq!(beat.base_mode, 0x80, "offset 6");
    assert_eq!(beat.system_status, 4, "offset 7");
    assert_eq!(beat.mavlink_version, 3, "offset 8");
    assert!(beat.is_armed());
}

#[test]
fn arming_is_a_bit_test_not_an_equality_test() {
    // Armed plus bit 0 (manual input enabled): still armed, and not equal to
    // 0x80. An `== 0x80` comparison would call this disarmed.
    let mut payload = HEARTBEAT;
    payload[6] = 0x81;
    assert!(manual::parse_heartbeat(&payload).is_armed());

    // Every other bit set, safety-armed bit clear: disarmed despite a large
    // `base_mode` value.
    payload[6] = 0x7F;
    assert!(!manual::parse_heartbeat(&payload).is_armed());
}

#[test]
fn gps_bytes_land_in_the_documented_fields_and_scale_to_si_units() {
    let gps = manual::parse_gps_raw_int(&GPS_RAW_INT);

    assert_eq!(gps.time_usec, 0);
    assert_eq!(gps.lat_e7, 129_716_000);
    assert_eq!(gps.lon_e7, 775_946_000);
    assert_eq!(gps.alt_mm, 920_000);
    assert_eq!(gps.eph, 120);
    assert_eq!(gps.epv, 0);
    assert_eq!(gps.vel_cms, 0);
    assert_eq!(gps.cog_cdeg, 0);
    assert_eq!(gps.fix_type, 3);
    assert_eq!(gps.satellites_visible, 11);

    assert_close(gps.lat_deg(), 12.9716);
    assert_close(gps.lon_deg(), 77.5946);
    assert_close(gps.alt_m(), 920.0);
    assert_close(gps.hdop().expect("eph reported"), 1.2);
}

#[test]
fn negative_coordinates_and_altitude_survive_as_signed_values() {
    let gps = manual::parse_gps_raw_int(&GPS_SOUTHERN);

    assert_eq!(gps.lat_e7, -338_686_000);
    assert_eq!(gps.lon_e7, -431_729_000);
    assert_eq!(gps.alt_mm, -5_000);

    assert_close(gps.lat_deg(), -33.8686);
    assert_close(gps.lon_deg(), -43.1729);
    assert_close(gps.alt_m(), -5.0);
}

#[test]
fn unknown_hdop_sentinel_is_not_scaled_into_a_plausible_number() {
    // `eph = UINT16_MAX` means "the receiver cannot estimate it". Scaling it
    // would produce 655.35, which looks like a real - if terrible - dilution.
    let mut payload = GPS_RAW_INT;
    payload[20] = 0xFF;
    payload[21] = 0xFF;

    assert_eq!(manual::parse_gps_raw_int(&payload).hdop(), None);
}

#[test]
fn a_truncated_heartbeat_is_zero_padded_not_rejected() {
    // MAVLink 2 drops trailing zero bytes. Six bytes is a legitimate frame for
    // a vehicle whose last three fields are all zero.
    let truncated = &HEARTBEAT[..6];
    let beat = manual::parse_heartbeat(truncated);

    assert_eq!(
        beat.custom_mode, 5,
        "the bytes that are present still count"
    );
    assert_eq!(beat.vehicle_type, 2);
    assert_eq!(beat.autopilot, 3);
    assert_eq!(beat.base_mode, 0, "absent means zero, not an error");
    assert_eq!(beat.system_status, 0);
    assert_eq!(beat.mavlink_version, 0);
    assert!(!beat.is_armed());
}

#[test]
fn v2_extension_fields_after_the_core_layout_are_ignored() {
    // `alt_ellipsoid`, `h_acc`, `v_acc`, `vel_acc`, `hdg_acc` and `yaw` follow
    // byte 30. A receiver that does not use them must not shift the ones it
    // does use.
    let mut extended = GPS_RAW_INT.to_vec();
    extended.extend_from_slice(&[0xAA; 12]);

    assert_eq!(
        manual::parse_gps_raw_int(&extended),
        manual::parse_gps_raw_int(&GPS_RAW_INT)
    );
}

#[test]
fn a_complete_frame_decodes_through_the_envelope() {
    let raw = frames::build_frame(7, 1, 1, 0, &HEARTBEAT).expect("known message id");
    let frame = frames::parse_frame(&raw).expect("a self-built frame must parse");
    assert_eq!(frame.msgid, 0);
    assert_eq!(frame.seq, 7);

    let mut state = TelemetryState::default();
    let decoded =
        messages::decode(frame.msgid, frame.payload, &mut state).expect("the fixture must decode");

    assert_eq!(decoded, Decoded::Heartbeat);
    let beat = &state.heartbeat.as_ref().expect("heartbeat stored").value;
    assert!(beat.armed);
    assert_eq!(beat.mode, "LOITER");
    assert_eq!(beat.vehicle_type, "QUADROTOR");
    assert_eq!(beat.custom_mode, 5);
    assert_eq!(beat.base_mode, 0x80);
}

#[test]
fn the_two_implementations_agree_on_both_fixtures() {
    let mut state = TelemetryState::default();
    messages::decode(0, &HEARTBEAT, &mut state).expect("heartbeat decodes");
    messages::decode(24, &GPS_RAW_INT, &mut state).expect("gps decodes");

    assert_eq!(state.cross_checks, 2, "both frames were checked");
    assert_eq!(
        state.cross_check_failures, 0,
        "hand parser and crate must agree"
    );
    assert_eq!(state.last_mismatch, None);
}

#[test]
fn the_snapshot_reports_the_check_count() {
    let mut telemetry = TelemetryState::default();
    messages::decode(0, &HEARTBEAT, &mut telemetry).expect("heartbeat decodes");

    let session = Session {
        link: LinkStats::default(),
        telemetry,
        ..Session::default()
    };
    let rendered = session.snapshot(std::time::SystemTime::now());

    assert!(
        rendered.contains("1 hand-parsed frames checked  (0 mismatches)"),
        "{rendered}"
    );
    assert!(
        !rendered.contains("| mismatch"),
        "a clean session must not show a mismatch line:\n{rendered}"
    );
}
