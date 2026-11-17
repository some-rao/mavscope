//! Message payload decoding.
//!
//! # Two layers, two jobs
//!
//! [`crate::frames`] answers "is this a valid frame, and what message ID does it
//! carry?". This module answers the next question: "what do the payload bytes
//! mean?". Keeping them apart matters, because the envelope is identical for
//! every message while payload layouts differ per message type.
//!
//! # Why the `mavlink` crate does the payload half
//!
//! The field order, the little-endian encoding, the scale factors and the
//! MAVLink 2 "trim trailing zero bytes" rule are all defined by the official
//! message set. Hand-writing them for every message would be a transcription
//! exercise with a high chance of a silent bug. The `mavlink` crate is generated
//! from the official XML definitions, so it is the safer source of truth here.
//! The envelope stays hand-written, because that is the part the project exists
//! to demonstrate.
//!
//! # The hand-written check
//!
//! `HEARTBEAT` (id 0) and `GPS_RAW_INT` (id 24) are *also* decoded by hand in
//! [`manual`], at documented byte offsets. The running program uses the numeric
//! fields from that parser and takes only the enumeration *names* from the
//! crate, then compares the two implementations on every one of those frames. A
//! disagreement increments a counter that the snapshot displays, so a bug or a
//! dialect change cannot pass unnoticed.
//!
//! # Normalising units
//!
//! The wire format is built for a narrow radio link, not for humans: latitude is
//! stored as degrees times ten million, altitude in millimetres, attitude in
//! radians. Every conversion happens here, exactly once. Downstream code - the
//! text snapshot now, the dashboard and the log later - therefore only ever sees
//! SI units and cannot get a scale factor wrong on its own.
//!
//! Each conversion below is annotated with the unit MAVLink actually defines, so
//! the arithmetic can be checked against the message specification rather than
//! taken on trust.

use mavlink::dialects::common::{
    GpsFixType, MavAutopilot, MavMessage, MavType, ATTITUDE_DATA, BATTERY_STATUS_DATA,
    GLOBAL_POSITION_INT_DATA, GPS_RAW_INT_DATA, HEARTBEAT_DATA, SYS_STATUS_DATA, VFR_HUD_DATA,
};
use mavlink::{MavlinkVersion, Message};

use crate::state::{
    AttitudeState, BatteryState, GlobalPositionState, GpsState, HeartbeatState, Stamped,
    SysStatusState, TelemetryState, VfrHudState,
};

/// Hand-written payload decoders for the two messages this project exists to
/// explain.
///
/// # Why a second implementation
///
/// The `mavlink` crate is generated from the official XML, so it is the right
/// tool for volume. But it is also a black box: if it silently read the wrong
/// offset, nothing here would notice. This module reads the same bytes with
/// open-coded offsets, and [`crate::messages::decode`] compares the two on every
/// frame it receives. Two independent implementations agreeing is weak
/// evidence; two disagreeing is conclusive evidence that one is wrong.
///
/// # The bytes
///
/// Every offset below is from the first payload byte, and the field order is the
/// *wire* order, not the XML order. MAVLink sorts payload fields by descending
/// width before serialising, which is why `custom_mode` (four bytes) comes
/// before the five one-byte fields in `HEARTBEAT` even though the definition
/// lists `type` first.
///
/// # Truncation
///
/// MAVLink 2 drops trailing zero bytes, so a short payload is not an error - a
/// missing byte means that field was zero. [`array`] therefore zero-pads rather
/// than indexing out of bounds, which is exactly what the specification
/// requires of a receiver.
pub mod manual {
    /// Length of the `HEARTBEAT` payload, in bytes. `HEARTBEAT` has no v2
    /// extension fields, so this is also its full length.
    pub const HEARTBEAT_LEN: usize = 9;

    /// Length of the `GPS_RAW_INT` core payload, in bytes.
    ///
    /// MAVLink 2 defines six extension fields (`alt_ellipsoid`, `h_acc`,
    /// `v_acc`, `vel_acc`, `hdg_acc`, `yaw`) after byte 30. They are optional
    /// and unused by this build, so anything past this offset is ignored.
    pub const GPS_RAW_INT_LEN: usize = 30;

    /// Bit 7 of `base_mode`: `MAV_MODE_FLAG_SAFETY_ARMED`, numeric value 128.
    ///
    /// Arming is a *bit*, not a field and not an equality test: bits 0-6
    /// describe entirely unrelated properties such as manual control and
    /// stabilisation, so testing `base_mode == 128` would report a disarmed but
    /// manually controlled vehicle as armed.
    pub const BASE_MODE_SAFETY_ARMED: u8 = 0x80;

    /// Copy `N` bytes starting at `offset`, zero-padding the tail.
    ///
    /// This is the whole trick behind tolerating a truncated payload without a
    /// single bounds check at the call sites. `offset` may even be past the end
    /// of the buffer, which is what an entirely empty payload looks like.
    fn array<const N: usize>(payload: &[u8], offset: usize) -> [u8; N] {
        let mut out = [0u8; N];
        if offset < payload.len() {
            let available = (payload.len() - offset).min(N);
            out[..available].copy_from_slice(&payload[offset..offset + available]);
        }
        out
    }

    /// `HEARTBEAT` (message id 0, `crc_extra` 50) as it appears on the wire.
    ///
    /// ```text
    /// offset  size  field            unit
    /// ------  ----  ---------------  ------------------------------------
    ///   0..4     4  custom_mode      autopilot-specific mode number
    ///      4     1  type             MAV_TYPE vehicle class
    ///      5     1  autopilot        MAV_AUTOPILOT family
    ///      6     1  base_mode        bitmask, bit 7 = safety armed
    ///      7     1  system_status    MAV_STATE health
    ///      8     1  mavlink_version  protocol version, normally 3
    /// ```
    ///
    /// The three enumeration bytes are kept as raw numbers here. Turning them
    /// into names is the crate's job; this struct exists to prove the *offsets*
    /// and the *layout*, which is the part a hand-written parser can get wrong.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub struct Heartbeat {
        /// Autopilot-specific mode number, e.g. 5 = ArduCopter `LOITER`.
        pub custom_mode: u32,
        /// Vehicle class, e.g. 2 = quadrotor.
        pub vehicle_type: u8,
        /// Autopilot family, e.g. 3 = ArduPilot.
        pub autopilot: u8,
        /// Mode bitmask; bit 7 is the safety-armed flag.
        pub base_mode: u8,
        /// Vehicle health, e.g. 4 = active.
        pub system_status: u8,
        /// MAVLink protocol version the sender speaks, normally 3.
        pub mavlink_version: u8,
    }

    impl Heartbeat {
        /// Whether the motors are enabled.
        pub fn is_armed(&self) -> bool {
            self.base_mode & BASE_MODE_SAFETY_ARMED != 0
        }
    }

    /// Read `payload` as a `HEARTBEAT`.
    ///
    /// Never fails: a short payload is zero-padded, as MAVLink 2 permits.
    pub fn parse_heartbeat(payload: &[u8]) -> Heartbeat {
        Heartbeat {
            // `from_le_bytes` on a fixed-size array is the idiom for a
            // fixed-width field: no slicing, no length check, no panicking path.
            custom_mode: u32::from_le_bytes(array::<4>(payload, 0)),
            vehicle_type: array::<1>(payload, 4)[0],
            autopilot: array::<1>(payload, 5)[0],
            base_mode: array::<1>(payload, 6)[0],
            system_status: array::<1>(payload, 7)[0],
            mavlink_version: array::<1>(payload, 8)[0],
        }
    }

    /// `GPS_RAW_INT` (message id 24, `crc_extra` 24) as it appears on the wire.
    ///
    /// ```text
    /// offset  size  field               unit
    /// ------  ----  ------------------  ---------------------------------
    ///   0..8     8  time_usec           microseconds since the Unix epoch
    ///   8..12    4  lat                 degrees * 1e7, signed
    ///  12..16    4  lon                 degrees * 1e7, signed
    ///  16..20    4  alt                 millimetres above mean sea level
    ///  20..22    2  eph                 horizontal dilution * 100
    ///  22..24    2  epv                 vertical dilution * 100
    ///  24..26    2  vel                 ground speed, centimetres/second
    ///  26..28    2  cog                 course over ground, centidegrees
    ///     28     1  fix_type            GPS_FIX_TYPE quality
    ///     29     1  satellites_visible  satellites used in the solution
    /// ```
    ///
    /// Field widths come first because MAVLink reorders by width; note that
    /// `fix_type` and `satellites_visible` sit *after* the two-byte fields even
    /// though they are one byte each.
    ///
    /// The raw integers are stored exactly as transmitted. Scaling to degrees
    /// and metres is done by the accessors, so the values can be compared with
    /// the crate's integers without any floating-point tolerance.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub struct GpsRawInt {
        /// GPS time in microseconds since the Unix epoch, or 0 if unknown.
        pub time_usec: u64,
        /// Latitude in degrees times 1e7.
        pub lat_e7: i32,
        /// Longitude in degrees times 1e7.
        pub lon_e7: i32,
        /// Altitude above mean sea level in millimetres.
        pub alt_mm: i32,
        /// Horizontal dilution of precision times 100.
        pub eph: u16,
        /// Vertical dilution of precision times 100.
        pub epv: u16,
        /// Ground speed in centimetres per second.
        pub vel_cms: u16,
        /// Course over ground in centidegrees.
        pub cog_cdeg: u16,
        /// Fix quality, 0..=8 in the `GPS_FIX_TYPE` enumeration.
        pub fix_type: u8,
        /// Number of satellites used in the solution.
        pub satellites_visible: u8,
    }

    impl GpsRawInt {
        /// Latitude in degrees.
        pub fn lat_deg(&self) -> f64 {
            f64::from(self.lat_e7) / 1e7
        }

        /// Longitude in degrees.
        pub fn lon_deg(&self) -> f64 {
            f64::from(self.lon_e7) / 1e7
        }

        /// Altitude in metres above mean sea level.
        pub fn alt_m(&self) -> f64 {
            f64::from(self.alt_mm) / 1000.0
        }

        /// Horizontal dilution of precision, or `None` when not estimated.
        ///
        /// `UINT16_MAX` is the "unknown" sentinel. Scaling it would produce
        /// 655.35, a perfectly plausible-looking but fictional dilution.
        pub fn hdop(&self) -> Option<f64> {
            (self.eph != u16::MAX).then(|| f64::from(self.eph) / 100.0)
        }
    }

    /// Read `payload` as a `GPS_RAW_INT`, ignoring any v2 extension fields.
    ///
    /// Never fails: a short payload is zero-padded, as MAVLink 2 permits.
    pub fn parse_gps_raw_int(payload: &[u8]) -> GpsRawInt {
        GpsRawInt {
            time_usec: u64::from_le_bytes(array::<8>(payload, 0)),
            lat_e7: i32::from_le_bytes(array::<4>(payload, 8)),
            lon_e7: i32::from_le_bytes(array::<4>(payload, 12)),
            alt_mm: i32::from_le_bytes(array::<4>(payload, 16)),
            eph: u16::from_le_bytes(array::<2>(payload, 20)),
            epv: u16::from_le_bytes(array::<2>(payload, 22)),
            vel_cms: u16::from_le_bytes(array::<2>(payload, 24)),
            cog_cdeg: u16::from_le_bytes(array::<2>(payload, 26)),
            fix_type: array::<1>(payload, 28)[0],
            satellites_visible: array::<1>(payload, 29)[0],
        }
    }
}

/// Which tracked message a payload turned out to be.
///
/// Returning this rather than only mutating state gives the caller something to
/// print or count without re-inspecting the payload, and it keeps the "what did
/// I just receive?" decision in one place.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Decoded {
    /// `HEARTBEAT` (id 0).
    Heartbeat,
    /// `SYS_STATUS` (id 1).
    SysStatus,
    /// `GPS_RAW_INT` (id 24).
    GpsRawInt,
    /// `ATTITUDE` (id 30).
    Attitude,
    /// `GLOBAL_POSITION_INT` (id 33).
    GlobalPositionInt,
    /// `VFR_HUD` (id 74).
    VfrHud,
    /// `BATTERY_STATUS` (id 147).
    BatteryStatus,
    /// A message this build understands the framing of but does not track.
    ///
    /// A ground station must tolerate message types it has no use for. This
    /// variant is what stops a perfectly valid `SYSTEM_TIME` from being reported
    /// as an error.
    Untracked,
}

impl Decoded {
    /// The MAVLink message name, e.g. `HEARTBEAT`.
    pub fn name(self) -> &'static str {
        match self {
            Decoded::Heartbeat => "HEARTBEAT",
            Decoded::SysStatus => "SYS_STATUS",
            Decoded::GpsRawInt => "GPS_RAW_INT",
            Decoded::Attitude => "ATTITUDE",
            Decoded::GlobalPositionInt => "GLOBAL_POSITION_INT",
            Decoded::VfrHud => "VFR_HUD",
            Decoded::BatteryStatus => "BATTERY_STATUS",
            Decoded::Untracked => "UNTRACKED",
        }
    }

    /// One line describing the value that was just decoded.
    ///
    /// The state was updated immediately before this is called, so the line
    /// always reflects the newest value.
    pub fn detail(self, telemetry: &TelemetryState) -> String {
        match self {
            Decoded::Heartbeat => telemetry
                .heartbeat
                .as_ref()
                .map(|stamped| {
                    let beat = &stamped.value;
                    format!(
                        "{} {}  mode {}  armed {}",
                        beat.autopilot,
                        beat.vehicle_type,
                        beat.mode,
                        if beat.armed { "YES" } else { "no" }
                    )
                })
                .unwrap_or_default(),
            Decoded::SysStatus => telemetry
                .sys_status
                .as_ref()
                .map(|stamped| {
                    let sys = &stamped.value;
                    format!(
                        "load {:.1} %  comm drop {:.2} %  battery {}",
                        sys.load_pct,
                        sys.comm_drop_pct,
                        match (sys.voltage_v, sys.current_a) {
                            (Some(volts), Some(amps)) => format!("{volts:.1} V {amps:.1} A"),
                            _ => "--".to_string(),
                        }
                    )
                })
                .unwrap_or_default(),
            Decoded::GpsRawInt => telemetry
                .gps
                .as_ref()
                .map(|stamped| {
                    let gps = &stamped.value;
                    format!(
                        "{}  sats {}  {:.6}, {:.6}  alt {:.1} m  hdop {}",
                        gps.fix,
                        gps.satellites,
                        gps.lat_deg,
                        gps.lon_deg,
                        gps.alt_m,
                        match gps.hdop {
                            Some(hdop) => format!("{hdop:.1}"),
                            None => "--".to_string(),
                        }
                    )
                })
                .unwrap_or_default(),
            Decoded::Attitude => telemetry
                .attitude
                .as_ref()
                .map(|stamped| {
                    let att = &stamped.value;
                    format!(
                        "roll {:+.1}  pitch {:+.1}  yaw {:.1} deg",
                        att.roll_deg, att.pitch_deg, att.yaw_deg
                    )
                })
                .unwrap_or_default(),
            Decoded::GlobalPositionInt => telemetry
                .global_position
                .as_ref()
                .map(|stamped| {
                    let pos = &stamped.value;
                    format!(
                        "{:.6}, {:.6}  alt {:.1} m  rel {:.1} m  hdg {}",
                        pos.lat_deg,
                        pos.lon_deg,
                        pos.alt_m,
                        pos.relative_alt_m,
                        match pos.heading_deg {
                            Some(heading) => format!("{heading:.1}"),
                            None => "--".to_string(),
                        }
                    )
                })
                .unwrap_or_default(),
            Decoded::VfrHud => telemetry
                .vfr_hud
                .as_ref()
                .map(|stamped| {
                    let hud = &stamped.value;
                    format!(
                        "airspeed {:.1}  ground {:.1}  climb {:+.1} m/s  thr {:.0} %",
                        hud.airspeed_ms, hud.groundspeed_ms, hud.climb_ms, hud.throttle_pct
                    )
                })
                .unwrap_or_default(),
            Decoded::BatteryStatus => telemetry
                .battery
                .as_ref()
                .map(|stamped| {
                    let battery = &stamped.value;
                    format!(
                        "{} V  {} A  {}",
                        show(battery.voltage_v, 1),
                        show(battery.current_a, 1),
                        match battery.remaining_pct {
                            Some(pct) => format!("{pct:.0} %"),
                            None => "--".to_string(),
                        }
                    )
                })
                .unwrap_or_default(),
            Decoded::Untracked => "not tracked by this build".to_string(),
        }
    }
}

/// A payload that parsed as a frame but could not be interpreted.
///
/// This is not a link error: the bytes arrived intact and the checksum matched.
/// It means the sender and this decoder disagree about the message contents -
/// usually because the vehicle uses an enum value this dialect version does not
/// define. Report it, count it, and keep listening.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DecodeError {
    /// Message ID whose payload failed.
    pub msgid: u32,
    /// What the decoder objected to, in the crate's own words.
    pub reason: String,
}

impl std::fmt::Display for DecodeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "cannot decode msgid {}: {}", self.msgid, self.reason)
    }
}

impl std::error::Error for DecodeError {}

/// Decode one payload and merge the result into `state`.
///
/// The function is total: every payload either produces a [`Decoded`] value or a
/// [`DecodeError`], and the state is left untouched on error. Callers can
/// therefore log the failure and continue receiving without any special case.
pub fn decode(
    msgid: u32,
    payload: &[u8],
    state: &mut TelemetryState,
) -> Result<Decoded, DecodeError> {
    // MAVLink 2 may omit trailing zero bytes, and the crate understands that:
    // it zero-pads the payload to the full layout before reading the fields.
    // That is why a 16-byte `ATTITUDE` payload is still a valid 28-byte message.
    let message =
        MavMessage::parse(MavlinkVersion::V2, msgid, payload).map_err(|err| DecodeError {
            msgid,
            reason: err.to_string(),
        })?;

    match message {
        MavMessage::HEARTBEAT(data) => {
            // `payload` here is the wire bytes, not the crate's re-encoded
            // struct, so this really is a second opinion on the same input.
            let hand = manual::parse_heartbeat(payload);
            record_cross_check(state, heartbeat_mismatch(&hand, &data));
            state.heartbeat = Some(Stamped::now(heartbeat_state(&data, &hand)));
            state.counts.heartbeat += 1;
            Ok(Decoded::Heartbeat)
        }
        MavMessage::SYS_STATUS(data) => {
            state.sys_status = Some(Stamped::now(sys_status_state(data)));
            state.counts.sys_status += 1;
            Ok(Decoded::SysStatus)
        }
        MavMessage::GPS_RAW_INT(data) => {
            let hand = manual::parse_gps_raw_int(payload);
            record_cross_check(state, gps_mismatch(&hand, &data));
            state.gps = Some(Stamped::now(gps_state(&data, &hand)));
            state.counts.gps_raw_int += 1;
            Ok(Decoded::GpsRawInt)
        }
        MavMessage::ATTITUDE(data) => {
            state.attitude = Some(Stamped::now(attitude_state(data)));
            state.counts.attitude += 1;
            Ok(Decoded::Attitude)
        }
        MavMessage::GLOBAL_POSITION_INT(data) => {
            state.global_position = Some(Stamped::now(global_position_state(data)));
            state.counts.global_position_int += 1;
            Ok(Decoded::GlobalPositionInt)
        }
        MavMessage::VFR_HUD(data) => {
            state.vfr_hud = Some(Stamped::now(vfr_hud_state(data)));
            state.counts.vfr_hud += 1;
            Ok(Decoded::VfrHud)
        }
        MavMessage::BATTERY_STATUS(data) => {
            state.battery = Some(Stamped::now(battery_state(data)));
            state.counts.battery_status += 1;
            Ok(Decoded::BatteryStatus)
        }
        _ => {
            state.counts.other += 1;
            Ok(Decoded::Untracked)
        }
    }
}

/// Record the outcome of one hand-parser-versus-crate comparison.
///
/// Kept as a separate function so the two message arms above read as one line
/// each, and so the "what counts as a check" rule lives in exactly one place.
fn record_cross_check(state: &mut TelemetryState, mismatch: Option<&'static str>) {
    state.cross_checks += 1;
    if let Some(field) = mismatch {
        state.cross_check_failures += 1;
        state.last_mismatch = Some(field);
    }
}

/// Compare the hand-parsed `HEARTBEAT` with the crate's view of the same bytes.
///
/// Returns the name of the first field that disagrees. Only the numeric fields
/// are comparable: the crate exposes `mavtype`, `autopilot` and
/// `system_status` solely as enums with no numeric accessor, and adding a
/// dependency just to recover their numbers would be a poor trade. Those three
/// bytes are pinned to known values by the byte-vector tests instead.
fn heartbeat_mismatch(hand: &manual::Heartbeat, wire: &HEARTBEAT_DATA) -> Option<&'static str> {
    if hand.custom_mode != wire.custom_mode {
        return Some("HEARTBEAT.custom_mode");
    }
    if hand.base_mode != wire.base_mode.bits() {
        return Some("HEARTBEAT.base_mode");
    }
    if hand.mavlink_version != wire.mavlink_version {
        return Some("HEARTBEAT.mavlink_version");
    }
    None
}

/// Compare the hand-parsed `GPS_RAW_INT` with the crate's view of the same
/// bytes.
///
/// Unlike `HEARTBEAT`, every field of this message is comparable: the fix type
/// is translated back to its number by [`gps_fix_number`], and the remaining
/// fields are plain integers.
fn gps_mismatch(hand: &manual::GpsRawInt, wire: &GPS_RAW_INT_DATA) -> Option<&'static str> {
    if hand.time_usec != wire.time_usec {
        return Some("GPS_RAW_INT.time_usec");
    }
    if hand.lat_e7 != wire.lat {
        return Some("GPS_RAW_INT.lat");
    }
    if hand.lon_e7 != wire.lon {
        return Some("GPS_RAW_INT.lon");
    }
    if hand.alt_mm != wire.alt {
        return Some("GPS_RAW_INT.alt");
    }
    if hand.eph != wire.eph {
        return Some("GPS_RAW_INT.eph");
    }
    if hand.epv != wire.epv {
        return Some("GPS_RAW_INT.epv");
    }
    if hand.vel_cms != wire.vel {
        return Some("GPS_RAW_INT.vel");
    }
    if hand.cog_cdeg != wire.cog {
        return Some("GPS_RAW_INT.cog");
    }
    if hand.fix_type != gps_fix_number(wire.fix_type) {
        return Some("GPS_RAW_INT.fix_type");
    }
    if hand.satellites_visible != wire.satellites_visible {
        return Some("GPS_RAW_INT.satellites_visible");
    }
    None
}

/// `HEARTBEAT` (message id 0), nine bytes:
/// `custom_mode u32`, `type u8`, `autopilot u8`, `base_mode u8`,
/// `system_status u8`, `mavlink_version u8`.
///
/// The numbers come from the hand-written parser and only the enumeration
/// *names* come from the crate. If the two ever disagree, [`decode`] has
/// already recorded it as a cross-check failure before this runs, and the
/// snapshot shows the disagreement next to the values.
fn heartbeat_state(data: &HEARTBEAT_DATA, hand: &manual::Heartbeat) -> HeartbeatState {
    HeartbeatState {
        // Debug-formatting the generated enum gives `MAV_TYPE_QUADROTOR`; the
        // prefix is removed only for readability. The names themselves come
        // from the dialect, not from a hand-written table.
        vehicle_type: short_enum_name(&data.mavtype, "MAV_TYPE_"),
        autopilot: short_enum_name(&data.autopilot, "MAV_AUTOPILOT_"),
        // Arming is not a separate field. It is bit 7 of `base_mode`
        // (`MAV_MODE_FLAG_SAFETY_ARMED`, 0x80), so it is a bit test, not an
        // equality test: the other seven bits describe entirely different
        // things.
        armed: hand.is_armed(),
        base_mode: hand.base_mode,
        custom_mode: hand.custom_mode,
        mode: mode_name(data.autopilot, data.mavtype, hand.custom_mode),
        system_status: short_enum_name(&data.system_status, "MAV_STATE_"),
    }
}

/// `SYS_STATUS` (message id 1), 31 bytes in the v1-compatible core layout.
///
/// Only the fields this build displays are extracted. `load` is in units of
/// 0.1 %, `voltage_battery` in millivolts, `current_battery` in centiamps, and
/// `drop_rate_comm` in units of 0.01 %.
fn sys_status_state(data: SYS_STATUS_DATA) -> SysStatusState {
    SysStatusState {
        load_pct: f64::from(data.load) / 10.0,
        voltage_v: (data.voltage_battery != u16::MAX)
            .then(|| f64::from(data.voltage_battery) / 1000.0),
        current_a: (data.current_battery >= 0).then(|| f64::from(data.current_battery) / 100.0),
        remaining_pct: (data.battery_remaining >= 0).then(|| f64::from(data.battery_remaining)),
        comm_drop_pct: f64::from(data.drop_rate_comm) / 100.0,
    }
}

/// `GPS_RAW_INT` (message id 24).
///
/// `lat`/`lon` are degrees times 1e7, `alt` is millimetres, and `eph` is the
/// horizontal dilution of precision times 100 - smaller is better. `eph` is
/// `UINT16_MAX` when the receiver cannot estimate it, which is different from a
/// poor (large) value and must stay `None` rather than becoming 655.35.
///
/// As with `HEARTBEAT`, the values come from the hand-written parser; the crate
/// supplies only the fix-quality name.
fn gps_state(data: &GPS_RAW_INT_DATA, hand: &manual::GpsRawInt) -> GpsState {
    GpsState {
        fix: short_enum_name(&data.fix_type, "GPS_FIX_TYPE_"),
        fix_raw: hand.fix_type,
        satellites: hand.satellites_visible,
        lat_deg: hand.lat_deg(),
        lon_deg: hand.lon_deg(),
        alt_m: hand.alt_m(),
        hdop: hand.hdop(),
    }
}

/// Numeric GPS fix quality, so callers can test "2 or better" without string
/// comparison.
///
/// The values are the `GPS_FIX_TYPE` enumeration from the common dialect:
/// 0 no GPS, 1 no fix, 2 2D, 3 3D, 4 DGPS, 5 RTK float, 6 RTK fixed, 7 static,
/// 8 PPP.
fn gps_fix_number(fix: GpsFixType) -> u8 {
    match fix {
        GpsFixType::GPS_FIX_TYPE_NO_GPS => 0,
        GpsFixType::GPS_FIX_TYPE_NO_FIX => 1,
        GpsFixType::GPS_FIX_TYPE_2D_FIX => 2,
        GpsFixType::GPS_FIX_TYPE_3D_FIX => 3,
        GpsFixType::GPS_FIX_TYPE_DGPS => 4,
        GpsFixType::GPS_FIX_TYPE_RTK_FLOAT => 5,
        GpsFixType::GPS_FIX_TYPE_RTK_FIXED => 6,
        GpsFixType::GPS_FIX_TYPE_STATIC => 7,
        GpsFixType::GPS_FIX_TYPE_PPP => 8,
    }
}

/// `ATTITUDE` (message id 30).
///
/// The three angles arrive in radians; every human-facing display in aviation
/// uses degrees. Yaw keeps MAVLink's -180..180 convention instead of being
/// normalised to 0..360, because `GLOBAL_POSITION_INT` carries a separate
/// 0..360 compass heading and mixing the two conventions would be confusing.
fn attitude_state(data: ATTITUDE_DATA) -> AttitudeState {
    AttitudeState {
        roll_deg: f64::from(data.roll).to_degrees(),
        pitch_deg: f64::from(data.pitch).to_degrees(),
        yaw_deg: f64::from(data.yaw).to_degrees(),
    }
}

/// `GLOBAL_POSITION_INT` (message id 33).
///
/// `lat`/`lon` are degrees times 1e7, `alt` and `relative_alt` are millimetres
/// (above mean sea level and above the launch point respectively), and `hdg` is
/// the compass heading in centidegrees, with `UINT16_MAX` meaning "unknown".
fn global_position_state(data: GLOBAL_POSITION_INT_DATA) -> GlobalPositionState {
    GlobalPositionState {
        lat_deg: f64::from(data.lat) / 1e7,
        lon_deg: f64::from(data.lon) / 1e7,
        alt_m: f64::from(data.alt) / 1000.0,
        relative_alt_m: f64::from(data.relative_alt) / 1000.0,
        heading_deg: (data.hdg != u16::MAX).then(|| f64::from(data.hdg) / 100.0),
    }
}

/// `VFR_HUD` (message id 74).
///
/// Already in friendly units: metres per second, metres, degrees, percent. No
/// conversion is needed, which is exactly why this message is easy to get right
/// and `GPS_RAW_INT` is not.
fn vfr_hud_state(data: VFR_HUD_DATA) -> VfrHudState {
    VfrHudState {
        airspeed_ms: f64::from(data.airspeed),
        groundspeed_ms: f64::from(data.groundspeed),
        alt_m: f64::from(data.alt),
        climb_ms: f64::from(data.climb),
        heading_deg: f64::from(data.heading),
        throttle_pct: f64::from(data.throttle),
    }
}

/// `BATTERY_STATUS` (message id 147).
///
/// There is no single "pack voltage" field. The message carries up to ten cell
/// voltages in millivolts, with `UINT16_MAX` marking an unused slot, so the pack
/// voltage is the sum of the populated cells. `current_battery` is centiamps and
/// `battery_remaining` is percent; both use -1 for "not measured".
fn battery_state(data: BATTERY_STATUS_DATA) -> BatteryState {
    let cell_mv: u32 = data
        .voltages
        .iter()
        .filter(|&&mv| mv != u16::MAX)
        .map(|&mv| u32::from(mv))
        .sum();

    BatteryState {
        voltage_v: (cell_mv > 0).then(|| f64::from(cell_mv) / 1000.0),
        current_a: (data.current_battery >= 0).then(|| f64::from(data.current_battery) / 100.0),
        remaining_pct: (data.battery_remaining >= 0).then(|| f64::from(data.battery_remaining)),
    }
}

/// Turn a generated enum value into its short name, e.g. `MAV_TYPE_QUADROTOR`
/// into `QUADROTOR`.
///
/// The prefix is cosmetic. The variant name itself is authoritative because it
/// comes from the generated dialect, so nothing here can drift away from the
/// specification.
fn short_enum_name<T: std::fmt::Debug>(value: &T, prefix: &str) -> String {
    let debug = format!("{value:?}");
    debug.strip_prefix(prefix).unwrap_or(&debug).to_string()
}

/// Human-readable flight mode.
///
/// MAVLink deliberately does not define what `custom_mode` means: it is
/// autopilot-specific. Translating the number is only safe when both the
/// autopilot family *and* the vehicle class are known. When they are not, the
/// raw number is shown rather than a plausible-looking but wrong name - a ground
/// station that displays the wrong mode is worse than one that admits it does
/// not know.
fn mode_name(autopilot: MavAutopilot, vehicle: MavType, custom_mode: u32) -> String {
    if autopilot == MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA && is_rotorcraft(vehicle) {
        if let Some(name) = ardupilot_copter_mode(custom_mode) {
            return name.to_string();
        }
    }
    format!("MODE {custom_mode}")
}

/// Whether a vehicle class is flown by ArduCopter rather than ArduPlane,
/// Rover, Sub or Tracker.
///
/// ArduCopter's mode numbering is not shared with ArduPlane, and the VTOL
/// classes are ArduPlane airframes, so they are deliberately excluded.
fn is_rotorcraft(vehicle: MavType) -> bool {
    matches!(
        vehicle,
        MavType::MAV_TYPE_QUADROTOR
            | MavType::MAV_TYPE_COAXIAL
            | MavType::MAV_TYPE_HELICOPTER
            | MavType::MAV_TYPE_HEXAROTOR
            | MavType::MAV_TYPE_OCTOROTOR
            | MavType::MAV_TYPE_TRICOPTER
            | MavType::MAV_TYPE_DODECAROTOR
            | MavType::MAV_TYPE_DECAROTOR
            | MavType::MAV_TYPE_GENERIC_MULTIROTOR
    )
}

/// ArduCopter flight-mode numbers.
///
/// Source: the `Mode::Number` enumeration in `ArduCopter/mode.h` in the official
/// ArduPilot repository. The gaps are real - numbers 8, 10, 12 and 30 have no
/// Copter mode - so they return `None` rather than being invented.
pub fn ardupilot_copter_mode(custom_mode: u32) -> Option<&'static str> {
    match custom_mode {
        0 => Some("STABILIZE"),
        1 => Some("ACRO"),
        2 => Some("ALT_HOLD"),
        3 => Some("AUTO"),
        4 => Some("GUIDED"),
        5 => Some("LOITER"),
        6 => Some("RTL"),
        7 => Some("CIRCLE"),
        9 => Some("LAND"),
        11 => Some("DRIFT"),
        13 => Some("SPORT"),
        14 => Some("FLIP"),
        15 => Some("AUTOTUNE"),
        16 => Some("POSHOLD"),
        17 => Some("BRAKE"),
        18 => Some("THROW"),
        19 => Some("AVOID_ADSB"),
        20 => Some("GUIDED_NOGPS"),
        21 => Some("SMART_RTL"),
        22 => Some("FLOWHOLD"),
        23 => Some("FOLLOW"),
        24 => Some("ZIGZAG"),
        25 => Some("SYSTEMID"),
        26 => Some("AUTOROTATE"),
        27 => Some("AUTO_RTL"),
        28 => Some("TURTLE"),
        _ => None,
    }
}

/// Format an optional number, or `--` when the vehicle did not report it.
fn show(value: Option<f64>, decimals: usize) -> String {
    match value {
        Some(number) => format!("{number:.decimals$}"),
        None => "--".to_string(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink::dialects::common::{MavBatteryFunction, MavBatteryType, MavModeFlag, MavState};

    /// Serialise a message to a bare payload, which is what `decode` consumes.
    ///
    /// Going through the crate's encoder rather than hand-writing bytes means the
    /// test uses the same field order the real sender would. A hand-written
    /// payload here would only prove that the test and the decoder share the
    /// author's assumptions.
    fn payload_of(message: MavMessage) -> (u32, Vec<u8>) {
        let mut buf = [0u8; 280];
        let len = message.ser(MavlinkVersion::V2, &mut buf);
        (message.message_id(), buf[..len].to_vec())
    }

    fn heartbeat() -> MavMessage {
        MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            custom_mode: 5, // ArduCopter LOITER
            mavtype: MavType::MAV_TYPE_QUADROTOR,
            autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            base_mode: MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED,
            system_status: MavState::MAV_STATE_ACTIVE,
            mavlink_version: 3,
        })
    }

    fn gps() -> MavMessage {
        MavMessage::GPS_RAW_INT(GPS_RAW_INT_DATA {
            time_usec: 0,
            lat: 129_716_000, // 12.9716 degrees
            lon: 775_946_000, // 77.5946 degrees
            alt: 920_000,     // 920 m above mean sea level
            eph: 120,         // HDOP 1.2
            epv: 0,
            vel: 0,
            cog: 0,
            fix_type: GpsFixType::GPS_FIX_TYPE_3D_FIX,
            satellites_visible: 11,
        })
    }

    fn attitude() -> MavMessage {
        MavMessage::ATTITUDE(ATTITUDE_DATA {
            time_boot_ms: 0,
            roll: 0.1,
            pitch: -0.05,
            yaw: 3.0,
            rollspeed: 0.0,
            pitchspeed: 0.0,
            yawspeed: 0.0,
        })
    }

    fn decode_one(message: MavMessage) -> (Decoded, TelemetryState) {
        let (msgid, bytes) = payload_of(message);
        let mut state = TelemetryState::default();
        let decoded = decode(msgid, &bytes, &mut state).expect("payload must decode");
        (decoded, state)
    }

    fn assert_close(actual: f64, expected: f64) {
        assert!(
            (actual - expected).abs() < 1e-3,
            "expected {expected}, got {actual}"
        );
    }

    #[test]
    fn heartbeat_reports_armed_state_and_copter_mode_name() {
        let (decoded, state) = decode_one(heartbeat());
        assert_eq!(decoded, Decoded::Heartbeat);

        let beat = &state.heartbeat.expect("heartbeat stored").value;
        assert!(beat.armed, "bit 7 of base_mode is the arming flag");
        assert_eq!(beat.mode, "LOITER");
        assert_eq!(beat.vehicle_type, "QUADROTOR");
        assert_eq!(beat.autopilot, "ARDUPILOTMEGA");
        assert_eq!(beat.system_status, "ACTIVE");
        assert_eq!(beat.custom_mode, 5);
        assert_eq!(state.counts.heartbeat, 1);
    }

    #[test]
    fn disarmed_heartbeat_is_not_reported_as_armed() {
        let mut message = heartbeat();
        if let MavMessage::HEARTBEAT(ref mut data) = message {
            data.base_mode = MavModeFlag::empty();
        }
        let (_, state) = decode_one(message);
        assert!(!state.heartbeat.expect("stored").value.armed);
    }

    #[test]
    fn gps_scales_degrees_and_millimetres_to_si_units() {
        let (decoded, state) = decode_one(gps());
        assert_eq!(decoded, Decoded::GpsRawInt);

        let sat = &state.gps.expect("gps stored").value;
        assert_close(sat.lat_deg, 12.9716);
        assert_close(sat.lon_deg, 77.5946);
        assert_close(sat.alt_m, 920.0);
        assert_close(sat.hdop.expect("hdop reported"), 1.2);
        assert_eq!(sat.fix, "3D_FIX");
        assert_eq!(sat.fix_raw, 3);
        assert_eq!(sat.satellites, 11);
    }

    #[test]
    fn unknown_hdop_stays_none_instead_of_becoming_655() {
        let mut message = gps();
        if let MavMessage::GPS_RAW_INT(ref mut data) = message {
            data.eph = u16::MAX;
        }
        let (_, state) = decode_one(message);
        assert_eq!(state.gps.expect("stored").value.hdop, None);
    }

    #[test]
    fn a_disagreeing_hand_parse_is_named() {
        // The cross-check is only worth having if it can fail. Feed the
        // comparison a hand parse that is deliberately wrong and confirm the
        // offending field is reported rather than averaged away.
        let (msgid, bytes) = payload_of(heartbeat());
        let wire = match MavMessage::parse(MavlinkVersion::V2, msgid, &bytes).expect("fixture") {
            MavMessage::HEARTBEAT(data) => data,
            other => panic!("expected HEARTBEAT, got {other:?}"),
        };

        let hand = manual::parse_heartbeat(&bytes);
        assert_eq!(heartbeat_mismatch(&hand, &wire), None, "agree on the wire");

        let wrong_mode = manual::Heartbeat {
            custom_mode: hand.custom_mode + 1,
            ..hand
        };
        assert_eq!(
            heartbeat_mismatch(&wrong_mode, &wire),
            Some("HEARTBEAT.custom_mode")
        );

        let wrong_flags = manual::Heartbeat {
            base_mode: 0x7F,
            ..hand
        };
        assert_eq!(
            heartbeat_mismatch(&wrong_flags, &wire),
            Some("HEARTBEAT.base_mode")
        );

        let wrong_version = manual::Heartbeat {
            mavlink_version: 9,
            ..hand
        };
        assert_eq!(
            heartbeat_mismatch(&wrong_version, &wire),
            Some("HEARTBEAT.mavlink_version")
        );
    }

    #[test]
    fn a_disagreeing_gps_parse_is_named() {
        let (msgid, bytes) = payload_of(gps());
        let wire = match MavMessage::parse(MavlinkVersion::V2, msgid, &bytes).expect("fixture") {
            MavMessage::GPS_RAW_INT(data) => data,
            other => panic!("expected GPS_RAW_INT, got {other:?}"),
        };

        let hand = manual::parse_gps_raw_int(&bytes);
        assert_eq!(gps_mismatch(&hand, &wire), None, "agree on the wire");

        let wrong_lat = manual::GpsRawInt {
            lat_e7: hand.lat_e7 + 1,
            ..hand
        };
        assert_eq!(gps_mismatch(&wrong_lat, &wire), Some("GPS_RAW_INT.lat"));

        let wrong_sats = manual::GpsRawInt {
            satellites_visible: 3,
            ..hand
        };
        assert_eq!(
            gps_mismatch(&wrong_sats, &wire),
            Some("GPS_RAW_INT.satellites_visible")
        );
    }

    #[test]
    fn attitude_is_converted_from_radians_to_degrees() {
        let (decoded, state) = decode_one(attitude());
        assert_eq!(decoded, Decoded::Attitude);

        let att = &state.attitude.expect("attitude stored").value;
        assert_close(att.roll_deg, 5.729_578);
        assert_close(att.pitch_deg, -2.864_789);
        assert_close(att.yaw_deg, 171.887_34);
    }

    #[test]
    fn battery_voltage_is_the_sum_of_populated_cells() {
        let message = MavMessage::BATTERY_STATUS(BATTERY_STATUS_DATA {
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
            current_battery: 810, // 8.10 A
            id: 0,
            battery_function: MavBatteryFunction::MAV_BATTERY_FUNCTION_ALL,
            mavtype: MavBatteryType::MAV_BATTERY_TYPE_LIPO,
            battery_remaining: 75,
        });
        let (decoded, state) = decode_one(message);
        assert_eq!(decoded, Decoded::BatteryStatus);

        let battery = &state.battery.expect("battery stored").value;
        assert_close(battery.voltage_v.expect("voltage"), 12.3);
        assert_close(battery.current_a.expect("current"), 8.1);
        assert_close(battery.remaining_pct.expect("remaining"), 75.0);
    }

    #[test]
    fn an_untracked_message_is_counted_but_not_an_error() {
        // SYSTEM_TIME (id 2) is a real common-dialect message this build does not
        // track. It must decode cleanly and land in the `other` bucket.
        let bytes = [0u8; 12];
        let mut state = TelemetryState::default();
        let decoded = decode(2, &bytes, &mut state).expect("valid payload");
        assert_eq!(decoded, Decoded::Untracked);
        assert_eq!(state.counts.other, 1);
        assert_eq!(state.counts.tracked_total(), 0);
    }

    #[test]
    fn an_invalid_enum_value_is_a_decode_error_not_a_panic() {
        // HEARTBEAT with `mavtype` set to 200, a value the dialect does not
        // define. The crate rejects it, and the decoder must surface that as a
        // value rather than unwrapping it.
        let mut payload = vec![0u8; 9];
        payload[4] = 200;
        let error = decode(0, &payload, &mut TelemetryState::default())
            .expect_err("unknown vehicle type must be rejected");
        assert_eq!(error.msgid, 0);
        assert!(error.reason.contains("MavType"), "reason: {}", error.reason);
    }

    #[test]
    fn copter_mode_table_matches_arducopter_and_has_no_invented_entries() {
        assert_eq!(ardupilot_copter_mode(0), Some("STABILIZE"));
        assert_eq!(ardupilot_copter_mode(5), Some("LOITER"));
        assert_eq!(ardupilot_copter_mode(28), Some("TURTLE"));
        // 8, 10 and 12 are genuine gaps in the ArduCopter enumeration.
        assert_eq!(ardupilot_copter_mode(8), None);
        assert_eq!(ardupilot_copter_mode(10), None);
        assert_eq!(ardupilot_copter_mode(12), None);
        assert_eq!(ardupilot_copter_mode(999), None);
    }

    #[test]
    fn a_non_copter_autopilot_shows_the_raw_mode_number() {
        let mut message = heartbeat();
        if let MavMessage::HEARTBEAT(ref mut data) = message {
            data.autopilot = MavAutopilot::MAV_AUTOPILOT_PX4;
        }
        let (_, state) = decode_one(message);
        assert_eq!(state.heartbeat.expect("stored").value.mode, "MODE 5");
    }

    #[test]
    fn a_plane_shows_the_raw_mode_number_even_on_ardupilot() {
        let mut message = heartbeat();
        if let MavMessage::HEARTBEAT(ref mut data) = message {
            data.mavtype = MavType::MAV_TYPE_FIXED_WING;
        }
        let (_, state) = decode_one(message);
        assert_eq!(state.heartbeat.expect("stored").value.mode, "MODE 5");
    }
}
