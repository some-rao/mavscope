//! The window's data contract.
//!
//! This module is the only place where the library's types are reshaped into
//! something serialisable. Keeping the conversion here, rather than deriving
//! `Serialize` inside the library, is deliberate: the terminal build then has no
//! serialisation dependency at all, and the window's payload becomes a small,
//! documented interface instead of "whatever the state struct happens to hold
//! today".
//!
//! Field names are emitted in `camelCase` because the consumer is JavaScript.
//! Optional data stays `Option`/`null` all the way to the screen: the map from
//! "the vehicle did not report this" to `--` happens exactly once, in `main.js`.

use std::time::{SystemTime, UNIX_EPOCH};

use mavscope::alerts::Alert;
use mavscope::state::{
    AttitudeState, GlobalPositionState, GpsState, HeartbeatState, Session, VfrHudState,
};
use serde::Serialize;

/// One complete screen refresh, sent as a single event.
#[derive(Debug, Clone, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct SessionView {
    /// When this payload was produced, in milliseconds since the Unix epoch.
    ///
    /// The window keeps this number and computes the age of the data itself, so
    /// the "no update for N seconds" display keeps counting even after events
    /// stop arriving.
    pub emitted_at_ms: u64,
    /// Latest `HEARTBEAT`, if one has arrived.
    pub heartbeat: Option<HeartbeatView>,
    /// Latest `ATTITUDE`, if one has arrived.
    pub attitude: Option<AttitudeView>,
    /// Latest `GPS_RAW_INT`, if one has arrived.
    pub gps: Option<GpsView>,
    /// Latest `GLOBAL_POSITION_INT`, if one has arrived.
    pub position: Option<PositionView>,
    /// Latest `VFR_HUD`, if one has arrived.
    pub flight: Option<FlightView>,
    /// Battery figures merged from `BATTERY_STATUS` and `SYS_STATUS`.
    pub battery: Option<BatteryView>,
    /// How many messages have been decoded, by category.
    pub messages: MessageView,
    /// The hand-parser cross-check counters.
    pub verify: VerifyView,
    /// Transport-level counters.
    pub link: LinkView,
    /// Alerts active at the moment of the snapshot.
    pub alerts: Vec<AlertView>,
    /// Link-silence threshold in milliseconds.
    ///
    /// The window needs the number, not just the resulting alert: link silence
    /// is the one rule judged by a ticking clock, and the window must keep
    /// counting after events stop arriving. Rust owns the threshold, so the
    /// window and the terminal cannot disagree about what "silent" means.
    pub link_silence_ms: u64,
}

/// Who the vehicle is and what it is doing (`HEARTBEAT`, id 0).
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct HeartbeatView {
    /// Autopilot family, e.g. `ARDUPILOTMEGA`.
    pub autopilot: String,
    /// Vehicle class, e.g. `QUADROTOR`.
    pub vehicle_type: String,
    /// Human-readable mode, e.g. `LOITER`, or `MODE n` when it cannot be named.
    pub mode: String,
    /// Whether the motors are enabled.
    pub armed: bool,
    /// Vehicle health, e.g. `ACTIVE`.
    pub system_status: String,
}

/// Orientation in degrees (`ATTITUDE`, id 30).
#[derive(Debug, Clone, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct AttitudeView {
    /// Roll in degrees.
    pub roll_deg: f64,
    /// Pitch in degrees.
    pub pitch_deg: f64,
    /// Yaw in degrees, in MAVLink's -180..180 convention.
    pub yaw_deg: f64,
}

/// The GPS receiver's own fix (`GPS_RAW_INT`, id 24).
#[derive(Debug, Clone, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct GpsView {
    /// Fix quality name, e.g. `3D_FIX`.
    pub fix: String,
    /// Number of satellites used in the solution.
    pub satellites: u8,
    /// Latitude in degrees.
    pub lat_deg: f64,
    /// Longitude in degrees.
    pub lon_deg: f64,
    /// Altitude in metres above mean sea level.
    pub alt_m: f64,
    /// Horizontal dilution of precision, or `null` when not estimated.
    pub hdop: Option<f64>,
}

/// The fused position estimate (`GLOBAL_POSITION_INT`, id 33).
#[derive(Debug, Clone, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct PositionView {
    /// Latitude in degrees.
    pub lat_deg: f64,
    /// Longitude in degrees.
    pub lon_deg: f64,
    /// Altitude in metres above mean sea level.
    pub alt_m: f64,
    /// Height above the launch point in metres.
    pub relative_alt_m: f64,
    /// Compass heading in degrees, or `null` when not reported.
    pub heading_deg: Option<f64>,
}

/// The numbers a pilot reads off the panel (`VFR_HUD`, id 74).
#[derive(Debug, Clone, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct FlightView {
    /// Speed through the air in metres per second.
    pub airspeed_ms: f64,
    /// Speed over the ground in metres per second.
    pub groundspeed_ms: f64,
    /// Climb rate in metres per second.
    pub climb_ms: f64,
    /// Throttle setting as a percentage.
    pub throttle_pct: f64,
}

/// Battery figures, from either reporting message.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct BatteryView {
    /// Pack voltage in volts, or `null` when not reported.
    pub voltage_v: Option<f64>,
    /// Current draw in amps, or `null` when not measured.
    pub current_a: Option<f64>,
    /// Remaining charge as a percentage, or `null` when not estimated.
    pub remaining_pct: Option<f64>,
}

/// Message counters shown in the status bar.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Default)]
#[serde(rename_all = "camelCase")]
pub struct MessageView {
    /// Tracked messages decoded.
    pub tracked: u64,
    /// Valid messages of types this build does not track.
    pub other: u64,
}

/// The Phase 3 cross-check counters.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Default)]
#[serde(rename_all = "camelCase")]
pub struct VerifyView {
    /// Frames decoded by both the hand-written parser and the crate.
    pub checks: u64,
    /// Of those, how many disagreed.
    pub mismatches: u64,
    /// The field that disagreed most recently, if any ever has.
    pub last_mismatch: Option<&'static str>,
}

/// One active alert, projected for the window.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct AlertView {
    /// Stable identifier, e.g. `lowBattery`, for JavaScript to match on.
    pub kind: String,
    /// Display name, e.g. `LOW BATTERY`.
    pub label: String,
    /// Measured value and limit, e.g. `battery 15 % (limit 20 %)`.
    pub detail: String,
    /// When the condition first became true, in milliseconds since the epoch.
    pub since_ms: u64,
}

/// Transport counters, carried through from [`mavscope::state::LinkStats`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Default)]
#[serde(rename_all = "camelCase")]
pub struct LinkView {
    /// UDP datagrams received.
    pub datagrams: u64,
    /// Frames that parsed and checksummed correctly.
    pub frames: u64,
    /// Frames whose checksum did not match.
    pub crc_errors: u64,
    /// Frames whose payload could not be decoded.
    pub decode_errors: u64,
    /// Frames for a message ID with no known CRC extra.
    pub unknown_msgid: u64,
}

impl SessionView {
    /// Snapshot `session` for the window, stamped with `now`.
    ///
    /// Nothing is recomputed or corrected here: this is a straight projection of
    /// what the decoder already produced, so the window cannot show a number the
    /// terminal would disagree with.
    pub fn capture(session: &Session, now: SystemTime) -> Self {
        let telemetry = &session.telemetry;
        Self {
            emitted_at_ms: epoch_ms(now),
            heartbeat: telemetry
                .heartbeat
                .as_ref()
                .map(|stamped| HeartbeatView::from(&stamped.value)),
            attitude: telemetry
                .attitude
                .as_ref()
                .map(|stamped| AttitudeView::from(&stamped.value)),
            gps: telemetry
                .gps
                .as_ref()
                .map(|stamped| GpsView::from(&stamped.value)),
            position: telemetry
                .global_position
                .as_ref()
                .map(|stamped| PositionView::from(&stamped.value)),
            flight: telemetry
                .vfr_hud
                .as_ref()
                .map(|stamped| FlightView::from(&stamped.value)),
            battery: telemetry.battery_view().map(BatteryView::from),
            messages: MessageView {
                tracked: telemetry.counts.tracked_total(),
                other: telemetry.counts.other,
            },
            verify: VerifyView {
                checks: telemetry.cross_checks,
                mismatches: telemetry.cross_check_failures,
                last_mismatch: telemetry.last_mismatch,
            },
            link: LinkView {
                datagrams: session.link.datagrams,
                frames: session.link.frames,
                crc_errors: session.link.crc_errors,
                decode_errors: session.link.decode_errors,
                unknown_msgid: session.link.unknown_msgid,
            },
            alerts: session.alerts.active.iter().map(AlertView::from).collect(),
            link_silence_ms: session.alerts.config.link_silence.as_millis() as u64,
        }
    }
}

impl From<&Alert> for AlertView {
    fn from(value: &Alert) -> Self {
        Self {
            kind: value.kind.id().to_string(),
            label: value.kind.label().to_string(),
            detail: value.detail.clone(),
            since_ms: epoch_ms(value.since),
        }
    }
}

impl From<&HeartbeatState> for HeartbeatView {
    fn from(value: &HeartbeatState) -> Self {
        Self {
            autopilot: value.autopilot.clone(),
            vehicle_type: value.vehicle_type.clone(),
            mode: value.mode.clone(),
            armed: value.armed,
            system_status: value.system_status.clone(),
        }
    }
}

impl From<&AttitudeState> for AttitudeView {
    fn from(value: &AttitudeState) -> Self {
        Self {
            roll_deg: value.roll_deg,
            pitch_deg: value.pitch_deg,
            yaw_deg: value.yaw_deg,
        }
    }
}

impl From<&GpsState> for GpsView {
    fn from(value: &GpsState) -> Self {
        Self {
            fix: value.fix.clone(),
            satellites: value.satellites,
            lat_deg: value.lat_deg,
            lon_deg: value.lon_deg,
            alt_m: value.alt_m,
            hdop: value.hdop,
        }
    }
}

impl From<&GlobalPositionState> for PositionView {
    fn from(value: &GlobalPositionState) -> Self {
        Self {
            lat_deg: value.lat_deg,
            lon_deg: value.lon_deg,
            alt_m: value.alt_m,
            relative_alt_m: value.relative_alt_m,
            heading_deg: value.heading_deg,
        }
    }
}

impl From<&VfrHudState> for FlightView {
    fn from(value: &VfrHudState) -> Self {
        Self {
            airspeed_ms: value.airspeed_ms,
            groundspeed_ms: value.groundspeed_ms,
            climb_ms: value.climb_ms,
            throttle_pct: value.throttle_pct,
        }
    }
}

impl From<mavscope::state::BatteryView> for BatteryView {
    fn from(value: mavscope::state::BatteryView) -> Self {
        Self {
            voltage_v: value.voltage_v,
            current_a: value.current_a,
            remaining_pct: value.remaining_pct,
        }
    }
}

/// Milliseconds since the Unix epoch, saturating at zero before it.
///
/// A system clock set before 1970 would make `duration_since` fail; an age
/// display is a detail and must never be able to panic a receive loop.
fn epoch_ms(at: SystemTime) -> u64 {
    at.duration_since(UNIX_EPOCH)
        .map(|elapsed| elapsed.as_millis() as u64)
        .unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use mavscope::state::{
        AttitudeState, BatteryState, GlobalPositionState, GpsState, HeartbeatState, LinkStats,
        Stamped, SysStatusState, TelemetryState,
    };

    fn stamped<T>(value: T) -> Stamped<T> {
        Stamped::now(value)
    }

    #[test]
    fn an_empty_session_has_no_values_rather_than_zeroes() {
        // The window must be able to tell "not reported" from "reported as 0".
        // Both arrive at the same place, and only the null carries that meaning.
        let view = SessionView::capture(&Session::default(), UNIX_EPOCH);
        assert_eq!(view.emitted_at_ms, 0);
        assert!(view.heartbeat.is_none());
        assert!(view.attitude.is_none());
        assert!(view.gps.is_none());
        assert!(view.position.is_none());
        assert!(view.flight.is_none());
        assert!(view.battery.is_none());
        assert_eq!(view.messages, MessageView::default());
        assert_eq!(view.verify, VerifyView::default());
        assert_eq!(view.link, LinkView::default());
        assert!(view.alerts.is_empty());
        assert_eq!(view.link_silence_ms, 3000);
    }

    #[test]
    fn decoded_values_are_projected_without_being_changed() {
        let mut telemetry = TelemetryState {
            heartbeat: Some(stamped(HeartbeatState {
                vehicle_type: "QUADROTOR".to_string(),
                autopilot: "ARDUPILOTMEGA".to_string(),
                armed: true,
                base_mode: 0x80,
                custom_mode: 5,
                mode: "LOITER".to_string(),
                system_status: "ACTIVE".to_string(),
            })),
            attitude: Some(stamped(AttitudeState {
                roll_deg: 5.7,
                pitch_deg: -2.9,
                yaw_deg: 171.9,
            })),
            gps: Some(stamped(GpsState {
                fix: "3D_FIX".to_string(),
                fix_raw: 3,
                satellites: 11,
                lat_deg: 12.9716,
                lon_deg: 77.5946,
                alt_m: 920.0,
                hdop: Some(1.2),
            })),
            global_position: Some(stamped(GlobalPositionState {
                lat_deg: 12.9716,
                lon_deg: 77.5946,
                alt_m: 920.0,
                relative_alt_m: 12.0,
                heading_deg: Some(90.0),
            })),
            vfr_hud: Some(stamped(VfrHudState {
                airspeed_ms: 12.0,
                groundspeed_ms: 11.5,
                alt_m: 920.0,
                climb_ms: 0.3,
                heading_deg: 90.0,
                throttle_pct: 55.0,
            })),
            battery: Some(stamped(BatteryState {
                voltage_v: Some(12.3),
                current_a: None,
                remaining_pct: None,
            })),
            sys_status: Some(stamped(SysStatusState {
                load_pct: 25.0,
                voltage_v: None,
                current_a: Some(8.1),
                remaining_pct: Some(75.0),
                comm_drop_pct: 0.12,
            })),
            cross_checks: 200,
            cross_check_failures: 0,
            last_mismatch: None,
            ..TelemetryState::default()
        };
        telemetry.counts.heartbeat = 6;
        telemetry.counts.attitude = 6;

        let session = Session {
            link: LinkStats {
                frames: 42,
                ..LinkStats::default()
            },
            telemetry,
            ..Session::default()
        };

        let view = SessionView::capture(&session, UNIX_EPOCH);
        let heartbeat = view.heartbeat.expect("heartbeat present");
        assert_eq!(heartbeat.mode, "LOITER");
        assert!(heartbeat.armed);

        let attitude = view.attitude.expect("attitude present");
        assert_eq!(attitude.roll_deg, 5.7);

        let gps = view.gps.expect("gps present");
        assert_eq!(gps.satellites, 11);
        assert_eq!(gps.hdop, Some(1.2));

        let flight = view.flight.expect("flight present");
        assert_eq!(flight.throttle_pct, 55.0);

        // The merged battery view is what the window draws: voltage from the
        // dedicated message, current and charge from SYS_STATUS.
        let battery = view.battery.expect("battery present");
        assert_eq!(battery.voltage_v, Some(12.3));
        assert_eq!(battery.current_a, Some(8.1));
        assert_eq!(battery.remaining_pct, Some(75.0));

        assert_eq!(view.messages.tracked, 12);
        assert_eq!(view.verify.checks, 200);
        assert_eq!(view.link.frames, 42);
    }

    #[test]
    fn a_clock_before_1970_does_not_panic() {
        let before = UNIX_EPOCH - std::time::Duration::from_secs(1);
        let view = SessionView::capture(&Session::default(), before);
        assert_eq!(view.emitted_at_ms, 0);
    }

    #[test]
    fn active_alerts_are_projected_with_their_kind_and_since_time() {
        use mavscope::alerts::{Alert, AlertKind};

        let mut session = Session::default();
        session.alerts.active = vec![Alert {
            kind: AlertKind::LowBattery,
            since: UNIX_EPOCH + std::time::Duration::from_millis(1_000),
            detail: "battery 15 % (limit 20 %)".to_string(),
        }];

        let view = SessionView::capture(&session, UNIX_EPOCH);
        let alert = view.alerts.first().expect("one alert");
        assert_eq!(alert.kind, "lowBattery");
        assert_eq!(alert.label, "LOW BATTERY");
        assert_eq!(alert.detail, "battery 15 % (limit 20 %)");
        assert_eq!(alert.since_ms, 1_000);
    }
}
