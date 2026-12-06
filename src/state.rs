//! Shared flight state.
//!
//! Two kinds of data live here:
//!
//! * [`LinkStats`] - what happened at the transport level (Phase 1).
//! * [`TelemetryState`] - what the vehicle last told us (Phase 2).
//!
//! They are combined in [`Session`], which is what a receive run returns.
//!
//! The decoded values are deliberately **normalised**. MAVLink transmits raw
//! integers with scale factors baked in - latitude as degrees times ten
//! million, altitude in millimetres, attitude in radians - because that keeps
//! the radio link compact. Converting once, at the point of decoding, means
//! every consumer downstream (text snapshot, dashboard, log, replay) works in
//! SI units and cannot get the conversion wrong independently. Getting a
//! conversion wrong in one place is a bug; getting it wrong in four places is a
//! disaster.
//!
//! Fields that the vehicle may not report are `Option`s rather than zeroes. A
//! missing battery voltage and a genuine reading of 0.0 V look identical on a
//! gauge but mean opposite things, so the difference is preserved all the way to
//! the display.

use std::time::{Duration, SystemTime};

use crate::alerts::AlertState;

/// Counters describing what the receiver has seen so far.
///
/// Every received datagram increments exactly one of the categories below, so
/// the numbers can always be reconciled against `datagrams`. That property is
/// what makes the counters trustworthy in a demo: if you see 500 datagrams and
/// 500 frames with no errors, nothing silently vanished.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct LinkStats {
    /// UDP datagrams received from the socket.
    pub datagrams: u64,
    /// Frames that parsed completely and passed the checksum test.
    pub frames: u64,
    /// Frames whose checksum did not match - corrupted in transit.
    pub crc_errors: u64,
    /// Frames for a message ID this build has no checksum seed for.
    ///
    /// These are not errors: a ground station should tolerate message types it
    /// does not know. They are counted separately because their checksum was
    /// *not* verified, so they must not be presented as "good" data.
    pub unknown_msgid: u64,
    /// Datagrams that did not begin with a MAVLink start byte.
    pub bad_magic: u64,
    /// Datagrams using MAVLink v1 framing, which this phase does not decode.
    pub bad_version: u64,
    /// Datagrams that ended before the declared frame length.
    pub truncated: u64,
    /// Frames whose envelope was valid but whose payload could not be decoded.
    ///
    /// This is a **refinement of [`LinkStats::frames`]**, not a sibling of it: a
    /// frame that fails payload decoding is already counted in `frames`, because
    /// the bytes did arrive and did checksum correctly. It is therefore
    /// deliberately excluded from [`LinkStats::accounted_for`], which must stay
    /// equal to `datagrams`.
    pub decode_errors: u64,
}

impl LinkStats {
    /// Total datagrams that produced a frame or a classified error.
    ///
    /// `decode_errors` is not added here: those frames are already inside
    /// `frames`.
    pub fn accounted_for(&self) -> u64 {
        self.frames
            + self.crc_errors
            + self.unknown_msgid
            + self.bad_magic
            + self.bad_version
            + self.truncated
    }

    /// One-line progress summary, printed periodically during a long capture.
    pub fn ticker(&self) -> String {
        format!(
            "packets={} ok={} crc_err={} decode_err={} unknown={} bad_magic={} bad_ver={} trunc={}",
            self.datagrams,
            self.frames,
            self.crc_errors,
            self.decode_errors,
            self.unknown_msgid,
            self.bad_magic,
            self.bad_version,
            self.truncated
        )
    }
}

/// A value together with the moment it was last observed.
///
/// Keeping the timestamp next to the value is what lets a dashboard say
/// "attitude is 3.4 seconds old" instead of showing a stale number as if it
/// were current. It is also the basis for the link-silence alert in Phase 6.
#[derive(Debug, Clone)]
pub struct Stamped<T> {
    /// The most recent decoded value.
    pub value: T,
    /// Wall-clock time when it arrived.
    pub at: SystemTime,
}

impl<T> Stamped<T> {
    /// Wrap a freshly decoded value, stamping it with the current time.
    pub fn now(value: T) -> Self {
        Self {
            value,
            at: SystemTime::now(),
        }
    }

    /// How long ago this value was observed.
    ///
    /// A clock that has gone backwards yields zero rather than an error; an
    /// age is a display detail and must never be able to fail a decode.
    pub fn age(&self, now: SystemTime) -> Duration {
        now.duration_since(self.at).unwrap_or_default()
    }
}

/// `HEARTBEAT` (message id 0): who the vehicle is and what it is doing.
#[derive(Debug, Clone)]
pub struct HeartbeatState {
    /// Vehicle class, e.g. `QUADROTOR`.
    pub vehicle_type: String,
    /// Autopilot family, e.g. `ARDUPILOTMEGA`.
    pub autopilot: String,
    /// Whether the motors are enabled (`MAV_MODE_FLAG_SAFETY_ARMED`).
    pub armed: bool,
    /// Raw mode flags, kept for display and debugging.
    pub base_mode: u8,
    /// Autopilot-specific mode number.
    pub custom_mode: u32,
    /// Human-readable mode, e.g. `LOITER`, or `MODE n` when it cannot be named.
    pub mode: String,
    /// Vehicle health, e.g. `ACTIVE`.
    pub system_status: String,
}

/// `GPS_RAW_INT` (message id 24): the GPS receiver's own fix.
#[derive(Debug, Clone)]
pub struct GpsState {
    /// Fix quality name, e.g. `3D_FIX`.
    pub fix: String,
    /// Raw fix type, kept because "2 or better" is the usual usability test.
    pub fix_raw: u8,
    /// Number of satellites used.
    pub satellites: u8,
    /// Latitude in degrees.
    pub lat_deg: f64,
    /// Longitude in degrees.
    pub lon_deg: f64,
    /// Altitude in metres above mean sea level.
    pub alt_m: f64,
    /// Horizontal dilution of precision (lower is better), if reported.
    pub hdop: Option<f64>,
}

/// `ATTITUDE` (message id 30): orientation in degrees.
#[derive(Debug, Clone)]
pub struct AttitudeState {
    /// Roll in degrees.
    pub roll_deg: f64,
    /// Pitch in degrees.
    pub pitch_deg: f64,
    /// Yaw in degrees, in MAVLink's -180..180 convention.
    pub yaw_deg: f64,
}

/// `GLOBAL_POSITION_INT` (message id 33): the fused position estimate.
#[derive(Debug, Clone)]
pub struct GlobalPositionState {
    /// Latitude in degrees.
    pub lat_deg: f64,
    /// Longitude in degrees.
    pub lon_deg: f64,
    /// Altitude in metres above mean sea level.
    pub alt_m: f64,
    /// Height above the launch point in metres.
    pub relative_alt_m: f64,
    /// Compass heading in degrees, if reported.
    pub heading_deg: Option<f64>,
}

/// `VFR_HUD` (message id 74): the numbers a pilot would read off the panel.
#[derive(Debug, Clone)]
pub struct VfrHudState {
    /// Speed through the air in metres per second.
    pub airspeed_ms: f64,
    /// Speed over the ground in metres per second.
    pub groundspeed_ms: f64,
    /// Altitude in metres.
    pub alt_m: f64,
    /// Climb rate in metres per second.
    pub climb_ms: f64,
    /// Heading in degrees.
    pub heading_deg: f64,
    /// Throttle setting as a percentage.
    pub throttle_pct: f64,
}

/// `BATTERY_STATUS` (message id 147): the dedicated battery monitor's view.
#[derive(Debug, Clone)]
pub struct BatteryState {
    /// Pack voltage in volts, if the pack reports cell voltages.
    pub voltage_v: Option<f64>,
    /// Current draw in amps, if measured.
    pub current_a: Option<f64>,
    /// Remaining charge as a percentage, if the monitor estimates it.
    pub remaining_pct: Option<f64>,
}

/// `SYS_STATUS` (message id 1): autopilot health and its own battery view.
#[derive(Debug, Clone)]
pub struct SysStatusState {
    /// Autopilot CPU load as a percentage.
    pub load_pct: f64,
    /// Pack voltage in volts, if reported.
    pub voltage_v: Option<f64>,
    /// Current draw in amps, if measured.
    pub current_a: Option<f64>,
    /// Remaining charge as a percentage, if reported.
    pub remaining_pct: Option<f64>,
    /// Fraction of telemetry packets dropped, as a percentage.
    pub comm_drop_pct: f64,
}

/// The battery figures to display, merged from both reporting messages.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BatteryView {
    /// Pack voltage in volts, if either message reported one.
    pub voltage_v: Option<f64>,
    /// Current draw in amps, if either message reported one.
    pub current_a: Option<f64>,
    /// Remaining charge as a percentage, if either message reported one.
    pub remaining_pct: Option<f64>,
}

/// Per-message-type counters.
///
/// Useful for the dashboard ("am I actually receiving attitude?") and for tests
/// that need to prove a specific message arrived rather than just "something".
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct MessageCounts {
    /// `HEARTBEAT` messages decoded.
    pub heartbeat: u64,
    /// `SYS_STATUS` messages decoded.
    pub sys_status: u64,
    /// `GPS_RAW_INT` messages decoded.
    pub gps_raw_int: u64,
    /// `ATTITUDE` messages decoded.
    pub attitude: u64,
    /// `GLOBAL_POSITION_INT` messages decoded.
    pub global_position_int: u64,
    /// `VFR_HUD` messages decoded.
    pub vfr_hud: u64,
    /// `BATTERY_STATUS` messages decoded.
    pub battery_status: u64,
    /// Valid messages of types this program does not track.
    pub other: u64,
}

impl MessageCounts {
    /// Total tracked messages (excludes untracked types).
    pub fn tracked_total(&self) -> u64 {
        self.heartbeat
            + self.sys_status
            + self.gps_raw_int
            + self.attitude
            + self.global_position_int
            + self.vfr_hud
            + self.battery_status
    }
}

/// Everything the vehicle has told us.
#[derive(Debug, Default, Clone)]
pub struct TelemetryState {
    /// Latest `HEARTBEAT`.
    pub heartbeat: Option<Stamped<HeartbeatState>>,
    /// Latest `GPS_RAW_INT`.
    pub gps: Option<Stamped<GpsState>>,
    /// Latest `ATTITUDE`.
    pub attitude: Option<Stamped<AttitudeState>>,
    /// Latest `GLOBAL_POSITION_INT`.
    pub global_position: Option<Stamped<GlobalPositionState>>,
    /// Latest `VFR_HUD`.
    pub vfr_hud: Option<Stamped<VfrHudState>>,
    /// Latest `BATTERY_STATUS`.
    pub battery: Option<Stamped<BatteryState>>,
    /// Latest `SYS_STATUS`.
    pub sys_status: Option<Stamped<SysStatusState>>,
    /// Per-type message counters.
    pub counts: MessageCounts,
    /// Frames that both the hand-written parser and the `mavlink` crate decoded.
    ///
    /// Only `HEARTBEAT` and `GPS_RAW_INT` are decoded twice, so this counts
    /// those two message types and nothing else. Exposed so a demo can show a
    /// non-zero, verifiable number rather than an unqualified claim.
    pub cross_checks: u64,
    /// How many of those comparisons disagreed.
    ///
    /// Zero is the only acceptable value. A non-zero count means the two
    /// implementations read the same bytes differently, which is a bug in one of
    /// them and must be investigated, not averaged away.
    pub cross_check_failures: u64,
    /// The field that disagreed most recently, if any ever has.
    pub last_mismatch: Option<&'static str>,
}

impl TelemetryState {
    /// Battery figures, merged from `BATTERY_STATUS` and `SYS_STATUS`.
    ///
    /// Both messages carry battery data and which one is populated depends on
    /// the autopilot and its configuration. `BATTERY_STATUS` is the dedicated
    /// source and wins per field, but a field it leaves blank falls back to
    /// `SYS_STATUS` rather than being displayed as unknown. Raw cells are merged
    /// rather than whole messages, because a vehicle can legitimately report
    /// cell voltages in one message and the percentage in the other.
    pub fn battery_view(&self) -> Option<BatteryView> {
        let dedicated = self.battery.as_ref().map(|stamped| &stamped.value);
        let sys = self.sys_status.as_ref().map(|stamped| &stamped.value);
        if dedicated.is_none() && sys.is_none() {
            return None;
        }
        Some(BatteryView {
            voltage_v: dedicated
                .and_then(|battery| battery.voltage_v)
                .or_else(|| sys.and_then(|status| status.voltage_v)),
            current_a: dedicated
                .and_then(|battery| battery.current_a)
                .or_else(|| sys.and_then(|status| status.current_a)),
            remaining_pct: dedicated
                .and_then(|battery| battery.remaining_pct)
                .or_else(|| sys.and_then(|status| status.remaining_pct)),
        })
    }

    /// Age in seconds of the most recently updated message.
    ///
    /// Returns `None` when nothing has arrived yet, which is different from
    /// "arrived zero seconds ago" and must be displayed differently.
    pub fn newest_age(&self, now: SystemTime) -> Option<Duration> {
        let stamps = [
            self.heartbeat.as_ref().map(|s| s.at),
            self.attitude.as_ref().map(|s| s.at),
            self.gps.as_ref().map(|s| s.at),
            self.global_position.as_ref().map(|s| s.at),
            self.vfr_hud.as_ref().map(|s| s.at),
            self.battery.as_ref().map(|s| s.at),
            self.sys_status.as_ref().map(|s| s.at),
        ];
        stamps
            .into_iter()
            .flatten()
            .max()
            .map(|at| now.duration_since(at).unwrap_or_default())
    }
}

/// One receive session: link counters plus decoded flight state.
#[derive(Debug, Default, Clone)]
pub struct Session {
    /// Transport-level counters.
    pub link: LinkStats,
    /// Decoded telemetry.
    pub telemetry: TelemetryState,
    /// Active Phase 6 alerts and the thresholds that produced them.
    pub alerts: AlertState,
}

/// Width of the text snapshot, in characters.
///
/// One constant keeps the box aligned no matter which fields are present; a
/// hand-counted rule would drift the first time a value got longer.
const SNAPSHOT_WIDTH: usize = 80;

impl Session {
    /// Render the session as a plain text block.
    ///
    /// Missing messages show `--` rather than a zero or a stale value. A zero
    /// would be indistinguishable from a genuine reading of zero, which on a
    /// battery gauge is dangerously misleading.
    pub fn snapshot(&self, now: SystemTime) -> String {
        let telemetry = &self.telemetry;
        let mut out = border("MavScope");

        match &telemetry.heartbeat {
            Some(stamped) => {
                let beat = &stamped.value;
                out.push_str(&format!(
                    "| vehicle   {} {}\n",
                    beat.autopilot, beat.vehicle_type
                ));
                out.push_str(&format!(
                    "| mode      {}   armed {}\n",
                    beat.mode,
                    if beat.armed { "YES" } else { "no" }
                ));
                out.push_str(&format!("| status    {}\n", beat.system_status));
            }
            None => out.push_str("| vehicle   --\n| mode      --\n| status    --\n"),
        }

        match &telemetry.attitude {
            Some(stamped) => {
                let att = &stamped.value;
                out.push_str(&format!(
                    "| attitude  roll {:+6.1}  pitch {:+6.1}  yaw {:6.1} deg\n",
                    att.roll_deg, att.pitch_deg, att.yaw_deg
                ));
            }
            None => out.push_str("| attitude  --\n"),
        }

        match &telemetry.gps {
            Some(stamped) => {
                let gps = &stamped.value;
                out.push_str(&format!(
                    "| gps       {}  sats {:>2}  hdop {}\n",
                    gps.fix,
                    gps.satellites,
                    number(gps.hdop, 1)
                ));
            }
            None => out.push_str("| gps       --\n"),
        }

        match &telemetry.global_position {
            Some(stamped) => {
                let pos = &stamped.value;
                out.push_str(&format!(
                    "| position  {:.6}, {:.6}  alt {:.1} m  rel {:.1} m  hdg {}\n",
                    pos.lat_deg,
                    pos.lon_deg,
                    pos.alt_m,
                    pos.relative_alt_m,
                    number(pos.heading_deg, 1)
                ));
            }
            None => out.push_str("| position  --\n"),
        }

        match &telemetry.vfr_hud {
            Some(stamped) => {
                let hud = &stamped.value;
                out.push_str(&format!(
                    "| airspeed  {:.1} m/s  ground {:.1} m/s  climb {:+.1} m/s  thr {:.0} %\n",
                    hud.airspeed_ms, hud.groundspeed_ms, hud.climb_ms, hud.throttle_pct
                ));
            }
            None => out.push_str("| airspeed  --\n"),
        }

        match telemetry.battery_view() {
            Some(battery) => out.push_str(&format!(
                "| battery   {} V  {} A  {}\n",
                number(battery.voltage_v, 1),
                number(battery.current_a, 1),
                match battery.remaining_pct {
                    Some(pct) => format!("{pct:.0} %"),
                    None => "--".to_string(),
                }
            )),
            None => out.push_str("| battery   --\n"),
        }

        if self.alerts.active.is_empty() {
            out.push_str("| alerts    none\n");
        } else {
            // One line per alert: joining them would sooner or later overflow
            // the box width, and a clipped alert is worse than a second line.
            for alert in &self.alerts.active {
                out.push_str(&format!(
                    "| alert     {:<12} {}\n",
                    alert.kind.label(),
                    alert.detail
                ));
            }
        }

        let age = match telemetry.newest_age(now) {
            Some(age) => format!("{:.1} s", age.as_secs_f64()),
            None => "--".to_string(),
        };
        out.push_str(&format!(
            "| messages  {} decoded  ({} other)\n",
            telemetry.counts.tracked_total(),
            telemetry.counts.other
        ));
        // A visible, non-zero check count is the point of the hand-written
        // parser: it turns "I trust the library" into a number you can watch.
        out.push_str(&format!(
            "| verify    {} hand-parsed frames checked  ({} mismatches)\n",
            telemetry.cross_checks, telemetry.cross_check_failures
        ));
        if let Some(field) = telemetry.last_mismatch {
            out.push_str(&format!("| mismatch  {field} (hand parser vs crate)\n"));
        }
        out.push_str(&format!(
            "| link      {} frames  {} crc errors  {} decode errors  {} unknown  newest {age}\n",
            self.link.frames,
            self.link.crc_errors,
            self.link.decode_errors,
            self.link.unknown_msgid
        ));
        out.push_str(&closing_border());
        out
    }
}

/// Top border with a label, padded to the snapshot width.
fn border(label: &str) -> String {
    let mut line = format!("+-- {label} ");
    let used = line.chars().count();
    line.push_str(&"-".repeat(SNAPSHOT_WIDTH.saturating_sub(used)));
    line.push('\n');
    line
}

/// Bottom border, padded to the snapshot width.
fn closing_border() -> String {
    let mut line = String::from("+");
    line.push_str(&"-".repeat(SNAPSHOT_WIDTH - 1));
    line.push('\n');
    line
}

/// Format an optional number, or `--` when the vehicle did not report it.
fn number(value: Option<f64>, decimals: usize) -> String {
    match value {
        Some(number) => format!("{number:.decimals$}"),
        None => "--".to_string(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn accounting_adds_up() {
        let stats = LinkStats {
            datagrams: 10,
            frames: 7,
            crc_errors: 1,
            unknown_msgid: 1,
            bad_magic: 1,
            bad_version: 0,
            truncated: 0,
            decode_errors: 2,
        };
        assert_eq!(stats.accounted_for(), stats.datagrams);
    }

    #[test]
    fn decode_errors_are_a_subset_of_frames() {
        // A frame that failed payload decoding was still a frame, so it must not
        // be added again by `accounted_for`.
        let stats = LinkStats {
            datagrams: 1,
            frames: 1,
            decode_errors: 1,
            ..LinkStats::default()
        };
        assert_eq!(stats.accounted_for(), 1);
    }

    #[test]
    fn empty_state_shows_placeholders_not_zeros() {
        let snapshot = Session::default().snapshot(SystemTime::now());
        assert!(snapshot.contains("| mode      --"));
        assert!(snapshot.contains("| battery   --"));
        assert!(snapshot.contains("| alerts    none"));
        assert!(snapshot.contains("newest --"));
        assert!(!snapshot.contains("+0.0"));
    }

    #[test]
    fn alert_lines_fit_in_the_snapshot_box() {
        use crate::alerts::{Alert, AlertKind};

        let mut session = Session::default();
        session.alerts.active = vec![
            Alert {
                kind: AlertKind::LowBattery,
                since: SystemTime::UNIX_EPOCH,
                detail: "battery 15 % (limit 20 %)".to_string(),
            },
            Alert {
                kind: AlertKind::GpsLoss,
                since: SystemTime::UNIX_EPOCH,
                detail: "2D_FIX with 3 sats (need 3D and 6)".to_string(),
            },
            Alert {
                kind: AlertKind::LinkSilence,
                since: SystemTime::UNIX_EPOCH,
                detail: "no telemetry for 12.3 s (limit 3 s)".to_string(),
            },
            Alert {
                kind: AlertKind::Geofence,
                since: SystemTime::UNIX_EPOCH,
                detail: "350 m from home (limit 200 m)".to_string(),
            },
        ];

        let snapshot = session.snapshot(SystemTime::now());
        assert!(snapshot.contains("| alert     LOW BATTERY"));
        for line in snapshot.lines() {
            assert!(
                line.chars().count() <= SNAPSHOT_WIDTH,
                "alert line is too wide: {line}"
            );
        }
    }

    #[test]
    fn snapshot_borders_match_their_body() {
        let snapshot = Session::default().snapshot(SystemTime::now());
        let widths: Vec<usize> = snapshot.lines().map(|line| line.chars().count()).collect();
        assert_eq!(widths.first(), Some(&SNAPSHOT_WIDTH), "top border width");
        assert_eq!(widths.last(), Some(&SNAPSHOT_WIDTH), "bottom border width");
        for (index, width) in widths.iter().enumerate() {
            assert!(
                *width <= SNAPSHOT_WIDTH,
                "line {index} is {width} characters, wider than the box"
            );
        }
    }

    #[test]
    fn battery_falls_back_field_by_field() {
        let mut telemetry = TelemetryState {
            sys_status: Some(Stamped::now(SysStatusState {
                load_pct: 10.0,
                voltage_v: Some(11.0),
                current_a: Some(5.0),
                remaining_pct: Some(50.0),
                comm_drop_pct: 0.0,
            })),
            ..TelemetryState::default()
        };
        let merged = telemetry
            .battery_view()
            .expect("sys_status alone is enough");
        assert_eq!(merged.voltage_v, Some(11.0));

        // The dedicated message reports cell voltages only; the percentage must
        // still come from SYS_STATUS rather than being shown as unknown.
        telemetry.battery = Some(Stamped::now(BatteryState {
            voltage_v: Some(12.4),
            current_a: None,
            remaining_pct: None,
        }));
        let merged = telemetry.battery_view().expect("merged view");
        assert_eq!(merged.voltage_v, Some(12.4), "dedicated voltage wins");
        assert_eq!(merged.current_a, Some(5.0), "missing current falls back");
        assert_eq!(
            merged.remaining_pct,
            Some(50.0),
            "missing charge falls back"
        );
    }

    #[test]
    fn no_battery_messages_means_no_battery_view() {
        assert_eq!(TelemetryState::default().battery_view(), None);
    }
}
