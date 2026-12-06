//! Phase 6 alert rules: low battery, GPS loss, link silence and geofence.
//!
//! # Why alerts live in the library
//!
//! The terminal, the dashboard and replay all need the same judgement about
//! what "low battery" or "outside the fence" means. Putting the rules here, on
//! the shared [`Session`], means one implementation decides and every front end
//! merely displays it - the same argument that keeps one decoder in the
//! repository. A dashboard that computed its own thresholds would eventually
//! disagree with the terminal, and the operator would have to decide which one
//! to believe.
//!
//! # Missing data is not an alert
//!
//! Every rule requires the value it judges to be present. No battery message
//! means no battery alert - not "0 % battery". That is the same
//! `Option`-instead-of-zero rule the decoder follows everywhere: an alert that
//! fires because a sensor is absent would train the operator to ignore alerts.
//! The one exception is link silence, which is by definition about the absence
//! of traffic - but even it stays quiet until the first message has arrived, so
//! a receiver that was never fed does not start screaming.
//!
//! # Alerts are conditions, not events
//!
//! The active list is recomputed on every evaluation: a condition that clears
//! disappears, and one that persists keeps its original `since` timestamp. The
//! engine returns the kinds that were *newly* raised so a caller can print an
//! event line exactly once instead of every second.

use std::time::{Duration, SystemTime};

use crate::state::{Session, TelemetryState};

/// Thresholds for the Phase 6 alerts.
///
/// Defaults are deliberately conservative: a 20 % battery warning leaves time
/// to land, three seconds of silence is longer than the slowest ArduPilot
/// stream interval, and the geofence is off unless the operator gives it a
/// radius - no rule guesses where the fence should be.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AlertConfig {
    /// Warn when the remaining charge is at or below this percentage.
    pub battery_low_pct: f64,
    /// Warn when fewer satellites than this are used, or the fix is below 3D.
    pub gps_min_sats: u8,
    /// Warn when no telemetry has arrived for longer than this.
    pub link_silence: Duration,
    /// Warn when the vehicle is farther than this from its first fix.
    ///
    /// `None` disables the geofence. The launch point is the first position
    /// seen in the session, which for a replay is the first position in the log.
    pub geofence_radius_m: Option<f64>,
}

impl Default for AlertConfig {
    fn default() -> Self {
        Self {
            battery_low_pct: 20.0,
            gps_min_sats: 6,
            link_silence: Duration::from_secs(3),
            geofence_radius_m: None,
        }
    }
}

/// The four conditions this build can raise.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AlertKind {
    /// Remaining battery charge is at or below the configured limit.
    LowBattery,
    /// The GPS fix is worse than 3D or uses too few satellites.
    GpsLoss,
    /// No telemetry has arrived for longer than the configured limit.
    LinkSilence,
    /// The vehicle is outside the configured radius from its launch point.
    Geofence,
}

impl AlertKind {
    /// Every kind, in display order.
    pub const ALL: [AlertKind; 4] = [
        AlertKind::LowBattery,
        AlertKind::GpsLoss,
        AlertKind::LinkSilence,
        AlertKind::Geofence,
    ];

    /// Short human-readable name, e.g. `LOW BATTERY`.
    pub fn label(self) -> &'static str {
        match self {
            AlertKind::LowBattery => "LOW BATTERY",
            AlertKind::GpsLoss => "GPS LOSS",
            AlertKind::LinkSilence => "LINK SILENCE",
            AlertKind::Geofence => "GEOFENCE",
        }
    }

    /// Stable identifier for the window, e.g. `lowBattery`.
    ///
    /// The display label may be reworded; this is what JavaScript matches on.
    pub fn id(self) -> &'static str {
        match self {
            AlertKind::LowBattery => "lowBattery",
            AlertKind::GpsLoss => "gpsLoss",
            AlertKind::LinkSilence => "linkSilence",
            AlertKind::Geofence => "geofence",
        }
    }
}

/// One condition that is currently true.
#[derive(Debug, Clone, PartialEq)]
pub struct Alert {
    /// Which rule fired.
    pub kind: AlertKind,
    /// When the condition first became true, kept while it stays true.
    pub since: SystemTime,
    /// The measured value and the limit, e.g. `battery 15 % (limit 20 %)`.
    pub detail: String,
}

/// Alerts currently active, plus the thresholds that produced them.
///
/// The config travels with the state so a consumer (the window, the snapshot)
/// can render "3 s" or "20 %" without being handed a second settings object.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct AlertState {
    /// Thresholds used for the latest evaluation.
    pub config: AlertConfig,
    /// Active alerts, in [`AlertKind::ALL`] order.
    pub active: Vec<Alert>,
}

impl AlertState {
    /// The active alert of one kind, if any.
    pub fn get(&self, kind: AlertKind) -> Option<&Alert> {
        self.active.iter().find(|alert| alert.kind == kind)
    }

    /// Whether one kind is currently active.
    pub fn is_active(&self, kind: AlertKind) -> bool {
        self.get(kind).is_some()
    }
}

/// Evaluates the rules and remembers the launch point.
///
/// One engine per session: `home` must survive across evaluations, which is why
/// it is a field rather than a local. It is deliberately not part of
/// [`Session`]: the home point is derived from the stream, while the active
/// alerts are the report.
#[derive(Debug, Default)]
pub struct AlertEngine {
    /// First position seen, the reference for the geofence.
    home: Option<(f64, f64)>,
}

impl AlertEngine {
    /// A fresh engine with no launch point yet.
    pub fn new() -> Self {
        Self::default()
    }

    /// The launch point, once a position has been seen.
    pub fn home(&self) -> Option<(f64, f64)> {
        self.home
    }

    /// Evaluate every rule against `session`.
    ///
    /// `link_age` is the time since the last telemetry, supplied by the caller
    /// because only the caller knows what "now" means: the wall clock in a live
    /// run, or the gap between log records during replay. `None` means no
    /// message has arrived yet, so link silence cannot be judged.
    ///
    /// `now` stamps newly raised alerts. It is the log timestamp during replay,
    /// so `since` stays meaningful offline.
    ///
    /// Returns the kinds that became active in this evaluation, in
    /// [`AlertKind::ALL`] order.
    pub fn evaluate(
        &mut self,
        session: &mut Session,
        link_age: Option<Duration>,
        now: SystemTime,
    ) -> Vec<AlertKind> {
        let config = session.alerts.config;

        // The first fix is the launch point. For a live flight that is where
        // the vehicle took off; for a replay it is wherever the log begins, so a
        // capture that starts already outside the fence cannot retroactively
        // alarm - there is no earlier point to compare against.
        if self.home.is_none() {
            self.home = position_of(&session.telemetry);
        }

        let mut conditions: Vec<(AlertKind, String)> = Vec::new();

        if let Some(pct) = session
            .telemetry
            .battery_view()
            .and_then(|battery| battery.remaining_pct)
        {
            if pct <= config.battery_low_pct {
                conditions.push((
                    AlertKind::LowBattery,
                    format!("battery {pct:.0} % (limit {:.0} %)", config.battery_low_pct),
                ));
            }
        }

        if let Some(gps) = session.telemetry.gps.as_ref().map(|stamped| &stamped.value) {
            if gps.fix_raw < 3 || gps.satellites < config.gps_min_sats {
                conditions.push((
                    AlertKind::GpsLoss,
                    format!(
                        "{} with {} sats (need 3D and {})",
                        gps.fix, gps.satellites, config.gps_min_sats
                    ),
                ));
            }
        }

        if let Some(age) = link_age {
            if age > config.link_silence {
                conditions.push((
                    AlertKind::LinkSilence,
                    format!(
                        "no telemetry for {:.1} s (limit {:.0} s)",
                        age.as_secs_f64(),
                        config.link_silence.as_secs_f64()
                    ),
                ));
            }
        }

        if let (Some(radius), Some(home), Some(here)) = (
            config.geofence_radius_m,
            self.home,
            position_of(&session.telemetry),
        ) {
            let distance = distance_m(home, here);
            if distance > radius {
                conditions.push((
                    AlertKind::Geofence,
                    format!("{distance:.0} m from home (limit {radius:.0} m)"),
                ));
            }
        }

        // Rebuild the list from scratch: a condition that stopped being true
        // must disappear, and one that stayed true must keep its original
        // `since` so the display can say how long it has been up.
        let mut raised = Vec::new();
        let mut active = Vec::with_capacity(conditions.len());
        for (kind, detail) in conditions {
            let since = match session.alerts.get(kind) {
                Some(existing) => existing.since,
                None => {
                    raised.push(kind);
                    now
                }
            };
            active.push(Alert {
                kind,
                since,
                detail,
            });
        }
        session.alerts.active = active;
        raised
    }
}

/// Latitude/longitude of the best position estimate, fused first.
///
/// The fused `GLOBAL_POSITION_INT` is preferred over raw GPS for the same
/// reason the dashboard prefers it: it is the autopilot's own estimate, already
/// corrected, while the GPS is one sensor's view.
fn position_of(telemetry: &TelemetryState) -> Option<(f64, f64)> {
    telemetry
        .global_position
        .as_ref()
        .map(|stamped| (stamped.value.lat_deg, stamped.value.lon_deg))
        .or_else(|| {
            telemetry
                .gps
                .as_ref()
                .map(|stamped| (stamped.value.lat_deg, stamped.value.lon_deg))
        })
}

/// Great-circle distance between two coordinates, in metres.
///
/// Haversine on a spherical Earth. The error against the true ellipsoid is a
/// few tenths of a percent - irrelevant for "am I 200 m outside the fence",
/// and far cheaper than a geodesic solution.
fn distance_m(from: (f64, f64), to: (f64, f64)) -> f64 {
    /// Mean Earth radius in metres.
    const EARTH_RADIUS_M: f64 = 6_371_000.0;

    let lat1 = from.0.to_radians();
    let lat2 = to.0.to_radians();
    let delta_lat = lat2 - lat1;
    let delta_lon = (to.1 - from.1).to_radians();

    let h =
        (delta_lat / 2.0).sin().powi(2) + lat1.cos() * lat2.cos() * (delta_lon / 2.0).sin().powi(2);
    2.0 * EARTH_RADIUS_M * h.sqrt().asin()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::{BatteryState, GlobalPositionState, GpsState, Stamped};

    fn battery_session(pct: Option<f64>) -> Session {
        let mut session = Session::default();
        session.telemetry.battery = Some(Stamped::now(BatteryState {
            voltage_v: Some(12.0),
            current_a: None,
            remaining_pct: pct,
        }));
        session
    }

    fn gps_session(fix_raw: u8, satellites: u8) -> Session {
        let mut session = Session::default();
        session.telemetry.gps = Some(Stamped::now(GpsState {
            fix: "3D_FIX".to_string(),
            fix_raw,
            satellites,
            lat_deg: 12.9716,
            lon_deg: 77.5946,
            alt_m: 920.0,
            hdop: Some(1.2),
        }));
        session
    }

    fn position_session(lat: f64, lon: f64) -> Session {
        let mut session = Session::default();
        session.telemetry.global_position = Some(Stamped::now(GlobalPositionState {
            lat_deg: lat,
            lon_deg: lon,
            alt_m: 920.0,
            relative_alt_m: 12.0,
            heading_deg: Some(90.0),
        }));
        session
    }

    #[test]
    fn low_battery_raises_once_and_keeps_its_since_time() {
        let mut session = battery_session(Some(15.0));
        let mut engine = AlertEngine::new();

        let first = engine.evaluate(&mut session, None, SystemTime::UNIX_EPOCH);
        assert_eq!(first, vec![AlertKind::LowBattery]);
        let since = session
            .alerts
            .get(AlertKind::LowBattery)
            .expect("raised")
            .since;

        // Still low: no second "raised" event, and the original timestamp stays.
        let second = engine.evaluate(
            &mut session,
            None,
            SystemTime::UNIX_EPOCH + Duration::from_secs(30),
        );
        assert!(second.is_empty());
        assert_eq!(
            session
                .alerts
                .get(AlertKind::LowBattery)
                .expect("still raised")
                .since,
            since
        );
    }

    #[test]
    fn a_recovered_battery_clears_the_alert() {
        let mut session = battery_session(Some(15.0));
        let mut engine = AlertEngine::new();
        engine.evaluate(&mut session, None, SystemTime::UNIX_EPOCH);
        assert!(session.alerts.is_active(AlertKind::LowBattery));

        session.telemetry.battery = battery_session(Some(55.0)).telemetry.battery;
        engine.evaluate(&mut session, None, SystemTime::UNIX_EPOCH);
        assert!(!session.alerts.is_active(AlertKind::LowBattery));
    }

    #[test]
    fn an_unreported_battery_is_not_an_alert() {
        // Missing is not zero: no battery message must never look like 0 %.
        let mut session = battery_session(None);
        let mut engine = AlertEngine::new();
        let raised = engine.evaluate(&mut session, None, SystemTime::UNIX_EPOCH);
        assert!(raised.is_empty());
        assert!(session.alerts.active.is_empty());
    }

    #[test]
    fn gps_loss_is_a_bad_fix_or_too_few_satellites() {
        let mut engine = AlertEngine::new();

        let mut bad_fix = gps_session(2, 11);
        assert_eq!(
            engine.evaluate(&mut bad_fix, None, SystemTime::UNIX_EPOCH),
            vec![AlertKind::GpsLoss]
        );

        let mut few_sats = gps_session(3, 3);
        assert_eq!(
            engine.evaluate(&mut few_sats, None, SystemTime::UNIX_EPOCH),
            vec![AlertKind::GpsLoss]
        );

        let mut healthy = gps_session(3, 11);
        assert!(engine
            .evaluate(&mut healthy, None, SystemTime::UNIX_EPOCH)
            .is_empty());
    }

    #[test]
    fn link_silence_needs_a_known_age() {
        let mut session = Session::default();
        let mut engine = AlertEngine::new();

        // No message ever arrived: silence cannot be judged yet.
        assert!(engine
            .evaluate(&mut session, None, SystemTime::UNIX_EPOCH)
            .is_empty());

        // Five seconds of silence against a three-second limit.
        let raised = engine.evaluate(
            &mut session,
            Some(Duration::from_secs(5)),
            SystemTime::UNIX_EPOCH,
        );
        assert_eq!(raised, vec![AlertKind::LinkSilence]);
    }

    #[test]
    fn the_geofence_uses_the_first_fix_as_home() {
        let mut session = position_session(12.9716, 77.5946);
        session.alerts.config.geofence_radius_m = Some(50.0);
        let mut engine = AlertEngine::new();

        // First fix becomes home, so it is by definition inside.
        assert!(engine
            .evaluate(&mut session, None, SystemTime::UNIX_EPOCH)
            .is_empty());
        assert_eq!(engine.home(), Some((12.9716, 77.5946)));

        // ~111 m north: outside a 50 m fence.
        session.telemetry.global_position =
            position_session(12.9726, 77.5946).telemetry.global_position;
        assert_eq!(
            engine.evaluate(&mut session, None, SystemTime::UNIX_EPOCH),
            vec![AlertKind::Geofence]
        );

        // Back inside: the alert clears.
        session.telemetry.global_position =
            position_session(12.9717, 77.5946).telemetry.global_position;
        engine.evaluate(&mut session, None, SystemTime::UNIX_EPOCH);
        assert!(!session.alerts.is_active(AlertKind::Geofence));
    }

    #[test]
    fn one_degree_of_latitude_is_about_111_km() {
        let distance = distance_m((0.0, 0.0), (1.0, 0.0));
        assert!((distance - 111_194.9).abs() < 100.0, "got {distance} m");
    }

    #[test]
    fn missing_position_never_raises_the_geofence() {
        let mut session = Session::default();
        session.alerts.config.geofence_radius_m = Some(10.0);
        let mut engine = AlertEngine::new();
        assert!(engine
            .evaluate(&mut session, None, SystemTime::UNIX_EPOCH)
            .is_empty());
    }
}
