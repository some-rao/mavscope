//! JSONL logging and timed replay.
//!
//! # Why log the frame, not the decoded fields
//!
//! A log that stored "roll = 5.7 degrees" could only be replayed by a second
//! decoder that rebuilds [`Session`] from JSON - a parallel implementation that
//! would drift from the real one the first time a message field changed. This
//! module stores the complete MAVLink frame instead, so replay feeds the same
//! bytes through the same `frames` and `messages` parsers the live receiver
//! uses. The decoded fields in the record (`msgid`, `name`) exist only so a
//! human reading the log knows what the hex blob is; the frame is the source of
//! truth.
//!
//! # The record format
//!
//! One JSON object per line. JSONL is chosen over a single JSON array because
//! each line is independent: a truncated final line costs one record instead of
//! the whole file, and a writer can append without rewriting what came before.
//!
//! ```json
//! {"t_ms":1730000000123,"msgid":0,"name":"HEARTBEAT","frame":"fd0900..."}
//! ```
//!
//! `t_ms` is milliseconds since the Unix epoch - a wall-clock stamp, not a
//! monotonic counter, so a capture can be lined up against other systems' logs.
//! Replay uses the differences between consecutive stamps to reproduce the
//! original timing, divided by the requested speed.

use std::fs::File;
use std::io::{self, BufRead, BufReader, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use serde::{Deserialize, Serialize};

use crate::alerts::{AlertConfig, AlertEngine};
use crate::frames;
use crate::link::{self, LiveConfig};
use crate::state::Session;

/// One logged frame, as read back from a log file.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LogRecord {
    /// Wall-clock time of the capture, in milliseconds since the Unix epoch.
    pub at_ms: u64,
    /// Message ID recorded when the frame was logged.
    ///
    /// Informational only: [`LogRecord::frame`] is what replay decodes, and it
    /// carries its own message ID in the envelope.
    pub msgid: u32,
    /// Human-readable message name, e.g. `HEARTBEAT`.
    pub name: String,
    /// The complete MAVLink frame, envelope included.
    pub frame: Vec<u8>,
}

/// The on-disk shape of one line.
///
/// Kept separate from [`LogRecord`] so the public type can hold decoded bytes
/// while the file format stays exactly the documented JSON keys.
#[derive(Debug, Serialize, Deserialize)]
struct LogLine {
    /// Wall-clock milliseconds since the Unix epoch.
    t_ms: u64,
    /// Message ID, duplicated for human readers and for `jq` filters.
    msgid: u32,
    /// Message name, e.g. `HEARTBEAT`.
    name: String,
    /// Complete frame bytes, lowercase hex.
    frame: String,
}

/// Milliseconds since the Unix epoch.
///
/// A clock set before 1970 yields zero rather than an error: a timestamp is a
/// display and replay detail and must never be able to fail a capture.
fn epoch_ms(at: SystemTime) -> u64 {
    at.duration_since(UNIX_EPOCH)
        .map(|since| since.as_millis() as u64)
        .unwrap_or(0)
}

/// Lowercase hex, two characters per byte.
fn hex_encode(bytes: &[u8]) -> String {
    use std::fmt::Write as _;
    let mut out = String::with_capacity(bytes.len() * 2);
    for byte in bytes {
        // Writing into a String cannot fail; the result is discarded because
        // `fmt::Error` only exists to satisfy the `Write` trait signature.
        let _ = write!(out, "{byte:02x}");
    }
    out
}

/// Decode lowercase or uppercase hex back into bytes.
fn hex_decode(text: &str) -> Result<Vec<u8>, String> {
    if !text.len().is_multiple_of(2) {
        return Err(format!("odd number of hex digits ({})", text.len()));
    }
    let mut out = Vec::with_capacity(text.len() / 2);
    for pair in text.as_bytes().as_chunks::<2>().0 {
        let high = hex_digit(pair[0])?;
        let low = hex_digit(pair[1])?;
        out.push((high << 4) | low);
    }
    Ok(out)
}

/// Numeric value of one hex digit.
fn hex_digit(byte: u8) -> Result<u8, String> {
    match byte {
        b'0'..=b'9' => Ok(byte - b'0'),
        b'a'..=b'f' => Ok(byte - b'a' + 10),
        b'A'..=b'F' => Ok(byte - b'A' + 10),
        other => Err(format!("not a hex digit: {:?}", other as char)),
    }
}

/// Appends one JSON object per decoded frame.
#[derive(Debug)]
pub struct JsonlLogger {
    writer: BufWriter<File>,
}

impl JsonlLogger {
    /// Create (or truncate) the log file at `path`.
    pub fn create(path: &Path) -> io::Result<Self> {
        Ok(Self {
            writer: BufWriter::new(File::create(path)?),
        })
    }

    /// Write one record: the wall-clock time and the complete frame bytes.
    ///
    /// `msgid` is the frame's message ID. It is stored twice - as a number and
    /// inside the hex frame - on purpose: the number is what a human or `jq`
    /// filters on, and the frame is what replay decodes.
    pub fn write_frame(&mut self, at: SystemTime, msgid: u32, frame: &[u8]) -> io::Result<()> {
        let line = LogLine {
            t_ms: epoch_ms(at),
            msgid,
            name: frames::message_name(msgid).unwrap_or("UNKNOWN").to_string(),
            frame: hex_encode(frame),
        };
        let json = serde_json::to_string(&line).map_err(io::Error::other)?;
        self.writer.write_all(json.as_bytes())?;
        self.writer.write_all(b"\n")?;
        // Flush every record: a log still sitting in a buffer when Ctrl-C
        // arrives is a log that never existed. At telemetry rates one flush per
        // frame is cheap; losing the tail of a capture is not.
        self.writer.flush()
    }
}

/// A streaming reader over a JSONL log.
///
/// Yields one [`LogRecord`] per non-empty line, so a long capture is replayed
/// without loading the whole file into memory.
#[derive(Debug)]
pub struct LogReader {
    path: PathBuf,
    lines: io::Lines<BufReader<File>>,
    line_number: usize,
}

impl Iterator for LogReader {
    type Item = io::Result<LogRecord>;

    fn next(&mut self) -> Option<Self::Item> {
        loop {
            let line = match self.lines.next()? {
                Ok(line) => line,
                Err(err) => return Some(Err(err)),
            };
            self.line_number += 1;
            if line.trim().is_empty() {
                // Blank lines are harmless; a hand-edited file often ends with
                // one, and skipping them costs nothing.
                continue;
            }
            return Some(parse_record(&line).map_err(|err| {
                io::Error::new(
                    io::ErrorKind::InvalidData,
                    format!("{}:{}: {err}", self.path.display(), self.line_number),
                )
            }));
        }
    }
}

/// Open a JSONL log for streaming replay.
pub fn read_log(path: &Path) -> io::Result<LogReader> {
    let file = File::open(path)?;
    Ok(LogReader {
        path: path.to_path_buf(),
        lines: BufReader::new(file).lines(),
        line_number: 0,
    })
}

/// Parse one non-empty line into a [`LogRecord`].
fn parse_record(line: &str) -> Result<LogRecord, String> {
    let parsed: LogLine =
        serde_json::from_str(line).map_err(|err| format!("not a log record: {err}"))?;
    let frame = hex_decode(&parsed.frame)?;
    Ok(LogRecord {
        at_ms: parsed.t_ms,
        msgid: parsed.msgid,
        name: parsed.name,
        frame,
    })
}

/// Settings for [`run_replay`].
#[derive(Debug, Clone, Copy)]
pub struct ReplayConfig {
    /// Playback speed multiplier: `1.0` is the original rate, `0.0` (or any
    /// non-positive value) replays as fast as the decoder can go.
    pub speed: f64,
    /// Suppress the per-frame lines and alert events.
    pub quiet: bool,
    /// Alert thresholds. Replay judges them against the log's own timeline,
    /// so a recorded outage raises the same link-silence alert it would live.
    pub alerts: AlertConfig,
}

impl Default for ReplayConfig {
    fn default() -> Self {
        Self {
            speed: 1.0,
            quiet: false,
            alerts: AlertConfig::default(),
        }
    }
}

/// Replay a log through the same decoder as a live session.
///
/// Each record is fed to [`link::process_datagram`] as a one-frame datagram, so
/// replay exercises exactly the parsing, decoding and counting path the UDP
/// receiver does - there is no second decoder to drift. Waits between records
/// reproduce the logged wall-clock gaps divided by [`ReplayConfig::speed`].
pub async fn run_replay(path: &Path, cfg: ReplayConfig) -> io::Result<Session> {
    let mut session = Session::default();
    session.alerts.config = cfg.alerts;
    let mut alert_engine = AlertEngine::new();
    let live = LiveConfig {
        quiet: cfg.quiet,
        alerts: cfg.alerts,
        ..LiveConfig::default()
    };
    let mut previous: Option<u64> = None;

    for record in read_log(path)? {
        let record = record?;

        // Time since the previous record: both the wait to reproduce and the
        // link age to judge. `saturating_sub` treats an out-of-order
        // (hand-edited) log as "no wait" instead of a panic.
        let gap =
            previous.map(|previous| Duration::from_millis(record.at_ms.saturating_sub(previous)));
        if let Some(gap) = gap {
            if cfg.speed > 0.0 && !gap.is_zero() {
                let seconds = gap.as_secs_f64() / cfg.speed;
                tokio::time::sleep(Duration::from_secs_f64(seconds)).await;
            }
        }

        // One record is one frame, but the counter semantics stay the same as
        // live: a datagram was received, and `process_datagram` accounts for
        // what was inside it.
        session.link.datagrams += 1;
        link::process_datagram(&record.frame, &live, &mut session, None);

        // `gap` is how long the link was silent before this record, and the
        // record's stamp is "now" - so replay raises exactly the alerts the
        // live capture would have, on the log's own timeline.
        let at = UNIX_EPOCH + Duration::from_millis(record.at_ms);
        let raised = alert_engine.evaluate(&mut session, gap, at);
        if !cfg.quiet {
            link::print_alerts(&session, &raised);
        }

        previous = Some(record.at_ms);
    }

    Ok(session)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A unique path per test: tests run in parallel in one process, so the
    /// name, not just the process id, has to differ.
    fn temp_path(name: &str) -> PathBuf {
        std::env::temp_dir().join(format!("mavscope-log-{name}-{}.jsonl", std::process::id()))
    }

    #[test]
    fn hex_round_trips_and_rejects_bad_input() {
        let bytes = [0x00, 0x7F, 0xFD, 0xFF];
        let text = hex_encode(&bytes);
        assert_eq!(text, "007ffdff");
        assert_eq!(hex_decode(&text).expect("round trip"), bytes);

        assert!(hex_decode("abc").is_err(), "odd digit count");
        assert!(hex_decode("zz").is_err(), "not a hex digit");
    }

    #[test]
    fn a_written_record_reads_back_with_its_fields() {
        let path = temp_path("roundtrip");
        let raw = frames::build_frame(7, 1, 1, 0, &[0u8; 9]).expect("heartbeat frame");
        let at = UNIX_EPOCH + Duration::from_millis(1_700_000_000_123);

        {
            let mut logger = JsonlLogger::create(&path).expect("create log");
            logger.write_frame(at, 0, &raw).expect("write record");
        }

        let mut reader = read_log(&path).expect("open log");
        let record = reader.next().expect("one record").expect("valid record");
        assert!(reader.next().is_none(), "exactly one record");
        let _ = std::fs::remove_file(&path);

        assert_eq!(record.at_ms, 1_700_000_000_123);
        assert_eq!(record.msgid, 0);
        assert_eq!(record.name, "HEARTBEAT");
        assert_eq!(record.frame, raw);
    }

    #[test]
    fn blank_lines_are_skipped() {
        let path = temp_path("blank-lines");
        let raw = frames::build_frame(1, 1, 1, 0, &[0u8; 9]).expect("frame");
        {
            let mut logger = JsonlLogger::create(&path).expect("create log");
            logger
                .write_frame(UNIX_EPOCH, 0, &raw)
                .expect("write record");
        }
        // Append a blank line, as a hand-edited file often has.
        let mut text = std::fs::read_to_string(&path).expect("read log");
        text.push('\n');
        std::fs::write(&path, text).expect("append blank line");

        let records: Vec<_> = read_log(&path)
            .expect("open log")
            .collect::<io::Result<Vec<_>>>()
            .expect("blank lines are not records");
        let _ = std::fs::remove_file(&path);
        assert_eq!(records.len(), 1);
    }

    #[test]
    fn a_malformed_line_is_an_error_with_its_line_number() {
        let path = temp_path("malformed");
        std::fs::write(&path, "{\"t_ms\":1}\n").expect("write fixture");

        let mut reader = read_log(&path).expect("open log");
        let error = reader
            .next()
            .expect("one item")
            .expect_err("a truncated record must fail");
        let _ = std::fs::remove_file(&path);

        assert!(error.to_string().contains(":1:"), "{error}");
        assert!(error.to_string().contains("not a log record"), "{error}");
    }

    #[tokio::test]
    async fn replay_rebuilds_the_session_from_logged_frames() {
        let path = temp_path("replay-rebuild");
        let heartbeat = frames::build_frame(1, 1, 1, 0, &[0u8; 9]).expect("heartbeat");
        let attitude = frames::build_frame(2, 1, 1, 30, &[0u8; 28]).expect("attitude");

        {
            let mut logger = JsonlLogger::create(&path).expect("create log");
            logger
                .write_frame(UNIX_EPOCH + Duration::from_millis(100), 0, &heartbeat)
                .expect("write heartbeat");
            logger
                .write_frame(UNIX_EPOCH + Duration::from_millis(200), 30, &attitude)
                .expect("write attitude");
        }

        let session = run_replay(
            &path,
            ReplayConfig {
                speed: 0.0,
                quiet: true,
                ..ReplayConfig::default()
            },
        )
        .await
        .expect("replay must not fail");
        let _ = std::fs::remove_file(&path);

        assert_eq!(session.link.datagrams, 2);
        assert_eq!(session.link.frames, 2);
        assert_eq!(session.link.decode_errors, 0);
        assert_eq!(session.telemetry.counts.heartbeat, 1);
        assert_eq!(session.telemetry.counts.attitude, 1);
        assert!(session.telemetry.heartbeat.is_some());
        assert!(session.telemetry.attitude.is_some());
    }
}
