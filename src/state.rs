//! Running counters for a receive session.
//!
//! Phase 1 only needs link-level numbers. Phase 2 adds the decoded flight state
//! (`TelemetryState`) alongside these, which is why the file is called `state`
//! rather than `stats`.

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
}

impl LinkStats {
    /// Total datagrams that produced a frame or a classified error.
    pub fn accounted_for(&self) -> u64 {
        self.frames + self.crc_errors + self.unknown_msgid + self.bad_magic + self.bad_version
            + self.truncated
    }

    /// One-line progress summary, printed periodically during a long capture.
    pub fn ticker(&self) -> String {
        format!(
            "packets={} ok={} crc_err={} unknown={} bad_magic={} bad_ver={} trunc={}",
            self.datagrams,
            self.frames,
            self.crc_errors,
            self.unknown_msgid,
            self.bad_magic,
            self.bad_version,
            self.truncated
        )
    }
}

#[cfg(test)]
mod tests {
    use super::LinkStats;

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
        };
        assert_eq!(stats.accounted_for(), stats.datagrams);
    }
}
