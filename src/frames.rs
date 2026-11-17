//! MAVLink v2 frame parsing - the envelope only.
//!
//! # The wire format
//!
//! A MAVLink v2 frame is a byte string with this exact layout. Every offset is
//! from the first byte of the frame:
//!
//! ```text
//! offset  size  field             meaning
//! ------  ----  ----------------  ------------------------------------------
//!      0     1  magic             0xFD marks the start of a v2 frame
//!      1     1  payload length    how many payload bytes follow (0..=255)
//!      2     1  incompat flags    features a reader MUST understand
//!      3     1  compat flags      features a reader MAY ignore
//!      4     1  sequence           wraps 0..255, lets a reader spot loss
//!      5     1  system id         which vehicle (1 = the autopilot)
//!      6     1  component id      which part of it (1 = autopilot, 200 = GCS)
//!   7..10     3  message id       24-bit little-endian: which message this is
//!  10..10+L   L  payload          L bytes, layout set by the message id
//! 10+L..12+L   2  checksum         CRC-16/MCRF4XX, little-endian
//! 12+L..25+L  13  signature        optional; present only if flags & 0x01
//! ```
//!
//! Three details are easy to get wrong and worth remembering:
//!
//! 1. **The magic byte is not checksummed.** The CRC starts at the length field
//!    (offset 1) and covers everything up to but not including the checksum.
//! 2. **The message id is 24-bit and little-endian.** It is *not* a single byte
//!    like it was in MAVLink v1. That is why a v2 parser and a v1 parser are
//!    genuinely different pieces of code.
//! 3. **The checksum mixes in a per-message constant.** Each message type has a
//!    published "CRC extra" byte (sometimes called `crc_extra`). Both ends XOR
//!    it into the CRC as a final step. Its purpose is to catch the case where a
//!    sender and receiver disagree about that message's field layout but happen
//!    to produce a valid CRC over the same bytes.
//!
//! # What this module does and does not do
//!
//! Phase 1 works on the *envelope*: validate the frame, extract the header
//! fields, verify the checksum, and hand back the payload as opaque bytes. It
//! does not interpret the payload - decoding `HEARTBEAT` and `GPS_RAW_INT`
//! field by field is Phase 3. Keeping those two concerns apart is deliberate:
//! the envelope is the same for every message, while payload layouts differ per
//! message type.

/// Start byte of a MAVLink v2 frame.
pub const MAGIC_V2: u8 = 0xFD;

/// Start byte of a MAVLink v1 frame. Recognised only so the receiver can report
/// it clearly instead of calling it "bad magic".
pub const MAGIC_V1: u8 = 0xFE;

/// Bytes before the payload: magic + length + flags + sequence + ids + msgid.
pub const HEADER_LEN: usize = 10;

/// Bytes of checksum that follow the payload.
pub const CHECKSUM_LEN: usize = 2;

/// Bytes of optional trailing signature (MAVLink 2 message signing).
pub const SIGNATURE_LEN: usize = 13;

/// Bit in `incompat_flags` that announces a trailing signature.
pub const SIGNATURE_FLAG: u8 = 0x01;

/// Per-message checksum seed ("CRC extra"), sourced from the official generated
/// MAVLink C headers (`c_library_v2`) rather than from memory.
///
/// The value depends on the message's field layout, so it changes only when the
/// layout changes. A message ID missing from this table cannot have its checksum
/// verified, and is reported as `UnknownMessageId` rather than silently accepted.
pub fn crc_extra(msgid: u32) -> Option<u8> {
    match msgid {
        0 => Some(50),    // HEARTBEAT
        1 => Some(124),   // SYS_STATUS
        24 => Some(24),   // GPS_RAW_INT
        30 => Some(39),   // ATTITUDE
        33 => Some(104),  // GLOBAL_POSITION_INT
        74 => Some(20),   // VFR_HUD
        147 => Some(154), // BATTERY_STATUS
        _ => None,
    }
}

/// Human-readable name for the message IDs this build understands.
pub fn message_name(msgid: u32) -> Option<&'static str> {
    match msgid {
        0 => Some("HEARTBEAT"),
        1 => Some("SYS_STATUS"),
        24 => Some("GPS_RAW_INT"),
        30 => Some("ATTITUDE"),
        33 => Some("GLOBAL_POSITION_INT"),
        74 => Some("VFR_HUD"),
        147 => Some("BATTERY_STATUS"),
        _ => None,
    }
}

/// One step of the CRC-16/MCRF4XX algorithm used by MAVLink.
///
/// This is the "painless" table-free form: fold the incoming byte into the low
/// half of the register, then apply the four shifts corresponding to the chosen
/// polynomial (0x1021, used reflected). It is intentionally byte-at-a-time so
/// the arithmetic is easy to follow.
pub fn crc_accumulate(byte: u8, crc: u16) -> u16 {
    let tmp = byte ^ (crc & 0x00FF) as u8;
    // `<<` on u8 discards the high bits, matching the C reference exactly.
    let tmp = tmp ^ (tmp << 4);
    let tmp = tmp as u16;
    (crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)
}

/// A frame that parsed and checksummed correctly.
///
/// The payload is borrowed from the receive buffer, so constructing this costs
/// no allocation. That matters when the link runs at a few hundred frames per
/// second.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ParsedFrame<'a> {
    /// Sequence number, wrapping 0..=255. Used to spot lost frames.
    pub seq: u8,
    /// System ID - which vehicle sent this.
    pub sysid: u8,
    /// Component ID - which part of the vehicle sent this.
    pub compid: u8,
    /// 24-bit message ID.
    pub msgid: u32,
    /// Incompatibility flags (the top two bits are reserved padding).
    pub incompat_flags: u8,
    /// Compatibility flags (safe to ignore).
    pub compat_flags: u8,
    /// Undecoded payload bytes, `payload_len` of them.
    pub payload: &'a [u8],
    /// Checksum as it appeared on the wire.
    pub checksum: u16,
    /// Total bytes this frame occupied, including magic and checksum.
    pub frame_len: usize,
    /// Whether a 13-byte signature follows the checksum.
    pub signed: bool,
}

/// Why a datagram could not be accepted as a valid frame.
///
/// These are values, not panics: a ground station must keep running when the
/// radio delivers rubbish.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FrameError {
    /// Fewer bytes than the frame layout requires.
    TooShort { len: usize },
    /// First byte was not a MAVLink start byte at all.
    BadMagic { byte: u8 },
    /// A MAVLink v1 start byte, which this phase does not decode.
    UnsupportedVersion { magic: u8 },
    /// Header was fine but this message ID has no published checksum seed here.
    UnknownMessageId { msgid: u32 },
    /// Checksum disagreed with the computed one - the bytes were corrupted.
    BadChecksum {
        msgid: u32,
        computed: u16,
        received: u16,
    },
}

impl std::fmt::Display for FrameError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            FrameError::TooShort { len } => write!(f, "truncated frame ({len} bytes)"),
            FrameError::BadMagic { byte } => {
                write!(f, "bad magic 0x{byte:02X} (expected 0x{MAGIC_V2:02X})")
            }
            FrameError::UnsupportedVersion { magic } => {
                write!(
                    f,
                    "MAVLink v1 framing 0x{magic:02X} is not decoded in this build"
                )
            }
            FrameError::UnknownMessageId { msgid } => {
                write!(f, "unknown message id {msgid} (checksum not verified)")
            }
            FrameError::BadChecksum {
                msgid,
                computed,
                received,
            } => write!(
                f,
                "checksum mismatch on msgid {msgid}: computed 0x{computed:04X}, \
                 received 0x{received:04X}"
            ),
        }
    }
}

impl std::error::Error for FrameError {}

/// Parse one MAVLink v2 frame from the start of `buf`.
///
/// On success the returned frame borrows from `buf`; on failure the error says
/// exactly which check failed so the receiver can count it in the right bucket.
pub fn parse_frame(buf: &[u8]) -> Result<ParsedFrame<'_>, FrameError> {
    let Some(&magic) = buf.first() else {
        return Err(FrameError::TooShort { len: 0 });
    };
    if magic == MAGIC_V1 {
        return Err(FrameError::UnsupportedVersion { magic });
    }
    if magic != MAGIC_V2 {
        return Err(FrameError::BadMagic { byte: magic });
    }

    // We need at least the header plus the checksum before anything else can be
    // believed. The declared payload length is not trusted until the frame is
    // known to be long enough to contain it.
    if buf.len() < HEADER_LEN + CHECKSUM_LEN {
        return Err(FrameError::TooShort { len: buf.len() });
    }

    let payload_len = buf[1] as usize;
    let incompat_flags = buf[2];
    let compat_flags = buf[3];
    let seq = buf[4];
    let sysid = buf[5];
    let compid = buf[6];

    // 24-bit little-endian message id: least significant byte first. Written
    // out explicitly rather than with `from_le_bytes` because the field is only
    // three bytes long.
    let msgid = u32::from(buf[7]) | (u32::from(buf[8]) << 8) | (u32::from(buf[9]) << 16);

    let signed = incompat_flags & SIGNATURE_FLAG != 0;
    let total_len =
        HEADER_LEN + payload_len + CHECKSUM_LEN + if signed { SIGNATURE_LEN } else { 0 };

    if buf.len() < total_len {
        return Err(FrameError::TooShort { len: buf.len() });
    }

    let payload = &buf[HEADER_LEN..HEADER_LEN + payload_len];
    let checksum_at = HEADER_LEN + payload_len;
    let checksum = u16::from_le_bytes([buf[checksum_at], buf[checksum_at + 1]]);

    // Without the per-message seed there is no way to verify the checksum, and
    // an unverifiable frame must not be reported as good data.
    let Some(extra) = crc_extra(msgid) else {
        return Err(FrameError::UnknownMessageId { msgid });
    };

    // The checksum covers every byte from the length field through the end of
    // the payload, then the message's CRC extra byte. The magic byte at offset
    // 0 is deliberately excluded.
    let mut crc: u16 = 0xFFFF;
    for &byte in &buf[1..checksum_at] {
        crc = crc_accumulate(byte, crc);
    }
    crc = crc_accumulate(extra, crc);

    if crc != checksum {
        return Err(FrameError::BadChecksum {
            msgid,
            computed: crc,
            received: checksum,
        });
    }

    Ok(ParsedFrame {
        seq,
        sysid,
        compid,
        msgid,
        incompat_flags,
        compat_flags,
        payload,
        checksum,
        frame_len: total_len,
        signed,
    })
}

/// Build a complete, checksum-valid MAVLink v2 frame.
///
/// Used by the mock sender so that development never depends on SITL being
/// installed. Returns `None` when the message ID has no known checksum seed or
/// the payload is too long to encode.
pub fn build_frame(seq: u8, sysid: u8, compid: u8, msgid: u32, payload: &[u8]) -> Option<Vec<u8>> {
    let extra = crc_extra(msgid)?;
    if payload.len() > u8::MAX as usize {
        return None;
    }

    let mut frame = Vec::with_capacity(HEADER_LEN + payload.len() + CHECKSUM_LEN);
    frame.push(MAGIC_V2);
    frame.push(payload.len() as u8);
    frame.push(0); // incompat flags
    frame.push(0); // compat flags
    frame.push(seq);
    frame.push(sysid);
    frame.push(compid);
    // 24-bit little-endian message id.
    frame.push((msgid & 0xFF) as u8);
    frame.push(((msgid >> 8) & 0xFF) as u8);
    frame.push(((msgid >> 16) & 0xFF) as u8);
    frame.extend_from_slice(payload);

    let mut crc: u16 = 0xFFFF;
    for &byte in &frame[1..] {
        crc = crc_accumulate(byte, crc);
    }
    crc = crc_accumulate(extra, crc);
    frame.extend_from_slice(&crc.to_le_bytes());

    Some(frame)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Anchor the checksum implementation to the published catalogue value.
    ///
    /// CRC-16/MCRF4XX is defined in the CRC catalogue with
    /// `poly=0x1021 init=0xFFFF refin=true refout=true xorout=0x0000` and a
    /// check value of `0x6F91` for the ASCII string "123456789". If this test
    /// passes, the arithmetic matches every other conforming implementation -
    /// including ArduPilot's - rather than merely being self-consistent.
    #[test]
    fn crc_matches_known_check_value() {
        let mut crc: u16 = 0xFFFF;
        for byte in b"123456789" {
            crc = crc_accumulate(*byte, crc);
        }
        assert_eq!(crc, 0x6F91);
    }

    /// A HEARTBEAT frame produced independently from the documented algorithm:
    /// seq 42, system 1, component 1, nine zero payload bytes, checksum 0x842D.
    fn heartbeat_fixture() -> Vec<u8> {
        vec![
            0xFD, 0x09, 0x00, 0x00, 0x2A, 0x01, 0x01, 0x00, 0x00, 0x00, // header
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // payload
            0x2D, 0x84, // checksum 0x842D, little-endian
        ]
    }

    #[test]
    fn parses_a_known_heartbeat_frame() {
        let bytes = heartbeat_fixture();
        let frame = parse_frame(&bytes).expect("fixture must parse");
        assert_eq!(frame.msgid, 0);
        assert_eq!(frame.seq, 42);
        assert_eq!(frame.sysid, 1);
        assert_eq!(frame.compid, 1);
        assert_eq!(frame.payload.len(), 9);
        assert_eq!(frame.checksum, 0x842D);
        assert_eq!(frame.frame_len, 21);
        assert!(!frame.signed);
    }

    #[test]
    fn rejects_bad_magic() {
        let mut bytes = heartbeat_fixture();
        bytes[0] = 0x00;
        assert_eq!(
            parse_frame(&bytes),
            Err(FrameError::BadMagic { byte: 0x00 })
        );
    }

    #[test]
    fn reports_v1_framing_distinctly() {
        let mut bytes = heartbeat_fixture();
        bytes[0] = MAGIC_V1;
        assert_eq!(
            parse_frame(&bytes),
            Err(FrameError::UnsupportedVersion { magic: MAGIC_V1 })
        );
    }

    #[test]
    fn rejects_empty_input() {
        assert_eq!(parse_frame(&[]), Err(FrameError::TooShort { len: 0 }));
    }

    #[test]
    fn rejects_truncated_frame() {
        let bytes = heartbeat_fixture();
        let cut = &bytes[..bytes.len() - 3];
        assert_eq!(
            parse_frame(cut),
            Err(FrameError::TooShort { len: cut.len() })
        );
    }

    #[test]
    fn detects_a_corrupted_payload_byte() {
        let mut bytes = heartbeat_fixture();
        bytes[12] ^= 0xFF;
        match parse_frame(&bytes) {
            Err(FrameError::BadChecksum { msgid, .. }) => assert_eq!(msgid, 0),
            other => panic!("expected a checksum failure, got {other:?}"),
        }
    }

    #[test]
    fn unknown_message_id_is_not_silently_accepted() {
        // A structurally valid frame for message id 9999, which has no known
        // checksum seed in this build.
        let bytes = [
            0xFD, 0x02, 0x00, 0x00, 0x07, 0x01, 0x01, 0x0F, 0x27, 0x00, 0x00, 0x00, 0x00, 0x00,
        ];
        assert_eq!(
            parse_frame(&bytes),
            Err(FrameError::UnknownMessageId { msgid: 9999 })
        );
    }

    #[test]
    fn build_then_parse_roundtrips_for_every_known_message() {
        for msgid in [0u32, 1, 24, 30, 33, 74, 147] {
            let payload = vec![0x5Au8; 8];
            let raw = build_frame(9, 3, 7, msgid, &payload).expect("known message id");
            let frame = parse_frame(&raw).expect("self-built frame must parse");
            assert_eq!(frame.msgid, msgid);
            assert_eq!(frame.seq, 9);
            assert_eq!(frame.sysid, 3);
            assert_eq!(frame.compid, 7);
            assert_eq!(frame.payload, &payload[..]);
            assert_eq!(frame.frame_len, raw.len());
        }
    }

    #[test]
    fn build_refuses_unknown_message_id() {
        assert!(build_frame(0, 1, 1, 4242, &[0u8; 4]).is_none());
    }

    #[test]
    fn byte_flip_anywhere_in_the_frame_is_detected() {
        // Walk every byte except the magic (which is not checksummed) and
        // confirm the checksum catches each single-bit change in the body.
        let original = build_frame(1, 1, 1, 30, &[0x11u8; 28]).unwrap();
        for (index, byte) in original.iter().enumerate().skip(1) {
            let mut broken = original.clone();
            broken[index] = byte ^ 0x01;
            assert!(
                parse_frame(&broken).is_err(),
                "corruption at byte {index} went undetected"
            );
        }
    }
}
