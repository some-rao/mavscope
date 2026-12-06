//! MavScope - MAVLink telemetry decoding for a terminal ground station.
//!
//! The real program is the `mavscope` binary, but all of the interesting logic
//! lives here in the library. That split exists for one practical reason:
//! Rust integration tests (the ones in `tests/`) can only link against a
//! library, never against a binary. Putting the decoder in a library is what
//! makes the end-to-end test - "run the mock sender, receive it, check the
//! counters" - possible at all.

pub mod alerts;
pub mod frames;
pub mod link;
pub mod log;
pub mod messages;
pub mod state;
