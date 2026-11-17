# AGENTS.md

Condensed working agreement for **MavScope**. Read this before touching the
repository. The owner writes no Rust; the agent implements, the owner reviews,
runs and explains.

## Project

A Rust ground station for MAVLink v2 telemetry from an ArduPilot SITL drone:
decode frames, show live flight state in a terminal dashboard, log and replay.
Binary crate `mavscope`, Rust edition 2021, stable toolchain, `tokio` for async.

## Non-negotiable rules

1. **One phase at a time.** At the end of a phase run `cargo build`,
   `cargo test`, `cargo clippy --all-targets -- -D warnings`, update
   `WALKTHROUGH.md`, commit, then **stop** and report. Never begin the next
   phase unprompted.
2. **No placeholders.** No stubs, `todo!()`, `unimplemented!()` or TODO markers
   in a delivered phase. If a claim is made, it must run.
3. **Ask before adding a dependency.** Prefer few, well-known crates. Approved
   or pending dependencies are listed below and must be kept current.
4. **Never invent MAVLink.** Field layouts and message IDs come from the official
   common dialect (`common.xml`). Hand-parsed messages get a comment citing
   message ID, field order and the CRC extra value.
5. **Code teaches.** Doc comments on every public item. Plain-language comments
   on every protocol decision (frame layout, checksum scope, sequence handling).
   No clever one-liners without a comment. The owner must be able to explain any
   line in an interview.
6. **Small reviewable diffs.** One phase, one commit, clear message.
7. **Adapt to the OS.** Detect the platform and give commands that work on it.
   Do not assume Linux.
8. **Never fake success.** If SITL will not install, say so, use the documented
   mock-sender fallback, and report the limitation plainly.
9. **`WALKTHROUGH.md` is a deliverable.** Every phase appends a section: what was
   built and why, key concepts, how to run and demo it, and 3-5 likely interview
   questions with short answers.

## Architecture (fixed interfaces)

| File | Responsibility | Phase |
| --- | --- | --- |
| `src/main.rs` | CLI dispatch (`clap`): `live`, `replay`, `mock`, `--hexdump`, `--port` | 0-1 |
| `src/link.rs` | UDP bind and receive loop, reconnect behaviour | 1 |
| `src/frames.rs` | Hand-rolled MAVLink v2 frame parsing and CRC | 3 |
| `src/messages.rs` | Decoded message types | 2 |
| `src/state.rs` | `TelemetryState`, per-type counters, link stats | 2 |
| `src/log.rs` | JSONL logging and replay reading | 5 |
| `src/ui.rs` | `ratatui` + `crossterm` dashboard | 4 |
| `tests/` | Parser vectors from real captures; end-to-end mock run | 3+ |

## Phases

- **0 Scaffold** - crate, `.gitignore`, README, AGENTS.md, version banner. Done.
- **1 UDP listener + raw frames** - bind 14550, per-packet summary, `--hexdump`,
  packet and CRC-error counters, mock sender.
- **2 Decode core messages** - `mavlink` crate into `TelemetryState`, one-second
  text snapshot.
- **3 Hand-rolled parser** - byte-level v2 parser, CRC-16/MCRF4XX with CRC extra,
  `HEARTBEAT` and `GPS_RAW_INT` decoded manually, byte-vector fixtures.
- **4 TUI dashboard** - ~5 Hz refresh, artificial horizon, `q` quits, `--` for
  missing data.
- **5 Logging + replay** - JSONL with wall-clock stamps, replay at original rate
  with `--speed Nx`.
- **6 Stretch** - low battery, GPS loss, link silence, geofence radius.

## Dependencies

Phase 0 uses none. Proposed set, awaiting owner approval:

| Crate | Purpose | Phase |
| --- | --- | --- |
| `clap` (derive) | CLI parsing | 1 |
| `tokio` | async UDP receive loop | 1 |
| `mavlink` | official dialect definitions and decoding | 2 |
| `serde`, `serde_json` | JSONL logging | 3-5 |
| `ratatui`, `crossterm` | terminal dashboard | 4 |
| `anyhow` or `thiserror` | error context | 1 |

Add nothing outside this table without asking first.

## Environment notes

- Windows 11, PowerShell, `x86_64-pc-windows-msvc`, Rust 1.98.1, git, Docker CLI
  installed but daemon stopped, `pymavlink` absent.
- Because of that, Phases 1-5 are developed against the mock sender; SITL is
  verified opportunistically and any gap is reported, not papered over.
- Windows has no `--network host` for Docker, so SITL ports must be published
  with `-p 14550:14550/udp`.

## Verification command

```powershell
cargo build; cargo test; cargo clippy --all-targets -- -D warnings
```

A phase is not done until all three are clean.
