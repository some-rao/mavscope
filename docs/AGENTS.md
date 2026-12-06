# AGENTS.md

Condensed working agreement for **MavScope**. Read this before touching the
repository. The owner writes no Rust; the agent implements, the owner reviews,
runs and explains.

## Project

A Rust ground station for MAVLink v2 telemetry from an ArduPilot SITL drone:
decode frames, show live flight state in a desktop window (Tauri 2.0) or as a
plain-text terminal snapshot, log and replay. Library + binary crate `mavscope`,
Rust edition 2021, stable toolchain, `tokio` for async.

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
| `src/messages.rs` | Payload decoding into `TelemetryState` | 2 |
| `src/state.rs` | `TelemetryState`, per-type counters, link stats, `Session` | 2 |
| `src/log.rs` | JSONL logging and replay reading | 5 |
| `src/alerts.rs` | Alert rules, thresholds, geofence distance | 6 |
| `src-tauri/` | Tauri 2.0 desktop app: window, commands, event push | 4 |
| `tests/` | Parser vectors from real captures; end-to-end mock run | 3+ |

## Phases

- **0 Scaffold** - crate, `.gitignore`, README, AGENTS.md, version banner. **Done.**
- **1 UDP listener + raw frames** - bind 14550, per-packet summary, `--hexdump`,
  packet and CRC-error counters, mock sender. **Done.**
- **2 Decode core messages** - `mavlink` crate into `TelemetryState`, one-second
  text snapshot, `--snapshot` mode. **Done.**
- **3 Hand-rolled parser** - byte-level v2 parser, CRC-16/MCRF4XX with CRC extra,
  `HEARTBEAT` and `GPS_RAW_INT` decoded manually, byte-vector fixtures. **Done.**
- **4 Tauri desktop dashboard** - Tauri 2.0 window, artificial horizon, `--` for
  missing data, live values pushed from the receive loop, Start/Stop controls
  that release and rebind the port. The Phase 2 text snapshot stays as the
  headless mode. **Done.**
- **5 Logging + replay** - JSONL with wall-clock stamps, replay at original rate
  with `--speed Nx`. **Done.**
- **6 Stretch** - low battery, GPS loss, link silence, geofence radius.
  **Done.**

### Deliberate deviations from the original brief

Recorded so future sessions do not "fix" them by accident:

- **`src/lib.rs` exists alongside `src/main.rs`.** Integration tests in `tests/`
  can only link a library, not a binary. Without the lib target there is no
  end-to-end test of sender-feeds-receiver, which Phase 1 explicitly requires.
- **The frame envelope parser landed in Phase 1, not Phase 3.** Phase 1 cannot
  report a message ID or count checksum errors without it. Phase 3 extends it
  with payload decoding rather than writing it from scratch.
- **`--max-frames` / `--max-datagrams` added.** Bounds make scripted capture and
  deterministic tests possible; without them a corruption test would have to
  wait on a timeout.
- **Payload decoding landed in Phase 2, through the `mavlink` crate.** The
  original brief put payload decoding in Phase 3. Phase 2 now uses the crate for
  all seven tracked messages; Phase 3 adds a hand-written decoder for
  `HEARTBEAT` and `GPS_RAW_INT` as an *independent cross-check* on the crate,
  rather than as the only decoder. This keeps the "code teaches" goal (Phase 3
  shows the byte layout) without a transcription-heavy Phase 2.
- **`--snapshot` added to `live`.** The brief asks for a one-second text
  snapshot. Making it a flag, rather than the only output, keeps the per-frame
  mode from Phase 1 available for wire-level demos. The two are mutually
  exclusive: mixing them turns the dashboard into a scrolling log.
- **`LinkStats::decode_errors` is a subset of `frames`.** A frame can be
  structurally perfect and checksum-clean while its payload cannot be
  interpreted (the crate is strict about enum values). Such a frame is still a
  frame, so `accounted_for()` deliberately omits `decode_errors` and the
  datagram reconciliation invariant from Phase 1 still holds.
- **Phase 4 frontend is Tauri 2.0, not `ratatui`.** Changed at the owner's
  explicit request on 2026-11-17. Consequences to preserve: decoding stays in the
  library and the UI only consumes `Session`/`TelemetryState`; the Phase 2 text
  snapshot remains the headless mode and is not deleted; `src/ui.rs` and
  `ratatui`/`crossterm` are no longer planned. The Tauri app lives in
  `src-tauri/` and depends on the `mavscope` library by path, so there is still
  one decoder, not two.
- **Phase 4 frontend is static HTML with no npm.** The owner chose this on
  2026-11-17, superseding the earlier note that Tauri implies a Node toolchain.
  `withGlobalTauri: true` exposes the v2 API as `window.__TAURI__`; the page uses
  `core.invoke` and `event.listen` directly. Do not "modernise" this by adding
  Vite, React or `@tauri-apps/api` without asking: one `cargo build --workspace`
  must remain enough to build the whole app.
- **Workspace, not a standalone crate.** The root `Cargo.toml` declares
  `members = ["src-tauri"]`. Every verification command must use `--workspace`;
  a plain `cargo test` silently skips the app's three `view.rs` tests.
- **The window receives state through an observer, not a second decoder.**
  `link::open_live` binds the socket, `link::serve_with` runs the one receive
  loop and calls `on_update(&Session)` after every datagram. Terminal mode passes
  a no-op observer; the app passes one that throttles events to 50 ms and emits a
  `SessionView`. `LiveConfig.quiet` suppresses stdout **and** per-frame stderr;
  the CLI keeps both. The desktop binary is GUI-subsystem in debug builds too,
  so opening it never creates a console window.
- **Tauri window sizes are physical pixels.** CSS sizes are logical pixels, so
  on a scaled display a 1200px window is only ~740 CSS px wide. The config uses
  1800x1000 with compact and stacked CSS breakpoints, and the page scrolls as a
  last resort. Do not reduce the window size to "1200x700" to match the CSS;
  that is what clips the dashboard on Windows with 150-200% scaling.
- **Stopping the receiver aborts and awaits the task.** A bare `abort()` is not
  enough: the socket is only released once the task reaches an await point. The
  stop command awaits the handle so a restart on the same port cannot fail.
- **Unknown message ids are normal, not a fault to print.** An autopilot streams
  many message types outside the seven this decoder tracks. They are counted in
  `LinkStats::unknown_msgid` and shown in the window's status bar. Only the CLI
  prints `unknown message id N (checksum not verified)`; the app's `quiet` mode
  silences it so no console scrolls with diagnostics nobody is reading.
- **Phase 3 is a cross-check, not a replacement.** `messages::manual` decodes
  `HEARTBEAT` (id 0) and `GPS_RAW_INT` (id 24) from the raw payload bytes. The
  production path takes the **numeric** fields from that parser and only the
  **enumeration names** from the crate, then compares the two on every such
  frame (`TelemetryState::cross_checks` / `cross_check_failures`). Do not
  "simplify" this by deleting one implementation: the second one is the whole
  point of the phase, and the snapshot's `verify` line is the evidence. Do not
  move payload parsing into `frames.rs` either - that module stays envelope-only.
  `HEARTBEAT` compares only numeric fields (`custom_mode`, `base_mode.bits()`,
  `mavlink_version`), because `mavtype`/`autopilot`/`system_status` have no
  numeric accessor in the crate and adding `num-traits` was not worth it; those
  three bytes are pinned by the fixtures in `tests/parser_vectors.rs`.
- **The mock sender carries real values and is deterministic.** Its flight
  profile is a pure function of the lap number: lap zero is exactly the
  documented constants (so tests can assert them), later laps bank and climb (so
  a live demo moves). Nothing reads the wall clock.
- **The log stores whole frames, not decoded fields.** A record is
  `{t_ms, msgid, name, frame-hex}`; replay feeds `frame` back through
  `frames::parse_frame` and `messages::decode` via `link::process_datagram`. A
  decoded-fields log would need a second state-building path that drifts the
  first time a message changes. `msgid` and `name` are for humans, not replay.
- **A failed log write is reported and then logging stops; receiving
  continues.** A ground station must not stop showing telemetry because a disk
  filled. The error goes to stderr once and the logger is dropped.
- **The desktop app does not log.** `LiveConfig::log` is `None` there; logging
  and replay are terminal features in Phase 5, and the dashboard needs no
  change.
- **Alerts are conditions, not latched events.** The active list is recomputed
  on every evaluation; a cleared condition disappears, and a persisting one
  keeps its original `since`. The engine returns only newly raised kinds so a
  caller prints one event line, not one per second. Do not turn this into a
  latch without asking: an alert that stays up after the battery recovers is a
  false alarm the operator learns to ignore.
- **Missing data never raises an alert.** No battery message is not 0 %
  battery. Every rule requires its value to be present (`Option` semantics from
  Phase 2). Link silence is the one rule about absence, and even it stays quiet
  until the first message has arrived.
- **Link silence is judged by the clock, not by packets.** `serve_with` runs its
  one-second tick even without `--snapshot` so a silent link is still
  evaluated. The dashboard cannot receive that tick (the observer only fires on
  datagrams), so `SessionView` carries `linkSilenceMs` and `main.js` applies it
  to the age it already displays - one threshold owned by Rust, evaluated by
  whichever side owns a running clock.
- **The geofence reference is the first fix.** For a live flight that is the
  launch point; for a replay it is the start of the log. A capture that begins
  already outside the fence cannot retroactively alarm, and the mock (which
  does not move horizontally) cannot demonstrate the geofence - the unit tests
  and a moving capture do.
- **Replay judges alerts on the log's timeline.** The gap between records is
  the link age, and the record stamp is `now`, so battery/GPS/geofence/link
  alerts are reproducible offline with no drone and no wall-clock waiting.

## Dependencies

In use (approved by the owner):

| Crate | Version | Purpose | Phase |
| --- | --- | --- | --- |
| `clap` (derive) | 4.6 | CLI parsing | 1 |
| `tokio` | 1.54 | async UDP receive, timers, Ctrl-C | 1 |
| `mavlink` | 0.21 | official dialect definitions and payload decoding | 2 |
| `tauri`, `tauri-build` | 2 | desktop shell, IPC commands, event push | 4 |
| `serde` (derive) | 1 | JSON-serialisable `SessionView`; JSONL record struct | 4-5 |
| `serde_json` | 1 | JSONL logging and replay reading | 5 |

Tokio features are limited to `rt-multi-thread`, `macros`, `net`, `time`,
`signal`. `mavlink` is pinned to `default-features = false, features = ["std",
"dialect-common"]`: the defaults add the ardupilotmega dialect and the
TCP/serial/serde transports, none of which are used, and roughly triple the
build time. Add nothing outside this table without asking the owner first.

Planned but **deliberately not used**: `@tauri-apps/cli`, `@tauri-apps/api` and
any npm package. The frontend in `ui/` is static HTML/CSS/JS embedded by
`tauri-build`; `withGlobalTauri: true` exposes `window.__TAURI__`. There is no
`node_modules` tree and no frontend build step. WebView2 is a system runtime
(preinstalled on Windows 11), not a crate.

Protocol constants (message IDs, payload lengths, `crc_extra` values) were read
from the official generated MAVLink C headers in `mavlink/c_library_v2`, not
recalled from memory. If a value is ever added, cite the same source.

## Environment notes

- Windows 11, PowerShell, `x86_64-pc-windows-msvc`, Rust 1.98.1, git, Docker CLI
  installed but daemon stopped, `pymavlink` absent.
- Because of that, Phases 1-5 are developed against the mock sender; SITL is
  verified opportunistically and any gap is reported, not papered over.
- **Phase 4 is verified end to end against the real window.** With WebView2
  remote debugging enabled, the running `mavscope-app` window was fed the built-in
  mock sender; its DOM showed the decoded `LOITER`/armed state, position, battery
  and `24 agreed` from the hand check, then a Stop/Listen cycle re-bound the same
  port and received a fresh stream. SITL itself is still unverified (Docker daemon
  stopped), so do not present a SITL session as tested.
- **SITL remains unverified as of Phase 4.** The Docker daemon is not running on
  this machine, so `README.md` marks the SITL commands as documented-but-untested.
  Everything claimed for Phases 1-4 was demonstrated against the built-in mock
  sender over a real UDP socket. Do not present SITL as verified until a real
  session against `sim_vehicle.py` has happened.
- Windows has no `--network host` for Docker, so SITL ports must be published
  with `-p 14550:14550/udp`.
- Raw `raw.githubusercontent.com` fetches via Python's `urllib` return 404 in
  this environment, while PowerShell `Invoke-WebRequest` succeeds. Use
  `Invoke-WebRequest` for one-off source lookups.

## Verification command

```powershell
cargo build --workspace --all-targets
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings
cargo fmt --all -- --check
```

A phase is not done until all four are clean. `--workspace` is required because
`src-tauri` is a second crate.
