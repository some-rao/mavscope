# MavScope - Walkthrough

This document is the owner's guide to the project. It assumes you read code but
do not write Rust. Each phase gets its own section: what was built and why, the
concepts behind it, how to run and demo it, and the questions an interviewer is
likely to ask.

Read the phase sections in order. By the end you should be able to defend every
design decision in the repository without editing a single line of it.

---

## The project in one paragraph

A drone in flight streams a continuous, binary telemetry feed telling anyone
listening where it is, how it is oriented, how much battery is left and what it
intends to do next. MavScope listens to that feed, decodes it, and draws it on a
terminal dashboard - a ground station in software. The feed is **MAVLink**, the
de-facto standard for this in the open-source and much of the commercial drone
world. The drone is **ArduPilot SITL**, which runs the genuine autopilot firmware
on a laptop so no hardware is needed.

---

## Phase 0 - Scaffold

### What was built and why

Four things, and nothing else, on purpose:

1. **`Cargo.toml`** - the package manifest. Declares the crate name (`mavscope`),
   the version, and Rust edition 2021. Dependencies are deliberately empty at
   this point.
2. **`src/main.rs`** - the entry point. It prints `mavscope 0.1.0` and exits.
3. **`README.md` and `AGENTS.md`** - the human documentation (how to run it) and
   the working agreement (how it gets built, phase by phase).
4. **`.gitignore`** - keeps build output (`target/`) and runtime logs out of the
   repository, while *keeping* `Cargo.lock` under version control.

The point of a scaffold phase is to prove the toolchain works end to end before
any real logic exists. If `cargo build`, `cargo test` and `cargo clippy` are all
green on an almost-empty crate, then any failure in a later phase is a failure of
*my code*, not of the environment. Getting that clean signal early saves hours of
confusion later.

### Key concepts

**What MAVLink is.** A compact binary message protocol for drones. Every message
is a small packet of fixed layout, identified by a number (a "message ID"). A
`HEARTBEAT` is message 0 and says "I am alive, I am a quadcopter, I am in
LOITER mode". A `GPS_RAW_INT` is message 24 and carries latitude, longitude and
fix quality. The layouts are published in an XML file called a *dialect*; the
ArduPilot one is `common.xml`. Because both ends use the published layout, no
negotiation is needed - just bytes.

**Why binary and not text like JSON.** Telemetry goes over a radio link measured
in a few kilobits per second. A `HEARTBEAT` as JSON is roughly 150 bytes; in
MAVLink it is 9 bytes of payload inside a 12-byte frame. At 10 Hz across a dozen
message types that difference decides whether the link works at all.

**What SITL is.** "Software In The Loop" - the real ArduPilot autopilot
firmware, compiled to run as a desktop program instead of on a flight controller
board. It thinks it is flying, simulates physics, and emits a real MAVLink
stream. For development this is ideal: no hardware, fully reproducible, and any
bug is your bug rather than a bad USB cable.

**Why a mock sender as well.** SITL is a large, finicky install. A ground station
must never be blocked on its data source, so the repository ships a small
*stand-in drone*: a Rust program that emits real, valid MAVLink frames with known
fixed values. Two benefits - development is unblocked immediately, and the tests
can assert exact expected numbers ("latitude must equal 12.9716") instead of the
much weaker "some message arrived".

**Why Rust for this.** Three reasons worth saying out loud in an interview.
*Memory safety without a garbage collector* - a decoder processes untrusted bytes
at high rate, and Rust makes buffer overruns impossible while keeping latency
predictable. *A type system that encodes the protocol* - a decoded
`GpsRawInt` is a distinct type from a decoded `Attitude`, so mixing them up is a
compile error, not a silent wrong reading on the dashboard. *Zero-cost
abstractions* - the decoder compiles down to roughly the same work as hand-written
C, so the safety is genuinely free.

**Why edition 2021.** It is the current stable edition with the mature borrow
checker and is what every crate in the ecosystem targets. Editions are per-crate
and backward compatible, so this is a low-risk, current choice rather than a
bleeding-edge one.

**Why `env!("CARGO_PKG_VERSION")` instead of a hard-coded `"0.1.0"`.** The macro
reads the version out of `Cargo.toml` at compile time. Bump the manifest and the
banner follows automatically. Hard-coding the string creates a second source of
truth that silently goes stale - a small habit, but exactly the kind of thing a
reviewer notices.

**Why zero dependencies in Phase 0.** The brief requires asking before adding a
dependency. Phase 0 needs none: printing a version is one `println!`. Adding
`clap` and `tokio` now, before there is anything for them to do, would be
untestable scaffolding.

**Why one phase per commit.** Each phase is a self-contained idea that can be
reviewed, demonstrated and explained. If Phase 3 breaks something, the diff is
small enough to read. It also means the owner always has a working system to
show, at every point in the project's life.

### How to run and demo it

From the repository root:

```powershell
cargo build
cargo test
cargo clippy --all-targets -- -D warnings
cargo run
```

Expected output of the last command:

```
mavscope 0.1.0
```

The demo for this phase is honestly just that: the toolchain is installed, the
crate compiles, the tests and linter are clean, and the binary runs. Say so
plainly rather than overselling it - the substance arrives in Phase 1.

### Likely interview questions

**1. What does this program do right now?**
It is a scaffold. It compiles and prints its version. The value of the phase is
that the build, test and lint pipeline is proven clean before real logic is
added, so later failures are unambiguously code failures.

**2. Why not just start with the dashboard, which is the visible part?**
Because a dashboard with nothing to display cannot be tested. The decoding
pipeline is the substance and the dashboard is the presentation; building the
pipeline first means every later UI change is made against real data.

**3. Why SITL instead of recording a real flight?**
Reproducibility. SITL can be driven into a known state on demand, so a bug can be
reproduced exactly. A recording is also useful - that is what the replay mode in
Phase 5 is for - but it cannot be re-run under new conditions.

**4. What is the risk in using the `mavlink` crate rather than parsing everything
by hand?**
The risk is that you trust a dependency you have not read, and you learn the
protocol only superficially. The mitigation in this project is that Phase 3
hand-parses two messages from scratch - so the crate is used with understanding,
and the hand-rolled parser acts as an independent check on it.

**5. Why TCP is absent from the design?**
Telemetry is a live, loss-tolerant stream where the newest value matters more
than every value. TCP's retransmission would add latency for data that is already
obsolete, and a single dropped packet would stall the feed. UDP drops the stale
packet and moves on, which is the correct trade for real-time telemetry. (Serial
is how you would talk to real hardware, and that is a documented extension, not a
rewrite.)

---

---

## Phase 1 - UDP listener and raw frames

### What was built and why

The receiver now actually receives. Five things landed:

1. **A CLI** (`clap`) with two working modes: `live` and `mock`. Both take
   `--port` (default 14550).
2. **A UDP receive loop** (`tokio`) that binds `127.0.0.1:14550`, reads
   datagrams, and stops cleanly on Ctrl-C.
3. **A MAVLink v2 frame parser** (`src/frames.rs`) that validates the frame
   envelope and the checksum. This is the interview centrepiece, so it is
   documented byte by byte at the top of the file.
4. **Counters** (`src/state.rs`) for datagrams, good frames, checksum errors,
   unknown message IDs, bad magic, v1 framing, and truncation.
5. **A mock sender** (`mavscope mock`) that emits valid frames, so nothing
   depends on SITL being installed.

A design decision worth understanding: the crate is now **both a library and a
binary**. The binary (`main.rs`) is thin - it parses arguments and calls the
library. The library holds all the logic. This is not decoration: Rust
integration tests can only link against a library, so without the split there
could be no end-to-end test of "sender feeds receiver". That is exactly the test
the phase requires.

### Key concepts

**Why there is no TCP here.** Telemetry is a stream where the newest value
matters and older values are already stale. If a packet is lost, the right
response is to use the next one, not to stall the feed waiting for a
retransmission. UDP behaves that way; TCP would trade latency for completeness
and let one lost packet freeze the display.

**Why the listener binds `127.0.0.1` and not `0.0.0.0`.** MAVLink has no
authentication. Anything that can reach the port can inject believable
telemetry. Binding to loopback means only programs on this machine can talk to
the decoder - the secure default. Opening it to the network would need an
explicit flag and a deliberate decision, not an accident.

**The frame layout.** A MAVLink v2 frame is: magic `0xFD`, payload length, two
flag bytes, sequence, system ID, component ID, a **24-bit little-endian message
ID**, the payload, and a 2-byte checksum. Three details matter:

- The magic byte is **not** covered by the checksum. The checksum starts at the
  length byte (offset 1).
- The message ID is **three bytes, least significant first**. MAVLink v1 used a
  single byte, which is why v1 and v2 parsers are genuinely different code.
- A 13-byte signature may follow the checksum when `incompat_flags & 0x01` is
  set. This build recognises it and reports the frame as `signed`, but does not
  yet verify the signature.

**How the checksum works.** MAVLink uses CRC-16/MCRF4XX: polynomial `0x1021`,
initial value `0xFFFF`, reflected input and output, no final XOR. Three things
make it more than a textbook CRC:

1. It runs over the length byte **through the end of the payload** - not over
   the magic byte, and not over the checksum itself.
2. A final **CRC extra** byte, published per message type, is fed through the
   same accumulator after the payload. Its job is to catch the failure mode
   where two different message layouts happen to produce a valid checksum over
   the same bytes - i.e. a protocol mismatch that a plain CRC would miss.
3. The message ID participates through that CRC extra, which is why a parser
   cannot verify a checksum without knowing the message type.

That last point has a real consequence: for a message ID with no known CRC
extra, the checksum **cannot** be verified. This build reports those as
`unknown message id (checksum not verified)` and counts them separately. It
never presents them as good data. A ground station should tolerate unknown
messages, but it must not pretend they are validated.

**Why the CRC test is trustworthy.** The unit test does not check the CRC
against itself. It checks the published catalogue value: CRC-16/MCRF4XX over the
ASCII string `123456789` must equal `0x6F91`. If that passes, the arithmetic
agrees with every conforming implementation, including ArduPilot's. The
HEARTBEAT fixture (`crc=0x842D`) was then generated from that anchored
implementation, so it is a real cross-check rather than a snapshot of a bug.

**Why a mock sender is not cheating.** It provably cannot be an independent
proof of protocol conformance - it uses the same `frames` module the receiver
parses with, so a shared misunderstanding would cancel out. What it *does* do is
guarantee development is never blocked on SITL, and it makes tests assert exact
numbers. Protocol conformance is proven separately, by talking to real ArduPilot
SITL. The values in the code are not guesses either: message IDs, payload
lengths and CRC extras were read from the official generated MAVLink C headers,
not from memory.

**Why one counter per outcome.** `LinkStats::accounted_for()` must equal the
datagram count. Every failure mode increments exactly one bucket. That property
is what makes the counters meaningful in a demo: if 500 datagrams arrive, the
buckets must add to 500. No packet can vanish into an unclassified void.

**Why parsing stops at the first bad frame in a datagram.** After a corrupt
frame you do not know where the next one begins, so continuing would be
guessing. A byte-scanner that hunts for the next `0xFD` is a legitimate later
refinement; inventing one now would be code that looks clever but is untested.

### How to run and demo it

Terminal 1 - the listener:

```powershell
cargo run --release -- live
```

Terminal 2 - the stand-in drone:

```powershell
cargo run --release -- mock --frames 12 --rate 2
```

You should see twelve one-line summaries, then a summary block where
`datagrams received` and `frames decoded` both read 12 and every error counter
reads 0.

Add `--hexdump` to the listener to see the raw bytes:

```powershell
cargo run --release -- live --hexdump
```

The 60-second demo script: start `live --hexdump`, start
`mock --frames 7 --rate 1`, and narrate the hex dump while it arrives - point at
byte 0 (`FD`, the magic), byte 1 (`09`, nine payload bytes), bytes 7-9 (the
24-bit message ID, `00 00 00` for HEARTBEAT), the payload, and the final two
checksum bytes. Then press Ctrl-C and show that the counters reconcile.

If you have Docker running, swap the mock for real SITL (`README.md` has the
commands) and the same line format appears, with real flight values.

To prove corruption is handled rather than fatal, the test suite does it:

```powershell
cargo test
```

`corruption_over_the_wire_is_counted_not_panicked` sends one good and one
corrupted frame and asserts exactly one checksum error - the program does not
crash, and the bad frame is not counted as good.

### Likely interview questions

**1. Walk me through a MAVLink frame.**
Magic `0xFD`, payload length, incompat flags, compat flags, sequence, system ID,
component ID, 24-bit little-endian message ID, payload, then a 2-byte
CRC-16/MCRF4XX checksum, and optionally a 13-byte signature. The checksum covers
from the length byte to the end of the payload plus a per-message CRC extra byte;
the magic byte is excluded.

**2. Why does the checksum need a per-message constant?**
Because a CRC only proves the bytes were not corrupted - it cannot detect that
sender and receiver disagree about what those bytes mean. The CRC extra is
derived from the message's field layout, so a layout mismatch fails the
checksum. It turns a silent misinterpretation into a visible error.

**3. What happens when you receive a message type you do not know?**
The frame is structurally valid, but the checksum cannot be verified without
that message's CRC extra. This decoder counts it as `unknown message id`, prints
it as unverified, and never reports it as good data. That is deliberate: accepting
unverified bytes as telemetry is how you get a dashboard showing confident
nonsense.

**4. Why is the payload opaque in this phase?**
Because the envelope is identical for every message type, while each payload
layout is different. Separating them means the framing code is written and tested
once, and payload decoding (Phase 3) can be added per message without touching
the transport. It also keeps each commit small enough to review.

**5. Why UDP, and what breaks because of it?**
UDP is correct for live telemetry: stale data is worthless, so dropping a packet
beats delaying the stream. What breaks is delivery guarantees - packets can be
lost, duplicated or reordered. That is why the sequence byte exists: it lets a
consumer detect loss, and it is the hook for the "link quality" number the
dashboard will show later.

**6. Why does the program stop parsing a datagram after a bad frame?**
Because a corrupt frame gives no reliable information about where the next frame
starts. Continuing would mean guessing a boundary and possibly reporting garbage
as telemetry. Stopping and counting is honest; a proper byte-level
resynchroniser is a separate, testable feature.

---

## Phase 2 - Decoding the core message set

### What was built and why

Phase 1 could tell you that a frame was well formed and what type it was. Phase 2
turns those bytes into flight state you can read. Four things landed:

1. **`src/messages.rs`** - decodes seven messages (`HEARTBEAT`, `SYS_STATUS`,
   `GPS_RAW_INT`, `ATTITUDE`, `GLOBAL_POSITION_INT`, `VFR_HUD`,
   `BATTERY_STATUS`) and merges each one into the shared state.
2. **`src/state.rs`** - a `TelemetryState` that holds the latest value of each
   message together with the moment it arrived (`Stamped<T>`), plus per-message
   counters, and a `Session` that pairs it with the Phase 1 link counters.
3. **`--snapshot`** - a one-second refresh of the flight state instead of a
   scrolling log, and a final state block printed when any run ends.
4. **A mock sender with real values** - an armed quadcopter in `LOITER` over
   Bengaluru, so the decoded numbers can be asserted exactly.

One new dependency: **`mavlink` 0.21**, approved by the owner, with default
features switched off so only the `common` dialect is compiled. The defaults pull
in the ardupilotmega dialect and the TCP/serial transports, none of which this
program uses, and roughly triple the build time.

### Key concepts

**Two layers, two jobs.** The envelope (magic byte, length, checksum) is identical
for every message, while the payload layout is different for every message. Phase
1 wrote and tested the envelope. Phase 2 adds the payload half. Keeping them apart
means a new message type is a new `match` arm, not a change to the transport.

**Normalise units exactly once.** MAVLink is built for a narrow radio link, so it
sends integers with the scale factors baked in: latitude as degrees times ten
million (`129716000` = `12.9716`), altitude in millimetres, attitude in radians,
voltage in millivolts, current in centiamps. Every conversion happens in
`messages.rs`, at the point of decoding. Everything downstream works in SI units.
The alternative - converting at the point of display - means four separate places
can each get the factor wrong, and a factor-of-ten bug in a latitude looks like a
perfectly plausible coordinate.

**MAVLink 2 trims trailing zero bytes.** A fixed-layout message does not have to
be sent at full length: if the last fields are zero, the sender omits them. An
`ATTITUDE` is 28 bytes on paper but arrives as 16 bytes here, because the angular
rates are zero. The receiver zero-pads back to the full layout. This is why you
cannot check "payload length must equal 28" - that check would reject perfectly
valid traffic. The crate handles the padding; the point is knowing it happens.

**`custom_mode` is autopilot-specific, not a MAVLink field with fixed meaning.**
MAVLink defines the *number* but not what it means; each autopilot assigns its
own. ArduCopter 5 is `LOITER`; PX4 5 is something else; ArduPlane has a different
table again. So the mode is only translated when the autopilot says
`ARDUPILOTMEGA` **and** the vehicle class is a rotorcraft (ArduCopter, not
ArduPlane/Rover/Sub). Otherwise the display says `MODE 5`. Showing the wrong mode
name is worse than admitting the number is not understood.

**Arming is a bit, not a field.** There is no `armed` boolean in `HEARTBEAT`. Bit
7 of `base_mode` is `MAV_MODE_FLAG_SAFETY_ARMED` (0x80); the other seven bits
describe unrelated things such as manual input and HIL. So arming is a bit test
(`contains`), never an equality test.

**There is no single "battery voltage" field.** `BATTERY_STATUS` carries up to ten
individual cell voltages in millivolts, with `UINT16_MAX` marking an unused slot,
so the pack voltage is the sum of the populated cells. Current and remaining
charge use -1 for "not measured". `SYS_STATUS` carries its own copy of the same
figures. The display merges them field by field: the dedicated message wins where
it has a value, and a field it leaves blank falls back to `SYS_STATUS`. That is
why the state stores `Option<f64>` rather than `f64`.

**Missing is not zero.** A vehicle that does not report HDOP, or has no battery
telemetry, must not show `0.0`. Zero volts and "no reading" mean opposite things
on a gauge. Every optional field is `Option`, and the snapshot prints `--`. The
first block printed by `--snapshot`, before any data has arrived, is all `--` for
exactly this reason - it is a deliberate demonstration, not an empty screen.

**Three different failures, three different counters.** A corrupted frame is a
*checksum* error. A message type with no published CRC extra is an *unknown
message id* - not an error, just unverifiable. A frame that is intact but whose
payload cannot be interpreted is a *decode* error. The third is new in this phase
and matters: the `mavlink` crate is strict about enumeration values, so a vehicle
reporting a `MAV_TYPE` this dialect version does not define fails the whole
payload parse. That is a value, not a panic - it is counted, reported, and the
receiver keeps listening. Note that a decode error is a *subset* of `frames`, not
a new bucket, so the reconciliation rule from Phase 1 still holds:
`accounted_for() == datagrams`.

**The mock is a function, not a clock.** The synthetic flight is a pure function
of the lap number. Lap zero is exactly the documented constants, so a test can
assert `roll == 5.7296°`; later laps add a gentle bank and climb, so a live demo
does not look frozen. Nothing reads the wall clock, so a test run and a demo run
see the same sequence.

### How to run and demo it

Terminal 1, the dashboard:

```powershell
cargo run --release -- live --snapshot
```

Terminal 2, the stand-in drone:

```powershell
cargo run --release -- mock --frames 70 --rate 10
```

The block redraws once per second: mode `LOITER`, `armed YES`, `3D_FIX` with 11
satellites, a bank that grows and returns, height above home drifting between 9
and 15 m, 12.3 V and 8.1 A. Press Ctrl-C and the final state block plus the link
summary are printed.

For the wire-level view, drop `--snapshot`:

```powershell
cargo run --release -- live --max-frames 14
```

Each frame now prints two lines - the envelope line from Phase 1, and a `->` line
with the decoded value, so you can point at a `HEARTBEAT` and read
`ARDUPILOTMEGA QUADROTOR mode LOITER armed YES` underneath it.

The 60-second demo script: run `live --snapshot` and `mock --rate 10` side by
side, narrate one block top to bottom (who, what mode, where, how fast, how much
power), then stop the mock and watch the `newest` age climb while the values stay
put - that is the difference between "the last thing I heard" and "what is
happening now", which is the whole reason every value is stamped.

For proof that the numbers are exact, not merely plausible:

```powershell
cargo test
```

`mock_lap_zero_decodes_to_the_documented_values` asserts the constants, and
`mock_stream_arrives_intact_and_decodes` does the same through a real UDP socket.

### Likely interview questions

**1. How do you know the decoded numbers are correct, rather than just
self-consistent?**
Three ways. The scale factors are documented per field in the code and match the
MAVLink specification (degrees times 1e7, millimetres, radians, centidegrees,
millivolts, centiamps). The payload layouts and enum names come from the generated
dialect, not from memory, so field order cannot drift. And the tests assert
physical values - 12.9716° latitude, 920 m, 5.7296° of roll from 0.1 radians -
rather than "a message arrived". The honest limitation is that the mock uses the
same crate the receiver decodes with, so this proves internal consistency; real
conformance needs ArduPilot SITL, which is still unverified on this machine.

**2. Why use a crate for payload decoding when Phase 1 hand-writes the frame
parser?**
Because the two have different risk profiles. The envelope is small, fixed and the
part the project exists to demonstrate, so hand-writing it teaches and proves the
protocol. Payload decoding is seven layouts, each with its own field order and
scale factors; hand-writing all of them would be a transcription exercise whose
failure mode is a silent wrong number. Phase 3 hand-writes two of them anyway, as
an independent cross-check on the crate - the crate is trusted, but not blindly.

**3. What does `custom_mode` mean, and why does the display sometimes show
`MODE 5` instead of a name?**
`custom_mode` is a number whose meaning is assigned by the autopilot, not by
MAVLink. ArduCopter 5 is LOITER; PX4 and ArduPlane number their modes differently.
Translating it is only safe when both the autopilot family and the vehicle class
are known, so the code translates only for ArduPilot rotorcraft and otherwise
shows the raw number. A ground station that displays the wrong flight mode is more
dangerous than one that says it does not know.

**4. Why are missing values `Option` rather than zero?**
Because zero is a legitimate reading. `0.0 V` on a battery gauge and "this vehicle
does not report battery voltage" would look identical, and the first one should
trigger an emergency. MAVLink itself uses sentinels - `UINT16_MAX` for an unused
cell or an absent HDOP, `-1` for unmeasured current - and those are mapped to
`None`, then displayed as `--`. The distinction survives all the way from the
wire to the screen.

**5. What can still go wrong with this decoder?**
The `mavlink` crate rejects a whole payload if any enum field holds a value the
dialect does not define, so a newer firmware reporting a new vehicle type would
cost us that `HEARTBEAT` - it is counted as a decode error, not a crash, but the
data is lost. We do not verify MAVLink 2 message signatures, so the signature is
recognised and reported but not authenticated. MAVLink v1 is classified and
ignored. And the listener is loopback-only by design. Those are all stated limits
with a clear next step, not hidden assumptions.

**6. Why stamp every value with a time?**
Because "where is the drone?" and "where was the drone three seconds ago?" are
different questions. Each decoded value carries the instant it arrived, so the
display can show the age of the data and a later phase can alert on link silence.
Without timestamps, a frozen feed and a hovering drone look exactly the same - and
that is the failure that gets people killed in real operations.

---

## What comes next

**Phase 3 - hand-rolled payload parser.** Keep the `mavlink` crate, but add a
byte-level decoder in `src/frames.rs` for `HEARTBEAT` (id 0) and `GPS_RAW_INT`
(id 24): read each field at its documented offset, apply the scale factors by
hand, and prove it agrees with the crate. Byte-vector fixtures come from real
captures, so the two independent decoders can be compared on the same bytes.

**Phase 4 - Tauri 2.0 desktop dashboard.** At the owner's request this replaces
the originally briefed ratatui dashboard. The window lives in `src-tauri/` and
depends on the `mavscope` library by path, so there is still exactly one decoder:
the receive loop runs in-process and pushes `Session` snapshots to the webview as
events. The Phase 2 text snapshot stays as the headless mode and is not deleted.
This phase is the first one that needs a Node.js toolchain.
