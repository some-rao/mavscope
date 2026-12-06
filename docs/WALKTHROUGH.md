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
intends to do next. MavScope listens to that feed, decodes it, and draws it on a desktop dashboard or in a
plain-text terminal snapshot - a ground station in software. The feed is
**MAVLink**, the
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

## Phase 3 - Hand-written payload parser

### What was built and why

Phase 2 made the program useful. Phase 3 makes it *provable*. Three things landed:

1. **`messages::manual`** - a self-contained module that decodes `HEARTBEAT`
   (message id 0) and `GPS_RAW_INT` (id 24) straight from the payload bytes, with
   every field offset written out and documented in a table.
2. **A live cross-check** - the running program takes its numbers from that
   hand-written parser, takes only the enumeration *names* from the `mavlink`
   crate, and compares the two on every one of those frames. The snapshot gained
   a `verify` line that counts the comparisons and any disagreements.
3. **`tests/parser_vectors.rs`** - payloads written out as literal bytes, from
   the documented layout rather than from the crate's encoder.

No new dependency. The whole phase is standard library plus what was already
there.

The design decision worth understanding: this is not a rewrite that throws the
crate away, and it is not a cosmetic duplicate that always agrees. It is a
**differential test that runs in production**. Two independent implementations
reading the same bytes is weak evidence when they agree and conclusive evidence
when they do not.

### Key concepts

**The wire order is not the XML order.** This is the single most important thing
Phase 3 teaches. A message definition lists fields in whatever order reads best,
but MAVLink serialises them sorted by **descending width**. So `HEARTBEAT` is
defined with `type` first, yet on the wire the four-byte `custom_mode` comes
first:

```text
offset  size  field
  0..4     4  custom_mode    u32, little-endian
     4     1  type           u8
     5     1  autopilot      u8
     6     1  base_mode      u8
     7     1  system_status  u8
     8     1  mavlink_version u8
```

A parser written from the definition text, in reading order, gets every field
wrong - and the values still look plausible. That is exactly the silent bug the
byte table exists to prevent, and why the code cites the message id and CRC
extra next to the layout.

**`GPS_RAW_INT` shows the same rule again.** The two one-byte fields,
`fix_type` and `satellites_visible`, sit *after* the two-byte fields:

```text
offset  size  field
  0..8     8  time_usec           u64, microseconds
  8..12    4  lat                 i32, degrees * 1e7, signed
 12..16    4  lon                 i32, degrees * 1e7, signed
 16..20    4  alt                 i32, millimetres, signed
 20..22    2  eph                 u16, horizontal dilution * 100
 22..24    2  epv                 u16, vertical dilution * 100
 24..26    2  vel                 u16, centimetres/second
 26..28    2  cog                 u16, centidegrees
    28     1  fix_type            u8
    29     1  satellites_visible  u8
```

**Truncation is not corruption.** MAVLink 2 drops trailing zero bytes before
sending, so a short payload is perfectly legal - a missing byte means that field
was zero. A hand parser that insists on a full-length payload would reject valid
traffic, and one that indexes blindly would panic on it. The fix is one small
helper, `array::<N>(payload, offset)`, which copies what is there and fills the
rest with zeroes. Every field read goes through it, so there is no bounds
arithmetic anywhere else.

**Signedness is where a hand parser actually breaks.** Latitude, longitude and
altitude are *signed* integers. Reading them as unsigned gives a latitude of
about 395 degrees for Cape Town instead of -33.87. The test file carries a
southern-hemisphere, below-sea-level fixture specifically to pin this.

**Sentinels are not values.** `eph == 65535` means "this receiver cannot estimate
HDOP", not "HDOP is 655". Scaled, that would be 655.35 - a plausible-looking
number. The accessor `hdop()` returns `None` instead, and the display shows `--`.

**Arming is a bit, not a field.** There is no `armed` field in `HEARTBEAT`. Bit 7
of `base_mode` is `MAV_MODE_FLAG_SAFETY_ARMED` (0x80), and the other seven bits
describe unrelated features. So the check is `base_mode & 0x80 != 0`, never
`base_mode == 0x80`. The fixture that sets `base_mode = 0x81` and `0x7F` proves
both directions.

**Why compare integers, not floats.** The hand parser stores exactly what arrived
(`lat_e7`, `alt_mm`, `eph`) and exposes `lat_deg()`/`alt_m()`/`hdop()` for
display. The comparison is therefore `hand.lat_e7 == crate.lat` - an exact
integer check. Comparing converted floats would need a tolerance, and a tolerance
would quietly absorb exactly the kind of off-by-a-scale-factor bug the check
exists to catch.

**Where the crate still wins.** Enumeration names. Turning byte 3 into
`ARDUPILOTMEGA` is a lookup table with dozens of entries that is generated from
the official XML; retyping it would add risk without adding understanding. So
the crate supplies names, the hand parser supplies numbers, and the numbers are
what get compared. In `HEARTBEAT` the three enum bytes (`type`, `autopilot`,
`system_status`) have no numeric accessor in the crate, so they are not compared
live - they are pinned by the byte fixtures instead. `GPS_RAW_INT` is compared
in full, because its fix type can be translated back to a number by a small
exhaustive `match`.

**What "0 mismatches" proves, and what it does not.** It proves the two
implementations agree on every frame received. It does not prove either matches
ArduPilot, because the mock sender and the crate share a code path. That is why
the phase also has hand-typed byte vectors, and why the README still marks SITL
as unverified on this machine.

### How to run and demo it

Terminal 1:

```powershell
cargo run --release -- live --snapshot
```

Terminal 2:

```powershell
cargo run --release -- mock --frames 700 --rate 200
```

The final block now contains:

```text
| messages  700 decoded  (0 other)
| verify    200 hand-parsed frames checked  (0 mismatches)
| link      700 frames  0 crc errors  0 decode errors  0 unknown  newest 0.0 s
```

Read that as: 700 frames arrived; 200 of them were `HEARTBEAT` or `GPS_RAW_INT`,
so 200 frames were decoded twice by two separate implementations; the two
implementations disagreed zero times. The ratio is not a coincidence - two of the
seven messages in each mock lap are checked, so `verify` is two sevenths of
`messages`.

For the per-frame view, drop `--snapshot`:

```powershell
cargo run --release -- live --max-frames 14
```

and point at the `->` line under each `HEARTBEAT` and `GPS_RAW_INT` frame: those
values now come from the hand-written parser, not the crate.

The tests are the honest demonstration that the check can fail:

```powershell
cargo test
```

`a_disagreeing_hand_parse_is_named` deliberately corrupts one field of a correct
hand parse and asserts the comparison names it. A cross-check that has never been
seen to fail is not evidence. `tests/parser_vectors.rs` then pins the layout from
the other direction: the byte vectors are written by hand, so a wrong offset in
*both* decoders would still fail those tests.

### Likely interview questions

**1. You already use a generated MAVLink crate. Why write a parser by hand?**
Two reasons. The first is understanding: reading a field at a documented offset
is the only way to show you know the wire format rather than trusting a library.
The second is verification: the crate is a black box, so a wrong offset inside it
would be invisible. Now every `HEARTBEAT` and `GPS_RAW_INT` is decoded twice, by
code that shares nothing, and a disagreement is a visible counter instead of a
silent wrong number on the dashboard.

**2. How do you know your byte offsets are right?**
Three independent lines of evidence. The offsets are documented in a table next
to the message id and CRC extra, taken from the official generated headers. The
byte-vector tests write the payload out literally, including a negative
coordinate and a below-sea-level altitude, so a signedness or ordering mistake
fails a test rather than passing a round trip. And the live cross-check compares
against the crate on every real frame. The remaining gap is ArduPilot itself: the
mock sender shares the crate's encoder, so conformance still needs SITL, which is
not yet verified here.

**3. What breaks if you assume a payload is always the full declared length?**
MAVLink 2 trims trailing zero bytes, so `ATTITUDE` often arrives 16 bytes long
instead of 28, and a `HEARTBEAT` with an all-zero tail can be six. A strict length
check would reject legal traffic - the receiver would look like it was dropping
packets. This is why short payloads are zero-padded rather than rejected, and why
"corrupt" and "short" are different error classes.

**4. Why does the program take the numbers from the hand parser instead of the
crate?**
So that the hand parser is exercised in the real path rather than only in tests.
If the display read the crate while the hand parser ran in a corner, a bug in the
hand parser would never matter and the check would slowly rot. Reading from it
means the visible numbers are the ones being verified - and only the enum names
come from the crate, which is the one thing not worth retyping.

**5. What does the `verify` line actually mean, and what would a non-zero count
tell you?**
It means N frames were decoded by both implementations and they agreed. A non-zero
mismatch count would name the field that disagreed, for example
`GPS_RAW_INT.lat`. That would mean one of the two readers is wrong: either the
offset table, the scale factor, or the crate's own dialect version. The state also
keeps `last_mismatch` so the failure is visible, not just counted - a ground
station that quietly averages two disagreeing decoders is worse than one that
refuses to guess.

---

## Phase 4 - Tauri desktop dashboard

### What was built and why

Phases 1-3 produced a decoder you could read on a terminal. Phase 4 gives it a
window without changing the decoder. Three pieces were added:

1. **`src-tauri/`** - a Tauri 2.0 crate that owns the window, two IPC commands
   (`start`, `stop`) and the event channel to the page. It depends on `mavscope`
   by path, so there is still exactly one parser in the repository.
2. **`ui/`** - static `index.html`, `style.css` and `main.js`. No npm, no
   bundler, no `node_modules`. `withGlobalTauri: true` exposes `window.__TAURI__`,
   so the page calls `core.invoke` and `event.listen` directly. The owner chose
   this to keep the demo to one `cargo build`.
3. **A hook in the library** - `open_live(port)` binds the socket so bind errors
   are reported immediately; `serve_with(socket, cfg, on_update)` runs the same
   receive loop as before and calls the observer after each fully decoded
   datagram. `run_live` and `serve` are thin wrappers with a no-op observer.

The window shows a canvas artificial horizon, vehicle identity and mode, fused
position (or raw GPS when the fused estimate is missing, labelled so the source
is never ambiguous), flight numbers, battery and GNSS, plus a status bar with
link counters and the Phase 3 hand-check result. The two front ends cannot drift:
both read the same `Session`.

### Key concepts

**One decoder, two front ends.** The Tauri crate never touches a UDP packet. It
asks the library to bind, then hands the socket to `serve_with` on a background
task and forwards `SessionView` snapshots to the page. The terminal passes a
no-op observer. That is the observer pattern used to avoid a second protocol
implementation - the classic ground-station bug is a GUI that disagrees with the
logger because someone copied the parsing code.

**A serialisable boundary.** `view.rs` converts the library's `Session` into
`SessionView`, a flat structure with `camelCase` fields. Keeping `serde` out of
the library means the terminal build has no serialisation dependency, and the
window has a small documented interface instead of "whatever the state struct
happens to hold today". Every missing value stays `null` all the way to
JavaScript, where it becomes `--` - never `0`. The three tests in `view.rs` pin
that an empty session stays empty, that decoded numbers pass through unchanged,
and that a clock before 1970 cannot panic the timestamp.

**Throttling at the source.** A SITL stream can run at hundreds of frames a
second; a display cannot read more than a few dozen changes a second. The
observer emits at most once per 50 ms (20 Hz) and emits the first update
immediately. The receive loop itself stays unaware of the window's frame rate,
and the terminal mode is unaffected. The library test
`the_observer_sees_every_datagram_in_order` proves the callback runs once per
datagram and always *after* the decode.

**The instrument is geometry, not an image.** The canvas is clipped to a circle;
the sky and ground are drawn in a coordinate system translated by pitch and
rotated by roll, while the aircraft symbol and the roll pointer are drawn
outside that transform because they are fixed to the airframe. With no attitude
data the world is omitted entirely - a level blue-and-brown horizon would look
like a perfectly level aircraft, which is a claim the program cannot make. The
canvas backing store is sized to the displayed size times the device pixel ratio
so the drawing stays sharp when the window grows.

**Window sizes are physical pixels.** On this machine (162% display scaling) a
1200px Tauri window is only about 740 CSS pixels wide. The first window build was
therefore clipped even though the page was correct in a browser at the same
nominal size. The config now asks for 1800x1000 and the stylesheet has compact
and stacked breakpoints, with scrolling as a last resort. A readout must never
be clipped just because the operating system scales the display.

**Stop means abort *and* await.** `abort()` only takes effect at the task's next
await point. The stop command awaits the handle, which guarantees the socket has
been dropped before `start` binds it again. Binding happens in the command, not
inside the task, so "address in use" comes back as a visible error string in the
status pill instead of vanishing into a background thread.

**Least privilege.** The capability grants only `core:default`, and the CSP
allows scripts and styles from the app itself plus Tauri's IPC origin. The window
has no filesystem, shell, HTTP or clipboard access.

### How to run and demo it

```powershell
cargo run --release --bin mavscope-app
```

The window opens and starts listening on UDP `14550` immediately. It is a
GUI-subsystem executable in both debug and release builds, so no black terminal
opens alongside it; parser diagnostics stay in the CLI where they are useful. In
a second terminal send it live frames:

```powershell
cargo run --release --bin mavscope -- mock --rate 20
```

For the demo, point at three things in order: the artificial horizon moving with
roll and pitch; the `Position` panel heading changing from `fused` to absent when
you stop sending `GLOBAL_POSITION_INT`; and the `hand check` count in the status
bar climbing in step with the frames. Then press **Stop**, send another mock
burst - nothing arrives - and press **Listen** again: the port is rebound and the
counters start fresh. Finally, stop sending data and watch the status pill change
from `live` to `idle · no update for N s`; the age is computed from the wall
clock, so it keeps counting when events stop. That is the anti-staleness story an
interviewer will want to hear.

The phase was verified against the *real* window, not only a browser mock: with
WebView2 remote debugging enabled, the running app received the mock stream and
its DOM showed `LOITER`, `armed`, the fused position, 12.3 V, `3D_FIX` and
`24 agreed`; a Stop/Listen cycle then re-bound port 14550 and received a new
stream with fresh counters. SITL itself is still **unverified** - the Docker
daemon is stopped on this machine - so do not claim a SITL session in an
interview. The mock sender goes over a real UDP socket and uses the real encoder.

Verification command for this phase (all four clean):

```powershell
cargo build --workspace --all-targets
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings
cargo fmt --all -- --check
```

### Likely interview questions

**1. Why Tauri rather than Electron, or a UI written entirely in Rust?**
Tauri uses the system WebView2 runtime instead of shipping a browser, so the
binary is far smaller, and it lets the existing Rust library remain the whole
application logic. A Rust-only UI would have meant rewriting canvas drawing and
layout from scratch; Electron would have added a Chromium copy and a Node build
step. Here `cargo build --workspace` produces a working app, and the only new
crate for the window is `tauri` plus `serde` for the payload.

**2. Walk me through the path from a UDP packet to a number on the screen.**
`open_live(14550)` binds the socket; `serve_with` parses and checks the frame,
decodes the payload into `Session`, and calls the observer after the state is
complete. The observer builds `SessionView` and emits it as a
`mavscope://telemetry` event, at most every 50 ms. The page's `event.listen`
callback receives the object and `render()` writes text into the DOM and redraws
the horizon canvas. No polling, no second parser, no shared mutable state across
threads.

**3. Why throttle in Rust, and why 50 ms specifically?**
Because the receive rate is set by the drone, not by the display, and 200 layout
passes a second would burn CPU for changes nobody can read. The observer is the
single place that knows both sides, so the limit lives there and the library's
receive loop stays generic. 20 Hz is already faster than the eye can resolve
fine numeric changes; the first event is never delayed, and the age counter
keeps ticking from the wall clock even after events stop.

**4. How does the dashboard distinguish "not reported" from "reported as zero"?**
The library uses `Option` for every value that may be absent. `SessionView`
preserves that as JSON `null`, and `main.js` has one `num()` helper that renders
`null`, `undefined`, `NaN` and `Infinity` as `--` while formatting real numbers.
So a battery of exactly 0 V shows `0.0 V`, and a battery that was never reported
shows `--`. The empty horizon is handled the same way: no attitude means no
horizon is drawn, rather than a fictitious level one.

**5. What happens if the port is already in use, and how do you restart cleanly?**
The socket is bound in the `start` command, before the task is spawned, so a bind
failure reaches the page as the command's error string - the status pill shows
the real OS message. On stop, the task handle is aborted and then awaited; the
socket is dropped when the task ends, so a following `start` can bind the same
port. Spawning a new task without that await could fail with "address in use"
purely because the old task had not been scheduled yet.

---

## Phase 5 - JSONL logging and timed replay

### What was built and why

Phase 4 gave the decoder a window. Phase 5 gives it a memory: four things
landed.

1. **`src/log.rs`** - a JSONL writer, a streaming reader, and a timed replay
   driver. One JSON object per decoded frame, with the wall-clock time and the
   complete frame bytes in hex.
2. **`live --log FILE`** - the receive loop writes each decoded frame as it
   arrives. The desktop app passes `log: None`, so the window is unchanged.
3. **`replay FILE [--speed N]`** - reads a capture back and pushes every frame
   through the *same* receive-loop decoder, waiting between records to
   reproduce the original timing divided by the speed.
4. **`tests/log_replay.rs`** - captures a real mock stream over UDP, replays the
   file, and asserts the replayed session has identical counters and values.

One new dependency: **`serde_json`** (with `serde` now a direct dependency of
the library, though it was already in the tree through Tauri). Approved by the
owner before it was added.

### Key concepts

**Log the frame, not the decoded state.** The tempting design is a log full of
`{"roll_deg": 5.7, "mode": "LOITER"}`. The problem appears at replay: something
must turn those fields back into `TelemetryState`, and that something is a
second decoder with its own bugs. The moment a message gains a field, the two
implementations drift and the replay quietly disagrees with live. So the log
stores the original bytes and replay calls the same `frames::parse_frame` and
`messages::decode` as the UDP loop. `msgid` and `name` are in the record only so
a human (or `jq`) can read the log; the frame is the source of truth.

**JSONL, not a JSON array.** One object per line means every line is
independent. The writer can append without rewriting the file, a crash costs at
most the last line, and the reader can stream a long capture without loading it
all into memory. The cost is that the file is not one valid JSON document - you
need `jq -s` or a line-by-line reader - which is a fair trade for a log.

**Wall-clock time, not a monotonic counter.** `t_ms` is milliseconds since the
Unix epoch, so a capture can be lined up with logs from other systems. The
trade-off is that the wall clock can jump (NTP correction, manual change), so
replay treats a negative gap as "no wait" rather than panicking or sleeping for
a negative duration. Timing inside the process would have been monotonic, but
then the log would be useless outside the process that wrote it.

**Replay is the same code path, not a lookalike.** `run_replay` feeds each
logged frame to `link::process_datagram` - the exact function the socket loop
calls - with a one-frame datagram. That is why the integration test can assert
equality of every per-message counter and of the hand-parser cross-check count,
not merely "something decoded". A replay feature that shares no code with live
is a demo; one that shares the decoder is evidence.

**Timing is a delta, scaled.** The first record plays immediately. Each later
one waits `(t[i] - t[i-1]) / speed`. `--speed 1` is the original rate, `--speed
2` twice as fast, and `--speed 0` means no delay at all - which is what the
tests use, because a test must never depend on wall time.

**Durability beats throughput at this scale.** Every record is flushed
immediately. A buffer that still holds the last two seconds of a flight when
Ctrl-C arrives is a log that lied about what it captured. At telemetry rates
the extra syscall is noise; losing the tail of a log is not.

**A broken log write must not blind the operator.** If the disk fills, the
write error is printed once and logging stops, but the receive loop keeps
running and the dashboard keeps updating. A ground station that goes dark
because a log file failed is worse than one with an incomplete log.

**What the log does not contain.** Only frames that decoded are logged. Link
errors - checksum failures, unknown message IDs, truncation - never reach the
log, so a replay of a noisy capture shows cleaner link counters than the live
session did. That is deliberate: the log is a record of decoded telemetry, not
a byte-level packet capture. If the raw stream is ever needed, that is a
different feature with a different file format.

### How to run and demo it

Terminal 1 - capture a stream:

```powershell
cargo run --release -- live --log capture.jsonl
```

Terminal 2 - the stand-in drone:

```powershell
cargo run --release -- mock --frames 70 --rate 10
```

Press Ctrl-C in terminal 1, then inspect the file:

```powershell
Get-Content capture.jsonl -TotalCount 3
```

Each line is one frame. Replay it:

```powershell
cargo run --release -- replay capture.jsonl
cargo run --release -- replay capture.jsonl --speed 2
cargo run --release -- replay capture.jsonl --speed 0
```

The replay prints the same per-frame lines as a live run and ends with the same
state block and link summary. For the demo, capture a moving stream, replay it
at `--speed 1`, and point at the fact that the attitude values move exactly as
they did live - then replay at `--speed 0` to show that only the waiting
changed, not the decoded result.

The honest proof is the test suite:

```powershell
cargo test --workspace
```

`a_live_capture_replays_into_the_same_session` captures 21 frames over a real
UDP socket, replays the log, and asserts that every per-message counter, the
cross-check count and the decoded values match the live session.

### Likely interview questions

**1. Why log raw frames instead of decoded telemetry?**
Because replay must be trustworthy. Decoded fields would need a second
reconstruction path with its own bugs and its own drift as messages evolve.
Raw frames go back through the one decoder, so a replay bug would have to be a
decoder bug - which the live path would already show. It also means the log is
forward-compatible: a later decoder version can extract more from the same
capture.

**2. Why JSONL rather than a binary format?**
Readability and crash safety. A human can open the file, and each line is
independent, so a truncated final line loses one record instead of the file.
A binary format would be smaller and faster, but at these rates the log is not
the bottleneck and debuggability wins. The frame itself is already compact hex.

**3. How does replay reproduce the original timing?**
It stores wall-clock milliseconds per record and sleeps the difference between
consecutive records divided by `--speed`. The first record is immediate. A
negative gap (clock jump or hand-edited file) becomes no wait via
`saturating_sub`, and `--speed 0` disables waiting entirely so tests are
deterministic.

**4. What happens if a log line is corrupt?**
There are two different failures and they are treated differently. Malformed
JSON or invalid hex is an error naming `file:line`, because the reader cannot
even recover bytes. A well-formed record whose frame fails the checksum is
handled by the same `process_datagram` path as live: it is classified into the
link counters and replay continues, so a partly damaged capture still yields
everything that survived.

**5. Why flush every line?**
Because the most likely moment to lose data is Ctrl-C, and buffered data is
lost exactly then. One flush per frame is cheap at telemetry rates, and the
alternative is a log that looks complete but silently misses its tail.

---

## Phase 6 - Alerts and geofence

### What was built and why

Phase 5 gave the decoder a memory. Phase 6 gives it a judgement. Four things
landed:

1. **`src/alerts.rs`** - `AlertConfig` (thresholds), `AlertKind`, `Alert`,
   `AlertState` and an `AlertEngine` that evaluates four rules and remembers the
   launch point.
2. **Evaluation in the shared loop** - `serve_with` judges the rules after every
   datagram *and* on its one-second tick, so link silence is noticed while
   nothing is arriving. Newly raised alerts print as one event line.
3. **CLI thresholds** - `--battery-low`, `--gps-min-sats`, `--link-silence` and
   `--geofence-radius` on both `live` and `replay`.
4. **The window** - `SessionView` carries the active alerts and the
   link-silence threshold; the dashboard renders an alert strip and applies the
   threshold to its own ticking age clock.

No new dependency. The geofence distance is a few lines of haversine, which is
also a good interview answer.

### Key concepts

**Alerts are conditions, not events.** The active list is recomputed from the
current state on every evaluation. A condition that clears disappears; one that
persists keeps its original `since` timestamp. The engine returns only the
kinds that were *newly* raised, so the terminal prints one line per transition
instead of one line per second. A latch that stays up until an operator
acknowledges it is a legitimate design - but it is a different one, and it needs
an acknowledge action that does not exist yet.

**Missing data is not an alert.** No battery message must never be read as
"0 % battery". Every rule requires the value it judges to be present, the same
`Option`-not-zero rule the decoder follows everywhere. Link silence is the one
rule about absence, and even it stays quiet until the first message has
arrived: a receiver that was never fed must not start screaming.

**Link silence needs a clock, not a packet.** Every other rule can be judged
when a datagram arrives. Silence is exactly the case where nothing arrives, so
the receive loop's one-second tick runs even without `--snapshot` and evaluates
the rules. The dashboard cannot receive that tick - its observer only fires on
datagrams - so the view carries `linkSilenceMs` and `main.js` applies it to the
age it already displays. One threshold, owned by Rust, evaluated by whichever
side has a running clock.

**Home is the first fix.** The geofence compares the current position against
the first position seen in the session: the launch point in a live flight, the
start of the log in a replay. That definition means a capture which begins
already outside the fence cannot retroactively alarm - there is no earlier
point to compare against - and it needs no extra input from the operator. The
distance is haversine on a spherical Earth, accurate to a few tenths of a
percent, which is irrelevant at the scale of "am I outside 200 m".

**Replay judges on the log's timeline.** For each record, the gap since the
previous record is the link age, and the record's timestamp is "now". A
recorded outage therefore raises the same link-silence alert it would live, and
a battery sag raises at the right record - alerts are testable offline with no
drone and no wall-clock waiting.

**One rule set, two front ends.** The terminal snapshot and the window read the
same `AlertState`. The window's strip is a projection, not a second
implementation: if the two ever disagreed, the operator would have to decide
which display to believe, which is exactly the failure this project's single
decoder exists to prevent.

### How to run and demo it

Live, with thresholds low enough that the mock trips them:

```powershell
cargo run --release -- live --snapshot --battery-low 80 --gps-min-sats 12
cargo run --release -- mock --rate 5
```

The snapshot grows two lines:

```text
| alert     LOW BATTERY  battery 75 % (limit 80 %)
| alert     GPS LOSS     3D_FIX with 11 sats (need 3D and 12)
```

Link silence is the one to demo by stopping the sender: leave `live` running,
send a burst with `mock --frames 7`, then stop sending. After three seconds a
`LINK SILENCE` line appears in the snapshot (and the status pill in the window
turns to `idle · no update for N s`).

The geofence needs horizontal movement, which the mock does not produce - its
position is fixed on purpose so tests can assert exact coordinates. Use a
moving capture or SITL:

```powershell
cargo run --release -- replay moving-capture.jsonl --geofence-radius 100
```

Offline, with the Phase 5 log:

```powershell
cargo run --release -- replay capture.jsonl --speed 0 --battery-low 80
```

That prints the alert events and the active set in the closing snapshot.
`tests/log_replay.rs` asserts the same thing without a human reading it.

### Likely interview questions

**1. Why are alerts recomputed instead of latched?**
Because the condition is the truth. If the battery recovers, an alarm that
stays up is a false alarm, and false alarms train an operator to ignore the
panel. The current design keeps `since` while the condition persists, so the
display can still say "low battery for 40 s", but it clears the moment the
measurement says otherwise. A latch with an acknowledge action is a valid
alternative for conditions that need operator attention - it is just a
different product decision, and it is not implemented here.

**2. Why does a missing battery reading not raise a low-battery alert?**
Because zero is a legitimate reading and absence is not zero. A vehicle with no
battery telemetry is not a vehicle at 0 %; it is a vehicle whose state is
unknown. Treating those as the same would fire an alarm on every vehicle that
does not report a field, which is worse than staying quiet. The same rule
applies to GPS and position.

**3. How can link silence fire when no packets arrive to trigger evaluation?**
The receive loop owns a one-second timer, and the timer branch evaluates the
rules whether or not data arrived. The dashboard has no such event stream, so
the view sends it the threshold and JavaScript applies it to the wall-clock age
it already renders - the window keeps counting after events stop, which is the
whole point.

**4. How is the geofence distance computed, and where is home?**
Haversine great-circle distance on a spherical Earth with a mean radius, a few
tenths of a percent off the true ellipsoid - irrelevant at fence scale. Home is
the first position seen in the session, fused position preferred over raw GPS.
That makes it the launch point live and the log start on replay, with no extra
configuration.

**5. How do you test alerts without flying a drone?**
Two layers. Unit tests in `alerts.rs` construct a `Session` with exact values
and assert each rule, including that a missing value raises nothing and that
`since` survives repeated evaluations. An integration test captures the mock
stream to JSONL, replays it with an 80 % battery limit, and asserts the low
battery alert is active - the same code path the live receiver uses, with no
wall-clock waiting.

---

## Where the project stands

All six phases are delivered: UDP receive and frame parsing, the core message
set, the hand-written cross-check, the Tauri dashboard, JSONL logging with timed
replay, and the alert rules. The verification command stays the same -
`cargo build --workspace --all-targets`, `cargo test --workspace`,
`cargo clippy --workspace --all-targets -- -D warnings`, `cargo fmt --all -- --
check` - and a phase is not done until all four are clean.

Honest limits that remain, all documented rather than hidden: SITL has never
been verified on this machine (Docker daemon stopped), MAVLink 2 signatures are
recognised but not verified, a corrupt datagram stops parsing at the first bad
frame instead of resynchronising, and the listener is loopback-only. Each is a
well-scoped next feature rather than a mystery.
