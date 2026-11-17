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

## What comes next

**Phase 1 - UDP listener and raw frames.** Bind `127.0.0.1:14550`, receive
packets, print a one-line summary per packet (length, message ID, sequence
number), count packets and CRC errors, add a `--hexdump` mode, and build the mock
sender so the phase is testable without SITL.

This is where the first dependency request arrives: `tokio` for the async receive
loop and `clap` for the command line - both to be approved by the owner before
use.
