# Learning resources

You said you are starting from zero on drones. This file is the reading path
that matches **this** project, in the order you actually need it. Everything
here is chosen because MavScope touches it - not because it is generally
interesting.

Read section 2 first. It is the mental model; without it the links in section 3
are just words.

---

## 1. How to use this file

- **Do not read everything.** Section 2 plus sections 3.3 (MAVLink) and 3.5
  (Rust) is roughly 90% of what an interviewer will probe.
- **Read one topic, then go and look at the code that implements it.** Every
  topic below names the file it corresponds to. Reading the docs and then the
  code is what makes it stick.
- **You are not being asked to write Rust.** You are being asked to explain
  decisions. So focus on *why*, not syntax.

Time budget that is realistic for a final-year student with other work:
**about 10 focused hours** to be genuinely comfortable, spread over a week.

---

## 2. The mental model (read this before anything else)

A drone is a flying machine with three software layers stacked on top of each
other:

| Layer | What it does | In this project |
| --- | --- | --- |
| **Flight controller firmware** (the autopilot) | Stabilises the aircraft, runs the control loops, decides how to fly a mission | ArduPilot - we do not write this |
| **Communication protocol** | The binary language the autopilot and a ground station speak | MAVLink - this is what we decode |
| **Ground station** | A human-readable cockpit: shows state, sends commands | **MavScope** - this is what you are building |

The key idea: **a drone is constantly narrating itself.** Ten to fifty times a
second the autopilot broadcasts small binary messages - "I am armed", "my
latitude is X", "my battery is at 71%". Anyone listening can reconstruct the
flight without asking. That narration is *telemetry*.

So the project is not really "drone software". It is a **protocol decoder with a
display attached**. That framing is worth saying out loud in an interview,
because it is honest about what the work is.

Three terms you will need immediately:

- **SITL** (Software In The Loop): the real autopilot firmware compiled to run
  on a laptop, thinking it is flying a simulated aircraft. Gives you real
  telemetry with no hardware.
- **Ground station (GCS)**: the software a human uses to watch and command the
  drone. Real examples: QGroundControl, Mission Planner. MavScope is a small
  one.
- **Frame**: one packet on the wire - a header, a payload, and a checksum. All
  of `src/frames.rs` is about this.

---

## 3. Topic by topic

### 3.1 Drones in general (start here, ~1 hour)

- **ArduPilot Copter documentation** - <https://ardupilot.org/copter/docs/>.
  Read only: *Introduction*, *Flight Modes*, *Arming the Motors*, and *Failsafe*.
  Those four pages give you the vocabulary every other document assumes.
- **PX4 documentation** - <https://docs.px4.io/>. A different autopilot from
  ArduPilot; you do not need it, but skimming its *Concepts* page is the fastest
  way to see what is common across all autopilots versus what is brand-specific.
- Book, optional and free: *Small Unmanned Aircraft: Theory and Design*
  (Beard & McLain, BYU). The flight-dynamics chapters are beyond what you need;
  the early chapters on what a UAV system comprises are excellent. Search for
  the free PDF from the BYU MAGICC lab.

What you must be able to say afterwards: what an autopilot is, what "armed"
means, what RTL (Return To Launch) is, what a failsafe is, and what a flight
mode is.

### 3.2 ArduPilot and SITL (~1 hour)

- **SITL overview** -
  <https://ardupilot.org/dev/docs/sitl-simulator-software-in-the-loop.html>.
- **`sim_vehicle.py` options** (the launcher SITL uses) -
  <https://ardupilot.org/dev/docs/using-sitl-for-ardupilot-testing.html>.
- **ArduPilot developer docs root** - <https://ardupilot.org/dev/>.

The one thing to understand: SITL emits MAVLink on UDP port 14550 by default.
That single fact is why MavScope listens where it does.

If Docker is available, the container route in `README.md` is the least painful
install. If it is not, **do not spend days on ArduPilot** - the mock sender
exists precisely so the project is not blocked. Say that plainly in an
interview; it shows judgement rather than a gap.

### 3.3 MAVLink - the actual subject of this project (~3 hours, highest value)

This is the material to know cold.

- **Developer guide index** - <https://mavlink.io/en/>. Start at *MAVLink
  Basics*.
- **Serialization / packet format** - <https://mavlink.io/en/guide/serialization.html>.
  This is the page that explains field ordering, the checksum, and the CRC extra
  byte. Read it twice. It maps one-to-one onto `src/frames.rs`.
- **MAVLink 2** - <https://mavlink.io/en/guide/mavlink_2.html>. Covers the
  24-bit message ID, payload truncation, and message signing - all three appear
  in the frame parser.
- **Message definitions** - <https://mavlink.io/en/messages/common.html>. The
  reference for every message you decode. Learn to read one table: field name,
  type, units, description, and the "CRC extra" value at the bottom.
- **Message signing** - <https://mavlink.io/en/guide/message_signing.html>.
  Optional, but it is the answer to "how do you stop someone injecting fake
  telemetry?", which is exactly the kind of question a defence interviewer
  asks.

**The four MAVLink facts that will be tested:**

1. Hex `0xFD` starts a v2 frame; `0xFE` starts v1.
2. The message ID is **24-bit little-endian**. v1 used one byte.
3. The checksum is CRC-16/MCRF4XX, covering length-through-payload, plus a
   per-message **CRC extra** byte.
4. Payload fields are ordered by **size, largest first**, not by the order they
   appear in the XML. This is the single most common source of bugs in hand-
   written decoders, and Phase 3 will deal with it directly.

### 3.4 Ground stations you can compare against (~30 min)

- **QGroundControl** - <http://qgroundcontrol.com/>. Install it.
- **Mission Planner** - <https://ardupilot.org/planner/>.

Install QGroundControl once and fly the SITL drone with it. Ten minutes of
watching a real ground station tells you more about what MavScope should show
than any document. It is also a fair answer to "how is yours different?" - yours
is a decoder you wrote and can explain line by line, not a product.

### 3.5 Rust (~3 hours, only what this project uses)

You do not need to write Rust, but you must not be frightened by the files.

- **The Rust Book** - <https://doc.rust-lang.org/book/>. Read chapters 1-6,
  then 9 (error handling), 10 (traits and lifetimes), and 16 (concurrency).
  Skip the rest for now.
- **Rust by Example** - <https://doc.rust-lang.org/rust-by-example/>. Better
  than the Book when you want to see a construct working rather than explained.
- **The Tokio tutorial** - <https://tokio.rs/tokio/tutorial>. Chapters 1-4.
  This is the async runtime behind the receive loop.
- **`clap` documentation** - <https://docs.rs/clap/latest/clap/>. Only the
  derive examples matter.
- **`ratatui` documentation** - <https://ratatui.rs/>. Needed in Phase 4.

Specific Rust concepts that appear in `src/frames.rs`, in the order you will hit
them:

| Concept | Where it matters |
| --- | --- |
| `&[u8]` slices and indexing | Reading bytes out of the receive buffer |
| `Result<T, E>` and `?` | Every parse step returns an error instead of panicking |
| `enum` with data (tagged unions) | `FrameError` carries *why* a frame was rejected |
| Borrowed struct fields | `ParsedFrame<'a>` points into the buffer, no copy |
| `u8` / `u16` / `u32` and casts | Bit widths are the whole point of a binary protocol |
| `impl Display` | Turning an error enum into a readable message |
| `#[cfg(test)] mod tests` | Unit tests live next to the code they test |

### 3.6 Networking and UDP (~45 min)

- **Beej's Guide to Network Programming** - <https://beej.us/guide/bgnet/>.
  Read the intro and the UDP sections. Skip the C API details; the concepts are
  what matter.
- **Wireshark** - <https://www.wireshark.org/>. Optional but powerful: capture
  `lo` / loopback, filter `udp.port == 14550`, and *see* the frames. Do this
  once and the hex dump in the terminal stops being abstract.

### 3.7 Binary protocols and checksums (~45 min, optional, very high payoff)

- **A Painless Guide to CRC Error Detection Algorithms**, Ross Williams. The
  classic explanation of what a CRC actually computes. Search the title; it is
  freely available.
- **The CRC catalogue** - <https://reveng.sourceforge.io/crc-catalogue/>. Where
  the `0x6F91` check value in our test comes from. Being able to say "my
  implementation is verified against the published catalogue value, not against
  itself" is a strong answer.

---

## 4. Vocabulary you must not fumble

| Term | Meaning | Why it matters here |
| --- | --- | --- |
| Telemetry | The stream of state data a vehicle broadcasts | The entire project |
| Frame | One packet on the wire, with header and checksum | `src/frames.rs` |
| Payload | The message-specific bytes inside a frame | Decoded in Phase 3 |
| Message ID | Which message this is (24-bit in v2) | Selects the payload layout |
| CRC extra | Per-message checksum seed | Verifies layout agreement |
| Sequence | Wrapping 0-255 counter | Detects packet loss |
| Dialect | The XML set of message definitions | `common.xml` is the main one |
| GCS | Ground Control Station | What MavScope is |
| SITL | Autopilot firmware running as a simulator | Our data source |
| Arming | Enabling motors - the drone will fly | Shown on the dashboard |
| Flight mode | How the autopilot behaves (STABILIZE, LOITER, AUTO...) | Shown on the dashboard |
| RTL | Return To Launch - autonomous come-home | Failsafe behaviour |
| Failsafe | Automatic action when the link is lost | Why link silence is an alert |
| Geofence | A boundary the aircraft should not cross | Phase 6 stretch |
| EKF | Extended Kalman Filter - fuses sensors into one estimate | Where position comes from |
| HDOP | Horizontal Dilution Of Precision - GPS quality | A GPS field you will decode |
| Airspeed | Speed through the air (needs a pitot tube) | `VFR_HUD` |
| Groundspeed | Speed over the ground (from GPS) | `VFR_HUD` |
| Attitude | Roll, pitch, yaw - orientation in space | `ATTITUDE` |
| RSSI | Received Signal Strength Indicator | Link-quality intuition |

---

## 5. One-week plan that actually fits in a week

| Day | Do this | Time |
| --- | --- | --- |
| 1 | Section 2 of this file, then ArduPilot *Introduction* + *Flight Modes* | 1.5 h |
| 2 | MAVLink *Basics* + *Serialization*. Then read `src/frames.rs` top comment | 1.5 h |
| 3 | MAVLink *v2* page + pick three messages from `common.html` and read their tables | 1.5 h |
| 4 | Rust Book ch. 1-6, skimming. Then re-read `src/frames.rs` and `src/link.rs` | 2 h |
| 5 | Tokio tutorial ch. 1-4. Run the demo in `WALKTHROUGH.md` and narrate it aloud | 1.5 h |
| 6 | Install QGroundControl, fly SITL, watch the same data in a real GCS | 1 h |
| 7 | Rehearse the interview questions at the end of each `WALKTHROUGH.md` phase | 1 h |

---

## 6. The defence / India context (for the application, not the code)

You are applying to DRDO and iDEX, so know what those are and why this project is
relevant to them - without overclaiming.

- **iDEX** (Innovations for Defence Excellence) - <https://idex.gov.in/>.
  The MoD's innovation programme: problem statements come from the armed forces
  and defence PSUs, and startups or individuals propose solutions. Note the
  internship entry: final-year undergraduates and postgraduates, age limit 26.
- **DRDO** - <https://www.drdo.gov.in/>.
- **DGCA Drone Rules (India)** - <https://www.dgca.gov.in/>. Worth knowing that
  Indian airspace regulation distinguishes drone categories by weight and
  requires registration and remote ID.

**How to frame MavScope honestly.** Do not claim it is a counter-drone system.
Say what is true:

> "This is a ground station: it decodes an open telemetry protocol, validates
> every frame cryptographically, and presents flight state. The same three skills
> - binary protocol parsing, checksum validation, and live state handling - are
> the foundation of drone forensics and of telemetry-link analysis, which are
> active defence problem areas. The hand-written parser matters because in a
> security context you cannot trust a library you have not verified."

That is accurate, technically specific, and does not inflate the scope. Defence
interviewers respect a bounded claim far more than a grand one.

---

## 7. What to read before each phase

| Phase | Read first |
| --- | --- |
| 2 (decode messages) | `common.html` entries for HEARTBEAT, GPS_RAW_INT, ATTITUDE, BATTERY_STATUS |
| 3 (hand-rolled parser) | MAVLink *Serialization*, especially field ordering and CRC extra |
| 4 (TUI) | `ratatui` docs, "hello world" and layout examples |
| 5 (log and replay) | `serde` + `serde_json` docs; the JSONL format is one JSON object per line |
| 6 (alerts, geofence) | ArduPilot *Failsafe* page, and the haversine distance formula |

---

## 8. A note on what "learning a domain" means here

You do not need to become a drone engineer. You need to be able to answer, in
your own words, three questions:

1. **What is flowing over the wire, and why is it binary?**
2. **How do I know the bytes are correct?** (checksum, CRC extra, why both)
3. **What did I do when the data was bad or missing?** (counters, `--` on the
   dashboard, never crash)

Those three answers cover roughly 80% of the technical questions a defence panel
will ask about a telemetry decoder. The rest is detail you can look up.
