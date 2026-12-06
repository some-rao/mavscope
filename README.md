# MavScope

A MAVLink telemetry decoder and terminal ground station, written in Rust.

MavScope receives the MAVLink v2 telemetry stream that an ArduPilot drone emits,
decodes it, and renders the vehicle's live flight state in a desktop dashboard
(Tauri 2.0), with a plain-text terminal snapshot for headless use. Captures can
be written to a JSONL log and replayed at their original rate, and the decoder
raises alerts for low battery, GPS loss, a silent link and leaving a geofence.

It is built to be read as well as run: the wire format is hand-parsed and
documented byte by byte, so the protocol knowledge is visible in the code rather
than hidden inside a library.

**Status: Phase 6 of 6 (alerts), complete.** The decoder receives MAVLink
v2 frames over UDP, validates them, decodes the seven core messages into live
flight state, and can show that state either as a one-second text snapshot or in
a desktop window with an artificial horizon. `HEARTBEAT` and `GPS_RAW_INT` are
also decoded a second time, by hand, at documented byte offsets, and the two
implementations are compared on every one of those frames. `live --log FILE`
writes every decoded frame to JSONL, and `replay FILE` runs the capture back
through the same decoder at its original rate (scaled by `--speed`). Alerts for
low battery, GPS loss, link silence and the geofence are evaluated in the same
shared loop and shown in the snapshot, the window and every replay. Each phase
was delivered and reviewed separately; see `WALKTHROUGH.md` for what each phase
contains and how to explain it.

**New to drones?** Read `LEARNING.md` first - it is a reading path matched to
this project, with a one-week plan and the vocabulary an interviewer will use.

---

## What it will do

| Capability | Phase | State |
| --- | --- | --- |
| Receive MAVLink over UDP, count packets and CRC errors | 1 | done |
| Decode the core telemetry message set into live state | 2 | done |
| Hand-written `HEARTBEAT` / `GPS_RAW_INT` decoders, cross-checked live | 3 | done |
| Desktop dashboard (Tauri 2.0) with attitude indicator and link stats | 4 | done |
| JSONL logging and timed replay | 5 | done |
| Alerts and geofence warnings | 6 (stretch) | done |

---

## Requirements

- **Rust** stable toolchain (tested on 1.98.1), `cargo` and `cargo clippy`
- **A drone to talk to**, which means either:
  - ArduPilot SITL (Software In The Loop) — preferred, see below, or
  - the built-in mock sender — available from Phase 1 and enough for the whole
    of Phases 1-5
- For the desktop dashboard only: the **WebView2 runtime** (preinstalled on
  Windows 11). **No Node.js and no npm are needed**: the window is plain HTML,
  CSS and JavaScript, embedded by Tauri at compile time. The CLI and the text
  snapshot need neither WebView2 nor Node.

Nothing else. There is no database, no external service, no hardware.

### Install Rust (if needed)

Windows (PowerShell):

```powershell
winget install Rustlang.Rustup
```

Or download `rustup-init` from <https://rustup.rs>. Then confirm:

```powershell
rustc --version
cargo --version
cargo clippy --version
```

If `cargo clippy` is missing:

```powershell
rustup component add clippy
```

---

## Running the drone (ArduPilot SITL)

SITL runs the real ArduPilot autopilot firmware as a normal program on your
machine and streams MAVLink exactly as the flight controller would. It is the
most realistic test signal available without hardware.

### Option A — Docker (preferred)

> **Verification status: not yet verified in this environment.** The Docker CLI
> is installed on the author's machine but the Docker daemon was not running at
> the time of writing, so these commands are the documented procedure rather
> than a tested transcript. Phase 1 verifies them before relying on them.

Start Docker Desktop first, confirm the daemon is up:

```powershell
docker info --format '{{.ServerVersion}}'
```

Then run SITL. The container needs to publish the MAVLink UDP port back to the
host, which is what `--network host` does. On **Linux** and **macOS**:

```bash
docker run --rm -it --network host ardupilot/ardupilot-dev
```

On **Windows** `--network host` does not exist, so publish the port explicitly:

```powershell
docker run --rm -it -p 14550:14550/udp ardupilot/ardupilot-dev
```

Inside the container, start the simulator:

```bash
sim_vehicle.py -v ArduCopter --console --map
```

MAVLink then flows to `127.0.0.1:14550` on the host, which is MavScope's default.

If the image tags differ on your Docker Hub, check
<https://hub.docker.com/r/ardupilot/ardupilot-dev> for the current tag. A stock
`ubuntu:24.04` container with the ArduPilot source built inside it is the
fallback route and is documented in the ArduPilot dev docs.

### Option B — native build

```bash
git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git
cd ardupilot
./Tools/environment_install/install-prereqs-ubuntu.sh -y
. ~/.profile
./waf configure --board sitl
./waf copter
cd Tools/autotest
./sim_vehicle.py -v ArduCopter --console --map
```

Windows users: run this in WSL2, not PowerShell. ArduPilot's build system is
POSIX-oriented and the native Windows path is not supported.

`sim_vehicle.py` supports `--out` to add extra MAVLink endpoints, which is how a
second consumer can listen without disturbing the built-in console:

```bash
./sim_vehicle.py -v ArduCopter --out udp:127.0.0.1:14551
```

### Option C — mock sender (always works)

`mavscope mock` emits valid MAVLink v2 `HEARTBEAT`, `SYS_STATUS`, `GPS_RAW_INT`,
`ATTITUDE`, `GLOBAL_POSITION_INT`, `VFR_HUD` and `BATTERY_STATUS` frames to
`127.0.0.1:14550`. It describes an armed ArduCopter quadrotor in `LOITER` over
Bengaluru at 920 m, with 11 satellites, 12.3 V and 75 % battery. The first lap is
exactly those constants and later laps add a gentle bank and climb, so tests can
assert exact numbers while a live demo still moves.

This exists so development is never blocked on a SITL install, and so the tests
can assert expected values instead of "something arrived".

---

## Running MavScope

Two terminals. **Terminal 1** - the decoder:

```powershell
cargo run --release -- live
```

**Terminal 2** - a drone to talk to, if SITL is not running:

```powershell
cargo run --release -- mock --frames 12 --rate 2
```

Each frame prints as two lines - the envelope, then the decoded value - and the
session ends with the final flight state and a reconciliation:

```
[000001] HEARTBEAT              msgid=0   len=9   seq=0   sys=1 comp=1 crc=0xD4DC
           -> ARDUPILOTMEGA QUADROTOR  mode LOITER  armed YES
[000002] SYS_STATUS             msgid=1   len=31  seq=1   sys=1 comp=1 crc=0xCE00
           -> load 25.0 %  comm drop 0.12 %  battery 12.3 V 8.1 A
...

+-- MavScope -------------------------------------------------------------------
| vehicle   ARDUPILOTMEGA QUADROTOR
| mode      LOITER   armed YES
| status    ACTIVE
| attitude  roll  +15.0  pitch   -0.2  yaw  171.9 deg
| gps       3D_FIX  sats 11  hdop 1.2
| position  12.971600, 77.594600  alt 920.0 m  rel 12.5 m  hdg 90.0
| airspeed  12.0 m/s  ground 11.5 m/s  climb +0.3 m/s  thr 55 %
| battery   12.3 V  8.1 A  75 %
| messages  14 decoded  (0 other)
| verify    4 hand-parsed frames checked  (0 mismatches)
| link      14 frames  0 crc errors  0 decode errors  0 unknown  newest 0.0 s
+-------------------------------------------------------------------------------

--- link summary ---
  datagrams received : 14
  frames decoded     : 14
  checksum errors    : 0
  payload errors     : 0
  unknown message id : 0
  bad magic          : 0
  unsupported version: 0
  truncated          : 0
```

### Options

| Flag | Mode | Meaning |
| --- | --- | --- |
| `--port` | both | UDP port, default `14550` |
| `--hexdump` | live | print a hex dump beneath every frame |
| `--snapshot` | live | redraw the flight state once a second instead of per frame |
| `--max-frames` | live | stop after N good frames (`0` = until Ctrl-C) |
| `--max-datagrams` | live | stop after N datagrams (`0` = until Ctrl-C) |
| `--frames` | mock | frames to send (`0` = until interrupted) |
| `--rate` | mock | frames per second (`0` = unthrottled) |
| `--log FILE` | live | write every decoded frame to a JSONL log |
| `--battery-low PCT` | live, replay | warn at or below this charge, default `20` |
| `--gps-min-sats N` | live, replay | warn below this many satellites or without a 3D fix, default `6` |
| `--link-silence SECS` | live, replay | warn after this long without telemetry, default `3` |
| `--geofence-radius M` | live, replay | warn beyond this distance from the first fix, `0` = off |
| `--speed N` | replay | playback speed: `1` original, `2` double, `0` no delay |

### Logging and replay

`live --log capture.jsonl` appends one JSON object per decoded frame:

```json
{"t_ms":1762358400123,"msgid":0,"name":"HEARTBEAT","frame":"fd09000000010100000000..."}
```

`t_ms` is the wall-clock time in milliseconds since the Unix epoch, and `frame`
is the complete MAVLink frame in hex. Replay decodes that frame with the same
parser the live receiver uses - the log never stores decoded fields, so there is
no second decoder that could drift:

```powershell
cargo run --release -- replay capture.jsonl
cargo run --release -- replay capture.jsonl --speed 2   # twice as fast
cargo run --release -- replay capture.jsonl --speed 0   # no delay
```

### Alerts

Four conditions are evaluated continuously and shown in the snapshot, the
desktop window and every replay:

| Alert | Raised when |
| --- | --- |
| `LOW BATTERY` | remaining charge is at or below `--battery-low` |
| `GPS LOSS` | the fix is below 3D, or fewer than `--gps-min-sats` satellites are used |
| `LINK SILENCE` | no telemetry has arrived for `--link-silence` seconds |
| `GEOFENCE` | the vehicle is farther than `--geofence-radius` metres from its first fix |

A missing value never raises an alert: no battery message is not 0 % battery.
The geofence reference is the first position seen - the launch point in a live
flight, the start of the log in a replay - so a capture that begins outside the
fence cannot retroactively alarm.

`--snapshot` is the mode to demo: it replaces the scrolling log with a single
block that refreshes once per second, which is what a ground station operator
actually watches. Before the first message arrives it shows `--` rather than
zeroes, because "no data yet" and "a reading of zero" are different facts.

Ctrl-C stops the listener cleanly and prints the final state and summary.

---

## Running the desktop dashboard

One command starts the window:

```powershell
cargo run --release --bin mavscope-app
```

The window begins listening on UDP `14550` as soon as it opens, so a running SITL
or mock sender is picked up immediately. It is a GUI executable in both debug and
release builds, so no console window appears beside it; parser diagnostics such
as `unknown message id ...` stay in the CLI. The port field and the **Listen** /
**Stop** buttons control the receiver; **Stop** frees the port, and **Listen**
binds it again. The status pill reports `live`, `listening` (no data yet) or
`idle` (no update for N seconds), so a silent link is visible rather than looking
like a healthy frozen display.

To drive it without SITL, leave the window open and run this in a second terminal:

```powershell
cargo run --release --bin mavscope -- mock --rate 20
```

The dashboard receives exactly the same events the text mode prints: Rust pushes
one state snapshot at most every 50 ms, and the window renders only the newest
one. Missing values show as `--`, never as `0`.

> Tauri sizes windows in **physical** pixels while CSS uses logical pixels. On a
> display scaled to 150-200% the window looks smaller in CSS terms, so the
> stylesheet has compact and stacked layouts that keep every readout reachable
> (and scroll if even that is too small). The window's default size is chosen so
> the full dashboard fits on a 1080p display at 162% scaling.

---

## Decoded message set

Definitions come from the official MAVLink **common** dialect, not from memory.
All seven are decoded through the generated `mavlink` crate. `HEARTBEAT` and
`GPS_RAW_INT` are additionally decoded by hand in `messages::manual`, at
documented byte offsets; the running program takes its numbers from that parser,
takes only the enumeration names from the crate, and compares the two on every
such frame. The snapshot's `verify` line counts those comparisons.

| Message | ID | What MavScope uses it for |
| --- | --- | --- |
| `HEARTBEAT` | 0 | Vehicle type, autopilot, flight mode, armed flag |
| `SYS_STATUS` | 1 | Sensor health, CPU load, link quality |
| `GPS_RAW_INT` | 24 | Fix type, satellites, lat/lon/alt, HDOP |
| `ATTITUDE` | 30 | Roll, pitch, yaw, and their rates |
| `GLOBAL_POSITION_INT` | 33 | Fused position, relative altitude, heading |
| `VFR_HUD` | 74 | Airspeed, groundspeed, throttle, climb rate |
| `BATTERY_STATUS` | 147 | Voltage, current, remaining charge |

---

## Development workflow

Every phase must leave the tree green:

```powershell
cargo build --workspace --all-targets
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings
cargo fmt --all -- --check
```

The `--workspace` flag matters: `src-tauri` is a second crate, so a plain
`cargo test` would silently skip the window code. Clippy is run with
`-D warnings` so a warning is a build failure rather than something that quietly
accumulates.

## Project layout

```
mavscope/
  Cargo.toml
  src/
    lib.rs         library root (exists so tests can link the decoder)
    main.rs        process entry point and CLI dispatch
    alerts.rs      low battery, GPS loss, link silence, geofence  (Phase 6, done)
    link.rs        UDP bind, receive loop, mock sender   (Phase 1, done)
    frames.rs      MAVLink v2 envelope parsing and CRC  (Phase 1, done)
    messages.rs    payload decoding, hand-written check   (Phase 2-3, done)
    state.rs       LinkStats and TelemetryState          (Phase 1-2, done)
    log.rs         JSONL write and timed replay          (Phase 5, done)
  src-tauri/       Tauri 2.0 desktop app                 (Phase 4, done)
    src/main.rs    thin binary entry point
    src/lib.rs     window setup, managed receiver state
    src/control.rs start/stop commands, event throttle  (Phase 4, done)
    src/view.rs    serializable SessionView + tests     (Phase 4, done)
    tauri.conf.json window, CSP, embedded frontend
    capabilities/  least-privilege permissions
    icons/         application icons                    (Phase 4, done)
  ui/              static frontend, no npm              (Phase 4, done)
    index.html     dashboard markup
    style.css      dark cockpit theme, responsive layouts
    main.js        bridge, rendering, attitude canvas
  tests/
    live_capture.rs   mock sender -> real receiver, over a real socket
    log_replay.rs     live capture -> JSONL -> replay, same decoded state
    parser_vectors.rs hand-written byte fixtures for HEARTBEAT and GPS_RAW_INT
  AGENTS.md        condensed brief for future sessions
  LEARNING.md      reading path for someone new to drones
  WALKTHROUGH.md   plain-language guide and interview prep
```
