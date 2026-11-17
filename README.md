# MavScope

A MAVLink telemetry decoder and terminal ground station, written in Rust.

MavScope receives the MAVLink v2 telemetry stream that an ArduPilot drone emits,
decodes it, and renders the vehicle's live flight state in a terminal dashboard.
It also logs every decoded message to disk and can replay a recording back
through the same code path.

It is built to be read as well as run: the wire format is hand-parsed and
documented byte by byte, so the protocol knowledge is visible in the code rather
than hidden inside a library.

**Status: Phase 1 of 6 (UDP listener and raw frame parsing).** The decoder
receives MAVLink v2 frames over UDP, validates them, and reports them; payload
decoding is Phase 3. Each phase is delivered and reviewed separately; see
`WALKTHROUGH.md` for what each phase contains and how to explain it.

**New to drones?** Read `LEARNING.md` first - it is a reading path matched to
this project, with a one-week plan and the vocabulary an interviewer will use.

---

## What it will do

| Capability | Phase | State |
| --- | --- | --- |
| Receive MAVLink over UDP, count packets and CRC errors | 1 | done |
| Decode the core telemetry message set into live state | 2 | next |
| Hand-rolled frame parser (magic, CRC-16/MCRF4XX, CRC extra) | 3 | |
| Terminal dashboard with attitude indicator and link stats | 4 | |
| JSONL logging and timed replay | 5 | |
| Alerts and geofence warnings | 6 (stretch) | |

---

## Requirements

- **Rust** stable toolchain (tested on 1.98.1), `cargo` and `cargo clippy`
- **A drone to talk to**, which means either:
  - ArduPilot SITL (Software In The Loop) — preferred, see below, or
  - the built-in mock sender — available from Phase 1 and enough for the whole
    of Phases 1-5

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

From Phase 1, `mavscope mock` emits valid MAVLink v2 `HEARTBEAT`, `GPS_RAW_INT`,
`ATTITUDE`, `SYS_STATUS` and `BATTERY_STATUS` frames to
`127.0.0.1:14550` with known, fixed values. This exists so development is never
blocked on a SITL install, and so tests can assert exact expected values instead
of "something arrived".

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

Each frame prints as one line, and the session ends with a reconciliation:

```
[000001] HEARTBEAT              msgid=0   len=9   seq=0   sys=1 comp=1 crc=0x8BD9
[000002] SYS_STATUS             msgid=1   len=31  seq=1   sys=1 comp=1 crc=0x0F11
...

--- link summary ---
  datagrams received : 12
  frames decoded     : 12
  checksum errors    : 0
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
| `--max-frames` | live | stop after N good frames (`0` = until Ctrl-C) |
| `--max-datagrams` | live | stop after N datagrams (`0` = until Ctrl-C) |
| `--frames` | mock | frames to send (`0` = until interrupted) |
| `--rate` | mock | frames per second (`0` = unthrottled) |

Ctrl-C stops the listener cleanly and prints the summary.

`replay` arrives in Phase 5.

---

## Decoded message set

Definitions come from the official MAVLink **common** dialect, not from memory.
Phase 3 hand-parses the first two; the rest go through the `mavlink` crate.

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
cargo build
cargo test
cargo clippy --all-targets -- -D warnings
```

Clippy is run with `-D warnings` so a warning is a build failure rather than
something that quietly accumulates.

## Project layout

```
mavscope/
  Cargo.toml
  src/
    lib.rs         library root (exists so tests can link the decoder)
    main.rs        process entry point and CLI dispatch
    link.rs        UDP bind, receive loop, mock sender   (Phase 1, done)
    frames.rs      MAVLink v2 envelope parsing and CRC  (Phase 1, done)
    messages.rs    decoded message types                (Phase 2)
    state.rs       LinkStats, then TelemetryState       (Phase 1, growing)
    log.rs         JSONL write and replay               (Phase 5)
    ui.rs          ratatui dashboard                    (Phase 4)
  tests/
    live_capture.rs  mock sender -> real receiver, over a real socket
  AGENTS.md        condensed brief for future sessions
  LEARNING.md      reading path for someone new to drones
  WALKTHROUGH.md   plain-language guide and interview prep
```
