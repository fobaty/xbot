# Architecture

## Components

```
RC TX ──CRSF──> XR1 ──UART1──┐
BNO055 ──I2C1───────────────┤
VL53L5CX ──I2C0─────────────┤
USB ──CDC-ACM────────────────┼──> Pico 2 W ──USART2──> STM32F103 ──> hub motors
RPi ──PIO UART───────────────┘         │
  ├── web UI / AP+STA                  └──> telemetry / blackbox / defmt
  └── LiDAR (USB) · maps · navigation · I2S mic (capture, noise log)
  └── BQ34Z100-G1 pack gauge (I2C1, 0x55; monitor only)
```

The Pico is the only real-time bridge and safety authority. It runs the
speed-mode balance cascade, command arbitration and watchdog, and it arms on a
console heartbeat, a radio switch edge or a mission ARM request. The STM32F103
keeps the power stage and its own FOC/current and wheel-speed loops, so the Pico
commands wheel speed rather than torque; it is the only board that drives the
motors. The Pico keeps the BNO055 22-byte calibration profile in the last 4 KiB
of its QSPI flash and restores it at boot; the verified profile satisfies the
accelerometer side of the arm gate while the live `CALIB_STAT` accelerometer
level can stay below 3. The mission computer owns the web UI, the UART transport
and the browser deadman; it proposes setpoints, requests mission arming and can
ask for an explicit stop, and the Pico decides whether that request passes the
shared safety gate.

An optional forward VL53L5CX-class ToF lives on its own I2C0 bus and streams an
8×8 grid to the mission service as five chunked frames per complete frame. Its
gate runs on the Pico after arbitration and before the controller, so it can withhold
forward motion under console, radio or mission authority alike. It is an
assist, not a safety-rated interlock: it may only remove forward motion, never
arm, raise a limit or disable balancing, and a missing or stale frame opens it.

A TI BQ34Z100-G1 coulomb counter is on the mission computer's I2C1 bus at
`0x55`; the header readout and Settings card show its live voltage, current,
state of charge, temperature and flags through `GET /api/gauge`, plus a
configurable multi-day voltage/current history (30 days by default) at
`GET /api/gauge/history` recorded by a 5 s background sampler and persisted
under `[gauge] history_file` across restarts, with separate charged and
discharged mAh/Wh totals per selected period and Pi-off gaps reconciled from the
gauge's remaining capacity.
It is a monitor only: it does not replace the BMS or the
Pico voltage limits, and its readings are not yet in Pico telemetry or control
([`bq34z100.md`](bq34z100.md)). The durable mission log under
`[logging] directory` embeds a fresh gauge reading in its 1 Hz unified sample
and integrates discharge energy into per-mode totals for analysis
(`GET /api/log/history`).

One WS2812B pixel on GP6 (PIO0 state machine 2, one DMA channel) carries motion
and status. It is the only output besides the motor command and it is strictly
display-only: a separate 20 ms task samples the newest feedback, the mainboard
frame age, the state machine and the pack voltage under one lock, and writes the
pixel only when the colour changes. Nothing in the indicator can change a
setpoint, a limit or the arm decision.

## Crate split

| Crate | Path | Property |
|---|---|---|
| `xbot-core` | `firmware/pico2w/core/` | `no_std`, `forbid(unsafe_code)`, I/O-free, host-tested; owns the ToF gate |
| Pico firmware | `firmware/pico2w/fw/` | Embassy hardware tasks, separate target workspace, added at build step 4; `codec/` is host-tested |
| `xbot-console` | `app/xbot-console/` | Host desktop console: USB link, telemetry, logs, recording |
| `xbot-mission` | `app/xbot-mission/` | RPi web service: Axum UI over TLS with a local CA, UART transport, mission deadman, ToF grid reassembly, 50 Hz motion trace recorder, tuning snapshot, JSONL mission journal, read-only BQ34Z100-G1 gauge and history, LiDAR USB task, in-process navigation pump, authenticated remote observation/setpoint feed for a command post, lazy CSI camera, capture-only audio and noise log, SWD diagnostics |
| `xbot-node` | `app/xbot-node/` | Early RPi setpoint-mapping prototype, kept host-tested |
| `xbot-lidar` | `app/xbot-lidar/` | I/O-free STL-27L frame parser and revolution builder; no dependencies, `forbid(unsafe_code)` |
| `xbot-nav-core` | `app/xbot-nav-core/` | I/O-free odometry, scan matching, occupancy map, localisation, planning and following; no dependencies, `forbid(unsafe_code)` |
| `xbot-map` | `app/xbot-map/` | Offline mapping pass and goal check: a recorded run in, a checksummed map out; wheel replay includes pose-graph loop closure |
| `xbot-remote` | `app/xbot-remote/` | Versioned observation-feed and setpoint wire protocol shared by the robot and a command post |
| `xbot-command` | `app/xbot-command/` | Command post: local-CA HTTPS client, remote map/navigate sessions, `map`/`navigate` CLI; never arms the robot |
| `xbot-metrics` | `app/xbot-metrics/` | Offline 50 Hz motion feature report, candidate set, diagnostic findings and entity catalog; never edits robot.toml, firmware or a recording |
| `xbot-advisor` | `app/xbot-advisor/` | Offline condition labels, deterministic classifier training, hold-out evaluation and advisory profile proposals from recorded runs; never edits robot.toml, firmware or a recording and has no control path |
| `xbot-sim` | `app/xbot-sim/` | Host simulator for torque-mode balance gains, simulator-only Simplex/residual evidence, offline longitudinal speed replay, bounded deterministic calibration and candidate-profile envelope filtering; owns no robot numbers and has no firmware or hardware path |
| `xbot-record` | `app/xbot-record/` | Versioned JSONL scan/odometry/health recording; no device access |

`xbot-mission` serves an embedded single-page UI, keeps a session cookie and
streams SETPOINT frames at the configured control period. It decodes
TELEMETRY, DETAIL, MOTION, TOF and chunked `TOF_GRID 0x0E` frames into one
snapshot (the legacy `TOF 0x09` frame is expanded for older images); the
snapshot also carries the compiled tuning/limits, home and IMU calibration,
bench state, ToF overlay settings, the latest motion trace state and
navigation health. It archives telemetry and detail to a rotating
JSONL file with a 1 Hz unified mode/sensor/energy journal and mirrors the tail
to the page. An explicit stop travels as a short `MISSION_FLAG_DISARM`
burst, retried until telemetry confirms `IDLE`. The browser sends a small tick
body while the page is visible; the service streams arm-flagged SETPOINT
frames at the control period, and the Pico expires mission authority on its own
after `mission_authority_window_ms` without one. The startup lease bounds only
the wait for the first accepted tick after ARM. After that first tick, a
browser tick gap past `[time] command_timeout_ms` enters semi-managed degraded
mode instead of releasing authority: the service keeps the arm heartbeat and
the last accepted manual command at `[mission] degraded_speed_fraction` while
the Pico ToF gate stays active, then ramps speed back when ticks resume. An
engaged navigation route keeps its fresh autonomous follower setpoints at
full speed. Explicit STOP/DISARM, sleep, stale
telemetry, link loss, Pico authority loss and the startup deadline still
release authority. Deployment scripts, systemd units and the NetworkManager
AP/STA manager live in `deploy/mission/`.

Mission automation is a separate layer inside the same service: a file-backed
task store, a scheduler, a bounded executor and a validated application catalog.
It is designed in [`apps.md`](apps.md) and is not part of the control path. Tasks
can log, wait and publish events; they cannot arm the robot, open a device or
send a setpoint. A future motion capability stays inside an operator-held lease
and the same Pico gate. The data root is the systemd `StateDirectory`
(`/var/lib/xbot`), with human-editable `tasks/` and `apps/` directories and a
rotated `runs/history.jsonl` audit.

Perception is a third mission module beside the transport and the UI. A LiDAR
task owns `/dev/xbot-lidar`, parses the STL-27L stream through `xbot-lidar` and
publishes the newest revolution and its health; `xbot-nav-core` localises that
scan against a saved map, plans and follows a path, and the navigation pump
writes the resulting wheel speeds through the ordinary mission gate. The map
file is produced offline by `xbot-map` from a `xbot-record` run, so the
reference never moves under a live plan. Scans, odometry and goals never grant
authority: a stale scan, refused match or missing map holds zero wheel speeds;
a browser tick stall keeps the goal engaged with fresh follower setpoints at
full speed until ticks resume. The Pico still arbitrates every frame and lets the radio
stick win. The driver and navigation cores are I/O-free, so the same code runs
on the robot or on a command post (`xbot-command`) while the robot only executes
gated setpoints and keeps balancing without the host. Wheel replay closes loops
in an SE(2) pose graph before saving so larger maps stay consistent; a lost
command post expires remote motion to zero on the robot.

`core/` owns units, filters, controllers, protocol codecs, the state machine,
the config schema, the forward ToF gate and the display-only motion policy.
`fw/` owns IMU, mainboard link, balance tick, USB console, radio, mission link,
forward ToF, WS2812 indicator and watchdog tasks. No hardware access exists in
`core/`.

### Mission modules (planned)

The automation foundation adds a self-contained module beside the existing
transport and web code, so the control path keeps its current shape:

| Module | Ownership |
|---|---|
| `automation::model` | `Task`, `Trigger`, `Step`, `Run`, validation |
| `automation::store` | data root, atomic TOML writes, JSONL audit, scheduler anchors |
| `automation::scheduler` | due-time evaluation, one active run per task, concurrency cap |
| `automation::executor` | step loop, cancellation, timeout, dry-run |
| `automation::apps` | manifest discovery, capability validation |
| `automation::api` | `/api/v1` handlers, auth reuse, error mapping |

The engine receives only a narrow host interface for `log` and `emit`. It has no
handle to the UART, the network manager or the control state, which makes the
authority boundary a compile-time property rather than a convention.

## Engineering rules

- Pure computation crates use `#![forbid(unsafe_code)]`; hardware crates use
  `#![deny(unsafe_code)]` with a small reviewed HAL module.
- No heap in control or ISR paths: static buffers, `heapless`, fixed arrays.
- No `unwrap`, `expect` or `panic!` in production control or transport paths;
  typed errors lead to a defined safe state.
- Commands are latest-value; telemetry may drop. Bounded queues have an
  explicit overflow policy.
- Assistive sensors may only remove motion. The forward ToF gate clamps speed
  after arbitration; it never adds motion, arms the robot or widens a limit.
- The pack gauge is monitor-only. No gauge reading may gate an arm request, a
  setpoint or a safety limit; the BMS and the Pico voltage thresholds remain
  authoritative.
- Validate before applying: length → version → CRC → sequence → age → range.
- No blocking I/O, logging or flash writes in the balance path (period in
  `robot.toml`). Use deferred
  logging and counters.
- Release profile: `opt-level = 3`, LTO, one codegen unit, `panic = "abort"`.
- Host tests cover unit behaviour, golden vectors, corrupt/truncated/stale
  frames and deterministic random streams.

## Build order

The executable runbook for these steps, including tool installation and flash
commands, is [`getting-started.md`](getting-started.md).

1. Freeze hardware truth (`docs/wiring.md`, `docs/hardware.md`, `docs/bom.md`,
   `robot.toml`).
2. STM32F103 bench bring-up with the pinned C firmware, wheels lifted.
3. Pico `core/` with host tests and green quality gates.
4. Pico `fw/` and USB console, still wheels lifted, no arming.
5. Radio ingest, channel map, arming gate and failsafe, with approval.
6. Mission computer link, `xbot-mission` web service and deployment scripts.
7. Mission automation: task store, scheduler, `/api/v1` and app registry as
   specified in [`apps.md`](apps.md); no motion steps before the safety review.
8. Rust FOC replacement only after stable balance, using measured golden vectors.

## Quality gates

```
cargo fmt --all -- --check
cargo check --workspace --all-targets
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings
```

No change to the control path is complete without before/after jitter evidence
from a spare GPIO and a logic analyser, or an explicit statement that the path is
unchanged.
