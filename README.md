# XBOT

A self-balancing two-wheeled robot built from a stock hoverboard.

XBOT keeps the hoverboard's original STM32F103 mainboard as the motor/power
authority and adds a Raspberry Pi Pico 2 W as the real-time bridge and safety
authority. A Raspberry Pi Zero 2 W mission computer serves the web UI, proposes
setpoints, requests mission arming and can ask for an explicit stop; it never
commands motor torque directly, and the Pico decides whether every arm request
passes its safety gate. An optional forward ToF sensor lets the Pico withhold
forward motion near an obstacle, but it is an assist, not a safety-rated
interlock.

**New here?** Start with [`docs/getting-started.md`](docs/getting-started.md):
tools, current status and the full bring-up sequence.

## Demo

[![XBOT balancing demo](https://img.youtube.com/vi/aWsx9H0b8OE/maxresdefault.jpg)](https://youtu.be/aWsx9H0b8OE?si=LsEjhkYpsnoy29Fc)

Click the thumbnail to watch the robot in action on YouTube.

## Hardware used from the hoverboard

The robot is a stock hoverboard plus one added controller board. The mainboard
is neither replaced nor bypassed: it remains the only board that drives the
wheel motors.

| Donor part | Specification | Role |
|---|---|---|
| Mainboard | STM32F103RCT6, Cortex-M3 72 MHz, 256 KB flash, 48 KB RAM, 12 MOSFETs in two 3-phase bridges | FOC, current limits, power latch, telemetry; not a torque actuator node |
| Hub motors | 2× direct-drive brushless, about 350 W each, 3 hall sensors each, 6.5 in wheels | Drive and speed feedback |
| Battery | 10s2p Li-ion, 36 V nominal, 42.0 V full, about 30 V cutoff, 4.4 A·h, ~158 W·h, integrated BMS | Energy |
| Power button | Momentary input, firmware-held latch on PA5 | Power on/off; not an emergency stop |
| Charge port | BMS charge input | Charging |
| Hoverboard cables | 2× 4-pin cable, each with GND, 12/15 V and two signal wires | Mainboard command/feedback and debug/future hip link |

Discarded: both sideboards, the deck and the plastic covers. The sideboards
contain their own MCU, an MPU6050-class IMU, battery LEDs and optical footpad
sensors. They are UART slaves that transmit on the same two signal wires now
used by the Pico links, so keeping them connected would put two transmitters on
one line. Power-on is unaffected: the button and latch live on the mainboard.

Added to the robot:

| Part | Selection | Role |
|---|---|---|
| Real-time controller | Raspberry Pi Pico 2 W (RP2350, dual Cortex-M33 150 MHz, FPU, 520 KB SRAM, 4 MB flash) | Balance loop, arbitration, safety state machine, IMU, radio, links, motion indicator, watchdog |
| Radio transmitter | BetaFPV LiteRadio 3 Pro, ExpressLRS 2.4 GHz, 8 channels | Operator input; optional arming source |
| Radio receiver | RadioMaster XR1, ExpressLRS 2.4 GHz, CRSF output | CRSF stream into Pico UART1 |
| IMU | Bosch BNO055, 9-DOF with onboard fusion | Tilt and tilt rate for the balance loop; 22-byte calibration profile saved in reserved Pico flash and restored across resets and SWD reflashes |
| Forward ToF | ST VL53L5CX-class 8×8 multizone, 8×8 mode chunked on the wire, 3.3 V I/O on I²C0 | Forward obstacle assist; optional, and an assist rather than a safety interlock |
| Motion indicator | WS2812B-compatible smart LED, one pixel, `VDD` from 5.0 V through a silicon diode, GP6 data direct | Blue blink forward, red blink reverse, yellow blink armed and still, dim green disarmed, plus fault/link/pack codes; display-only |
| 360° LiDAR | LDROBOT STL-27L (D800) with CP2102 adapter, 921 600 8N1 | Scan source for mapping and waypoint navigation on the mission computer; perception only, never in the balance path |
| DC-DC | LM2596HVS buck, pack input, 5.0 V output, 2 A branch fuse | Pico 2 W, Raspberry Pi Zero 2 W, XR1, BNO055, ToF module, indicator strip and LiDAR adapter; everything except the mainboard |
| Mission computer | Raspberry Pi Zero 2 W | Wi-Fi access point or router client, web UI with read-only Wi-Fi channel diagnostics, mission link, LiDAR ingest, offline mapping and navigation, mission-arm heartbeat and stop requests; the Pico decides, the Pi never commands torque directly |
| Battery gauge | TI BQ34Z100-G1, I²C `0x55` on the Pi I2C1 bus, 1 MΩ / 22 kΩ divider and salvaged 5 mΩ low-side shunt | Pack voltage, current, state of charge, temperature and flags in the header and Settings card, plus multi-day history (30 days by default), mission history and journal energy totals; monitor only, never in the control or safety path |

The transmitter and receiver must be bound on the same ExpressLRS major version.
The radio is a command and arming input, not a safety path. Full specifications
live in [`docs/hardware.md`](docs/hardware.md); authoritative pins and cables
are in [`docs/wiring.md`](docs/wiring.md).

## Control architecture

```mermaid
flowchart TB
    TX["LiteRadio 3 Pro<br/>ELRS 2.4 GHz"]
    RX["XR1 receiver<br/>CRSF"]
    IMU["BNO055<br/>I2C"]
    TOF["VL53L5CX ToF<br/>I2C0"]
    PICO["Pico 2 W · RP2350<br/>balance, arbitration, safety, ToF gate"]
    MCU["Hoverboard mainboard<br/>STM32F103RCT6 · FOC"]
    MOT["2× hub motors"]
    BAT["10s2p pack"]
    OP["Operator<br/>phone, tablet or PC"]
    LIDAR["STL-27L LiDAR<br/>Pi USB OTG"]
    PC["Raspberry Pi Zero 2 W<br/>mission computer · web UI<br/>LiDAR ingest, mapping, navigation"]
    GAUGE["BQ34Z100-G1<br/>pack gauge · I2C1 0x55"]

    OP -->|"Wi-Fi · browser"| PC
    TX -->|"2.4 GHz · RC"| RX
    RX -->|"UART1 · CRSF"| PICO
    IMU -->|"I2C1"| PICO
    TOF -->|"I2C0 · 8×8"| PICO
    LIDAR -->|"USB · 921 600 8N1 scans"| PC
    GAUGE -.->|"I2C1 · monitor only"| PC
    PC -->|"PIO UART · setpoints, arm heartbeat, stop"| PICO
    PICO -->|"UART0 · commands"| MCU
    MCU -->|"feedback frames"| PICO
    BAT --> MCU
    MCU --> MOT
```

The operator opens the web UI in a browser on a phone, tablet or PC over Wi-Fi:
the mission computer serves its own access point, or joins a saved uplink to a
router while still serving the page. The RC path is separate: the LiteRadio 3 Pro
transmits to the XR1 receiver, which feeds the Pico over CRSF and never traverses
the mission computer. The LiDAR path is also local to the mission computer: a
STL-27L on the Pi USB OTG port feeds scans to the in-process navigator, which
localises against a saved map, plans a path and follows it with wheel speeds.
Those speeds pass the same mission gate and Pico arbitration as the browser
stick. The LiDAR is perception only: a missing sensor, stale scan, refused match
or lost link yields zero setpoints, and neither the sensor nor the navigator can
arm the robot or enter the balance loop. Recordings become maps offline with
`xbot-map`, or live from the 360° LiDAR & Live map card behind
`mission.toml [mapping]`; the live map stays a session aid and navigation only
loads a saved map. A TI BQ34Z100-G1 pack gauge on the
Pi I2C1 bus (dashed in the diagram) reports live voltage, current, state of
charge, temperature and flags in the header and Settings card, keeps a
configurable multi-day history (30 days by default) and feeds the mission
journal's energy totals. It is a monitor only:
its readings never arm the robot, gate a setpoint or replace the BMS and Pico
voltage limits.

![XBOT mission console in a browser](docs/images/xbot-mission.png)

*The mission console served by the Raspberry Pi Zero 2 W: link and safety
chips, ARM/DISARM with the link/arm status, attitude and heading gauges, the
virtual stick, chassis telemetry and the live log.*

The balance loop depends on neither external link: losing the radio zeroes its
setpoints, and a browser tick stall after the first tick slows and holds a
manual mission command at the degraded speed fraction while waiting for ticks
to resume (fresh navigation setpoints keep their normal speed); neither cuts
the motor command. An
explicit `DISARM`/STOP is different: it asks the Pico to leave `BALANCE` for
`IDLE` and de-energise the bridges. The robot arms from the console (a 10 Hz
`ARM` heartbeat that also acts as the deadman), from the transmitter's arm
switch over CRSF, or from the web UI with an arm-flagged mission frame. All
three pass the same Pico gate, and releasing one authority only disarms when no
other authority still holds the robot. The mainboard zeroes its target on its
own after a command timeout even if the Pico watchdog fails. Rates, frame
formats and limits are owned by [`robot.toml`](robot.toml) and
[`docs/protocol.md`](docs/protocol.md); the state machine and watchdog chain are
in [`docs/safety.md`](docs/safety.md). Sleep from the web UI is the night mode:
the Pico holds the indicator strip dark and refuses every arm request, while the
Raspberry Pi, the Pico and the mission link stay awake so one click wakes the
robot again. It does not cut power to the STM32; the mainboard stays powered
with its bridge drivers disabled. A persistent home trim comes only from the
compiled `robot.toml` baseline or an explicit `HOME_CMD` capture; the Pico owns
an explicit zero-command `HOLD` condition with a bounded ephemeral compensation
offset that is never folded into the trim, freezes on command/capture/stale
feedback, rolls back on exit/fault/trim change and reports bounds and rollback
count in `HOLD_STATUS` (`0x12`). All setpoints from mission, console and radio
pass through a Pico post-arbitration setpoint ramp; safety stops bypass it (see
[`docs/motion.md`](docs/motion.md) §4.4 and [`docs/protocol.md`](docs/protocol.md)).
The explicit auto capture averages a continuous 2 s still window with spread
and mean-speed guards.

A forward ToF assist adds a third local input. While a fresh frame shows a masked
zone at or below `[tof] stop_mm`, the Pico clamps the forward component of the
arbitrated setpoint to zero; steering and reverse stay available so the operator
can escape. It never adds motion, never arms, never raises a limit and never
touches the speed controller directly. A stale or missing frame opens the gate,
because losing the assist must not leave a balancing robot without forward
authority. The sensor is optional: with nothing attached the firmware boots and
drives exactly as before.

A single WS2812B pixel on GP6 reports motion and status without a cable: blue
blink while the measured forward speed is positive, red while it is negative,
yellow blink while armed and standing still, dim green while disarmed, and fixed
fault, low-pack and link-loss codes above those. Direction comes from mainboard
feedback rather than the commanded setpoint, so a wheel held still shows the
armed blink instead of a motion colour. The pixel is display-only and sits
outside the control path; the code table is in
[`docs/wiring.md`](docs/wiring.md).

## Single source of truth

| Fact | Authoritative file |
|---|---|
| Every pin, cable, pad and voltage | `docs/wiring.md` |
| Every tunable number, limit and period | `robot.toml` |
| Every byte on a wire | `docs/protocol.md` |
| LiDAR sensor, protocol and driver | `docs/lidar.md` |
| Camera capture, stream, snapshots and advisory vision | `docs/camera.md` |
| Battery gauge registers, Data Flash and calibration | `docs/bq34z100.md` |
| Inventory identity and specs | `docs/hardware.md` |
| Safety state machine and watchdog chain | `docs/safety.md` |

No value is repeated in prose with a different meaning. Cross-references point
to the owner instead of copying values.

Build-time copies are derived from these owners and are never edited by hand:
`firmware/stm32f103/xbot-fork/Inc/config.h` (STM32 settings mirroring
`robot.toml`; the fetched fork clone is the source of truth) and
`firmware/pico2w/fw/app/build.rs` (Pico constants generated from
`robot.toml`).

The STM32 C sources live in
[`fobaty/hoverboard-firmware-hack-FOC`](https://github.com/fobaty/hoverboard-firmware-hack-FOC),
branch `xbot`. `make -C firmware/stm32f103 fetch` clones the pinned commit into
the ignored `xbot-fork/` path; the frozen images under `releases/stm32f103/`
need no source and no network.

## Repository layout

```
xbot/
├── Cargo.toml              # host workspace
├── README.md
├── LICENSE
├── robot.toml              # the single numeric configuration file
├── .gitignore
├── firmware/
│   ├── stm32f103/
│   │   ├── Makefile        # fetch/build/flash the C fork
│   │   ├── xbot-fork/      # fetched clone, ignored by git
│   │   ├── r-foc/          # Rust port, bench validation pending
│   │   ├── foc/            # MIT successor tree, no flashable image yet
│   │   ├── SOURCES.md      # fork branch, pinned commit and fetch steps
│   │   └── README.md       # build/flash procedure
│   └── pico2w/
│       ├── core/           # no_std, I/O-free, host-tested; owns the ToF gate
│       ├── fw/             # Embassy tasks
│       └── README.md       # firmware split and build-order policy
├── app/
│   ├── xbot-advisor/       # Offline condition labels and advisory profile proposals
│   ├── xbot-command/       # Command post: map or navigate over the robot's HTTPS feed
│   ├── xbot-console/       # Desktop bench console: telemetry, logs, setpoints
│   ├── xbot-lidar/         # STL-27L frame parser and revolution builder
│   ├── xbot-map/           # Offline mapping pass: recorded run in, map out (loop closure)
│   ├── xbot-metrics/       # Offline 50 Hz features, findings, catalog and post-run comparison
│   ├── xbot-mission/       # RPi web UI, UART transport, deadman, gauge, camera, audio, LiDAR, nav
│   ├── xbot-nav-core/      # Pose, odometry, mapping, planning, following, pose graph, no I/O
│   ├── xbot-node/          # First RPi setpoint-mapping prototype
│   ├── xbot-record/        # Versioned JSONL scans, odometry and health
│   ├── xbot-remote/        # Shared observation-feed and setpoint protocol
│   ├── xbot-sim/           # Balance-gain design, Simplex, replay, calibration and filtering
│   └── README.md
├── deploy/
│   ├── mission/            # SD provisioning, install and systemd units
│   └── swd/                # SWD flashing path: Pico 2 W primary, STM32F103 fallback
├── releases/               # frozen firmware pairs, hashes and rollback
└── docs/
    ├── getting-started.md  # tools, status and the bring-up runbook
    ├── wiring.md           # THE single pin/cable table
    ├── hardware.md
    ├── bom.md
    ├── lidar.md            # sensor facts, wire format, driver and bench plan
    ├── camera.md           # on-demand CSI camera, snapshots and advisory vision
    ├── bq34z100.md         # battery gauge wiring, register/API parsing, Data Flash, calibration and sealing
    ├── voice.md            # audio boundary, capture and noise log, wake and skills plan
    ├── navigation.md       # pose, odometry, mapping, records
    ├── motion.md           # condition-aware motion design, hold and adaptive profiles plan
    ├── diagnostics.md      # entity catalog, offline/live findings and reaction ladder
    ├── protocol.md
    ├── safety.md
    ├── architecture.md
    ├── apps.md             # task schema, app catalog, automation API
    ├── flashing.md         # flash, verify and recovery for both targets
    ├── plan.md             # task plan and open decisions
    ├── specs/              # FOC behaviour specs for the MIT successor tree
    └── images/             # pinout diagrams and the mission console screenshot
```

`firmware/pico2w/fw/` holds the Embassy tasks (IMU, mainboard link, balance
tick, USB console, watchdog, XR1 radio, RPi mission link, the forward ToF
assist and the WS2812 motion indicator); the pure `core/` layer and its host
tests are green.
`app/xbot-console` opens the Pico's CDC-ACM port for live command/reply testing,
telemetry capture and session recording. Arming needs the `[control]` gains and
the equilibrium pitch present; the console arms on a 10 Hz heartbeat, and the
RC transmitter and the web mission service are the other arming sources.
`app/xbot-sim` designs `TRQ_MODE` gains, so it does not apply while the
mainboard runs `SPD_MODE`.

## Quality gates

Run all four from the repository root:

```sh
cargo fmt --all -- --check
cargo check --workspace --all-targets
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings
```

Firmware targets add their own cross-build checks, documented with each target.

## Documentation

| Document | Contents |
|---|---|
| [`docs/getting-started.md`](docs/getting-started.md) | Tools, current status, bring-up runbook |
| [`docs/tuning-log.md`](docs/tuning-log.md) | Control tuning history, rejected trials, fixed gains and resync steps |
| [`docs/hardware.md`](docs/hardware.md) | Donor hardware, added parts, interfaces, bench checklist |
| [`docs/wiring.md`](docs/wiring.md) | Single cross-board pin/cable table |
| [`docs/bom.md`](docs/bom.md) | Part counts and owned parts |
| [`docs/protocol.md`](docs/protocol.md) | Every byte on every link |
| [`docs/lidar.md`](docs/lidar.md) | Spinning LiDAR: sensor facts, wire format, mounting, driver |
| [`docs/camera.md`](docs/camera.md) | On-demand CSI camera: stream, snapshots, event captures, advisory vision |
| [`docs/bq34z100.md`](docs/bq34z100.md) | BQ34Z100-G1 pack gauge: connections, register/API parsing, Data Flash, calibration, verification and sealing |
| [`docs/voice.md`](docs/voice.md) | Audio boundary, capture and noise log, wake and skills plan |
| [`docs/navigation.md`](docs/navigation.md) | Pose, odometry, scan-matching, mapping, planning, calibration and recording conventions |
| [`docs/motion.md`](docs/motion.md) | Condition-aware motion design, zero-command hold, surface profiles and adaptive driving plan |
| [`docs/diagnostics.md`](docs/diagnostics.md) | Entity catalog, offline/live diagnostic findings, auto recording, post-run analysis and the reaction ceiling ladder |
| [`docs/safety.md`](docs/safety.md) | State machine, watchdog chain, fault taxonomy |
| [`docs/architecture.md`](docs/architecture.md) | Components, crate split, build order |
| [`docs/apps.md`](docs/apps.md) | Mission tasks, triggers, runs, app catalog and automation API |
| [`docs/flashing.md`](docs/flashing.md) | Detailed STM32 and Pico flash, verify and recovery procedure |
| [`docs/plan.md`](docs/plan.md) | Task plan, milestones, open decisions |
| [`deploy/mission/README.md`](deploy/mission/README.md) | Pi image provisioning, network fallback, service operations |
| [`deploy/swd/README.md`](deploy/swd/README.md) | SWD flashing path: host setup and the OpenOCD writers for both targets |
| [`releases/README.md`](releases/README.md) | Frozen firmware pairs, hashes and rollback |
| [`robot.toml`](robot.toml) | The only owner of tunable numbers |

## Bench safety

No powered hardware run and no push without explicit approval. Bench work starts
with wheels lifted. The pin and cable facts are those recorded in
[`docs/wiring.md`](docs/wiring.md). Regenerative braking is a donor-specific
hazard; see [`docs/safety.md`](docs/safety.md) before any powered run.
