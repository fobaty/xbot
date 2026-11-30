# XBOT

A self-balancing two-wheeled robot built from a stock hoverboard.

XBOT keeps the hoverboard's original STM32F103 mainboard as the motor/power
authority and adds a Raspberry Pi Pico 2 W as the real-time bridge and safety
authority. A Raspberry Pi class mission computer proposes setpoints only; it
never arms the robot and never commands motor torque directly.

## Hardware used from the hoverboard

The robot is a stock hoverboard plus one added controller board. The mainboard
is neither replaced nor bypassed: it remains the only board that drives the
wheel motors. The Pico 2 W owns robot behaviour and safety logic.

Inventory identity and specifications are owned by
[`docs/hardware.md`](docs/hardware.md); pins and cables by
[`docs/wiring.md`](docs/wiring.md).

| Donor part | Specification | Role |
|---|---|---|
| Mainboard | STM32F103RCT6, Cortex-M3 72 MHz, 256 KB flash, 48 KB RAM, 12 MOSFETs in two 3-phase bridges | FOC, current limits, power latch, telemetry; not a torque actuator node |
| Hub motors | 2× direct drive, about 350 W each, 3 hall sensors each, 6.5 in wheel | Drive and speed feedback |
| Battery | 10s2p Li-ion, 36 V nominal, 42.0 V full, about 30 V cutoff, 4.4 A·h, ~158 W·h, integrated BMS | Energy |
| Power button | Momentary input, firmware-held latch on PA5 | Power on/off; not an emergency stop |
| Charge port | BMS charge input plus charge-detect line on PA12 | Charging and charge interlock |
| 4-pin cables | 2× GND, 12/15 V and two signal wires | Mainboard links; the 12/15 V conductor stays live |

Discarded: both sideboards, the deck and the plastic covers. The sideboards
contain their own MCU, an MPU6050-class IMU, the battery LEDs and optical
footpad sensors. They are UART slaves transmitting on the same two signal wires
now used by the Pico links, so they stay disconnected. Power-on is unaffected:
the button and latch are on the mainboard; the battery LEDs are not carried over.

Added to the robot:

| Part | Selection | Role |
|---|---|---|
| Real-time controller | Raspberry Pi Pico 2 W (RP2350, dual Cortex-M33 150 MHz with FPU, 520 KB SRAM, 4 MB flash) | Balance, arbitration, IMU, radio, links, safety |
| Radio transmitter | BetaFPV LiteRadio 3 Pro, ExpressLRS 2.4 GHz, 8 ch | Operator input; only arming source |
| Radio receiver | RadioMaster XR1, ExpressLRS 2.4 GHz, CRSF output | CRSF into Pico UART1 |
| IMU | Bosch BNO055, 9-DOF with onboard fusion | Tilt and tilt rate |
| DC-DC | At least 60 V input, 5 V / 1.5 A output, 2 A branch fuse | Pico, XR1 and BNO055 supply |
| Protection | Main fuse about 30–40 A, latching kill switch in the battery line | Hardware emergency stop |
| Mission computer | Raspberry Pi class computer | Setpoints only; never arms, never commands torque |

The transmitter and receiver must be bound on the same ExpressLRS major version;
XR1 TX/RX pads, the BNO055 address and charge-detect routing are bench checks.
The radio is a command and arming input, not a safety path.

## Authority model

| Actor | May propose setpoints | May arm | May command torque |
|---|---|---|---|
| RC transmitter (ExpressLRS) | yes | **yes (only source)** | via Pico |
| Mission computer (RPi) | yes | no | no |
| USB console (`jbot-consol`) | yes, with explicit operator flag | no | no |
| STM32F103 mainboard | no | no | yes, bounded by Pico + its own limits |

The latching kill switch is a hardware emergency stop independent of firmware.
The power button is not an emergency stop.

## Single source of truth

| Fact | Authoritative file |
|---|---|
| Every pin, cable, pad and voltage | `docs/wiring.md` |
| Every tunable number, limit and period | `robot.toml` |
| Every byte on a wire | `docs/protocol.md` |
| Inventory identity and specs | `docs/hardware.md` |
| Safety state machine and watchdog chain | `docs/safety.md` |

No value is repeated in prose with a different meaning. Cross-references point
to the owner instead of copying values.

## Repository layout

```
xbot/
├── Cargo.toml              # host workspace
├── README.md
├── AGENTS.md               # English-only and safety rules
├── robot.toml              # the single numeric configuration file
├── .gitignore
├── firmware/
│   ├── stm32f103/
│   │   ├── eferu-foc/      # pristine pinned C snapshot
│   │   ├── xbot-fork/      # the C tree that is built and flashed
│   │   ├── patches/        # recorded delta between the two trees
│   │   ├── SOURCES.md      # hashes and regeneration steps
│   │   └── README.md       # build/flash procedure
│   └── pico2w/
│       ├── core/           # no_std, I/O-free, host-tested
│       └── README.md       # firmware split and build-order policy
├── app/
│   ├── jbot-consol/        # USB debug console, telemetry capture
│   ├── xbot-node/          # RPi setpoint/telemetry service
│   └── README.md
└── docs/
    ├── wiring.md           # THE single pin/cable table
    ├── hardware.md
    ├── bom.md
    ├── protocol.md
    ├── safety.md
    └── architecture.md
```

`firmware/stm32f103/eferu-foc/` and `firmware/stm32f103/xbot-fork/` hold the
pinned C snapshot and the XBOT build tree. `firmware/pico2w/fw/` is still empty:
hardware tasks start only after the pure `core/` layer is green (build step 4).

## Quality gates

Run all four from the repository root:

```sh
cargo fmt --all -- --check
cargo check --workspace --all-targets
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings
```

Firmware targets add their own cross-build checks, documented with each target.

## Bench safety

No powered hardware run and no push without explicit approval. Bench work
starts with wheels lifted and the kill switch reachable.
