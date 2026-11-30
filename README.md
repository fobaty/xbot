# XBOT

A self-balancing two-wheeled robot built from a stock hoverboard.

XBOT keeps the hoverboard's original STM32F103 mainboard as the motor/power
authority and adds a Raspberry Pi Pico 2 W as the real-time bridge and safety
authority. A Raspberry Pi class mission computer proposes setpoints only; it
never arms the robot and never commands motor torque directly.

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
pinned C snapshot and the XBOT build tree. `firmware/pico2w/fw/` holds the
Embassy tasks (IMU, mainboard link, balance tick, USB console, watchdog, XR1
radio and RPi mission link); the pure `core/` layer and its host tests are
green. `app/jbot-consol` opens the Pico's CDC-ACM port for live command/reply
testing and telemetry capture. Arming stays disabled until gains are measured.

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
starts with wheels lifted and the kill switch reachable. The pin and cable
facts are those recorded in `docs/wiring.md`.
