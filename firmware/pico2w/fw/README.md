# Pico 2 W hardware tasks

Steps 4–6 of the build order: Embassy tasks on RP2350, still on the bench with
wheels lifted. Arming is possible only from the RC transmitter and only after
gains are measured. Target `thumbv8m.main-none-eabihf`.

## Workspace

| Member | Role | Verification |
|---|---|---|
| `codec/` | Pure wire codecs, channel map, console parser, IMU register decoding | host tests, `no_std`, `forbid(unsafe_code)` |
| `app/` | Embassy firmware binary, hardware drivers and tasks | cross-build and clippy for the target |

`codec/` mirrors the byte layouts in `docs/protocol.md`. Numeric limits are
generated from `robot.toml` by `app/build.rs`; no firmware source duplicates a
tunable value. Gains are absent in `robot.toml`, so arming is disabled until
they are measured.

## Assembled links

Only these connections are populated on the bench so far:

- GP16 UART0 TX → STM32 PA3, command frames on the left cable.
- GP17 UART0 RX ← STM32 PA2, feedback frames on the left cable.
- GP2 I2C1 SDA / GP3 I2C1 SCL → BNO055.
- GP12 PIO UART RX ← STM32 PB10 / GP13 PIO UART TX → STM32 PB11, wired for the
  optional debug bridge. The active pinned mainboard variant has USART3
  disabled, and `docs/protocol.md` defines no byte contract for this link, so
  step 4 does not drive it: no baud or frame format is invented.
- USB CDC-ACM → host PC, `jbot-consol` and flashing only. The console accepts
  `OPERATOR ON/OFF` for debug setpoint consent, structured `TELEM CORE|IMU|MB`
  sections and `LOG ON/OFF|DUMP` for the deferred log ring; none of these can
  arm the robot.

- GP4 UART1 TX / GP5 UART1 RX ← XR1 CRSF at `radio_baud`: radio task with
  channel map, arming gate and failsafe. Endpoints come from `robot.toml`.
- GP6 PIO UART TX / GP7 PIO UART RX ← RPi at `mission_baud`: COBS + CRC-16
  SETPOINT ingest, sequence/age/range validation and deferred TELEMETRY output.

GP10 timing marker and GP11 charge detect remain reserved, as recorded in
`docs/wiring.md`. The RPi-side access point, web API and automation scripts are
host-side work and are not part of this firmware.

## Verification commands

From the repository root:

```sh
cargo test --manifest-path firmware/pico2w/fw/Cargo.toml
cargo clippy --manifest-path firmware/pico2w/fw/Cargo.toml --all-targets -- -D warnings
cargo build --release --manifest-path firmware/pico2w/fw/Cargo.toml \
  --target thumbv8m.main-none-eabihf -p xbot-fw
cargo clippy --manifest-path firmware/pico2w/fw/Cargo.toml \
  --target thumbv8m.main-none-eabihf -p xbot-fw --bin xbot-fw -- -D warnings
```

No flashing, powered run, or arming without explicit approval. Bench runs start
with wheels lifted and the kill switch reachable.
