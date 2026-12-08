# Pico 2 W hardware tasks

Steps 4–6 of the build order: Embassy tasks on RP2350, still on the bench with
wheels lifted. Arming is possible from the USB console (10 Hz `ARM` deadman),
from the RC transmitter once that path is enabled, or from the web mission
service (arm-flagged SETPOINT deadman). Target `thumbv8m.main-none-eabihf`.

## Workspace

| Member | Role | Verification |
|---|---|---|
| `codec/` | Pure wire codecs, channel map, console parser, IMU register decoding | host tests, `no_std`, `forbid(unsafe_code)` |
| `app/` | Embassy firmware binary, hardware drivers and tasks | cross-build and clippy for the target |

`codec/` mirrors the byte layouts in `docs/protocol.md`. Numeric limits are
generated from `robot.toml` by `app/build.rs`; no firmware source duplicates a
tunable value. `robot.toml` carries the reference cascade gains and the recorded
equilibrium pitch, so the firmware can arm once the operator consents; a missing
key still keeps arming refused rather than inventing a value. Until the key is
recorded, the mission page's `Calibrate home` captures the stance in RAM, and a
reboot returns to the compiled value.

## Boot behaviour

`main` brings up USB, UART0, UART1 and the PIO mission UART before it touches
the IMU, and every task is spawned regardless of sensor health. The BNO055 task
waits for its power-on time, then retries discovery and initialisation on its
own; the state machine stays in self-test until the first good initialisation.
A missing, slow or unresponsive sensor therefore never hides the USB console or
the mainboard link.

## Assembled links

Only these connections are populated on the bench so far:

- GP16 UART0 TX → STM32 PA3, command frames on the left cable.
- GP17 UART0 RX ← STM32 PA2, feedback frames on the left cable.
- GP2 I2C1 SDA / GP3 I2C1 SCL → BNO055.
- GP12 PIO UART RX ← STM32 PB10 / GP13 PIO UART TX → STM32 PB11, wired for the
  optional debug bridge. The active pinned mainboard variant has USART3
  disabled, and `docs/protocol.md` defines no byte contract for this link, so
  step 4 does not drive it: no baud or frame format is invented.
- USB CDC-ACM → host PC, `xbot-console` only. Flashing uses the USB BOOTSEL
  mass-storage interface, not CDC-ACM. The console accepts
  `OPERATOR ON/OFF` for debug setpoint consent, structured `TELEM CORE|IMU|MB`
  sections and `LOG ON/OFF|DUMP` for the deferred log ring. `OPERATOR ON` plus
  `ARM` is the console arming path; consent alone does not arm.

- GP4 UART1 TX / GP5 UART1 RX ← XR1 CRSF at `radio_baud`: radio task with
  channel map, arming gate and failsafe. Endpoints come from `robot.toml`.
- GP6 PIO UART TX / GP7 PIO UART RX ← RPi at `mission_baud`: COBS + CRC-16
  SETPOINT ingest with the arm-flag heartbeat, sequence/age/range validation and
  deferred TELEMETRY output carrying state, authority bits and the last arm
  rejection. Telemetry does not require a fresh setpoint.

GP10 timing marker and GP11 charge detect remain reserved, as recorded in
`docs/wiring.md`. The RPi-side access point, web API and deployment scripts live
in `app/xbot-mission/` and `deploy/mission/` and are not part of this firmware.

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

## Flashing

The Pico 2 W is flashed over USB BOOTSEL as a UF2 file. The runner in
`.cargo/config.toml` is not used for flashing. Flashing requires explicit approval.

For bench work, a separate Raspberry Pi wired to the Pico writes the same ELF over
SWD with OpenOCD: `sudo deploy/swd/install.sh --with-probe-rs` once per host, then
`deploy/swd/flash-pico.sh <image>`. The assembled robot has no SWD link between the
mission computer and the Pico. Detail is in
[`docs/flashing.md` §6](../../../docs/flashing.md#6-flash-the-pico-2-w-over-swd-bench-alternative).

From the repository root, build the ELF and convert it to UF2. `picotool`
selects the RP2350 family ID (`0xe48bff59`) from `--platform`:

```sh
cargo build --release --manifest-path firmware/pico2w/fw/Cargo.toml \
  --target thumbv8m.main-none-eabihf -p xbot-fw
picotool uf2 convert -t elf \
  firmware/pico2w/fw/target/thumbv8m.main-none-eabihf/release/xbot-fw \
  firmware/pico2w/fw/target/xbot-fw.uf2 \
  --platform rp2350 --family 0xe48bff59
```

Hold BOOTSEL while connecting the Pico's USB to the host. The board mounts as a
mass-storage volume, normally `/Volumes/RP2350` on macOS. Copy the UF2 there;
the bootloader writes it and reboots into the application automatically:

```sh
cp firmware/pico2w/fw/target/xbot-fw.uf2 /Volumes/RP2350/
```

To verify what was written, re-enter BOOTSEL and compare flash against the ELF:

```sh
picotool verify -t elf \
  firmware/pico2w/fw/target/thumbv8m.main-none-eabihf/release/xbot-fw
```

This is a separate target workspace, so the default target directory is
`firmware/pico2w/fw/target/`; adjust the paths if `CARGO_TARGET_DIR` is set.

After the application boots, verify over USB with `xbot-console`: `PING` replies
`PONG`, `STATUS` reports a state and `ARM` replies `REJECTED: operator consent
required` until `OPERATOR ON`, with the gains and home present. Commands and
replies are owned by `docs/protocol.md`; the full bring-up order is in
`docs/getting-started.md`.

No flashing, powered run, or arming without explicit approval. Bench runs start
with wheels lifted and the kill switch reachable.
