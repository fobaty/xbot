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
recorded, `Calibrate manual home` in the mission page's
`Settings → IMU calibration (BNO055)` card captures the stance in RAM, and a
reboot returns to the compiled value.

## Boot behaviour

`main` brings up USB, UART0, UART1 and the PIO mission UART before it touches
the IMU, and every task is spawned regardless of sensor health. The BNO055 task
waits for its power-on time, then retries discovery and initialisation on its
own; the state machine stays in self-test until the first good initialisation.
Every register access is bounded by a 20 ms timeout, so a bus held low by the
sensor becomes a counted error and a re-probe instead of a task blocked forever
on an interrupt that never fires. The ToF task follows the same rule: it retries
I2C0 discovery and the microcode upload on its own, and the gate stays open
while it has no fresh frame. A missing, hung or unresponsive sensor therefore
never hides the USB console, the mainboard link or the balance loop.

The indicator proves the same rule from the other side: the pixel task sweeps
red, green and blue at full brightness at boot, then polls every 20 ms and logs
one `indicator RRGGBB` line for each policy or override colour change. A dark
pixel with no such line means the firmware never asked for light; a line with a
dark pixel means the wiring or the supply. The sweep and the
forced colours work without a mainboard, so the indicator can be checked before
the robot is assembled.

Before initialising I2C1, `main` bit-bangs nine SCL clocks and a STOP on GP2/GP3
so a BNO055 left holding SDA low by a reset during a transfer releases the bus.
The IMU task saves the 22-byte BNO055 calibration profile in the last 4 KiB
flash sector (`0x103FF000..0x10400000`, with `memory.x` capping the image at
4092 KiB), restores and reads back the offsets on boot, and keeps the verified
restored profile as the accelerometer backing for the boot session even when
the live `CALIB_STAT` accelerometer level later moves between 0 and 3. Without a
verified restored profile, a live calibration ready at accelerometer and gyro
level 3 writes the record. The arm gate and `IMU_CALIBRATION` telemetry carry
the saved and restored flags described in `docs/protocol.md`.

## Assembled links

The connections wired on the assembled robot are:

- GP12 UART0 TX → STM32 PA3, command frames on the left cable.
- GP13 UART0 RX ← STM32 PA2, feedback frames on the left cable.
- GP2 I2C1 SDA / GP3 I2C1 SCL → BNO055.
- GP20 I2C0 SDA / GP21 I2C0 SCL → forward ToF (VL53L5CX class), `LPn` on GP18
  and optional `INT` on GP19; `robot.toml [tof]` owns rate, mask and gate. Pico
  sleep stops ranging and drives `LPn` low; wake raises `LPn` and re-runs the
  full microcode upload before frames resume. The physical checklist remains
  open in `docs/hardware.md` §10.3.
- USB CDC-ACM → host PC, `xbot-console` only. Flashing uses SWD from the
  Raspberry Pi (primary) or the USB BOOTSEL mass-storage interface (fallback),
  not CDC-ACM. The console accepts
  `OPERATOR ON/OFF` for debug setpoint consent, structured `TELEM CORE|IMU|MB`
  sections, `LOG ON/OFF|DUMP` for the deferred log ring and
  `LED BLUE|RED|OFF|AUTO` for the indicator pixel. `OPERATOR ON` plus `ARM` is
  the console arming path; consent alone does not arm.

- GP4 UART1 TX / GP5 UART1 RX ← XR1 CRSF at `radio_baud`: radio task with
  channel map, arming gate and failsafe, plus battery and flight-mode telemetry
  back through the receiver. Endpoints come from `robot.toml`.
- GP16 PIO UART TX / GP17 PIO UART RX ← RPi at `mission_baud`: COBS + CRC-16
  SETPOINT ingest with the arm-flag heartbeat, sequence/age/range validation,
  bench `MOTOR`/`TUNE` commands and deferred TELEMETRY, DETAIL and chunked
  `TOF_GRID 0x0E` output carrying state, authority bits, the last arm rejection
  and the 8×8 ToF frame. Telemetry does not require a fresh setpoint.
- GP6 → WS2812B motion and status indicator, `VDD` through a silicon diode:
  PIO0 SM2, DMA_CH4. Blue blinking while the measured forward speed is positive,
  red while it is negative, yellow blink in `BALANCE`/`DAMPING` with no motion,
  dim green when disarmed, violet for a lost mainboard link, amber for a pack at
  or below `[voltage] warn_v`, and an orange double pulse for a latched fault.
  The pixel never feeds the control path.

The STM32 right-cable pair PB10/PB11 stays unused: the pinned `VARIANT_USART`
build disables USART3 and `docs/protocol.md` defines no debug-bridge contract.

GP11 charge detect remains reserved, as recorded in `docs/wiring.md`; no timing
marker pin is assigned. The RPi-side access point, web API and deployment
scripts live in `app/xbot-mission/` and `deploy/mission/` and are not part of
this firmware.

The forward ToF is optional: the task retries independently and the gate stays
open without it.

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

The primary path is SWD from the Raspberry Pi: `sudo deploy/swd/install.sh
--with-probe-rs` once per host, then `deploy/swd/flash-pico.sh <image>`. It writes
the image, verifies flash against the file, and resets into it; no USB data cable
or BOOTSEL button is needed. Flashing requires explicit approval. Detail is in
[`docs/flashing.md` §5](../../../docs/flashing.md#5-flash-the-pico-2-w-over-swd-primary).

USB BOOTSEL is the fallback when the SWD link is unavailable. From the repository
root, build the ELF and convert it to UF2. `picotool` selects the RP2350 family ID
(`0xe48bff59`) from `--platform`:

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

To verify a USB-flashed board, re-enter BOOTSEL and compare flash against the ELF:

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
with wheels lifted and the pack disconnect within reach.
