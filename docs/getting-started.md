# Getting started

This is the bring-up runbook: tools, current state and the order of operations
from a box of parts to the first powered bench run. It is a **procedure**, not a
fact owner. Pins, bytes, numbers and safety rules stay in the files listed in
[Where settings live](#where-settings-live) and in the repository
[single-source-of-truth table](../README.md#single-source-of-truth).

**Current state (updated 2026-12-01).** The STM32F103 tree builds cleanly and
was flashed and read-back-verified on 2026-11-30, but has not been powered-tested
on the bench. The Pico `core/` and `fw/codec/` host tests are green, `xbot-fw`
cross-builds, and the ELF was written to Pico flash over USB BOOTSEL and checked
with `picotool verify`. The console smoke test was re-run on 2026-12-01: `PING`
replies `PONG`, `STATUS` reports `IDLE`, and `TELEM CORE|IMU|MB` are populated.
The mainboard link is healthy — `LINK_MS` stays in the low milliseconds and
`TELEM MB` shows live position, current and battery values. Arming is disabled
because `robot.toml` `[control]` has no measured gains yet. Every powered step
requires explicit approval.

## 1. Install the tools

| Tool | Used for | Notes |
|---|---|---|
| Rust 1.99+ | host tests, Pico firmware | `rust-version` in every `Cargo.toml` |
| `rustup target add thumbv8m.main-none-eabihf` | Pico cross-build | target is always passed explicitly with `--target` |
| `picotool` | converting the Pico ELF to UF2 and verifying flash | `--platform rp2350` selects family ID `0xe48bff59` |
| `make` and `arm-none-eabi-gcc` | STM32 C build | `PREFIX = arm-none-eabi-` in the Makefile |
| `st-flash` (stlink tools) | STM32 flash | the `flash` target runs `st-flash --reset write build/hover.bin 0x8000000` |
| `xbot-console` or a serial terminal | console smoke test | see [`app/README.md`](../app/README.md) |

The STM32 build needs no network: both C snapshots are committed, with provenance
in [`firmware/stm32f103/SOURCES.md`](../firmware/stm32f103/SOURCES.md).

## 2. Read the rules before touching hardware

- [`docs/safety.md`](safety.md) — state machine, watchdog chain, fault severity, bench rules.
- [`docs/wiring.md`](wiring.md) — every pin, cable, pad and voltage; both donor sideboards stay disconnected.
- [`docs/hardware.md` §10](hardware.md#10-bench-checklist) — the bench checklist, in the order it must be done.

Non-negotiables: wheels lifted, kill switch reachable, no second ground path
through USB, no powered run without explicit approval. Arming needs measured
gains; the console arms on a heartbeat, the RC transmitter is an optional
second authority, and the mission computer only proposes setpoints.

## 3. Host checks (power off)

From the repository root:

```sh
cargo fmt --all -- --check
cargo check --workspace --all-targets
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings
```

Pico firmware adds its own checks:

```sh
cargo test --manifest-path firmware/pico2w/fw/Cargo.toml
cargo clippy --manifest-path firmware/pico2w/fw/Cargo.toml --all-targets -- -D warnings
cargo build --release --manifest-path firmware/pico2w/fw/Cargo.toml \
  --target thumbv8m.main-none-eabihf -p xbot-fw
```

Do not flash anything while any of these fail.

## 4. Wire and inspect (power off)

Work through [`docs/hardware.md` §10](hardware.md#10-bench-checklist). In short:
identify and insulate the 12/15 V conductors, leave both donor sideboards
disconnected, confirm the single star-point ground, confirm the left-cable
signals against `docs/wiring.md`, and check XR1 pads, BNO055 address and
charge-detect routing. Keep the kill switch in the battery line and reachable.
Nothing in this step is powered.

## 5. Flash the STM32F103 mainboard

The only build tree is `firmware/stm32f103/xbot-fork/`. Its settings are derived
from `robot.toml` through `patches/0002`; do not edit `Inc/config.h` in place.

```sh
make -C firmware/stm32f103/xbot-fork -e VARIANT=VARIANT_USART
make -C firmware/stm32f103/xbot-fork -e VARIANT=VARIANT_USART flash
```

Hold the power button during the write: no NRST wire is connected. Full detail,
including what the `flash` target runs and the recorded build result, is in
[`firmware/stm32f103/README.md`](../firmware/stm32f103/README.md). With the
wheels lifted, exercise speed commands and hall feedback before proceeding.

## 6. Flash the Pico 2 W

The Pico is flashed only over USB BOOTSEL as UF2; SWD/probe-rs is not a flashing
method here. Build and convert from the repository root:

```sh
cargo build --release --manifest-path firmware/pico2w/fw/Cargo.toml \
  --target thumbv8m.main-none-eabihf -p xbot-fw
picotool uf2 convert -t elf \
  firmware/pico2w/fw/target/thumbv8m.main-none-eabihf/release/xbot-fw \
  firmware/pico2w/fw/target/xbot-fw.uf2 \
  --platform rp2350 --family 0xe48bff59
```

Hold BOOTSEL while connecting USB; the board mounts as `/Volumes/RP2350` on
macOS. Copy the UF2 to that volume — the bootloader writes it and reboots into
the application automatically:

```sh
cp firmware/pico2w/fw/target/xbot-fw.uf2 /Volumes/RP2350/
```

To check what was written, re-enter BOOTSEL and compare flash with the ELF:

```sh
picotool verify -t elf \
  firmware/pico2w/fw/target/thumbv8m.main-none-eabihf/release/xbot-fw
```

The full flashing procedure, target-directory note and verification steps are in
[`firmware/pico2w/fw/README.md`](../firmware/pico2w/fw/README.md).

## 7. Console smoke test

With USB connected, check the port and open the console:

```sh
cargo run -p xbot-console -- --list
cargo run -p xbot-console -- --port /dev/cu.usbmodemXXXX   # macOS; Linux: /dev/ttyACM0
```

Select the Pico port and press **Connect**, or start with `--demo` to inspect
the window without hardware. `PING` must reply `PONG`; `STATUS` must report a
state; `TELEM ALL` must show populated sections. `ARM` must reply
`REJECTED: balance gains are absent` until step 9 fills `[control]`; with gains
present it is accepted only with consent and fresh sensors. Console commands and
replies are owned by
[`docs/protocol.md`](protocol.md#usb-console-text-protocol).

With the link open and the firmware in `IDLE`, press **Run checks** in the
**Bench check** panel. It scripts the same checks above plus the setpoint
lifecycle and reports `PASS`/`FAIL` for each step, which is the quickest way to
tell a working bench from a broken one. It never arms and never commands motion.
The same script runs without a window and exits non-zero on any failure:

```sh
cargo run -p xbot-console -- --check --port /dev/cu.usbmodemXXXX
```

### Bench motor test

With the wheels in the air, connect, tick **Operator consent**, and hold
**Hold to run** in the **Motor bench** panel. The console streams
`MOTOR <throttle> <steer>` at 10 Hz while the button is down and sends
`MOTOR OFF` on release, on consent change, on **STOP** and on disconnect. The
firmware scales the demand by `[bench] motor_torque_limit`, refuses it outside
`IDLE`, and disables the drivers when the demand is not refreshed within
`motor_hold_ms`. Watch `cmd1`/`cmd2` and the wheel speeds in the same panel to
confirm the command reached the mainboard and the encoders answer.

This is an open-loop check of wiring, direction and feedback, not arming: it
never runs the balance controller and never energises the motors outside
`IDLE`.

### Console arm (bench, before the radio)

Once `[control]` records the equilibrium pitch and has measured gains, the
console can arm without the radio:

1. Wheels on the ground, held by hand or on a stand, kill switch reachable, and
   a single ground path through USB (isolator or battery-powered host).
2. Tick **Operator consent**, then press **ARM**. The firmware accepts only in
   `IDLE` with fresh IMU/mainboard data and a tilt inside `tilt_limit_deg`.
3. Hold the joystick forward for a short push; the console keeps the arm alive
   with a 10 Hz `ARM` heartbeat and streams `SET` while the stick moves.
4. Release the stick, then **STOP** (or `Esc`): `DISARM`, `SET 0 0`,
   `OPERATOR OFF`.

Losing the window, the cable or the heartbeat disarms within
`console_arm_timeout_ms`. The torque is capped by `[control] torque_limit`, and
`[control] drive_tilt_limit_deg` sets the lean at full throttle; if the robot
drives backwards, flip that sign rather than editing firmware.

## 8. Bind and calibrate the radio

1. Bind the LiteRadio 3 Pro and XR1 on the same ExpressLRS major version.
2. Watch the channel monitor and set `[radio]` endpoints, centre and arm
   threshold in `robot.toml` from the observed values.
3. Confirm the channel map (`docs/protocol.md`) and configure the transmitter
   failsafe; verify CH3 arm/disarm and that a CRC or link gap zeroes setpoints
   while balancing continues (`docs/safety.md`).
4. The radio stays out of the arm chain until this step is complete; console
   arming is the bench path meanwhile.

## 9. Record home, measure gains, then enable arming

`robot.toml` `[control]` has no gains yet, so `xbot-fw` refuses every arm
request, console or radio. Home and gains both come from bench measurements,
not guesswork:

1. **Record home.** Put the chassis on its wheels at its mechanical
   equilibrium — the stance where it would balance — hold it steady, and read
   `TELEM IMU` pitch. Uncomment `[control] pitch_trim_deg` and write that value
   in degrees, with its sign. Rebuild and reflash: at the same stance pitch must
   now read `0.000`. If it does not, the value or sign is wrong, not the sensor.
   Every later angle, including the tilt guard, is relative to this home.
2. **Suspend or rope-hold the chassis** so it can pitch freely but cannot
   translate, kill switch reachable, one ground path. For the `K` measurement
   the wheels should carry the weight, with the rope just catching a lurch.
3. **Fix the sign.** Tilt the chassis forward by hand and watch
   `TELEM IMU <roll> <pitch> <heading> <gyro_x> <gyro_y> <gyro_z>`. The loop
   uses `pitch` and `gyro_y`; note which way each moves.
4. **Measure `K`.** With `OPERATOR ON` and the robot in `IDLE`, send
   `MOTOR 0.1 0`, wait half a second, `MOTOR 0 0`, then `MOTOR -0.1 0`. In the
   recorded CSV take the first ~100 ms of each step and compute
   `K = (Δgyro_y / Δt) / torque`, in `1/s²` per torque unit. Both wheels get the
   same demand, so `gyro_y` is the pitch reaction. A positive demand must move
   `gyro_y` **against** the pitch sign; if it moves with it, the pitch/gyro or
   drive direction is inverted and that is a mapping fix, not a gain.
5. **Measure `h`**, the centre of mass above the axle, in metres.
6. **Design the loop** with `xbot-sim` (see `app/README.md`). Start with
   `--omega 7 --zeta 0.7` and the current `torque_limit`,
   `drive_tilt_limit_deg`, `steering_gain` and `integral_limit`. The tool prints
   a paste-ready block and a verdict; a loop that oscillates, saturates or
   diverges is not ready.
7. **Paste the block** into `[control]`, rebuild and flash, and run
   `cargo run -p xbot-console -- --check`. The ARM step must now answer
   `REJECTED: operator consent required` (gains and home present, consent off).
8. **First armed run on the rope**, with `torque_limit` temporarily halved, no
   stick input: the chassis must chase the tilt back instead of oscillating.
   Only then does §10 apply, and the first drive is a short push from the
   console arm procedure above.

`tilt_kd` stays zero: rate damping lives in `tilt_rate_gain`, which the design
step sets directly from `zeta`. Re-run the tool whenever `K`, `h` or the wheel
set changes. Record the GP10 jitter evidence required by
[`docs/architecture.md`](architecture.md#quality-gates) when the control path
itself changes.

## 10. First powered run

Only after steps 1–9, and only with explicit approval: wheels lifted, kill
switch reachable, no USB ground loop, and a clear record of what changed. Close
the remaining items in [`docs/hardware.md` §10.3](hardware.md#103-open-powered-run-tests).

## Where settings live

| What you want to change | Where |
|---|---|
| Periods, timeouts, limits, baud rates, voltage thresholds, radio endpoints, gains | `robot.toml` |
| Pico firmware constants | generated from `robot.toml` by `firmware/pico2w/fw/app/build.rs` |
| STM32 build-time settings | `firmware/stm32f103/xbot-fork/Inc/config.h`, derived from `robot.toml` via `firmware/stm32f103/patches/0002`; change only the patch |
| Bytes on every wire | `docs/protocol.md` |
| Pins, cables, pads, voltages | `docs/wiring.md` |
| State machine, watchdog chain, fault rules | `docs/safety.md` |
| Hardware identity and inventory | `docs/hardware.md`, `docs/bom.md` |
| Vendor C snapshot hashes and regeneration | `firmware/stm32f103/SOURCES.md` |
