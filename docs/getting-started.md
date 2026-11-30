# Getting started

This is the bring-up runbook: tools, current state and the order of operations
from a box of parts to the first powered bench run. It is a **procedure**, not a
fact owner. Pins, bytes, numbers and safety rules stay in the files listed in
[Where settings live](#where-settings-live) and in the repository
[single-source-of-truth table](../README.md#single-source-of-truth).

**Current state (recorded 2026-11-29).** The STM32F103 tree builds cleanly but
has not been flashed or powered. The Pico `core/` and `fw/codec/` host tests are
green and `xbot-fw` cross-builds, but has not been flashed. Arming is disabled
because `robot.toml` `[control]` has no measured gains yet. Every powered step
requires explicit approval.

## 1. Install the tools

| Tool | Used for | Notes |
|---|---|---|
| Rust 1.99+ | host tests, Pico firmware | `rust-version` in every `Cargo.toml` |
| `rustup target add thumbv8m.main-none-eabihf` | Pico cross-build | target is always passed explicitly with `--target` |
| `probe-rs` | flashing the Pico over SWD, `defmt` RTT | install with `cargo install probe-rs-tools`; runner `probe-rs run --chip RP235x` is already configured in `firmware/pico2w/fw/.cargo/config.toml` |
| `make` and `arm-none-eabi-gcc` | STM32 C build | `PREFIX = arm-none-eabi-` in the Makefile |
| `st-flash` (stlink tools) | STM32 flash | the `flash` target runs `st-flash --reset write build/hover.bin 0x8000000` |
| `jbot-consol` or a serial terminal | console smoke test | see [`app/README.md`](../app/README.md) |

The STM32 build needs no network: both C snapshots are committed, with provenance
in [`firmware/stm32f103/SOURCES.md`](../firmware/stm32f103/SOURCES.md).

## 2. Read the rules before touching hardware

- [`docs/safety.md`](safety.md) — state machine, watchdog chain, fault severity, bench rules.
- [`docs/wiring.md`](wiring.md) — every pin, cable, pad and voltage; both donor sideboards stay disconnected.
- [`docs/hardware.md` §10](hardware.md#10-bench-checklist) — the bench checklist, in the order it must be done.

Non-negotiables: wheels lifted, kill switch reachable, no second ground path
through USB, no powered run without explicit approval. The RC transmitter is the
only arming source; USB and the mission computer can only propose setpoints.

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

The configured runner flashes over SWD. From the repository root:

```sh
cargo run --release --manifest-path firmware/pico2w/fw/Cargo.toml \
  --target thumbv8m.main-none-eabihf -p xbot-fw
```

To flash an already built ELF directly:

```sh
probe-rs run --chip RP235x \
  firmware/pico2w/fw/target/thumbv8m.main-none-eabihf/release/xbot-fw
```

The full flashing procedure, target-directory note and verification steps are in
[`firmware/pico2w/fw/README.md`](../firmware/pico2w/fw/README.md).

## 7. Console smoke test

With USB connected, check the port and open the console:

```sh
jbot-consol --list
jbot-consol --port /dev/cu.usbmodemXXXX   # macOS; Linux: /dev/ttyACM0
```

`PING` must reply `PONG`; `STATUS` must report a state; `TELEM CORE` must show
populated sections. `ARM` must reply `REJECTED` — consent and arming are
different things, and only the radio can arm. `--stdin` runs the parser without
hardware. Console commands and replies are owned by
[`docs/protocol.md`](protocol.md#usb-console-text-protocol).

## 8. Bind and calibrate the radio

1. Bind the LiteRadio 3 Pro and XR1 on the same ExpressLRS major version.
2. Watch the channel monitor and set `[radio]` endpoints, centre and arm
   threshold in `robot.toml` from the observed values.
3. Confirm the channel map (`docs/protocol.md`) and configure the transmitter
   failsafe; verify CH3 arm/disarm and that a CRC or link gap zeroes setpoints
   while balancing continues (`docs/safety.md`).
4. Do not arm before this step is complete.

## 9. Measure gains, then enable arming

`robot.toml` `[control]` is intentionally empty. Measure the controller gains on
the bench (GP10 timing marker and logic analyser per `docs/architecture.md`), add
them to `[control]`, and only then enable arming. Until then `xbot-fw` refuses to
arm regardless of the transmitter.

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
