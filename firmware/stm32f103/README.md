# STM32F103 firmware

The STM32F103 keeps the power stage and FOC/current loop. The robot ships the
patched C tree in speed/`SPD_MODE` configuration; the Rust port under `r-foc/`
is being brought up beside it.

## Split

- `eferu-foc/`: pristine upstream snapshot at `efb438b`. Reference only; do not
  build or edit it.
- `xbot-fork/`: the tree XBOT builds and flashes. It is `eferu-foc/` plus the
  recorded patches in `patches/`.
- `r-foc/`: Rust port of the active `VARIANT_USART` build. Host-tested and
  cross-built, not yet validated on the mainboard; see
  [`r-foc/README.md`](r-foc/README.md). It is a translation of the GPLv3 tree
  and stays GPL-3.0-only; the MIT successor is specified in
  [`docs/specs/foc/`](../../docs/specs/foc/README.md).
- `patches/`: applied on top of a pristine copy to regenerate `xbot-fork/`.
  Provenance and regeneration steps are in [`SOURCES.md`](SOURCES.md).

Numeric settings reach this tree from [`robot.toml`](../../robot.toml) through
patch `0002`. Pins and cables are owned by
[`docs/wiring.md`](../../docs/wiring.md); wire bytes by
[`docs/protocol.md`](../../docs/protocol.md).

## Current state

The current frozen pair, `v0.03`, is built from this tree: `SPD_MODE` with tank
steering, the 230400 baud command/feedback link, motor enable cue and the patch
`0003`/`0004` fixes. Its image is byte-identical to `v0.02`; the pair was frozen
again so the STM32 ships with the matching Pico image. The frozen manifest is
[`releases/stm32f103/v0.03/MANIFEST.md`](../../releases/stm32f103/v0.03/MANIFEST.md);
it is stored with the matching Pico image, but a board already on `v0.02` does
not need a reflash because the BIN is the same file.

## Build

From the repository root:

```sh
make -C firmware/stm32f103/xbot-fork -e VARIANT=VARIANT_USART
```

Output:

```text
firmware/stm32f103/xbot-fork/build/hover.bin
firmware/stm32f103/xbot-fork/build/hover.elf
```

The build is ignored by git. Do not edit `Inc/config.h` or `Src/` in place:
settings come from `robot.toml` through the recorded patches. A change to
`robot.toml` requires regenerating the tree, not editing the generated file.

The frozen `v0.03` build recorded `text 32408 / data 460 / bss 3160` and a
32868-byte `hover.bin`. The size and symbols of a local build can differ; the
frozen manifest records the released numbers.

## Flash

Flashing needs explicit approval. Wheels lifted, kill switch reachable, and the
Pico USB disconnected so the probe or the Pi is the only host ground path. The
board has no NRST wire: hold the mainboard power button through the entire write.

### 1. Connect the probe

Wire the ST-Link to SWDIO (PA13), SWCLK (PA14) and GND only. Do not power the
board from the probe's 3.3 V pin and do not connect the 12/15 V conductor.
Power the board and hold the power button, then check the probe:

```sh
st-info --probe
```

### 2. Pick the image

Frozen release:

```sh
st-flash --reset write releases/stm32f103/v0.03/hover-v0.03.bin 0x8000000
```

Local build:

```sh
make -C firmware/stm32f103/xbot-fork -e VARIANT=VARIANT_USART flash
```

The make target runs exactly `st-flash --reset write build/hover.bin
0x8000000`; it does not replace the power-button hold.

### 3. Write

1. Connect the battery through the kill switch and power the board.
2. Press and hold the power button.
3. Run one of the write commands above.
4. Keep holding until `st-flash` reports success.
5. Release the button and power-cycle the board.

Without an ST-Link, `deploy/swd/flash-stm32.sh` writes the same BIN over the
Raspberry Pi SWD link and verifies flash against the file. Hold the power button
the same way. Detail is in
[`docs/flashing.md` §4.5](../../docs/flashing.md#45-swd-fallback-from-the-raspberry-pi-no-st-link).

### 4. Verify

Read the same range back and compare the hash with the frozen BIN or the local
build:

```sh
mkdir -p .opencode-tmp
st-flash read .opencode-tmp/hover-readback.bin 0x8000000 0x10000
head -c 32868 .opencode-tmp/hover-readback.bin | shasum -a 256
```

The frozen `hover-v0.03.bin` hash is in
[`releases/stm32f103/v0.03/SHA256SUMS`](../../releases/stm32f103/v0.03/SHA256SUMS).
For a local build, compare with
`shasum -a 256 firmware/stm32f103/xbot-fork/build/hover.bin`. Remove the scratch
directory when done.

After the power cycle the board must answer on the serial link and report hall
feedback. With wheels lifted, exercise commands before any balance run.

## Rust port (r-foc)

`r-foc/` translates the active `VARIANT_USART` build to Rust 1:1, with the C
tree as the oracle. `r-foc-core` is pure `no_std` logic with host tests and
golden vectors from the C build; `r-foc-fw` is the register glue, cross-built
for `thumbv7m-none-eabi`. From the repository root:

```sh
make -C firmware/stm32f103/r-foc test
make -C firmware/stm32f103/r-foc clippy
make -C firmware/stm32f103/r-foc bin
```

`make bin` writes `r-foc/target/thumbv7m-none-eabi/release/r-foc-fw.bin`. Flash
it with the same probe, power-button hold and read-back rules as the C BIN, but
read back the Rust image's own length (32425 bytes at the last check, not the C
image's 32868). Per-function status, documented deviations and the bench
checklist are in [`r-foc/PORT_PLAN.md`](r-foc/PORT_PLAN.md).

The C tree remains the shipped build until the port passes that checklist.

## Troubleshooting

| Symptom | Check |
|---|---|
| `st-info --probe` finds nothing | Battery and kill switch on, power button state, SWDIO/SWCLK not swapped, common GND, ST-Link driver |
| Probe works, write fails | Disconnect Pico USB and other USB devices, retry with the button held, check the BIN path and `0x8000000` |
| Write succeeds, no feedback | Power-cycle, confirm `VARIANT_USART`, check UART pins against `wiring.md` |
| Board resets during write | The power button was released early; repeat holding it through the whole write |
| Old behaviour returns | Wrong BIN or nothing written; compare the read-back hash |
| Feedback link wedges until power cycle | Patch `0003` is missing; rebuild from `xbot-fork/`, not `eferu-foc/` |

The full cross-target procedure, including the Pico and the rollback order, is
in [`docs/flashing.md`](../../docs/flashing.md#4-flash-the-stm32f103).

## UART recovery (patch 0003)

The vendor HAL aborts the USART2 receive DMA on any noise, framing or overrun
error and never re-arms it, and `HAL_UART_Transmit_DMA` leaves `gState` busy
when the DMA start races the previous completion. Either wedges the feedback
link until a power cycle while the motor loop keeps running. `patches/0003`
re-arms RX from `HAL_UART_ErrorCallback` and aborts a transmit that has not
completed within 10 ms.

## XBOT deltas in the main loop (patch 0004)

- The motor-enable cue is timer driven (`beepPair()` / `beepService()`), not the
  vendor `beepShort()` plus `HAL_Delay()`. The blocking cue stalled the main loop
  for 100 ms on the exact edge where the Pico arms, which the Pico saw as a lost
  mainboard link and turned into a fault.
- A live control link suppresses the inactivity poweroff. The vendor timer counts
  a wheel command as activity only above 50 counts, and a balance command sits
  below that, so the board would otherwise cut power mid-run after
  `INACTIVITY_TIMEOUT`.

## Reference only

`https://github.com/patoGarces/Proyecto-Final-HoverRobot-ESP32` documents a
proven control/telemetry approach. Its relevant control changes are captured in
`patches/0001`; the ESP32 pin map is not used.
