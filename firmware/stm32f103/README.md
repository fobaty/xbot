# STM32F103 firmware

The STM32F103 keeps the power stage and FOC/current loop. The robot ships the
patched C tree in speed/`SPD_MODE` configuration; the Rust port under `r-foc/`
is being brought up beside it.

The shipped C tree is the `xbot` branch of
[`fobaty/hoverboard-firmware-hack-FOC`](https://github.com/fobaty/hoverboard-firmware-hack-FOC).
That fork holds the upstream history, the fork README and [`XBOT.md`](https://github.com/fobaty/hoverboard-firmware-hack-FOC/blob/xbot/XBOT.md).
The C sources are not stored in this repository: the `Makefile` here fetches the
pinned branch into `xbot-fork/`, which is ignored by git. The frozen BIN/ELF in
[`releases/stm32f103/`](../../releases/stm32f103) are tracked, so reflashing a
board needs no source and no network.

## Layout

- `Makefile`: fetch, build and flash entry point for the C tree.
- `xbot-fork/`: the fetched clone. It appears after `make fetch` and is never
  committed; provenance and the pinned commit are in [`SOURCES.md`](SOURCES.md).
- `r-foc/`: Rust port of the active `VARIANT_USART` build. Host-tested and
  cross-built, not yet validated on the mainboard; see
  [`r-foc/README.md`](r-foc/README.md). It is a translation of the GPLv3 tree
  and stays GPL-3.0-only; the MIT successor is specified in
  [`docs/specs/foc/`](../../docs/specs/foc/README.md).
- `foc/`: MIT-licensed, specification-derived successor tree. It has no
  flashable image yet.

Numeric settings reach this tree from [`robot.toml`](../../robot.toml), which
the fork branch mirrors. Pins and cables are owned by
[`docs/wiring.md`](../../docs/wiring.md); wire bytes by
[`docs/protocol.md`](../../docs/protocol.md).

## Current state

The current frozen pair, `v0.03`, is built from this tree: `SPD_MODE` with tank
steering, the 230400 baud command/feedback link, the motor-enable cue, the
USART2 recovery and the non-blocking main-loop fixes. Its image is byte-identical
to `v0.02`; the pair was frozen
again so the STM32 ships with the matching Pico image. The frozen manifest is
[`releases/stm32f103/v0.03/MANIFEST.md`](../../releases/stm32f103/v0.03/MANIFEST.md);
it is stored with the matching Pico image, but a board already on `v0.02` does
not need a reflash because the BIN is the same file.

## Build

From the repository root:

```sh
make -C firmware/stm32f103 build
```

The target clones the pinned fork commit on first use and then runs the vendor
Makefile with `VARIANT=VARIANT_USART`. To move the clone to a new pinned commit
after changing `FORK_COMMIT`, run `make -C firmware/stm32f103 update`.

Output:

```text
firmware/stm32f103/xbot-fork/build/hover.bin
firmware/stm32f103/xbot-fork/build/hover.elf
```

The clone and the build output are ignored by git. The fork's `xbot` branch is
the source of truth: do not edit `Inc/config.h` or `Src/` in the clone. A change
that starts in `robot.toml` is made on the fork branch, then `FORK_COMMIT` in
the Makefile and [`SOURCES.md`](SOURCES.md) are updated.

The frozen `v0.03` build recorded `text 32408 / data 460 / bss 3160` and a
32868-byte `hover.bin`. The size and symbols of a local build can differ; the
frozen manifest records the released numbers.

## Change the firmware

`fetch` leaves the clone on the pinned commit in detached HEAD, so a change
starts by returning it to the branch and pointing the push URL at the fork:

```sh
git -C firmware/stm32f103/xbot-fork checkout xbot
git -C firmware/stm32f103/xbot-fork remote set-url --push origin \
  git@github.com:fobaty/hoverboard-firmware-hack-FOC.git
```

Edit `Inc/config.h` for numbers and `Src/` for behaviour. The values mirror
[`robot.toml`](../../robot.toml), pins and cables belong to
[`docs/wiring.md`](../../docs/wiring.md), wire bytes to
[`docs/protocol.md`](../../docs/protocol.md). Build and check on the bench with
the wheels lifted:

```sh
make -C firmware/stm32f103/xbot-fork -e VARIANT=VARIANT_USART
```

Commit on `xbot` and push it to the fork, then pin the new commit in this
repository: `FORK_COMMIT` in [`Makefile`](Makefile) and the commit line in
[`SOURCES.md`](SOURCES.md). `make -C firmware/stm32f103 update` moves the
existing clone to the new pin and `make flash` builds and writes it.

A change that must be flashed and rolled back later also needs a frozen pair:
copy `build/hover.bin` and `build/hover.elf` into
`releases/stm32f103/vX.YY/`, write its `MANIFEST.md` and `SHA256SUMS`, and point
`RELEASE_BIN` in the Makefile at the new BIN.

## Flash

Flashing needs explicit approval. Wheels lifted, pack disconnect within reach,
and the Pico USB disconnected so the probe or the Pi is the only host ground
path. The board has no NRST wire: hold the mainboard power button through the
entire write.

### 1. Connect the probe

Wire the ST-Link to SWDIO (PA13), SWCLK (PA14) and GND only. Do not power the
board from the probe's 3.3 V pin and do not connect the 12/15 V conductor.
Power the board and hold the power button, then check the probe:

```sh
st-info --probe
```

### 2. Pick the image

Frozen release, no source tree needed:

```sh
make -C firmware/stm32f103 flash-release
```

That target writes `releases/stm32f103/v0.03/hover-v0.03.bin` at `0x8000000`.
To name a file explicitly:

```sh
st-flash --reset write releases/stm32f103/v0.03/hover-v0.03.bin 0x8000000
```

Local build:

```sh
make -C firmware/stm32f103 flash
```

That target fetches the fork if needed, builds it and runs exactly `st-flash
--reset write build/hover.bin 0x8000000`. None of the make targets replace the
power-button hold.

### 3. Write

1. Connect the battery and power the board.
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
| `st-info --probe` finds nothing | Battery connected, power button state, SWDIO/SWCLK not swapped, common GND, ST-Link driver |
| Probe works, write fails | Disconnect Pico USB and other USB devices, retry with the button held, check the BIN path and `0x8000000` |
| Write succeeds, no feedback | Power-cycle, confirm `VARIANT_USART`, check UART pins against `wiring.md` |
| Board resets during write | The power button was released early; repeat holding it through the whole write |
| Old behaviour returns | Wrong BIN or nothing written; compare the read-back hash |
| Feedback link wedges until power cycle | The USART2 recovery fix is missing; rebuild from `xbot-fork/` or the fork's `xbot` branch, not from upstream |

The full cross-target procedure, including the Pico and the rollback order, is
in [`docs/flashing.md`](../../docs/flashing.md#4-flash-the-stm32f103).

## USART2 recovery

The vendor HAL aborts the USART2 receive DMA on any noise, framing or overrun
error and never re-arms it, and `HAL_UART_Transmit_DMA` leaves `gState` busy
when the DMA start races the previous completion. Either wedges the feedback
link until a power cycle while the motor loop keeps running. The fork branch
re-arms RX from `HAL_UART_ErrorCallback` and aborts a transmit that has not
completed within 10 ms.

## Main-loop deltas

- The motor-enable cue is timer driven (`beepPair()` / `beepService()`), not the
  vendor `beepShort()` plus `HAL_Delay()`. The blocking cue stalled the main loop
  for 100 ms on the exact edge where the Pico arms, which the Pico saw as a lost
  mainboard link and turned into a fault.
- A live control link suppresses the inactivity poweroff. The vendor timer counts
  a wheel command as activity only above 50 counts, and a balance command sits
  below that, so the board would otherwise cut power mid-run after
  `INACTIVITY_TIMEOUT`.

## References

[`patoGarces/hoverrobot-firmware-hack-FOC`](https://github.com/patoGarces/hoverrobot-firmware-hack-FOC)
supplied the control, speed-mode and feedback changes in the fork's first
change set. The ESP32 project
[`Proyecto-Final-HoverRobot-ESP32`](https://github.com/patoGarces/Proyecto-Final-HoverRobot-ESP32)
documents the same proven control/telemetry approach; its pin map is not used.
