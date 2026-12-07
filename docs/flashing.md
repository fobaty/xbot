# Flashing firmware

This is the executable procedure for both firmware targets. It is a procedure,
not a fact owner: pins and pads are in [`wiring.md`](wiring.md), numbers in
[`robot.toml`](../robot.toml), bytes in [`protocol.md`](protocol.md), and safety
rules in [`safety.md`](safety.md). Frozen images and hashes are in
[`releases/`](../releases/README.md).

## 1. Choose the image

| Situation | Use |
|---|---|
| Rollback, reproduction, or first bring-up | The frozen release pair, for example [`v0.02`](../releases/pico2w/v0.02/MANIFEST.md) |
| Code or `robot.toml` changed locally | Build both targets from that tree |
| Only one board needs recovery | Still use the matching target from the same release tag |

A release is a matched pair. Do not flash the Pico from one release and the
STM32 from another: they share the command/feedback contract and the
`robot.toml` values embedded at build time.

The current frozen pair is:

```text
releases/pico2w/v0.02/xbot-fw-v0.02.uf2
releases/stm32f103/v0.02/hover-v0.02.bin
```

The release tag is `fw-v0.02`. The firmware does not print a version string yet;
identify a board by the release manifest and the image hash. The previous pair
`v0.01` remains available under tag `fw-v0.01`.

## 2. Safety and power state

Every powered step needs explicit approval. Wheels lifted, kill switch reachable,
and no second ground path through USB.

| Target | Robot power while flashing | Host connection |
|---|---|---|
| STM32F103 | Battery connected through the kill switch; board powered by the power button | ST-Link on SWDIO, SWCLK and GND; no Pico USB |
| Pico 2 W | Robot power off; USB is the only source, or use a USB isolator | USB data cable to the host; no battery ground loop |

For the Pico, do not connect USB while the Pico's 5 V feed is also live from the
robot rail unless the USB path is isolated. Use one of: robot power off with the
Pico feed isolated, a USB isolator, or a battery-powered host with no charger
connected. Reconnect the normal feed only after flashing.

For the STM32, the board must be powered for SWD access. Because the write erases
the application, hold the power button during the whole write: the
firmware-maintained latch is not available to keep the board alive. Disconnect
the Pico USB first so the ST-Link is the only host ground path. Connect only
SWDIO, SWCLK and GND; do not tie the ST-Link 3.3 V output to the board rail.

## 3. Host tools

Check the tools before touching either board:

```sh
rustc --version
cargo --version
picotool version
arm-none-eabi-gcc --version | head -1
st-flash --version
```

The Pico target must be installed:

```sh
rustup target add thumbv8m.main-none-eabihf
```

For a frozen release, fetch the tag and verify the artifacts:

```sh
git fetch --tags
git checkout fw-v0.02
cd releases/pico2w/v0.02 && shasum -a 256 -c SHA256SUMS
cd ../../stm32f103/v0.02 && shasum -a 256 -c SHA256SUMS
```

Return to the repository root before running build commands.

## 4. Flash the STM32F103

### 4.1 Connect the probe

The board has SWDIO on PA13 and SWCLK on PA14, 3.3 V logic, with no NRST wire.
Connect the ST-Link to SWDIO, SWCLK and GND. Leave the 12/15 V conductor
insulated and untouched. Do not connect Pico USB or a second USB device to the
robot.

Power the board and hold the power button, then check that the probe sees a
target:

```sh
st-info --probe
```

### 4.2 Get the image

For the frozen release, use the stored BIN directly:

```sh
ls -l releases/stm32f103/v0.02/hover-v0.02.bin
```

For a local build, use the pinned tree:

```sh
make -C firmware/stm32f103/xbot-fork -e VARIANT=VARIANT_USART
```

The build output is `firmware/stm32f103/xbot-fork/build/hover.bin`. Do not edit
`Inc/config.h` or `Src/` in place; settings come from `robot.toml` through the
recorded patches. Build output is ignored by git.

### 4.3 Write the image

With the wheels lifted, the kill switch reachable, and the battery connected:

1. Press and hold the mainboard power button.
2. Run the write, using either the frozen BIN or the local build:

   ```sh
   # Frozen release
   st-flash --reset write releases/stm32f103/v0.02/hover-v0.02.bin 0x8000000

   # Local build
   st-flash --reset write firmware/stm32f103/xbot-fork/build/hover.bin 0x8000000
   ```

3. Keep holding the power button until `st-flash` finishes.
4. Release the button and power-cycle the board.

`make -C firmware/stm32f103/xbot-fork -e VARIANT=VARIANT_USART flash` runs the
same `st-flash --reset write` command against the local build directory. It does
not replace the power-button hold.

### 4.4 Verify the write

Read the image back and compare its size and hash with the manifest or the
original BIN:

```sh
mkdir -p .opencode-tmp
st-flash read .opencode-tmp/hover-readback.bin 0x8000000 0x10000
head -c 32868 .opencode-tmp/hover-readback.bin | shasum -a 256
```

The hash must match `hover-v0.02.bin` in the release manifest. For a local build,
compare it with `shasum -a 256 firmware/stm32f103/xbot-fork/build/hover.bin`.
Remove the scratch file when done.

After the power cycle, the mainboard should be alive and sending feedback. With
the wheels lifted and operator consent, use the console motor bench test to
confirm commands and hall feedback before any balance run; see
[`getting-started.md` §7](getting-started.md#7-console-smoke-test).

### 4.5 STM32 troubleshooting

| Symptom | Check |
|---|---|
| `st-info --probe` finds nothing | Board power button held, battery and kill switch, SWDIO/SWCLK not swapped, common GND, ST-Link driver |
| Probe works but write fails | Disconnect Pico USB and other USB devices; retry with the button held; check the BIN path and address `0x8000000` |
| Write completes but no feedback | Power-cycle, confirm `VARIANT_USART` build, check the left-cable UART pins against `wiring.md` |
| Board resets during write | The power button was released too early; repeat with it held through the whole write |
| Old behaviour returns | The board was not written, or the wrong BIN was used; compare the read-back hash |

## 5. Flash the Pico 2 W

### 5.1 Enter BOOTSEL

The Pico is flashed only over USB BOOTSEL as a UF2. SWD/probe-rs is not a flashing
method for this project. With the robot power off and the Pico feed isolated:

1. Hold the **BOOTSEL** button.
2. Connect the Pico USB data cable to the host.
3. Release **BOOTSEL** when the mass-storage volume appears.

On macOS the volume is normally `/Volumes/RP2350`. On Linux it is normally under
`/media/$USER/` or `/run/media/$USER/`; check `lsblk` instead of assuming a path.
A charge-only cable or a hub can prevent enumeration.

### 5.2 Get the image

For the frozen release, use the stored UF2:

```sh
ls -l releases/pico2w/v0.02/xbot-fw-v0.02.uf2
```

For a local build, build and convert the ELF:

```sh
cargo build --release --manifest-path firmware/pico2w/fw/Cargo.toml \
  --target thumbv8m.main-none-eabihf -p xbot-fw
picotool uf2 convert -t elf \
  firmware/pico2w/fw/target/thumbv8m.main-none-eabihf/release/xbot-fw \
  firmware/pico2w/fw/target/xbot-fw.uf2 \
  --platform rp2350 --family 0xe48bff59
```

The Pico is a separate target workspace, so its default output directory is
`firmware/pico2w/fw/target/`; adjust the paths if `CARGO_TARGET_DIR` is set.

### 5.3 Copy the UF2

Copy the frozen or freshly built UF2 to the mounted volume and wait for the
bootloader to write it and reboot:

```sh
# Frozen release
cp releases/pico2w/v0.02/xbot-fw-v0.02.uf2 /Volumes/RP2350/

# Local build
cp firmware/pico2w/fw/target/xbot-fw.uf2 /Volumes/RP2350/
```

Do not unplug the cable while the volume is being written. The volume
disappears when the bootloader reboots into the application.

### 5.4 Verify the flash

Re-enter BOOTSEL and compare flash with the ELF:

```sh
picotool verify -t elf releases/pico2w/v0.02/xbot-fw-v0.02.elf
```

For a local build, use
`firmware/pico2w/fw/target/thumbv8m.main-none-eabihf/release/xbot-fw` instead.

Then boot the application and check the USB console:

```sh
cargo run -p xbot-console -- --list
cargo run -p xbot-console -- --port /dev/cu.usbmodemXXXX   # Linux: /dev/ttyACM0
```

`PING` must reply `PONG`; `STATUS` must report a state; `TELEM ALL` must show
populated sections. `ARM` remains refused until the console path is armed with
`OPERATOR ON`, a valid heartbeat, the gains block and a home pitch (compiled or
captured until reboot).
Commands and replies are owned by [`protocol.md`](protocol.md#usb-console-text-protocol).

### 5.5 Pico troubleshooting

| Symptom | Check |
|---|---|
| No mass-storage volume | Hold BOOTSEL while plugging in; use a data cable; try a direct port instead of a hub |
| Volume appears then disappears immediately | The image was already written and the board rebooted; re-enter BOOTSEL for verify |
| Copy fails or hangs | Leave the cable connected and wait; re-enter BOOTSEL and retry; check free space on the host |
| `picotool verify` mismatch | Reflash the matching UF2/ELF pair; verify the UF2 family is RP2350 (`0xe48bff59`) |
| No serial port or `PING` fails | Check the USB cable and port, reconnect, and confirm the Pico is not stuck in BOOTSEL |
| Console opens but `STATUS` is wrong | The wrong image or a mixed release is flashed; reflash the full pair from one tag |

## 6. Flash both targets in order

For a full release or rollback, use this order:

1. Power off and disconnect Pico USB.
2. Flash the STM32F103 and verify the read-back hash.
3. Power off the robot and isolate the Pico feed.
4. Flash the Pico 2 W and verify the ELF against flash.
5. Reconnect the normal supply and USB only after the single-ground rule is
   satisfied.
6. Run the console smoke test and the bench checks with wheels lifted.

The order is a convenience: the Pico console is easier to validate when the
mainboard already answers. It does not relax the rule that both images come from
the same release.

## 7. Rollback

```sh
git fetch --tags
git checkout fw-v0.02
cd releases/pico2w/v0.02 && shasum -a 256 -c SHA256SUMS
cd ../../stm32f103/v0.02 && shasum -a 256 -c SHA256SUMS
```

Then flash both images from that tag. The stored images are the rollback target;
rebuilding is not required. Do not rebuild from a later `robot.toml`: the image
already contains the configuration it was validated with.

## 8. After flashing

Record:

- release tag and target;
- image SHA-256;
- host tool versions;
- any deviation from this procedure;
- the first console result (`PING`, `STATUS`, `TELEM ALL`, fault counters).

Do not arm or drive until the checks in
[`getting-started.md`](getting-started.md) and
[`hardware.md` §10](hardware.md#10-bench-checklist) pass. The release manifest is
the record of what was tested, not a substitute for the bench checks.
