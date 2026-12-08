# Flashing firmware

This is the executable procedure for both firmware targets. It is a procedure,
not a fact owner: pins and pads are in [`wiring.md`](wiring.md), numbers in
[`robot.toml`](../robot.toml), bytes in [`protocol.md`](protocol.md), and safety
rules in [`safety.md`](safety.md). Frozen images and hashes are in
[`releases/`](../releases/README.md).

## 1. Choose the image

| Situation | Use |
|---|---|
| Rollback, reproduction, or first bring-up | The frozen release pair, for example [`v0.03`](../releases/pico2w/v0.03/MANIFEST.md) |
| Code or `robot.toml` changed locally | Build both targets from that tree |
| Only one board needs recovery | Still use the matching target from the same release tag |

A release is a matched pair. Do not flash the Pico from one release and the
STM32 from another: they share the command/feedback contract and the
`robot.toml` values embedded at build time.

The current frozen pair is:

```text
releases/pico2w/v0.03/xbot-fw-v0.03.uf2
releases/stm32f103/v0.03/hover-v0.03.bin
```

The release tag is `fw-v0.03`. The firmware does not print a version string yet;
identify a board by the release manifest and the image hash. The previous pair
`v0.02` remains available under tag `fw-v0.02`, and `v0.01` under `fw-v0.01`.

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

The SWD bench option in §6 is a separate arrangement: the Pico runs from its own
supply, the Raspberry Pi from its own supply, and the only conductors between them
are GND, SWDIO and SWCLK. It never applies to the assembled robot, whose harness
carries no SWD link.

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
openocd --version
```

`openocd` is only needed for the SWD bench option in §6; the BOOTSEL path does not
use it.

The Pico target must be installed:

```sh
rustup target add thumbv8m.main-none-eabihf
```

For a frozen release, fetch the tag and verify the artifacts:

```sh
git fetch --tags
git checkout fw-v0.03
cd releases/pico2w/v0.03 && shasum -a 256 -c SHA256SUMS
cd ../../stm32f103/v0.03 && shasum -a 256 -c SHA256SUMS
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
ls -l releases/stm32f103/v0.03/hover-v0.03.bin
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
   st-flash --reset write releases/stm32f103/v0.03/hover-v0.03.bin 0x8000000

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

The hash must match `hover-v0.03.bin` in the release manifest. For a local build,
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

The default method is USB BOOTSEL as a UF2. The SWD bench alternative is in §6.
With the robot power off and the Pico feed isolated:

1. Hold the **BOOTSEL** button.
2. Connect the Pico USB data cable to the host.
3. Release **BOOTSEL** when the mass-storage volume appears.

On macOS the volume is normally `/Volumes/RP2350`. On Linux it is normally under
`/media/$USER/` or `/run/media/$USER/`; check `lsblk` instead of assuming a path.
A charge-only cable or a hub can prevent enumeration.

### 5.2 Get the image

For the frozen release, use the stored UF2:

```sh
ls -l releases/pico2w/v0.03/xbot-fw-v0.03.uf2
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
cp releases/pico2w/v0.03/xbot-fw-v0.03.uf2 /Volumes/RP2350/

# Local build
cp firmware/pico2w/fw/target/xbot-fw.uf2 /Volumes/RP2350/
```

Do not unplug the cable while the volume is being written. The volume
disappears when the bootloader reboots into the application.

### 5.4 Verify the flash

Re-enter BOOTSEL and compare flash with the ELF:

```sh
picotool verify -t elf releases/pico2w/v0.03/xbot-fw-v0.03.elf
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

## 6. Flash the Pico 2 W over SWD (bench alternative)

The assembled robot carries no SWD link between the mission computer and the Pico:
the harness has only the mission UART and ground. This option is for a bench
Raspberry Pi wired to a Pico 2 W, or for a Pico whose USB port is unreachable. It
writes the same ELF as the UF2 path, so the release pairing rule in §1 is
unchanged. Pins and the resistor are owned by
[`wiring.md`](wiring.md#pico-swd-bench-link-raspberry-pi).

The writer is OpenOCD, not `probe-rs`. On this link the RP2350 reset sequence in
`probe-rs` clears the debug power request and the bit-bang SPI driver retries the
resulting `WAIT` only once, so `probe-rs download` fails deterministically.
`probe-rs` stays useful for identification and memory reads.

### 6.1 Wire the bench link

Power the Pico from its own USB supply or a separate 5 V source, and the Pi from
its own supply. Between the boards connect only:

| RPi header | Pico DEBUG | Note |
|---|---|---|
| 19 (GPIO10, SPI0 MOSI) | SWDIO | Through 1 kOhm |
| 21 (GPIO9, SPI0 MISO) | SWDIO | Direct, same point as header 19 |
| 23 (GPIO11, SPI0 SCLK) | SWCLK | Direct |
| 25 (GND) | GND | Single return |

No USB data cable between the boards and no 3.3 V wire. Check the board first: the
image and the `rp2350` target below assume a Pico 2 or Pico 2 W. A Pico 1 (RP2040)
needs a different image and target script and is not covered here.

### 6.2 Prepare the host

```sh
sudo deploy/swd/install.sh --with-probe-rs
```

The script installs `openocd`, checks that it carries the `linuxspidev` adapter and
the `rp2350` target, enables SPI0 through `raspi-config`, links
`/dev/spidev0.0` to `/dev/spidev_swd0`, and optionally installs the `probe-rs` CLI.
Reboot once if SPI was just enabled. Details, including what each step changes on
the host, are in [`deploy/swd/README.md`](../deploy/swd/README.md).

Confirm the link before writing anything:

```sh
probe-rs info --probe 0:0:/dev/spidev0.0 --protocol swd --chip RP235x --speed 1000 -v
```

A working link reports `DPv3`, two Cortex-M33 cores and the RP235x CoreSight ROM.
The chip ID at `0x40000000` on an RP2350 reads `0x20004927`.

### 6.3 Write and verify

```sh
# Frozen release
deploy/swd/flash-pico.sh releases/pico2w/v0.03/xbot-fw-v0.03.elf

# Local build
deploy/swd/flash-pico.sh \
  firmware/pico2w/fw/target/thumbv8m.main-none-eabihf/release/xbot-fw
```

The script writes the image, verifies flash against the file, and resets into it.
`--no-reset` leaves the core halted, `--speed KHZ` changes the SWD clock, and
`--device PATH` selects another spidev node. A measured run at 1000 kHz on a Pi
Zero 2 W wrote 174592 bytes in 6.7 s and verified them at 434 KiB/s.

The `verify_image` line of the log is the verification; this path produces no
read-back file. For a frozen release the ELF hash in
[`releases/pico2w/v0.03/SHA256SUMS`](../releases/pico2w/v0.03/SHA256SUMS) must
match the file that was written.

The console check in §5.4 applies unchanged: `PING`, `STATUS` and `TELEM ALL` over
USB.

### 6.4 SWD troubleshooting

| Symptom | Check |
|---|---|
| `... is missing; enable SPI0 and reboot` | SPI0 is disabled; rerun `deploy/swd/install.sh` and reboot |
| `openocd has no linuxspidev adapter` | The distribution OpenOCD is too old; it must list `linuxspidev` in `openocd -c "adapter list"` |
| `Error connecting DP: cannot read IDR` | SWDIO/SWCLK swapped, missing resistor, no common ground, or a stale link after a halted session; power-cycle the Pico and retry |
| `SWD DPIDR` printed but no flash bank | Not an RP2350 board, or the wrong OpenOCD target script |
| Write succeeds but the image does not run | Pico 1 (RP2040), or an image from another release |

## 7. Flash both targets in order

For a full release or rollback, use this order:

1. Power off and disconnect Pico USB.
2. Flash the STM32F103 and verify the read-back hash.
3. Power off the robot and isolate the Pico feed.
4. Flash the Pico 2 W and verify the ELF against flash (§5, or §6 on the bench).
5. Reconnect the normal supply and USB only after the single-ground rule is
   satisfied.
6. Run the console smoke test and the bench checks with wheels lifted.

The order is a convenience: the Pico console is easier to validate when the
mainboard already answers. It does not relax the rule that both images come from
the same release.

A target that did not change between two releases is stored again but does not
need a write. In `v0.03` the STM32 BIN is byte-identical to `v0.02`, so moving
between those two tags is a Pico-only flash.

## 8. Rollback

```sh
git fetch --tags
git checkout fw-v0.02
cd releases/pico2w/v0.02 && shasum -a 256 -c SHA256SUMS
cd ../../stm32f103/v0.02 && shasum -a 256 -c SHA256SUMS
```

Then flash both images from that tag. The stored images are the rollback target;
rebuilding is not required. Do not rebuild from a later `robot.toml`: the image
already contains the configuration it was validated with.

The Pico `v0.02` image still sends the 31-byte `DETAIL` frame, so a mission host
on 0.1.7 or newer rejects it; roll the mission back to 0.1.2 or earlier as part
of the rollback, or keep the Pico on `v0.03` and only roll back the other target.

## 9. After flashing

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
