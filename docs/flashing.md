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

`main` is ahead of this pair: it adds the forward ToF assist on the Pico and the
SWD/mainboard diagnostics in the mission service. That work has no frozen image
yet, so build the Pico from the committed tree when you want it; the pair above
stays the rollback baseline.

## 2. Safety and power state

Every powered step needs explicit approval. Wheels lifted, pack disconnect
within reach, and no second ground path through USB.

| Target | Robot power while flashing | Host connection |
|---|---|---|
| STM32F103 | Battery connected; board powered by the power button | ST-Link on SWDIO, SWCLK and GND, or the Pi SWD link (§4.5); no Pico USB |
| Pico 2 W (SWD, primary) | Pico on its own supply, Pi on its own supply | GND, SWDIO and SWCLK only; no USB data cable |
| Pico 2 W (USB, fallback) | Robot power off; USB is the only source, or use a USB isolator | USB data cable to the host; no battery ground loop |

For the SWD path, the Pico runs from its own supply and the Raspberry Pi from its
own supply; flashing adds only GND, SWDIO and SWCLK. Do not add a USB data cable
or a 3.3 V wire.

For the USB fallback, do not connect USB while the Pico's 5 V feed is also live
from the robot rail unless the USB path is isolated. Use one of: robot power off
with the Pico feed isolated, a USB isolator, or a battery-powered host with no
charger connected. Reconnect the normal feed only after flashing.

For the STM32, the board must be powered for SWD access. Because the write erases
the application, hold the power button during the whole write: the
firmware-maintained latch is not available to keep the board alive. Disconnect
the Pico USB first so the probe or the Pi is the only host ground path. Connect
only SWDIO, SWCLK and GND; do not tie the probe's or the Pi's 3.3 V rail to the
board.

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

`openocd` drives the primary Pico SWD path in §5 and the STM32 fallback in §4.5.
`picotool` is only needed for the USB fallback in §6, where it converts the ELF to
UF2 and verifies the flash.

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

For a local build, fetch and build the pinned fork branch:

```sh
make -C firmware/stm32f103 build
```

The first run clones the pinned commit into the ignored
`firmware/stm32f103/xbot-fork/`; the build output is
`firmware/stm32f103/xbot-fork/build/hover.bin`. Do not edit `Inc/config.h` or
`Src/` in place: the fork branch is the source of truth and its settings mirror
`robot.toml`.

### 4.3 Write the image

With the wheels lifted, the pack disconnect within reach, and the battery
connected:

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

`make -C firmware/stm32f103 flash` fetches the fork if needed, builds it and
runs the same `st-flash --reset write` command. `make -C firmware/stm32f103
flash-release` writes the frozen `v0.03` BIN without a source tree. Neither
target replaces the power-button hold.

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
confirm commands and feedback before any balance run; see
[`getting-started.md` §7](getting-started.md#7-console-smoke-test).

### 4.5 SWD fallback from the Raspberry Pi (no ST-Link)

When no ST-Link is at hand, the same Raspberry Pi link that flashes the Pico 2 W
writes the mainboard. The wiring, host setup and resistor are the Pico SWD link in
§5.1: STM32 PA13 is SWDIO, PA14 is SWCLK, plus a common GND. The board runs from
the battery and the Pi from its own supply; do not add a USB data cable or a 3.3 V
wire.

With the wheels lifted, the pack disconnect within reach, and the battery
connected, hold the power button and run:

```sh
# Frozen release
deploy/swd/flash-stm32.sh releases/stm32f103/v0.03/hover-v0.03.bin

# Local build
deploy/swd/flash-stm32.sh firmware/stm32f103/xbot-fork/build/hover.bin
```

The script writes the BIN at `0x08000000`, verifies flash against the file, and
resets into the image through `SYSRESETREQ`, because the Pi link carries no NRST
wire. Keep holding the power button until it exits: the application is erased
during the write, so its power latch cannot keep the board alive.

This path has no `st-flash read` read-back; `verify_image` is the check. For a
frozen release the file must match
[`releases/stm32f103/v0.03/SHA256SUMS`](../releases/stm32f103/v0.03/SHA256SUMS).
`--no-reset` leaves the core halted, `--speed KHZ` changes the SWD clock, and
`--device PATH` selects another spidev node.

### 4.6 STM32 troubleshooting

| Symptom | Check |
|---|---|
| `st-info --probe` finds nothing | Battery connected, power button held, SWDIO/SWCLK not swapped, common GND, ST-Link driver |
| Probe works but write fails | Disconnect Pico USB and other USB devices; retry with the button held; check the BIN path and address `0x8000000` |
| Write completes but no feedback | Power-cycle, confirm `VARIANT_USART` build, check the left-cable UART pins against `wiring.md` |
| Board resets during write | The power button was released too early; repeat with it held through the whole write |
| Old behaviour returns | The board was not written, or the wrong BIN was used; compare the read-back hash |
| `Error connecting DP: cannot read IDR` on the Pi link | SWDIO/SWCLK swapped, missing 1 kOhm resistor, no common ground, or a stale link after a halted session; power-cycle the board and retry |
| Pi link attaches but the write fails | Power button released early, or `target/stm32f1x.cfg` is missing from the OpenOCD install; rerun `deploy/swd/install.sh` |

## 5. Flash the Pico 2 W over SWD (primary)

This is the default path: the Pico is flashed from the Raspberry Pi over SWD, with
no USB data cable and no BOOTSEL button. It writes the ELF directly and verifies
flash against it, so the release pairing rule in §1 is unchanged. USB BOOTSEL in
§6 is the fallback when the SWD link is unavailable.

The writer is OpenOCD, not `probe-rs`. On this link the RP2350 reset sequence in
`probe-rs` clears the debug power request and the bit-bang SPI driver retries the
resulting `WAIT` only once, so `probe-rs download` fails deterministically.
`probe-rs` stays useful for identification and memory reads.

### 5.1 Wire the link

The Pico runs from its own supply, the Raspberry Pi from its own supply.
Flashing adds only ground and the two SWD signals: on the robot the mission Pi
carries this link, and on the bench a separate Pi is wired the same way.

| RPi header | Pico DEBUG | Note |
|---|---|---|
| 19 (GPIO10, SPI0 MOSI) | SWDIO | Through 1 kOhm |
| 21 (GPIO9, SPI0 MISO) | SWDIO | Direct, same point as header 19 |
| 23 (GPIO11, SPI0 SCLK) | SWCLK | Direct |
| 25 (GND) | GND | Single return |

No USB data cable between the boards and no 3.3 V wire. Check the board first: the
image and the `rp2350` target below assume a Pico 2 or Pico 2 W. A Pico 1 (RP2040)
needs a different image and target script and is not covered here.

### 5.2 Prepare the host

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

### 5.3 Write and verify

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

The image is capped at 4092 KiB by `memory.x`; OpenOCD erases only the sectors
covered by the ELF, so the last 4 KiB sector holding the BNO055 calibration
profile is preserved across an SWD reflash. A whole-chip erase clears it and
requires recalibration. After the reset, `/api/state` should still show
`imuCalibration.profileSaved = true`, `home.baselineTrimDeg = 0.81` and
`bench.tune = null`; a RAM home trim is lost with the reset and the next armed
session starts with a zero ephemeral HOLD offset (persistent trim changes only
through an explicit `HOME_CMD`).

The `verify_image` line of the log is the verification; this path produces no
read-back file. For a frozen release the ELF hash in
[`releases/pico2w/v0.03/SHA256SUMS`](../releases/pico2w/v0.03/SHA256SUMS) must
match the file that was written.

### 5.4 Verify the console

After the reset, boot the application and check the USB console:

```sh
cargo run -p xbot-console -- --list
cargo run -p xbot-console -- --port /dev/cu.usbmodemXXXX   # Linux: /dev/ttyACM0
```

`PING` must reply `PONG`; `STATUS` must report a state; `TELEM ALL` must show
populated sections. `ARM` remains refused until the console path is armed with
`OPERATOR ON`, a valid heartbeat, the gains block and a home pitch (compiled or
captured until reboot).
Commands and replies are owned by [`protocol.md`](protocol.md#usb-console-text-protocol).

### 5.5 SWD troubleshooting

On the robot the same check costs one click: the **Settings** page of
`xbot-mission` carries a read-only **Hub SWD (Pico2w)** card. It attaches
OpenOCD on the Pi's SPI0 link, reports the DPIDR, both targets, the `DHCSR`
core state, the uptime and the last reset cause, and never halts or writes the
Pico. A red `cannot read IDR` there means the same wiring fault as a failed
flash.

| Symptom | Check |
|---|---|
| `... is missing; enable SPI0 and reboot` | SPI0 is disabled; rerun `deploy/swd/install.sh` and reboot |
| `openocd has no linuxspidev adapter` | The distribution OpenOCD is too old; it must list `linuxspidev` in `openocd -c "adapter list"` |
| `Error connecting DP: cannot read IDR` | SWDIO/SWCLK swapped, missing resistor, no common ground, or a stale link after a halted session; power-cycle the Pico and retry. If it persists, run the spidev echo in `deploy/swd/README.md`: SWDIO can still echo while SWCLK is open |
| `SWD DPIDR` printed but no flash bank | Not an RP2350 board, or the wrong OpenOCD target script |
| Write succeeds but the image does not run | Pico 1 (RP2040), or an image from another release |

## 6. Flash the Pico 2 W over USB BOOTSEL (fallback)

Use this path when the SWD link is unavailable: a bench Pico with no debug wiring,
a Pico whose SWD pads are unreachable, or a host without the Pi's SPI0 setup. It
writes the same image as §5 through the RP2350 bootloader. With the robot power
off and the Pico feed isolated:

### 6.1 Enter BOOTSEL

1. Hold the **BOOTSEL** button.
2. Connect the Pico USB data cable to the host.
3. Release **BOOTSEL** when the mass-storage volume appears.

On macOS the volume is normally `/Volumes/RP2350`. On Linux it is normally under
`/media/$USER/` or `/run/media/$USER/`; check `lsblk` instead of assuming a path.
A charge-only cable or a hub can prevent enumeration.

### 6.2 Get the image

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

### 6.3 Copy the UF2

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

### 6.4 Verify the flash

Re-enter BOOTSEL and compare flash with the ELF:

```sh
picotool verify -t elf releases/pico2w/v0.03/xbot-fw-v0.03.elf
```

For a local build, use
`firmware/pico2w/fw/target/thumbv8m.main-none-eabihf/release/xbot-fw` instead.

The console check in §5.4 applies unchanged.

### 6.5 USB troubleshooting

| Symptom | Check |
|---|---|
| No mass-storage volume | Hold BOOTSEL while plugging in; use a data cable; try a direct port instead of a hub |
| Volume appears then disappears immediately | The image was already written and the board rebooted; re-enter BOOTSEL for verify |
| Copy fails or hangs | Leave the cable connected and wait; re-enter BOOTSEL and retry; check free space on the host |
| `picotool verify` mismatch | Reflash the matching UF2/ELF pair; verify the UF2 family is RP2350 (`0xe48bff59`) |
| No serial port or `PING` fails | Check the USB cable and port, reconnect, and confirm the Pico is not stuck in BOOTSEL |
| Console opens but `STATUS` is wrong | The wrong image or a mixed release is flashed; reflash the full pair from one tag |

## 7. Flash both targets in order

For a full release or rollback, use this order:

1. Power off and disconnect Pico USB.
2. Flash the STM32F103 and verify the read-back hash (§4.3, or §4.5 over the Pi
   when no ST-Link is available; that path verifies flash against the file).
3. Power off the robot and isolate the Pico feed.
4. Flash the Pico 2 W over SWD and verify the ELF against flash (§5, or §6 over
   USB when the SWD link is unavailable).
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
- the first console result (`PING`, `STATUS`, `TELEM ALL`, fault counters);
- persistence check from `/api/state`: `imuCalibration.profileSaved = true`,
  `home.baselineTrimDeg = 0.81`, `bench.tune = null`, and the mission service
  still active with `/var/lib/xbot/ui-settings.json` loaded.

Do not arm or drive until the checks in
[`getting-started.md`](getting-started.md) and
[`hardware.md` §10](hardware.md#10-bench-checklist) pass. The release manifest is
the record of what was tested, not a substitute for the bench checks.
