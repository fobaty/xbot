# Getting started

This is the bring-up runbook: tools, current state and the order of operations
from a box of parts to the first powered bench run. It is a **procedure**, not a
fact owner. Pins, bytes, numbers and safety rules stay in the files listed in
[Where settings live](#where-settings-live) and in the repository
[single-source-of-truth table](../README.md#single-source-of-truth).

**Current state (updated 2026-12-22).** The robot balances and drives on the
bench. The STM32F103 tree builds, is flashed and read-back-verified, and runs the
patched `SPD_MODE` build with tank steering; its serial link, wheel feedback and
non-blocking enable cue all work on the bench. The Pico `core/` and `fw/codec/`
host tests are green, `xbot-fw` cross-builds, and the ELF was written over SWD
and verified against flash. The console smoke test passes:
`PING`, `STATUS`, every telemetry section and the arm rejections. Console arming
is implemented, and each session starts with `arm_settle_ms` of zero wheel
command; the earlier settled-hold bench point kept the chassis inside 1.3° rms
and averaged 19/1000 command. The console joystick drives it forward, backward
and in both turn directions without a fall. The radio is bound and drives the
robot on the bench with the transmitter as the arming source; the transmitter
failsafe is verified. The 2026-12-22 60 rpm point drives stably forward and
reverse on smooth linoleum/laminate, with a gentle ~1.15 Hz standstill sway
remaining; see [`docs/tuning-log.md`](tuning-log.md) for the trial record and
resync checklist. The angle loop is a PI with `tilt_kd = 0.0006`; the outer
speed loop is proportional (`speed_kp = 0.01`, `speed_ki = 0`), rolled back to
the pre-19.12 baseline after the 0.006/80 rpm, slew-limit and speed-error-clamp
experiments made the chassis jerk; §9 records why. A TI
BQ34Z100-G1 pack gauge on Pi I2C1
(`0x55`) is configured for 10s2p and sealed; its divider and shunt are
calibrated, and the mission service shows live voltage, current, SOC,
temperature and flags in the header and Settings card, with a configurable
multi-day history (30 days by default) and journal energy totals. It is a monitor only: it does not arm, gate a setpoint
or replace the BMS and Pico voltage limits. Every powered step still requires
explicit approval.

The current frozen pair is `v0.03`; `v0.01` remains the first working pair for
rollback and reproduction. Images, hashes and the exact flash procedure are in
[`releases/`](../releases/README.md) and [`flashing.md`](flashing.md). `main`
also carries the forward ToF assist (Pico I2C0, `TOF_GRID 0x0E`, 8×8 dashboard tile),
which is not part of a frozen release and whose physical bring-up is pending; it
is optional, and an image built from `main` boots and drives exactly as `v0.03`
with nothing attached. The BNO055 calibration profile is stored in a reserved
Pico flash sector and restored across resets; the web IMU card marks the saved
accelerometer row ready while live `CALIB_STAT` accelerometer may read below
3/3. The mission service in `app/xbot-mission` serves the web UI, the arm lease
and diagnostics, opens the LiDAR USB port and pumps the navigation loop
in-process. The LiDAR driver, navigation core, JSONL recorder
and offline mapping tool are code-complete and host-tested without the sensor;
the 30-minute LiDAR soak, the `[geometry]` bench measurements and a room run are
still pending, and nothing in that path can arm the robot or enter the balance
loop. The I2S audio card (`[audio]`, [`voice.md`](voice.md)) carries the
INMP441 microphone and a MAX98357A amplifier on the shared I2S clocks. The
mission service uses capture for level, a VAD gate, bounded WAV clips and a
noise log through `arecord`, and playback for online radio through `mpg123` and
saved speech phrases through `espeak-ng`, scaled in software and piped to
`aplay`; audio never arms and never sets a setpoint. The INMP441 and ALSA card
`xbotmic` are verified on the Pi as of 2026-12-14, including a session that
writes the local-time CSV, event clips and scrollable chart; deciding whether a
loud event was snoring still needs a later classifier. The `xbot-audio`
full-duplex overlay, an ALSA playback tone, `mpg123` radio decoding and
`espeak-ng` Russian speech synthesis were verified on 2026-12-24 with capture
still live while playback ran. The Settings page
splits audio into Microphone, Speakers and Noise log blocks: Speakers sets
radio and speech volume independently and immediately, plays and stops a radio
stream and manages speech phrases,
while Noise log starts a session for 1-12 hours, charts it against local time
and opens each event clip. The
radio is bound, its `[radio]` map and arm interlock are calibrated,
its handset telemetry (`RxBt`, `FM`) is verified, reverse is available on the
same stick, and the remaining radio work is range and fault clearing. The STM32 Rust port in
`firmware/stm32f103/r-foc/` builds and is host-tested, but it is not validated
on the mainboard.

## 1. Install the tools

| Tool | Used for | Notes |
|---|---|---|
| Rust 1.99+ | host tests, Pico firmware | `rust-version` in every `Cargo.toml` |
| `rustup target add thumbv8m.main-none-eabihf` | Pico cross-build | target is always passed explicitly with `--target` |
| `picotool` | converting the Pico ELF to UF2 and verifying flash | `--platform rp2350` selects family ID `0xe48bff59` |
| `openocd` | SWD flashing from a Raspberry Pi | primary Pico path, and the STM32 fallback when no ST-Link is at hand; installed by [`deploy/swd/install.sh`](../deploy/swd/install.sh) |
| `make` and `arm-none-eabi-gcc` | STM32 C build | `PREFIX = arm-none-eabi-` in the Makefile |
| `st-flash` (stlink tools) | STM32 flash | the `flash` target runs `st-flash --reset write build/hover.bin 0x8000000` |
| `xbot-console` or a serial terminal | console smoke test | see [`app/README.md`](../app/README.md) |

The STM32 build needs no network: both C snapshots are committed, with provenance
in [`firmware/stm32f103/SOURCES.md`](../firmware/stm32f103/SOURCES.md).

## 2. Read the rules before touching hardware

- [`docs/safety.md`](safety.md) — state machine, watchdog chain, fault severity, bench rules.
- [`docs/wiring.md`](wiring.md) — every pin, cable, pad and voltage; both donor sideboards stay disconnected.
- [`docs/hardware.md` §10](hardware.md#10-bench-checklist) — the bench checklist, in the order it must be done.
- [`docs/tuning-log.md`](tuning-log.md) — control-gain history, rejected experiments, fixed working point and resynchronisation steps after a reboot/flash/deploy.

Non-negotiables: wheels lifted, the pack disconnect within reach, no second
ground path through USB, no powered run without explicit approval. Arming needs
the `[control]` gains and home; the console arms on a heartbeat, the RC
transmitter is an optional second authority, and the web mission service
requests arming
with its own heartbeat and the same Pico safety gate; its DISARM/STOP asks for
an explicit IDLE instead of only dropping thrust.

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
signals against `docs/wiring.md`, and check XR1 pads and BNO055 address.
Confirm the LM2596HVS output is 5.0 V before it reaches
the Pico, the Raspberry Pi, the XR1, the BNO055, the ToF or the indicator pixel;
it feeds every added board except the mainboard. Feed the pixel `VDD` from that
branch through a silicon diode and drive `DIN` from GP6 directly: the diode drop
brings `VDD` to about 4.3 V, which puts the input high threshold near 3.0 V and
keeps the 3.3 V data level valid. [`wiring.md`](wiring.md) owns the diode and
threshold details. No hardware kill switch is fitted, so keep the pack
disconnect within reach. Nothing in this step is powered.

## 5. Flash the STM32F103 mainboard

The C sources are not stored in this repository. A build fetches the pinned
`xbot` branch of `fobaty/hoverboard-firmware-hack-FOC` with
`make -C firmware/stm32f103 fetch`, which clones it into the ignored
`xbot-fork/` path; `make build` and `make flash` call it. The settings mirror
`robot.toml`, so change the fork branch rather than editing `Inc/config.h` or
`Src/`. `firmware/stm32f103/SOURCES.md` records the commit. A frozen image can
be written with `make -C firmware/stm32f103 flash-release` and needs no source.

The Rust port in `firmware/stm32f103/r-foc/` builds and is host-tested, but it
is not a release and has not been validated on the mainboard. This procedure
stays on the C tree until it passes the checklist in
[`r-foc/PORT_PLAN.md`](../firmware/stm32f103/r-foc/PORT_PLAN.md).

```sh
make -C firmware/stm32f103 build
make -C firmware/stm32f103 flash
```

Hold the power button during the write: no NRST wire is connected. Full detail,
including what the `flash` target runs and the recorded build result, is in
[`firmware/stm32f103/README.md`](../firmware/stm32f103/README.md). With the
wheels lifted, exercise speed commands and feedback before proceeding.

Without an ST-Link, the same Raspberry Pi SWD link that flashes the Pico writes the
BIN. Keep the power button held through the write:

```sh
deploy/swd/flash-stm32.sh releases/stm32f103/v0.03/hover-v0.03.bin
```

Wiring, power rules and the reset difference are in
[`flashing.md` §4.5](flashing.md#45-swd-fallback-from-the-raspberry-pi-no-st-link).

## 6. Flash the Pico 2 W

The primary path is SWD from the Raspberry Pi: it writes the ELF directly and
needs no USB data cable or BOOTSEL button. Build from the repository root:

```sh
cargo build --release --manifest-path firmware/pico2w/fw/Cargo.toml \
  --target thumbv8m.main-none-eabihf -p xbot-fw
sudo deploy/swd/install.sh --with-probe-rs      # once per host
deploy/swd/flash-pico.sh \
  firmware/pico2w/fw/target/thumbv8m.main-none-eabihf/release/xbot-fw
```

Wiring, power rules and the `probe-rs` limitation are in
[`flashing.md` §5](flashing.md#5-flash-the-pico-2-w-over-swd-primary).

USB BOOTSEL is the fallback when the SWD link is unavailable. Build and convert
the ELF, then hold BOOTSEL while connecting USB; the board mounts as
`/Volumes/RP2350` on macOS. Copy the UF2 to that volume — the bootloader writes it
and reboots into the application automatically:

```sh
picotool uf2 convert -t elf \
  firmware/pico2w/fw/target/thumbv8m.main-none-eabihf/release/xbot-fw \
  firmware/pico2w/fw/target/xbot-fw.uf2 \
  --platform rp2350 --family 0xe48bff59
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
state; `TELEM ALL` must show populated sections. `ARM` is refused until
`OPERATOR ON` and fresh sensors, and a missing gains block or home names the
missing piece; once steps 1–5 of §9 are done, `ARM` plus a 10 Hz heartbeat is
accepted. Console commands and replies are owned by
[`docs/protocol.md`](protocol.md#usb-console-text-protocol).

The indicator pixel is the one output that needs no mainboard: at boot it sweeps
red, green and blue for 120 ms each, and `LED BLUE`, `LED RED`, `LED OFF` and
`LED AUTO` then hold a steady colour or return to the status policy.
`LOG ON` shows one `indicator RRGGBB` line for each policy or override colour
change, which separates a firmware that never asked for light from a pixel that
cannot show it.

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
firmware scales the demand by `[bench] motor_speed_limit`, refuses it outside
`IDLE`, and disables the drivers when the demand is not refreshed within
`motor_hold_ms`. Watch `cmd1`/`cmd2` and the wheel speeds in the same panel to
confirm the command reached the mainboard and the encoders answer.

This is an open-loop check of wiring, direction and feedback, not arming: it
never runs the balance controller and never energises the motors outside
`IDLE`.

### Mission web bench (Raspberry Pi)

The same `MOTOR` and `TUNE` functions are available without USB in the web
Settings **Bench** card, over the mission UART and the authenticated mission
service. The card shows the compiled bench speed limit, hold/settle times and
the six compiled `[control]` defaults. Enter throttle and steer in `-1..1` and
hold **Hold to run**; the page refreshes the open-loop demand at 10 Hz only
while the control is down and sends **MOTOR OFF** on release, blur, hidden
view, leaving Settings, STOP, disarm, sleep or logout. The Pico still enforces
IDLE-only, fresh IMU/mainboard, tilt limit, settle time and hold timeout, and
never feeds the demand into the balance controller.

For `TUNE`, edit the six gain fields, press **Apply gains**, and arm; the gains
apply at the next ARM and stay until **Restore compiled** or a Pico reboot.
The service repeats each change over three 50 ms control periods and logs it.
The mission protocol frames, payloads and endpoints are owned by
[`docs/protocol.md`](protocol.md#mission-bench-commands).

### Console arm (bench, before the radio)

Once `[control]` carries gains and a home pitch is recorded — compiled in
`robot.toml` or captured in RAM from the web page — the console can arm without
the radio:

1. Wheels on the ground, held by hand or on a stand, pack disconnect within
   reach, and a single ground path through USB (isolator or battery-powered
   host).
2. Tick **Operator consent**, then press **ARM**. The firmware accepts only in
   `IDLE` with fresh IMU/mainboard data and a tilt inside `arm_tilt_limit_deg`
   (5° from the recorded equilibrium). Both wheels are held at zero for
   `[control] arm_settle_ms` while the
   mainboard enables its bridges (two short beeps); keep holding the chassis
   still until then.
3. Hold the joystick forward or back for a short push; the console keeps the arm
   alive with a 10 Hz `ARM` heartbeat and re-sends `SET` at 20 Hz because the
   setpoint lapses after `[timing] command_timeout_ms`.
4. Release the stick, then **STOP** (or `Esc`): `DISARM`, `SET 0 0`,
   `OPERATOR OFF`.

Losing the window, the cable or the heartbeat disarms within
`console_arm_timeout_ms`. Throttle sets a target wheel speed capped by
`[control] drive_speed_limit_rpm`, the common command is capped by
`[control] speed_limit`, and `[control] drive_tilt_limit_deg` sets the lean the
speed loop may request; if the robot drives backwards, follow the sign checks
in §9 rather than editing firmware.

## 8. Bind and calibrate the radio

1. Bind the LiteRadio 3 Pro and XR1 on the same ExpressLRS major version. The
   assembled pair runs v3 on both ends but not the same minor: transmitter
   3.3.2, XR1 3.5.2, FCC domain on both, bound from the module button with no bind phrase. Power the robot down before
   plugging the receiver in. A latched critical fault
   (`FAULT`, for example `mainboard_link_lost` from a hot-plug) blocks arming
   from the console, the radio and the web alike; clear it with `CLEAR` on the
   USB console or a power cycle, which is the only path today.
2. Send `RADIO` on the USB console and watch the raw channels while moving each
   stick and switch; `STEER`/`THROTTLE` show the normalised result. Both driving
   axes are on the sprung right stick: vertical is speed (centre zero, up
   forward, down reverse) and horizontal steers, so a released stick reads
   `THROTTLE 0.00`. Set `[radio] center` and `half_span` from the measured stick
   endpoints, `arm_stick_window` from the slop around centre, and
   `arm_threshold` between the switch's low and high values. The left stick is
   unused.
   `RADIO LINK` shows the receiver's
   RSSI, link quality and SNR. The web Settings → Radio card mirrors the same
   monitor over the mission link: raw channels, axes, the arm gate and launch
   interlock, the compiled map and the receiver UART/CRC totals, display only.
   `NOT CONNECTED` means no bytes have reached the Pico since boot, so the
   receiver is treated as absent and RC control stays inactive; `RECEIVER LOST`
   means bytes arrived and then stopped, which is the unplugged or unpowered
   case; `UART, NO FRAME` means bytes arrive but none decode. An invalid or
   duplicate channel map refuses to boot.
3. Confirm the channel map (`docs/protocol.md`) and configure the transmitter
   failsafe. To arm: right stick centred, then a fresh
   CH5 low→high edge (press the switch). If the switch is raised with the
   throttle or the steer off-centre the arm is refused and stays refused
   after the stick is corrected; release CH5, centre the stick and raise it
   again. At boot the firmware assumes the switch is high, so the first arm
   always needs that cycle.
   Verify a CRC or link gap zeroes setpoints while balancing continues
   (`docs/safety.md`); after a gap the switch must be released and raised again.
4. Discover the telemetry sensors on the handset once the link is up. The Pico
   sends a battery frame and the state as a flight-mode label every
   `[radio] telemetry_period_ms`, and the receiver forwards both over the air.
   On the LiteRadio 3 Pro open the model's telemetry page and run **Discover
   sensors**: expect `RxBt` (pack volts), `Bat%`, `Curr`, `Capa`, `FM` (state
   text) and the receiver's own `1RSS`/`2RSS`, `RQly` and `TQly`. `RxBt` stays
   absent until mainboard feedback is fresh and shows 0.1 V steps, so a 36.58 V
   pack reads 36.6 V. The percentage is a voltage estimate and sags with load,
   and `Capa` restarts at boot.
5. The radio stays out of the arm chain until this step is complete; console
   arming is the bench path meanwhile.
6. Bench record (2026-12-12), wheels lifted. The arm switch armed and disarmed
   the robot with no console session, the throttle drove the wheel pair and the
   steering differential was exercised in both directions (wheel speeds up to
   38 rpm), and neutral returned both wheels to zero. Cutting the transmitter
   while radio-armed left the state in `BALANCE`, dropped radio authority, held
   both setpoints at zero and counted exactly one `radio_failsafe`; the counter
   then stopped, and the link resumes only after CH5 is released and raised
   again. At that time reverse was console and web only. The image with CRSF
   telemetry was flashed later the same day over SWD; the handset discovered
   `RxBt` and `FM` and both updated live.
7. Bench record (2026-12-13), wheels lifted. Both driving axes moved to the
   sprung right stick: CH2 is the signed speed axis, CH1 steers, and the left
   CH3 is unused. A 60 s capture of the live monitor while moving the stick to
   its stops gave `throttle -0.91..+0.96` and `steer -1.00..+0.99` around a zero
   centre, so up is forward and down is reverse; CH2 runs raw 255..1758 against
   `center ± half_span`, which is why full vertical travel reads slightly under
   1. Arming with the stick centred and a fresh CH5 edge entered `BALANCE`
   (`FM` changed `IDLE`→`BAL`), a down deflection commanded reverse and the
   wheel pair turned backwards, and releasing the stick returned the command to
   zero.

## 9. Record home, check the mapping, then enable arming

Before arming, calibrate the BNO055. Open `Settings → IMU calibration
(BNO055)` and press `Start calibration`: with the wheels lifted and the chassis
still, wait until the gyroscope reaches `3/3`, then turn the chassis through
all six faces (upright, upside down, nose down, nose up, left side, right side)
and hold each still for about two seconds until the accelerometer reaches
`3/3`. The Pico saves the 22-byte profile to flash automatically and the card
shows `calibrated` with `profile saved`. After a power cycle the saved profile
is restored; BNO055 reports the live accelerometer level below `3/3` (often
`0/3`, sometimes `1/3` or `2/3`) while the restored profile supplies the
calibration. The card marks the accelerometer row saved, shows the live level
as `accel N/3 live (restored profile)`, and lists `profile saved`; `ARM` then
accepts the restored IMU once the gyro reaches `3/3`. A restored profile that
still matches the flash record keeps backing the accelerometer if the live
level later falls below `3/3`. Until a profile is saved or a live calibration
is ready, `ARM` is refused with code 12 (`IMU calibration is incomplete`).
Press `Start calibration` after any mechanical change: while the guide is open
it requires the live accelerometer to reach `3/3` and the Pico then overwrites
the saved profile in flash when the offsets changed. Re-measure
`[control] pitch_trim_deg` or capture manual home at the same time.

The mainboard runs `SPD_MODE` with `TANK_STEERING`: the Pico commands each
wheel's **speed**, and the STM32 closes the speed loop. That is not a torque
interface, so a torque controller cannot work here. The firmware therefore uses
the same cascade as the working hoverboard reference
(`patoGarces/HoverRobot-ESP32`): an inner angle PID on pitch and gyro rate
produces a common wheel-speed command, and an outer speed loop turns wheel-speed
error into the tilt reference that the angle loop holds. Both loops are needed:
a speed command proportional to tilt alone has no position stiffness, so the
chassis would drift instead of settling. The outer loop is proportional only;
step 5 records why the integral is zero.

1. **Record home.** Put the chassis on its wheels at its mechanical
   equilibrium — the stance where it would balance — and capture that angle.
   There are three equivalent paths, in order of convenience:

   - **Web console, manual.** Open `Settings → IMU calibration (BNO055)` and
     use `Manual home calibration`. With the wheels lifted, the chassis in
     `IDLE` with the motors off, hold it at the balance stance and press
     `Calibrate manual home`. The card shows the current trim, the compiled
     `robot.toml` baseline and their deviation; the captured value lasts until
     the Pico reboots.
   - **Web console, auto.** There is no mode selector: after every accepted arm
     enters `BALANCE`, the firmware waits for `arm_settle_ms`, for the sticks
     to stay centred for 0.8 s, and for the equilibrium hold to close a quiet
     window inside its 2 rpm deadband, then averages a continuous 2 s window.
     It rejects the window if it has fewer than 100 samples, a pitch standard
     deviation above 4.0°, or a mean wheel speed magnitude above 10 rpm, and a
     stick deflection aborts it and resets the budget for the next centred
     hold; up to three attempts are allowed per continuous hold. The RAM trim
     refines again after commanded motion stops and whenever the hold offset
     accumulates 0.10° of residual creep, so each standstill can fold the
     current equilibrium into the home trim. A separate bounded zero-command
     hold offset (1.5 s speed window, 2 rpm deadband, 0.02°/rpm-s gain, at most
     0.4° per window, ±3° maximum) removes residual creep between captures
     while the sticks stay centred; it pauses on a command/capture or stale
     feedback and resets when `BALANCE` ends or the home trim changes. This
     fine-tunes a working home; it cannot replace manual home when the compiled
     trim is far off.
   - **Back to the compiled value.** Press `Restore robot.toml trim` under
     `Manual home calibration` while in `IDLE` with the motors off. This drops
     the RAM capture without a reboot, which is the quickest way out of a bad
     manual capture.
   - **Permanent value.** Read `TELEM IMU` pitch at the same stance, write it in
     degrees with its sign into `[control] pitch_trim_deg`, rebuild and reflash.
     At the same stance pitch must now read `0.000`.

   A captured value is RAM only and is replaced by `robot.toml` on reboot; the
   compiled baseline is restored immediately and auto-home captures the current
   stance again on the next ARM. If the stance reads `0.000` but the sign is
   wrong, the value or sign is wrong, not the sensor. Every later angle,
   including the tilt guard, is relative to this home.
2. **Check the pitch sign and the rate axis.** Tilt the chassis by hand toward
   the direction you intend as forward and watch
   `TELEM IMU <roll> <pitch> <heading> <gyro_x> <gyro_y> <gyro_z>`. Pitch must
   grow **positive** when the chassis leans forward, and a clean rock must give
   `d(pitch)/dt ≈ gyro_x`. `gyro_y` is roll and must not enter the pitch loop.
   These are chassis axes: `xbot-fw-codec::imu::decode_sample` maps the chip
   frame, which sits a quarter turn from the chassis, before anything reads the
   sample, so a re-mounted module is fixed in that map and not here.
   If a forward lean reads negative, negate `tilt_kp`, `tilt_ki`, `tilt_kd`
   **and** `drive_tilt_limit_deg` together: the loop inherits the sensor sign,
   and this is a mapping fix, not tuning.
3. **Check the wheel command direction with the wheels off the ground.**
   `OPERATOR ON`, then `MOTOR 1 0` applies `motor_speed_limit` to both wheels;
   they must spin in the robot's forward direction. `MOTOR 0 1` adds a
   differential. `TELEM MB` must show `cmd1`/`cmd2` reaching both wheels. If one
   wheel is still, tank steering is wrong. If both spin backwards, swap the two
   motor phases on each side: the loop derives its sign from "positive command
   means forward", so this check comes before any armed run.
4. **Check the measured speed sign.** With the wheels in the air, `MOTOR 0.6 0`
   drives both wheels and `TELEM MB` must report `speedL − speedR` (what the
   controller calls `forward_speed_rpm`) as positive; that is the sign
   `calcAvgSpeed` uses inside the mainboard firmware. The motors are mounted
   mirrored, so the two raw signs differ by design and a forward roll by hand
   reads the same way. If the difference has the wrong sign, correct the
   motor phase or rotor feedback wiring rather than negating gains. A wrong sign
   here makes the outer loop command lean in the direction that accelerates the
   error.
5. **Start from the velocity-plant gains.** The mainboard runs `SPD_MODE`, so
   the Pico commands a wheel *speed* and the body feels the derivative of that
   command. The angle loop is therefore a PI, not a PID: stability requires
   `V·tilt_ki > g`, with `V` the wheel speed at full command (~3.45 m/s at
   400 rpm), so `tilt_ki` must exceed about `0.05` per degree. `[control]`
   carries `tilt_kp = 0.012`, `tilt_ki = 0.07`, `tilt_kd = 0.0006`; a pitch-rate
   gain divides the effective stiffness by `1 + V·tilt_kd/h` and the reference
   0.014 (and the later 0.004) limit-cycled the chassis at ~6 Hz. Bench runs on
   2026-12-22 showed `tilt_ki = 0.07` reduced the low-speed ~5.5 Hz
   pitch/speed chatter left by 0.06, and `tilt_kd = 0.0006` damped the residual
   ~1.6 Hz sway: 0.0005 still swayed on reverse and at standstill, while
   0.00025 swung the chassis ±20° at 1.6 Hz even at zero throttle. The outer
   loop uses `speed_kp = 0.01` with `speed_ki = 0`
   and `speed_kd = 0`: the reference measures forward speed as
   `(speedR - speedL)/20` and then normalises by 100, i.e. `v_rpm/1000`, so the
   reference constants divide by 1000. The loop is P-only on purpose: on the
   tether the integral wound up while the cable held the robot back and released
   the stored lean as a surge the moment the stick centred, and the mainboard
   speed estimate is quantised to whole rpm. Without it the lean is bounded by
   `speed_kp × drive_speed_limit_rpm` and centring the stick commands the
   braking lean at once. The 19–21.12 experiments (speed gain/cap changes,
   carpet/standstill integrals, slew limiting and speed-error clamping) were
   rolled back on 2026-12-21 to this baseline after persistent jerking. The
   forward ToF movement gate is enabled in `robot.toml` (`stop_mm = 400`,
   `clear_mm = 600`) as the forward collision guard; earlier bench runs kept it
   disabled.
   `speed_limit = 0.5` bounds the command to ten times
   the modelled recovery authority while a gain is still being proven;
   `drive_tilt_limit_deg = 10.0` matches `MAX_ANGLE_CONTROL`. The angle loop
   advances once per `angle_period_ms = 10.0`, i.e. at the 100 Hz IMU rate, and
   feeds the gyro rate (`pitch_rate_rad_s`) instead of differencing the fused
   angle. Do not decimate it to the reference's 10 Hz: that phase lag made every
   decimated hold fall in under a second. Raising `speed_kp` to 0.015 at the
   60 rpm cap made the outer loop hunt at full speed: the 9° full-stick demand
   was still being tracked by the angle loop when the speed error reversed, so
   the wheel command surged forward and back.
   The residual ~1.15 Hz standstill sway was traced on 2026-12-26 to the outer
   speed-to-lean loop gain near the positive real axis at zero command. The
   balance controller now scales that outer-loop output to 0.4 at centred
   throttle and returns smoothly to full gain by 0.6 throttle, leaving the
   validated manual drive and mapping response unchanged; see
   [`docs/tuning-log.md`](tuning-log.md). A wheels-lifted 50 Hz check is still
   required before judging the standstill improvement on the floor.
   The zero-wheel settle window let an arm at +4.3° tip to +6.1° before the
   loop started, and the first correction was a forward lurch. Arming now
   requires the chassis within `arm_tilt_limit_deg = 10.0` of the recorded
   equilibrium, in addition to `arm_still_rate_deg_s`; ten degrees allows
   arming from a larger lean for the loop to recover while the global 30°
   tilt cutoff still protects an armed run. Do not paste torque-mode gains from
   `xbot-sim`: that tool models `TRQ_MODE`, while this build is `SPD_MODE`.
   Expect to tune: these gains are a starting point, not a guarantee for this
   chassis. The `ki` terms are per second of real time whatever the loop periods
   are. On the bench, `TUNE` overrides the six loop gains for the next arm
   without a reflash (`TUNE OFF` restores the compiled set), which is the
   fastest way to sweep a gain after a hold.
6. **Rebuild and flash**, then run `cargo run -p xbot-console -- --check`. The
   ARM step must answer `REJECTED: operator consent required` (gains and home
   present, consent off).
7. **First armed run on the rope**, wheels loaded, safety rope just catching a
   lurch, no stick input. `ARM` first holds both wheels at zero for
   `arm_settle_ms` while the mainboard enables its bridges (two short beeps),
   then the chassis must drive under the lean and settle instead of oscillating
   or running away. If the command saturates on every half-cycle, the authority
   is too high: lower `speed_limit`, confirm `tilt_kd = 0`, and only then trim
   `tilt_kp` or `tilt_ki`. If it accelerates away, reduce `speed_kp`; if it is
   sluggish, raise `tilt_kp` for damping or `tilt_ki` for
   stiffness, but never below the `g/V` floor of about `0.05` per degree or the
   pendulum loses its stiffness and falls. Only then does §10 apply, and the
   first drive is a short push from the console arm procedure above.

`[control] speed_limit` caps the common wheel-speed command in both directions.
It is recovery authority, not travel speed: the cap has to exceed what catching
a lean needs, but it is also what bounds the loop's own excitation, so a run that
pins the command should lower it rather than raise it. `[control]
drive_speed_limit_rpm = 60.0` caps the requested speed at full stick (about
0.52 m/s). The cap is also the drive gain: a full-stick error becomes
`speed_kp × 60 = 0.6` of the lean range, i.e. 6°, so a smaller cap or gain
leaves the demand under the residual sway and the stick appears dead.
The reference `MAX_ANGLE_CONTROL` was 10°; this robot uses
`drive_tilt_limit_deg = 10.0`.

## 10. First powered run

Only after steps 1–9, and only with explicit approval: wheels lifted, pack
disconnect within reach, no USB ground loop, and a clear record of what
changed. Close the remaining items in
[`docs/hardware.md` §10.6](hardware.md#106-open-powered-run-tests).
The optional forward ToF has its own bring-up in
[§10.3](hardware.md#103-forward-tof-bring-up); finish the throttle-sign check in
§9 before trusting its gate in a powered run.

Bench record 2026-12-22: after the 40 rpm cap held only about 0.15-0.20 m/s at
full stick against floor drag, `drive_speed_limit_rpm` was raised to 60 and
mission `0.1.49` was deployed. Matched-speed runs exposed ~5.5 Hz pitch/speed
chatter at low speed (~14 rpm) and ~1.6 Hz sway. The final fixed point is
`tilt_kp = 0.012`, `tilt_ki = 0.07`, `tilt_kd = 0.0006`, `speed_kp = 0.01`,
`speed_ki = speed_kd = 0`; it is baked into `robot.toml` and the flashed Pico
image and drove stably forward and reverse on smooth linoleum/laminate. After a
power-cycle home-trim loss and a fresh BNO055 calibration, manual home was
re-measured and baked in as `pitch_trim_deg = 4.93`. After disassembly and
reassembly plus a forced BNO055 recalibration, manual home at equilibrium
measured `+0.81°`, which is now the compiled coarse baseline. A manual capture
is only a snapshot of one stance and surface; automatic home after each ARM
records the equilibrium of that session from a centred-stick 2 s still window
with spread and mean-speed guards, retries after stick deflections, and refines
the RAM trim again after motion and after a 0.10° hold-offset accumulation; a
bounded zero-command hold offset removes residual standstill creep between
captures. The full trial record, rejected settings and
the recovery/resync steps are in [`docs/tuning-log.md`](tuning-log.md).

Bench record 2026-12-24: the auto-home retry and equilibrium-hold build
(`0cdf19d`, image sha256 `62489b5837499233612f873a9962ae68054a75da3f593956decddca2bb6c800b`)
was flashed over SWD and verified in two 50 Hz powered recordings: a 24 s
centred stand held `-0.7 rpm` mean, and a 14.5 s post-drive stand converged to
`+1.0 rpm` mean at `-0.01°` relative pitch after one hold-offset update. Drive
direction asymmetry tracked the floor slope under the P-only speed loop in both
directions; gains and `speed_ki` unchanged.

Bench record 2026-12-21: the Pico was flashed over SWD with the rolled-back
control baseline (`tilt_kp = 0.012`, `speed_kp = 0.01`, `drive_speed_limit_rpm =
40`; the forward ToF gate is enabled in `robot.toml`). That step was completed on 2026-12-22 after the
reassembly and BNO055 recalibration: `pitch_trim_deg` was written as `0.81`,
the 60 rpm working image with restored auto-home and `arm_tilt_limit_deg = 5.0`
was flashed, and the chassis held and drove forward and reverse on the floor;
the record is in [`docs/tuning-log.md`](tuning-log.md).

The bench record so far, on the rope with the tether short: a settled hold keeps
the chassis inside 1.3° rms and averages 19/1000 command. With the speed loop
proportional (`speed_kp = 0.01`, `speed_ki = 0`) a full-stick console drive for
1.5 s moves the chassis about 21 cm forward and 12 cm backward, with the wheel
peaking near 48 rpm and pitch inside ±9° during the launch transient. Steering
at 0.30 adds a steady ±90 command differential (`steering_gain` 0.30 × 0.30)
inside the same envelope; positive `steer` speeds the left wheel and turns the
chassis right. The tether is a real constraint: with the cable taut behind the
robot a reverse command only rocks the chassis in place (pitch to −9°, no
translation), so give the cable slack before judging a direction. `DISARM` is
explicit — once the console stops sending `ARM`, the session disarms and the
chassis falls, so disarm with a hand on the rope rather than by letting the
heartbeat lapse.

## Where settings live

| What you want to change | Where |
|---|---|
| Periods, timeouts, limits, baud rates, voltage thresholds, radio endpoints, gains | `robot.toml` |
| Pico firmware constants | generated from `robot.toml` by `firmware/pico2w/fw/app/build.rs` |
| STM32 build-time settings | `firmware/stm32f103/xbot-fork/Inc/config.h` in the fetched clone, mirroring `robot.toml`; the fork branch is the source of truth |
| Bytes on every wire | `docs/protocol.md` |
| Pins, cables, pads, voltages | `docs/wiring.md` |
| State machine, watchdog chain, fault rules | `docs/safety.md` |
| Audio rate, VAD gate, clip cap, noise thresholds | `robot.toml [audio]`; the ALSA device is `mission.toml [audio]` |
| Gauge I2C device and address | `mission.toml [gauge]`; register, Data Flash and calibration facts in `docs/bq34z100.md` |
| Hardware identity and inventory | `docs/hardware.md`, `docs/bom.md` |
| Fork branch, snapshot hashes and refresh | `firmware/stm32f103/SOURCES.md` |
| Home trim baseline / per-session trim | `robot.toml [control] pitch_trim_deg` (persists in the image) and auto-home in Pico RAM after each ARM and at each settled standstill (retries after stick deflections, refines after motion and a 0.10° hold offset); see [`docs/tuning-log.md`](tuning-log.md#persistence-across-power-loss-pi-reboot-and-pico-flash-2026-12-22) |
| Zero-command equilibrium hold offset | Ephemeral in Pico RAM: 1.5 s speed window, 2 rpm deadband, `0.02°/rpm-s`, at most `0.4°` per window, offset bounded to `±3°` relative to the captured home trim; pauses on command/capture/stale feedback and resets when `BALANCE` ends or trim changes; reported in MOTION offset 42 (`docs/motion.md` §4.4) |
| BNO055 calibration profile | Last 4 KiB Pico flash sector; survives reset, power loss and SWD image flash; recalibrate after mechanical change |
| Mission config, service and ToF overlay settings | `/etc/xbot/mission.toml`, systemd `xbot-mission.service`, `/var/lib/xbot/ui-settings.json`; verified after reboot/flash in [`docs/tuning-log.md`](tuning-log.md#persistence-across-power-loss-pi-reboot-and-pico-flash-2026-12-22) |
