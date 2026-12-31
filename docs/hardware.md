# Hardware baseline

| Field | Value |
|---|---|
| Document | Physical inventory, controllers, radio link, IMU and interfaces |
| Code | HW-001 |
| Version | 0.1 |
| Scope | Hoverboard donor parts, Pico 2 W bridge, radio, BNO055, mission computer, host console |

This is the single description of the physical robot. Inventory identity and
specifications are owned here; pin and cable facts are owned by
[`wiring.md`](wiring.md), tunable numbers by [`robot.toml`](../robot.toml), wire
bytes by [`protocol.md`](protocol.md), and the safety model by
[`safety.md`](safety.md). Nothing is repeated here with a different value: this
document points to the owner instead of copying a limit or a frame layout.

> **Baseline decisions.** The STM32F103 keeps the power stage and FOC/current
> loop and runs the pinned third-party C firmware in speed/`SPD_MODE`
> configuration; it is not a torque actuator node. The Pico 2 W owns the
> balance loop and safety authority. Arming comes from the console heartbeat,
> the radio (optional) or the web mission service. The mission computer requests
> arming and proposes setpoints, but the Pico applies the same safety gate to
> every source. Link rates and frame formats are those in `robot.toml` and
> `protocol.md`, not the torque-mode baseline from the reference project.

## 1. Where the hardware comes from

The robot is a stock hoverboard plus one added controller board. The mainboard
is neither replaced nor bypassed: it remains the only board that drives the
wheel motors. The Pico 2 W owns robot behaviour and safety logic.

| Part | Quantity | Specification | Role |
|---|---:|---|---|
| Mainboard (**donor**) | 1 | STM32F103RCT6, Cortex-M3 72 MHz, 256 KB flash, 48 KB RAM, 12 MOSFETs in two 3-phase bridges | FOC, current limits, power latch, telemetry |
| Hub motor (**donor**) | 2 | Direct drive, about 350 W each, 3 hall sensors each, 6.5 in wheel | Drive and speed feedback |
| Battery (**donor**) | 1 | 10s2p Li-ion, 36 V nominal, 42.0 V full, about 30 V cutoff, 4.4 A·h, ~158 W·h, integrated BMS | Energy |
| Battery gauge (**added**) | 1 | TI BQ34Z100-G1, I²C `0x55` on the mission computer, external 1 MΩ / 22 kΩ divider, salvaged 5 mΩ `R005` low-side shunt fitted | Coulomb counter and state-of-charge monitor for the 10s2p pack; monitor only, the BMS still protects and the Pico keeps voltage thresholds |
| Power button (**donor**) | 1 | Momentary input, firmware-held latch on PA5 | Power on/off, not an emergency stop |
| Charge port (**donor**) | 1 | BMS charge input | Charging |
| Pico 2 W (**added**) | 1 | RP2350, dual Cortex-M33 150 MHz with FPU, 520 KB SRAM, 4 MB flash, 2 UART + PIO, CYW43439 | Balance, arbitration, IMU, radio, links |
| Radio TX (**added**) | 1 | BetaFPV LiteRadio 3 Pro, ExpressLRS 2.4 GHz, 8 ch | Operator input; optional arming source |
| Radio RX (**added**) | 1 | RadioMaster XR1, ExpressLRS 2.4 GHz, CRSF output | CRSF into Pico UART1 |
| IMU (**added**) | 1 | Bosch BNO055, 9-DOF with onboard fusion | Tilt and tilt rate |
| ToF (**added**) | 1 | ST VL53L5CX-class 8×8 multizone, 8×8 mode chunked on the wire, 3.3 V I/O, I²C `0x29`, `VIN` from the fused LM2596HVS 5.0 V branch | Forward obstacle assist |
| Microphone (**added**) | 1 | INMP441-class mono MEMS, I2S slave, 24-bit, 3.3 V, ~1.4 mA, `L/R` tied low | Voice capture and noise log on the mission computer; perception only, never control |
| Amplifier (**added**) | 1 | MAX98357A-class mono I2S amplifier, 3.3 V I2S and `SD_MODE`, 5.0 V supply, mono BTL output | Radio and speech playback on the mission computer through ALSA card `xbotmic` |
| Speaker set (**added**) | 1 set | 4 Ω or higher combined load across MAX98357A `OUT+`/`OUT-` | Voice playback output |
| Indicator (**added**) | 1 | WS2812B-compatible smart LED, currently a single pixel, `VDD` from the fused 5.0 V branch through a silicon diode, GP6 data direct | Blue blink forward, red blink reverse, yellow blink armed and still, dim green disarmed, orange fault pulse, amber low-pack tick, violet link-loss pulse; display-only |
| DC-DC (**added**) | 1 | LM2596HVS buck, pack input, 5.0 V output, 2 A branch fuse | Pico 2 W, Raspberry Pi Zero 2 W, XR1, BNO055, ToF module and MAX98357A amplifier |

**Discarded:** both sideboards, the deck and the plastic covers. The sideboards
contain their own MCU, an MPU6050-class IMU, the battery LEDs and optical
footpad sensors. They are UART slaves that transmit on the same two signal wires
now used by the Pico links; keeping them connected would put two transmitters on
one line. They remain disconnected.

The power button and latch are on the mainboard, so removing the sideboards does
not affect power-on. Battery LEDs are not carried over.

## 2. STM32F103 mainboard

Annotated mainboard photo (reference diagram from the jbot hardware
documentation; the authoritative XBOT pin map is in [`wiring.md`](wiring.md)):

![Annotated STM32F103 hoverboard mainboard](images/mainboard_pinout.png)

### 2.1 Capabilities

| Function | Detail |
|---|---|
| MCU | STM32F103RCT6, 72 MHz, 256 KB flash, 48 KB SRAM |
| Power stage | 2 × 3-phase MOSFET bridges, 12 FETs |
| Current sensing | Phase shunts per motor plus DC-link shunt, sampled by ADC/DMA |
| Rotor feedback | Three hall inputs per motor, active low |
| Battery measurement | Resistive divider into ADC, calibrated in firmware |
| User I/O | Status LED and buzzer on the mainboard |
| Power control | Firmware-held latch on PA5; the button is only an input |
| Debug | SWD on PA13/PA14, 3.3 V logic, no NRST wire |
| Firmware baseline | Pinned patched C firmware in speed/`SPD_MODE`; serial zero-command timeout in `robot.toml` |

Timer topology, ADC/DMA alignment, dead time and hall/phase mapping stay owned by
the pinned firmware. They become golden vectors for a later Rust FOC rewrite;
no values are guessed here.

### 2.2 External connectors

The mainboard exposes exactly two 4-pin cables. Each carries GND, 12/15 V and
two signal wires.

| Cable | Signal pins | MCU function | Logic | Notes |
|---|---|---|---|---|
| Left | PA2, PA3 | USART2 (PA2 TX, PA3 RX) | 3.3 V only, not 5 V tolerant | Pico command/feedback link |
| Right | PB10, PB11 | USART3 TX/RX or I2C2 SCL/SDA | 5 V tolerant, wired at 3.3 V | Reserved; future hip link |

The 12/15 V conductor stays live while the board is on. Identify it by
multimeter, insulate it and never let it touch logic. Pin-by-pin assignment is
in [`wiring.md`](wiring.md).

### 2.3 Design constraints

- The left cable carries the command and feedback frames described in
  [`protocol.md`](protocol.md), with an XOR checksum and no sequence field.
  The exact field offsets are frozen in [`protocol.md`](protocol.md) from the pinned firmware snapshot.
- The mainboard zeroes the wheel command after the command timeout in `robot.toml` even if
  the Pico watchdog fails. This is the second safety layer.
- I2C2 shares PB10/PB11 with USART3; only one function can be active. I2C1
  (PB8/PB9) and CAN are not routed.
- No third or fourth motor can be driven: the board has exactly two 3-phase
  bridges.

## 3. Pico 2 W

Pico 2 W board pinout (reference diagram; the authoritative XBOT pin map is in
[`wiring.md`](wiring.md)):

![Raspberry Pi Pico 2 W pinout](images/pico2w-pinout.png)

### 3.1 Capabilities

| Function | Detail |
|---|---|
| MCU | RP2350, dual Cortex-M33 150 MHz, single-precision FPU, 520 KB SRAM, 4 MB QSPI flash |
| Timers | Hardware timers and alarms for the balance tick |
| UARTs | 2 hardware PL011 UARTs plus PIO-based UARTs |
| I2C | Hardware controllers, rate in `robot.toml` |
| PIO | Extra UART for the mission link |
| USB | Full-speed device, debug console; BOOTSEL mass storage is the fallback flashing path |
| Watchdog | On-chip watchdog, fed only after a healthy balance step, fresh IMU sample and valid mainboard link |
| Wireless | CYW43439 present on the 2 W variant; not initialised in the current firmware |
| Logic level | 3.3 V; GPIO are not 5 V tolerant |

### 3.2 Links at a glance

| Link | Pico side | Peer | contract |
|---|---|---|---|
| Mainboard command/feedback | UART0 on GP12 TX / GP13 RX | STM32 PA3 / PA2 | [`protocol.md`](protocol.md) |
| Radio | UART1 on GP4 TX / GP5 RX | XR1 RX / TX | CRSF in [`protocol.md`](protocol.md) |
| IMU | I2C1 on GP2 SDA / GP3 SCL | BNO055 | `robot.toml` for rate |
| Forward ToF | I2C0 on GP20 SDA / GP21 SCL, `LPn` on GP18, `INT` optional on GP19 | VL53L5CX-class module | `robot.toml` for rate and gate |
| Mission computer | PIO UART on GP16 TX / GP17 RX | RPi GPIO15 / GPIO14 | COBS + CRC-16 in [`protocol.md`](protocol.md) |
| Motion indicator | PIO0 SM2 on GP6 | WS2812B `DIN` direct; strip `VDD` through a silicon diode | `robot.toml` for threshold and blink |
| Console | USB CDC-ACM | Host PC | `xbot-console`, debug only |
| Programming | SWD from the Raspberry Pi (primary); USB mass storage (BOOTSEL) fallback | Pi / host PC | OpenOCD writes and verifies the ELF; `picotool` converts and verifies the UF2 fallback |

GP20/GP21 carry the dedicated ToF bus in the header block GP18–GP21, together
with `LPn` and the optional `INT`; the former torque-link mapping on GP0/GP1 is
retired. The sensor keeps its own bus so the 84 KB microcode upload can never
stall the 100 Hz BNO055. Full pin table and spare GPIO list are in
[`wiring.md`](wiring.md).

### 3.3 Mounting and wiring rules

- Mount the Pico on a rigid plate away from motor phase cables, with USB
  reachable for a console without opening the robot.
- Keep the BNO055 wiring short and twisted: I2C runs next to switching bridges.
- Route CRSF and mission-link wiring away from phase cables; add ferrites if
  error counters move.
- Pico, mainboard and mission computer share one ground at the battery star
  point. Never add a second return path through USB while powered.

## 4. Motors

| Parameter | Value | Source |
|---|---|---|
| Type | 3-phase brushless direct-drive hub motor | Donor |
| Rated power | about 350 W each | Donor |
| Hall sensors | 3 per motor, active low | Donor |
| Wheel diameter | 6.5 in | Donor |
| Speed and current limits | in `robot.toml` | Configuration, not restated here |
| Continuous torque | not measured | Bench work required under load |

Do not raise speed or current limits until MOSFET and pack temperatures have
been measured under load. The original 4.4 A·h 2p pack cannot sustain the
current that some upstream profiles assume.

## 5. Battery and power

### 5.1 Pack

| Parameter | Value |
|---|---|
| Configuration | 10s2p Li-ion |
| Nominal voltage | 36 V |
| Full charge | 42.0 V |
| Cutoff | about 30 V (BMS) |
| Capacity | 4.4 A·h, about 158 W·h |
| Protection | Integrated BMS: overvoltage, overcurrent, short circuit, balancing |
| Charging | Original charger through the original charge port |

The BMS is not a control layer. Firmware must derate before the BMS trips,
because a BMS cut under load removes torque instantly. Voltage thresholds are in
`robot.toml`; they are configuration values and are not duplicated here.

### 5.2 Regenerative braking

A balancing robot regenerates whenever it leans back. A nearly full pack can
open the charge path on overvoltage, leaving the DC link with nowhere to put the
energy. Start runs near the charge limit in `robot.toml`, keep regen current
limited and never test on a freshly charged pack.

### 5.3 Added power hardware

| Item | Requirement | Reason |
|---|---|---|
| DC-DC | LM2596HVS buck, pack input, 5.0 V output, 2 A branch fuse | Pico 2 W, Raspberry Pi Zero 2 W, XR1, BNO055, ToF, WS2812B strip, LiDAR adapter and MAX98357A; everything except the mainboard |
| Battery gauge supply | 3.3 V from the Raspberry Pi 3V3 rail for now; dedicated 3.3 V LDO directly from the battery planned | BQ34Z100-G1 `REGIN`/`CE`; temporary wiring, not final |

The buck is the only supply for added electronics. The STM32F103 mainboard stays
on the pack directly, as in the donor. Because the Pico and the mission computer
share one LM2596HVS 5.0 V output, a Raspberry Pi load spike is also a Pico supply
disturbance; hardening and splitting that rail is W2 in [`plan.md`](plan.md).

Do not power the Pico from the mainboard's internal 5 V rail without measuring
headroom and inrush. The power button is not an emergency stop: the firmware
holds the latch on PA5. No main fuse and no kill switch are fitted on the
current build, so a firmware hang has no hardware cutoff; disconnect the pack to
remove power.

### 5.5 Battery gauge (BQ34Z100-G1)

The stock pack has no coulomb counter, so a TI BQ34Z100-G1 gauge is added as
a monitor of pack voltage, current and state of charge. It does not replace the
BMS protection or the Pico voltage thresholds in `robot.toml`.

Pin assignment, resistor values and capacitor values are in
[`wiring.md`](wiring.md#raspberry-pi-i2c--bq34z100-g1). Data Flash values,
register access and calibration are in [`bq34z100.md`](bq34z100.md).

Bench status: the gauge is wired to the Raspberry Pi I²C1 bus at `0x55`. The
original gauge's `BAT` input was damaged during bench work; a replacement
BQ34Z100-G1 is fitted, its Data Flash is configured for 10s2p and sealed, and
its voltage is calibrated against a lab supply after re-soldering the divider
resistors (12.02 V and 42.05 V at no load, `Voltage Divider = 46581`). The
divider is now connected to the pack `P+`/`B+` and measures the real battery.
The gauge itself is still supplied from the Pi 3V3 rail; its own 3.3 V LDO
directly from the battery is planned. The mission service reads it for the
header and Settings card (`GET /api/gauge`), keeps a configurable multi-day
history (30 days by default) and embeds a fresh reading in the journal. The salvaged 5 mΩ `R005` low-side shunt and its
filter are fitted (target ≤20 A, ±25 A gauge range); current was calibrated at
1.002 A (`Current() = -1001 mA` at 41.94 V) after the shunt and filter were
re-soldered with the same values, and zero-load `Current()` is `0 mA`, while full-range
current and state-of-charge accuracy remain unverified. Pico firmware does not
consume the gauge yet.

## 6. Radio link

| Item | Selection |
|---|---|
| Transmitter | BetaFPV LiteRadio 3 Pro, ExpressLRS 2.4 GHz, 8 channels |
| Receiver | RadioMaster XR1, ExpressLRS 2.4 GHz, CRSF output |
| Link | CRSF on Pico UART1, rate in `robot.toml`, 3.3 V logic |
| Arming | USB console heartbeat (`OPERATOR ON` + `ARM`), radio arm switch with the right stick centred, or the web mission heartbeat with its explicit ARM click |
| Failsafe | Verified on the assembled link (`getting-started.md` §8 step 6): loss of frames zeroes radio setpoints and keeps the robot balancing, with one `radio_failsafe` counted. Returning radio input needs a fresh arm-switch edge ([`plan.md`](plan.md) D7) |
| Downlink | Verified on the assembled link (`getting-started.md` §8 step 6): the handset discovers `RxBt` and `FM` from the battery frame `0x08` and state text `0x21` every `[radio] telemetry_period_ms` ([`protocol.md`](protocol.md)) |

Both ends run ExpressLRS v3 but not the same minor version: the transmitter is
3.3.2 and the XR1 is 3.5.2. Both ends are on the FCC regulatory domain and are
bound from the module button with no bind phrase; the link binds and decodes
because the major version and the domain match. Aligning the minor versions is
a follow-up, not a blocker. The channel map and failsafe are in
[`protocol.md`](protocol.md). Measured on the assembled set:

| Control | Channel | Raw range |
|---|---|---|
| Steering (right stick, horizontal) | CH1 | 186–1811 |
| Throttle (right stick, vertical, centre = stop, down = reverse) | CH2 | 255–1758 |
| Left stick (ratcheted) | CH3 | unused |
| Arm switch (pressed) | CH5 | 191 / 1792 |

The TX/RX pad assignment of the XR1 is recorded in [`wiring.md`](wiring.md);
receiver label order is not used as evidence.

## 7. IMU

| Parameter | Value |
|---|---|
| Part | Bosch BNO055, 9-DOF with onboard sensor fusion |
| Interface | I2C1 on the Pico, rate in `robot.toml`, module pull-ups |
| Address | 0x28 or 0x29; the firmware probes both at boot |
| Mode | `IMUPLUS` (accelerometer + gyro); magnetometer heading is corrupted by motor current |
| Outputs | Euler pitch/roll and calibrated gyro |
| Sample period | in `robot.toml`; slower than the balance step |
| Mounting | Rigidly fixed, low and centred between the wheels; module X to the rear, Y to the right, Z up |
| Calibration | Saved in the last 4 KiB flash sector (`0x103FF000..0x10400000`) with CRC-8 and restored at boot; re-run after any mechanical change |

The BNO055 publishes one fused sample per `imu_period_ms`, which is slower than
the balance tick, so the controller advances once per sample and takes its rate
term from the mapped pitch-rate gyro instead of differencing the fused angle.
`xbot-core::filter` implements gyro propagation between fusion samples; the
shipped path does not use it.

Every register access is bounded by a 20 ms timeout. A BNO055 that holds SDA low
would otherwise block the async I2C driver forever, which looks like a frozen
gyro on the mission page and in the console while the rest of the robot keeps
running; with the timeout it counts as an `IMU` fault and the task re-probes.
Before handing GP2/GP3 to the I2C1 controller at boot, the firmware also
bit-bangs nine SCL clocks followed by a STOP sequence, so a sensor left holding
SDA low by a reset during a transfer releases the bus.

The 22-byte BNO055 calibration profile is stored in the last 4 KiB sector of
the Pico's 4 MiB QSPI flash (`0x103FF000..0x10400000`) as a magic/version header,
the profile and a CRC-8. `memory.x` limits the firmware image to 4092 KiB so it
cannot overlap the record. At boot the IMU task reads and validates the record,
writes the profile registers before entering `IMUPLUS`, and reads them back to
verify the load. A blank, corrupt or non-matching record falls back to fresh
calibration. BNO055 `CALIB_STAT` reports the live calibration routine rather
than the loaded offset registers, so a restored profile leaves the gyro level
to reach 3 automatically while the live accelerometer level stays below 3
(often 0, sometimes 1 or 2 as its routine progresses). The firmware treats the
verified restored profile as the accelerometer calibration once the gyro
reaches level 3 while live accelerometer remains below 3. When live
accelerometer and gyro both reach level 3, it reads the active profile once and
keeps the restored fallback if it still matches the flash record; only changed
offsets are written over the flash record and drop the restored fallback. A
matching profile keeps backing the accelerometer if the live level later falls
below 3. When no verified profile is restored, the firmware writes the current
profile to flash as soon as live accelerometer and gyro reach level 3.

The reserved sector is outside the image range capped by `memory.x`, and the
SWD writer (`deploy/swd/flash-pico.sh`) erases only sectors covered by the
firmware image, so a normal Pico reflash preserves the calibrated profile as
well as a reset or power cycle. A whole-chip erase, flashing an image that
ignores `memory.x`, or a mechanical change needs a fresh calibration. The live
status after the 2026-12-22 calibration reports `profileSaved = true`.

The `Settings → IMU calibration (BNO055)` card reads the same `CALIB_STAT`
levels from the `IMU_CALIBRATION` frame and guides the two required levels:
hold the chassis still until the gyro reaches 3/3, then turn it through six
faces, holding each still for about two seconds, until the accelerometer
reaches 3/3. After a reboot a restored profile is shown as
`accel 0/3 live (restored profile)` (or the reported live level), the
accelerometer row is marked saved with all three pips lit, and progress counts
the restored profile as its saved half. Pressing `Start calibration` switches
the guide to live accelerometer progress, so the six faces must reach 3/3 to
replace the saved profile. The system level is informational; the
magnetometer level is displayed but ignored by the `IMUPLUS` arm gate.

The same card carries `Manual home calibration`: `Calibrate manual home`
records the held stance in `IDLE` with the motors off, and
`Restore robot.toml trim` returns to the compiled baseline. An explicit auto
capture (`HOME_CMD` mode 1) runs in `BALANCE` and averages a continuous 2 s
still window; a window with fewer than 100 samples, a pitch standard deviation
above 4.0°, or a mean wheel speed magnitude above 10 rpm is rejected, leaving
the last trim in place, and a stick deflection aborts it. Routine refinement
does not recapture raw pitch: the explicit zero-command `HOLD` condition
removes residual standstill creep with an ephemeral bounded offset (1.5 s speed
window, 0.5 rpm deadband, 0.02°/rpm-s gain, at most 0.4°/window, 3° limit),
freezes on commands/captures/stale feedback, rolls back and counts rollback
when `BALANCE` ends, the trim changes, a tilt fault occurs or disarm happens,
and freezes/reports at its bound in `HOLD_STATUS`. The offset is never folded
into the RAM home trim; persistent trim changes happen only through an explicit
`HOME_CMD` capture or baseline restore.

The module's chip frame is a quarter turn away from the chassis frame, so the
chip reports chassis pitch as Euler roll. The BNO055 also reports Euler roll
inverted against its own Y gyro, so the map flips that rate's sign as well.
`xbot-fw-codec::imu::decode_sample` maps every sample into chassis axes before
anything else sees it; the loop, telemetry and the web page stay in the chassis
frame and never learn the mounting.

## 8. Mission computer

Raspberry Pi 40-pin header pinout (reference diagram; the authoritative XBOT pin
map is in [`wiring.md`](wiring.md)):

![Raspberry Pi 40-pin header pinout](images/rpi-pinout.png)

| Parameter | Value |
|---|---|
| Role | Web UI, mission transport, telemetry and mission-arm heartbeat |
| Selection | Raspberry Pi Zero 2 W, Raspberry Pi OS Lite 64-bit |
| Link | PIO UART on the Pico to RPi GPIO14/GPIO15, 8N1, rate in `robot.toml` |
| Frame | Frozen COBS frame in [`protocol.md`](protocol.md) |
| Authority | May request mission arming and propose setpoints inside the validity window in `robot.toml`; the Pico applies the safety gate; never commands the motors |
| Network | AP fallback and optional uplink through NetworkManager; web UI over HTTPS on port 443 |
| Perception | LDROBOT STL-27L on the USB OTG port through its CP2102 adapter (`10c4:ea60`, `/dev/xbot-lidar`); one-way UART at 921 600 8N1, see [`lidar.md`](lidar.md) |
| Audio | Full-duplex I2S card `xbotmic` via the `xbot-audio` overlay: INMP441 capture on GPIO20 and MAX98357A playback on GPIO21 with `SD_MODE` on GPIO16, sharing BCLK/LRCLK on GPIO18/19. Capture is bounded WAV clips plus the noise log (local-time CSV, event clips, chart) through `arecord`; playback is operator-requested online radio (`mpg123`) and synthesized speech (`espeak-ng`) scaled in software and fed to `aplay`; see [`voice.md`](voice.md) |
| Deployment | [`deploy/mission/`](../deploy/mission/README.md): first-boot install, systemd units, provisioning |

## 9. Host debug console

`xbot-console` is a development-only desktop console for commands, monitoring,
telemetry capture and logging. It is not in the balance path, but it is the bench
arming authority: `ARM` repeated at 10 Hz with `OPERATOR ON` holds a session, and
a stopped heartbeat disarms. Its text line protocol is in [`protocol.md`](protocol.md).

## 10. Bench checklist

Complete these in order. This is a procedure, not a fact owner: pin and cable
facts are in [`wiring.md`](wiring.md), numbers in `robot.toml`, wire bytes in
[`protocol.md`](protocol.md) and safety rules in [`safety.md`](safety.md). Every
powered step requires explicit approval, wheels lifted and the pack disconnect
within reach. The full command sequence is in
[`getting-started.md`](getting-started.md).

### 10.1 Power-off inspection

- [ ] Both donor sideboards are disconnected; the 12/15 V conductor in each cable is identified and insulated.
- [ ] Pico, mainboard and mission computer share exactly one star-point ground; no second return path through USB.
- [ ] Left-cable signals between `PA2`/`PA3` and `GP13`/`GP12` match `wiring.md` at 3.3 V.
- [ ] XR1 TX/RX pads and BNO055 address match `wiring.md`.
- [ ] Mainboard UART rate matches the pinned firmware source and `robot.toml` `[links]`.

### 10.2 Bring-up, wheels lifted

- [x] Host quality gates pass (`README.md`) and `xbot-fw` cross-builds (`firmware/pico2w/fw/README.md`).
- [x] STM32F103 is built and flashed from the fetched fork tree `firmware/stm32f103/xbot-fork/`; hold the power button during the write (`firmware/stm32f103/README.md`).
- [x] Speed commands and feedback respond on the left cable; motors stay inert without an explicit enable in the command (`protocol.md`).
- [x] Pico is flashed over SWD from the Raspberry Pi and verified against flash (`firmware/pico2w/fw/README.md`); `PING`, `STATUS` and `TELEM CORE` work over USB.
- [x] BNO055 calibration profile survives a Pico reset and SWD reflash: the restored profile reports `ready=true`, `profileSaved=true` and `profileRestored=true` while live `CALIB_STAT` accelerometer remains below 3/3; the reserved sector is outside the 4092 KiB image cap.
- [x] Console arm works: `OPERATOR ON`, `ARM` at 10 Hz holds `BALANCE`, and a stopped heartbeat disarms within `console_arm_timeout_ms`.
- [x] Radio is bound on the same ELRS major version; channel map and arm gate calibrated from the channel monitor, and `[radio]` in `robot.toml` updated.
- [x] Transmitter failsafe, drive directions and neutral braking verified on lifted wheels (`plan.md` R5).
- [ ] Range, antenna placement and EMC verified (`plan.md` R8).
- [x] Equilibrium pitch recorded as `[control] pitch_trim_deg` and `[control]` gains present, before arming is enabled.

On the rope, with the wheels loaded: a settled hold stays inside 1.3° rms, and
the console joystick drives forward, backward and in both turn directions
without a fall. The measured distances and the cable caveat are in
[`getting-started.md` §10](getting-started.md#10-first-powered-run).

### 10.3 Forward ToF bring-up

- [ ] Power the Pico with the module unplugged: boot reaches `IDLE` and the dashboard shows `NO SENSOR`; there is no fault and no balance change.
- [ ] Measure module `VIN` at 5.0 V and its LDO output and idle `SDA`/`SCL` at 3.3 V. Pico GPIO are not 5 V tolerant.
- [ ] Wire `SDA` GP20, `SCL` GP21, `LPn` GP18 and a common ground; the boot log reports the detected variant and frames appear at the configured rate.
- [ ] Confirm the canonical 8×8 view maps top-of-frame to row 0 (the Pico rotates the raw sensor indices 180° when `[tof] flip_180 = true`, the default for the rotated mount) and that the default `zone_mask` excludes the two floor rows (48–63); set `flip_180` or adjust the mask if the mounting angle differs.
- [ ] With wheels lifted, approach from the front: forward is removed at `stop_mm`, steering and reverse still respond, and forward returns after `clear_mm` holds for `release_hold_ms`.
- [ ] Unplug the sensor while armed: the gate opens, the robot keeps balancing and reports a stale frame rather than a fault.
- [ ] Only after the throttle sign check of `docs/getting-started.md` §9 and the T7 review, keep `[tof] enabled = true` for a powered run.

### 10.4 Motion indicator bring-up

GP6 drives `DIN` directly. The strip `VDD` is fed from the 5.0 V branch through
a silicon diode, which drops the rail to about 4.3 V and lowers the pixel's
input high threshold to about 3.0 V, so the 3.3 V GPIO is enough. Never power
the strip at a full 5.0 V with GP6 data direct.

- [x] With no mainboard connected, `LED BLUE`, `LED RED` and `LED OFF` light and clear the pixel from the USB console, and `LED AUTO` returns it to the status policy. Bench run on VBUS through the 1N4007 only.
- [x] Boot sweeps red, green and blue at full brightness, 120 ms each, then follows the status policy; disarmed afterwards is steady dim green. Confirmed on the diode bench setup.

### 10.5 Audio bring-up

- [x] `arecord -l` lists the `xbotmic` card and a short capture at `plughw:CARD=xbotmic,DEV=0` writes audible samples; the Settings card shows a live level.
- [x] The Settings card records a bounded WAV, and a noise log writes one row per second with the Pi's local timestamp.
- [x] A loud event links a clip that plays from the timeline, and the chart scrolls back through earlier hours.
- [x] The `xbot-audio` overlay binds card `xbotmic` with both playback and capture; `aplay -l` and `arecord -l` list it, service capture stays live at 16 kHz while `aplay` of a test WAV runs, and the driver logs `voicehat-codec: Enabling audio amp...` / `Disabling audio amp...`.
- [ ] Confirm audible speaker output at low volume and verify the physical MAX98357A `SD_MODE` / GPIO16 wiring.

### 10.6 Open powered-run tests

- [ ] Measure continuous and peak torque per wheel and MOSFET temperature under load.
- [ ] Verify pack cutoff and BMS behaviour under regeneration.
- [ ] Measure actuator delay and jitter on a spare GPIO with a logic analyser, to interpret the gains rather than guess them.

### 10.7 Battery gauge bring-up

Detailed configuration and calibration: [`bq34z100.md`](bq34z100.md).

- [x] I²C bus 1 is enabled and the BQ34Z100-G1 answers at `0x55` (`i2cdetect -y 1`).
- [x] Data Flash is configured for 10s2p (4400 mAh, 158 W·h, Qmax 4400 mAh, `CC Gain = 0.858593` Xemics `80 5b cc c2`, `CC Delta = 1022360.625` Xemics `94 79 99 8a`, `Voltage Divider = 46581`, `Flash Update OK Cell Volt = 2935`) and sealed.
- [x] External divider 1 MΩ / 22 kΩ is installed and voltage is calibrated after re-soldering the divider resistors: 12.02 V reads 12.020 V and 42.05 V reads 42.134 V at no load (`Voltage Divider = 46581`).
- [x] Fit the salvaged 5 mΩ `R005` low-side shunt; calibrated at 1.003 A, then re-soldered with the same values and recalibrated at 1.002 A (`Current() = -1001 mA`, zero-load `0 mA`).
- [ ] Verify the BMS charge-path topology and check full-range current calibration and shunt temperature rise at higher load (target ≤20 A).
- [x] Connect the divider to the pack `P+`/`B+` and read the real pack voltage (`Voltage()` follows the battery, not a bench supply).
- [ ] Confirm `Voltage()` tracks a multimeter at full charge.
- [x] Show live gauge registers in the header and Settings page (`GET /api/gauge`), a configurable multi-day voltage/current history (`GET /api/gauge/history`) and a fresh reading in the 1 Hz mission journal.
- [ ] Decide whether gauge SOC enters Pico telemetry as a monitor value; it must stay outside the drive and safety path.
