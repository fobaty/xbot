# Wire protocols — single source of truth

This file owns every byte on every wire. Link rates, timeouts and control
limits are configuration values in `robot.toml`; pin assignments live in
`docs/wiring.md`. A change to a frozen byte layout must be recorded explicitly
in this file.

## Links

| Link | Physical layer | Frame contract | Status |
|---|---|---|---|
| Pico ↔ STM32F103 | Left cable, USART2, 3.3 V | 9-byte command, 30-byte mainboard feedback, XOR checksum, no sequence | 230400 from pinned firmware |
| Radio TX ↔ XR1 → Pico | ExpressLRS 2.4 GHz, CRSF on Pico UART1 | CRSF frames, type `0x16` RC channels | CRSF after binding |
| Pico ↔ RPi mission | PIO UART, 8N1, one shared ground | COBS-framed header + payload, CRC-16/CCITT-FALSE | Frozen except field semantics |
| USB console | CDC-ACM | Text line protocol, debug only | Frozen; firmware + `xbot-console` implemented |
| SWD / defmt RTT | Probe | Vendor protocol | Not owned here |

All multi-byte integers are little-endian.

## Pico ↔ STM32F103

Both frames start with `0xABCD` little-endian and use a `u16` little-endian XOR
checksum over all preceding bytes. There is no sequence field. The layout is
frozen from the pinned `firmware/stm32f103/xbot-fork/` structs; the reasoning
is recorded below in this file.

Command, 9 bytes (`SerialCommand` in `Inc/util.h`):

| Offset | Size | Field |
|---|---|---|
| 0 | 2 | start, `0xABCD` little-endian (wire bytes CD AB) |
| 2 | 2 | steer, `i16`, -1000..1000; left wheel speed setpoint under `TANK_STEERING` |
| 4 | 2 | speed, `i16`, -1000..1000; right wheel speed setpoint under `TANK_STEERING` |
| 6 | 1 | enable, `u8`; motors enable only when this is 1 and both inputs are near centre |
| 7 | 2 | 16-bit XOR over little-endian words in bytes 0..6; the odd trailing byte goes into the low half |

The STM32 build defines `TANK_STEERING`, so it does **not** mix these fields:
`steer` reaches the left bridge and `speed` the right bridge directly. Both are
wheel-speed setpoints because `CTRL_MOD_REQ = SPD_MODE`. The names survive from
the upstream union layout; the Pico encoder treats them as left and right.

Feedback, 30 bytes (`SerialFeedback` in `Inc/util.h`), sent every 10 ms:

| Offset | Size | Field |
|---|---|---|
| 0 | 2 | start, `0xABCD` little-endian (wire bytes CD AB) |
| 2 | 2 | cmd1, `i16` |
| 4 | 2 | cmd2, `i16` |
| 6 | 2 | speedR_meas, `i16`, rpm |
| 8 | 2 | speedL_meas, `i16`, rpm |
| 10 | 4 | posR, `i32` wheel position ticks |
| 14 | 4 | posL, `i32` wheel position ticks |
| 18 | 2 | currentR, `i16`, A * 100 |
| 20 | 2 | currentL, `i16`, A * 100 |
| 22 | 2 | batVoltage, `i16`, V * 100 |
| 24 | 2 | boardTemp, `i16`, °C * 10 (tenths of a degree Celsius) |
| 26 | 1 | statusCode, `u8` |
| 27 | 1 | isCharging, `u8` |
| 28 | 2 | 16-bit XOR of the 16-bit fields; `statusCode` and `isCharging` are each folded into the low half |

The mainboard zeroes the wheel command after its fixed 100 ms timeout (20 x
5 ms main-loop ticks, `SERIAL_TIMEOUT` in the pinned STM32 firmware) without a
valid frame; the Pico streams a frame every balance cycle, so that link stays
fresh. The Pico and mission service apply `command_timeout_ms` from `robot.toml`
(currently 250 ms) to their sensor, console and web-setpoint freshness checks.
The mainboard timeout is independent of the Pico watchdog. The XOR primitive is
implemented and tested in `xbot-core`; the command encoder, feedback decoder and streaming
resynchroniser are implemented in `firmware/pico2w/fw/codec/`.

### Why this layout is frozen

The vendor snapshot did not contain the field offsets. Both structs come from
the pinned `firmware/stm32f103/xbot-fork/` tree: `SerialCommand` and
`SerialFeedback` in `Inc/util.h`, supplied by the pinned patoGarces branch. Its
feedback checksum omitted the two 32-bit position fields, and its `main.c`
truncated those fields to 16 bits when assigning them, so the canonical frame
could not be used as-is.

The XBOT fork assigns the position fields as `i32` and includes them in the
checksum on both USART2 and USART3 feedback paths. Command and feedback structs
stay packed at 9 and 30 bytes; no other field semantics changed. Both structs
are packed little-endian, so the 16-bit start word is CD AB on the wire, not
AB CD. The checksum is the XOR of the 16-bit field values, not of arbitrary
byte words: for the command, `enable` is a single `u8` folded into the low half;
for the feedback, `statusCode` and `isCharging` are two separate `u8` values,
each folded into the low half. The `i32` positions are XORed at full width and
the accumulator is truncated to `u16`, so only their low 16 bits contribute;
XOR-ing all wire bytes as 16-bit words instead inverts the checksum whenever
the two positions differ in sign. Packing bytes 26..28 of the feedback into one
little-endian word would put `isCharging` in the high half and reject every
frame while charging. A Pico decoder must reproduce the field-wise expression in
`main.c`. Golden vectors from the real mainboard are still required before the
balance link is trusted, and changing this layout must be recorded explicitly
in this file.

## Radio: CRSF

Frame layout:

| Offset | Field | Value |
|---|---|---|
| 0 | Sync | `0xC8` |
| 1 | Length | `2 + payload_len` (type, payload and CRC) |
| 2 | Type | `0x16` for RC channels |
| 3.. | Payload | `payload_len` bytes |
| last | CRC-8 | Over type and payload bytes |

The full frame is `Length + 2` bytes. An RC frame is therefore
`C8 18 16 <22 bytes> <CRC>` (26 bytes), and a link-statistics frame is
`C8 0C 14 <10 bytes> <CRC>` (14 bytes). The length field and CRC coverage
follow the CRSF wire format used by the XR1; a receiver frame with `0x17`
or `0x0B` in the length byte is malformed.

CRC-8 uses polynomial `0xD5`, initial value `0x00`, no final xor. Golden vector:
CRC-8 of ASCII `123456789` is `0xBC`.

RC channels payload is 22 bytes holding 16 channels of 11 bits each, packed
least-significant-bit first. Channel assignment is owned here; the endpoints and
the three decoded slot numbers live in `[radio]` of `robot.toml` and were
measured by moving one control at a time. Indices are zero-based, must stay
inside `0..=15` and be distinct: the build and the codec reject a duplicate or
out-of-range assignment.

| Channel | Index | Function | `[radio]` key |
|---|---|---|---|
| CH1 | 0 | Steering (right stick, horizontal) | `steer_channel` |
| CH2 | 1 | Throttle (right stick, vertical, centre = stop, down = reverse) | `throttle_channel` |
| CH3 | 2 | Spare (left stick, ratcheted) | — |
| CH4 | 3 | Spare | — |
| CH5 | 4 | Arm (pressed = armed) | `arm_channel` |
| CH6–CH16 | 5–15 | Spare / telemetry | — |

The receiver also emits CRSF link statistics as type `0x14`, payload 10 bytes;
the uplink fields are what the dashboard shows:

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | uplink RSSI, antenna 1, dBm magnitude (72 means -72 dBm) |
| 1 | 1 | uplink RSSI, antenna 2, dBm magnitude |
| 2 | 1 | uplink link quality, percent |
| 3 | 1 | uplink SNR, `i8`, dB |
| 4 | 1 | active antenna, 0 or 1 |
| 5 | 1 | RF mode |
| 6 | 1 | uplink TX power |
| 7 | 1 | downlink RSSI, dBm magnitude |
| 8 | 1 | downlink link quality, percent |
| 9 | 1 | downlink SNR, `i8`, dB |

The Pico stores the uplink fields and a timestamp; link statistics never arm,
disarm or change a setpoint. Frames of other CRSF types are ignored, so a
receiver that sends telemetry beside the RC channels is not counted as CRC
corruption.

Downlink, the Pico writes two CRSF telemetry frames on UART1 TX (GP4) and the
receiver forwards them over the air to the handset. Both use the framing above:

| Type | Payload | Content |
|---|---|---|
| `0x08` | 8 | battery: voltage `u16` big-endian in 0.1 V, current `u16` big-endian in 0.1 A, consumed capacity `u24` big-endian in mAh, remaining `u8` percent |
| `0x21` | 0–16 | flight mode: ASCII state label, at most five characters so the handset widget fits (`BOOT`, `TEST`, `IDLE`, `BAL`, `DAMP`, `FAULT`, `OFF`, `ESTOP`) |

The Pico rounds the mainboard's centivolt and centiamp values to these 0.1
steps; EdgeTX shows the voltage as `RxBt` with one decimal, so a 36.58 V pack
reads 36.6 V. Both frames are sent every `[radio] telemetry_period_ms`. The
battery frame is omitted while mainboard feedback is stale, so a frozen pack
voltage never looks live on the transmitter. Remaining charge is still the
linear estimate between `[voltage] full_v` and `stop_v`: a BQ34Z100-G1 coulomb
counter is read by the mission service for the header and Settings card
([`bq34z100.md`](bq34z100.md)), but it is not integrated into this telemetry
path yet, so the value sags under load and decides nothing. Consumed capacity
accumulates from the two motor currents and resets on reboot. Link quality is
not repeated here: the receiver already emits its own `0x14` frame.

A CRC failure or a `command_timeout_ms` (`robot.toml`) gap zeroes setpoints and
keeps balancing. The gap is measured from the last decodable RC frame, so
link-statistics or telemetry frames that keep the UART busy do not hold radio
authority alive. A link loss drops radio authority; when frames return, the
transmitter arm switch must be released and raised again before it can command,
so a switch left high through the gap cannot re-arm the robot. An arm edge is
also refused unless the right stick is centred on both axes (throttle inside
`arm_stick_window`, steering inside the deadband; see the `RADIO_CHANNELS`
flags); a refused edge consumes the edge, so arming needs a fresh switch cycle.
Failsafe is configured on the transmitter.

## Mission computer: COBS frame

Payload before COBS framing, all little-endian:

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | version (`u8`), currently `2` |
| 1 | 1 | type (`u8`) |
| 2 | 1 | flags (`u8`) |
| 3 | 2 | seq (`u16`) |
| 5 | 4 | timestamp_us (`u32`) |
| 9 | 0..=53 | payload |
| 9 + payload_len | 2 | CRC-16/CCITT-FALSE over bytes `0..9+payload_len` |

Frame length before COBS is at most 64 bytes. COBS uses a `0x00` delimiter;
the decoder rejects a delimiter inside the encoded block. CRC-16 uses
polynomial `0x1021`, initial value `0xFFFF`, no reflection, no final xor.
Golden vector: CRC-16 of ASCII `123456789` is `0x29B1`.

Message types:

| Type | Name | Payload |
|---|---|---|
| `0x01` | SETPOINT | throttle `i16`, steer `i16`, little-endian, -1000..1000; flag bit 0 requests mission arming, bit 1 requests an explicit stop |
| `0x02` | TELEMETRY | state, attitude, wheel speeds, battery, faults, authority and rejection (17 bytes) |
| `0x03` | PING | Empty |
| `0x04` | DETAIL | compass heading, gyro rates, sensor ages, mainboard feedback, the last fault and the counter-only fault totals (47 bytes), sent at 10 Hz |
| `0x05` | RADIO | CRSF uplink RSSI, link quality, SNR and sample age (10 bytes), sent at 5 Hz |
| `0x06` | HOME_CMD | capture mode or baseline restore requested by the host (1 byte), repeated over three control periods |
| `0x07` | HOME | capture phase, progress, reject reason and the effective trim (7 bytes), sent at 10 Hz |
| `0x08` | HOME_BASE | compiled `[control] pitch_trim_deg` baseline, sent at 10 Hz |
| `0x09` | TOF | legacy forward 4×4 distances, the gate decision and the frame age (53 bytes), sent at 10 Hz |
| `0x0A` | RADIO_CHANNELS | raw CRSF channels, decoded axes, the compiled `[radio]` map and receiver UART diagnostics (53 bytes), sent at 5 Hz |
| `0x0B` | SLEEP_CMD | sleep mode requested by the host (1 byte: 0 awake, 1 sleep), repeated over three control periods |
| `0x0C` | SLEEP | confirmed Pico sleep state (1 byte flags, bit 0 asleep), sent beside every TELEMETRY frame |
| `0x0D` | IMU_CALIBRATION | BNO055 live calibration levels, flash profile saved/restored flags, and the status age (4 bytes), sent at 10 Hz |
| `0x0E` | TOF_GRID | one 15-zone chunk of an 8×8 forward ToF frame with the gate decision and frame id (53 bytes), one chunk per 20 ms tick, full frame at 10 Hz |
| `0x0F` | BENCH_MOTOR_CMD | open-loop bench motor request (5 bytes): op `0` off / `1` apply, throttle and steer `i16` little-endian -1000..1000; off requires the remaining bytes to be zero |
| `0x10` | BENCH_TUNE_CMD | bench balance-gain override (25 bytes): op `0` off / `1` apply, then six `f32` little-endian gains `tilt_kp`, `tilt_ki`, `tilt_kd`, `speed_kp`, `speed_ki`, `speed_kd` in finitely bounded `0..=1`; off requires the remaining bytes to be zero |
| `0x11` | MOTION | 50 Hz motion diagnostics: state, authority, active profile, IMU, mainboard feedback, ToF gate, applied setpoint, controller terms, hold offset and wheel/encoder state (53 bytes) |
| `0x12` | HOLD_STATUS | 50 Hz explicit HOLD state, flags, bounded offset, configured limit and cumulative rollback count (10 bytes) |

SETPOINT flags:

| Bit | Name | Meaning |
|---|---|---|
| 0 | `MISSION_FLAG_ARM` | The mission computer requests and refreshes its arm heartbeat. The flag is level-triggered: the next accepted frame without it releases mission authority. |
| 1 | `MISSION_FLAG_DISARM` | Explicit operator stop. Unlike losing bit 0, it leaves `BALANCE`/`DAMPING` for `IDLE` and de-energises the bridges. Never combined with bit 0. |
| 2..7 | reserved | Must be zero; a non-zero reserved bit rejects the frame. |

SETPOINT payload, offsets relative to the payload start:

| Offset | Size | Field |
|---|---|---|
| 0 | 2 | throttle, `i16`, -1000..1000 |
| 2 | 2 | steer, `i16`, -1000..1000 |

TELEMETRY payload, offsets relative to the payload start:

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | state: 0 Boot, 1 SelfTest, 2 Idle, 3 Balance, 4 Damping, 5 Fault, 6 Shutdown, 7 EStop |
| 1 | 2 | pitch, `i16`, degrees * 100 |
| 3 | 2 | roll, `i16`, degrees * 100 |
| 5 | 2 | speedR, `i16`, rpm |
| 7 | 2 | speedL, `i16`, rpm |
| 9 | 2 | battery, `i16`, V * 100 |
| 11 | 4 | total fault count, `u32` |
| 15 | 1 | authority bits: bit 0 console, bit 1 radio, bit 2 mission |
| 16 | 1 | last mission arm rejection code, 0 when none |

DETAIL payload, offsets relative to the payload start. Fields whose sensor is
missing are zeroed and their age is `0xFFFF`; the host must show the age rather
than trust the zero:

| Offset | Size | Field |
|---|---|---|
| 0 | 2 | heading, `u16`, degrees * 100, `0..35999` (wraps at north) |
| 2 | 2 | gyro X, `i16`, mrad/s |
| 4 | 2 | gyro Y, `i16`, mrad/s |
| 6 | 2 | gyro Z, `i16`, mrad/s |
| 8 | 2 | IMU temperature, `i16`, degrees C * 100 |
| 10 | 2 | IMU age, `u16`, ms, `0xFFFF` when absent |
| 12 | 2 | mainboard frame age, `u16`, ms, `0xFFFF` when absent |
| 14 | 4 | right wheel position, `i32` |
| 18 | 4 | left wheel position, `i32` |
| 22 | 2 | right motor current, `i16`, A * 100 |
| 24 | 2 | left motor current, `i16`, A * 100 |
| 26 | 2 | mainboard temperature, `i16`, degrees C * 10 |
| 28 | 1 | mainboard status code, raw; zero while feedback is stale |
| 29 | 1 | charging flag, 0 or 1; zero while feedback is stale |
| 30 | 1 | last fault index, `0xFF` when none; order is `imu_timeout`, `mainboard_link_lost`, `tilt_cutoff`, `watchdog_bite`, `battery_critical`, `radio_failsafe`, reserved, `crc_failure`; index 6 and values above 7 are reserved and decode as no fault |
| 31 | 4 | `imu_timeout` counter total, `u32`, cumulative since boot |
| 35 | 4 | `mainboard_link_lost` counter total, `u32`, cumulative since boot |
| 39 | 4 | `crc_failure` counter total, `u32`, cumulative since boot |
| 43 | 4 | `radio_failsafe` counter total, `u32`, cumulative since boot |

Wire wheel positions keep the mainboard's mirrored motor signs: rolling the
robot forward decreases raw `posR` and increases `posL`. The mission protocol
decoders negate `posR` once at decode, so `Detail.pos_r`, `Motion.pos_r` and
odometry recordings are forward-positive for both wheels.

The last four fields are the guards that only bump a counter and never enter
the fault log; the TELEMETRY `faults` total alone cannot say which one fired.
Counters live in RAM and restart at zero on a Pico reboot.

RADIO payload, offsets relative to the payload start. Until the receiver emits
its first link statistics frame, `flags` is zero and the host must show "no
radio sample" rather than a 0 % link:

| Offset | Size | Field |
|---|---|---|
| 0 | 2 | uplink RSSI, `i16`, dBm (negative) |
| 2 | 1 | uplink link quality, percent, `0..100` |
| 3 | 1 | uplink SNR, `i8`, dB |
| 4 | 1 | active antenna, 0 or 1 |
| 5 | 1 | RF mode |
| 6 | 1 | uplink TX power |
| 7 | 2 | sample age, `u16`, ms, `0xFFFF` when no sample |
| 9 | 1 | flags: bit 0 means a link statistics sample is present; other bits are reserved and must be zero |

RADIO_CHANNELS payload, offsets relative to the payload start. This is a
display-only monitor. The map is always valid and repeated in every frame; the
raw block is zero and the axes are zero until the receiver yields an RC frame:

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | flags: bit 0 means an RC frame sample is present, bit 1 means the decoded arm switch is high, bit 2 means the throttle stick is inside the neutral window, bit 3 means the steering stick is inside the deadband; other bits are reserved and must be zero. Bits 1–3 without bit 0 are invalid |
| 1 | 2 | sample age, `u16`, ms, `0xFFFF` when no sample; a present flag with `0xFFFF` is invalid |
| 3 | 2 | steer axis, `i16`, -1000..1000 |
| 5 | 2 | throttle axis, `i16`, -1000..1000 (centre is zero, up is forward, down is reverse) |
| 7 | 1 | steer channel index, `0..15` |
| 8 | 1 | throttle channel index, `0..15`, distinct from steer |
| 9 | 1 | arm channel index, `0..15`, distinct from both |
| 10 | 2 | `[radio] center`, `u16` |
| 12 | 2 | `[radio] half_span`, `u16`, non-zero |
| 14 | 2 | `[radio] arm_threshold`, `u16`, greater than `center` |
| 16 | 32 | 16 raw CRSF channels, `u16` little-endian, in receiver order |
| 48 | 2 | age of the last completed receiver UART read, `u16`, ms, `0xFFFF` when no block has arrived since boot |
| 50 | 2 | radio decoder CRC-error total, `u16`, cumulative and saturating |
| 52 | 1 | receiver UART framing/overrun/break error total, `u8`, saturating |

An invalid map (duplicate or out-of-range index, zero span, unreachable arm
threshold) is rejected by the firmware at boot and by the host on the wire. A
frame whose raw block or axes are non-zero without the present flag is invalid,
so a zero channel cannot be mistaken for a centred stick. Both axes are signed:
the throttle centre is zero, up is forward and down is reverse, so a released
sprung stick never commands motion. Bits 2 and 3 report the launch interlock
compiled from `[radio] arm_stick_window`: an arm edge is accepted only with the
throttle inside that window around centre and the steering stick inside the
deadband. The three diagnostic fields
describe the receiver UART, not the RC sample: they stay meaningful while
`present` is clear, so the host can show "bytes arrived but no frame decoded"
instead of a bare "no radio" for a mis-bauded or unbound receiver.

HOME_CMD payload:

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | mode: 0 manual (motors off, `IDLE`), 1 auto (while `BALANCE`), 2 restore the compiled baseline; other values are rejected |

The Pico validates state, the tilt limit and IMU freshness before starting a
capture. A mode the current state cannot satisfy is reported as a rejection in
the next HOME frame. Mode 2 restores `[control] pitch_trim_deg` without a
reboot and is accepted only while `IDLE` with the motors off.

HOME payload:

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | flags: bit 0 means a trim is recorded; other bits are reserved and must be zero |
| 1 | 1 | phase: 0 idle, 1 capturing, 2 applied, 3 rejected |
| 2 | 1 | reject: 0 none, 1 manual needs `IDLE`, 2 auto needs `BALANCE`, 3 busy, 4 IMU stale, 5 outside the tilt limit, 6 standstill was not quiet enough, 7 not finite, 8 cancelled by a state change |
| 3 | 1 | progress percent, `0..100` |
| 4 | 1 | mode of the last capture: 0 manual, 1 auto |
| 5 | 2 | effective trim, `i16`, degrees * 100; meaningless unless flag bit 0 is set |

The trim is RAM only. A successful capture replaces the boot value until the
Pico reboots; the permanent value remains `[control] pitch_trim_deg` in
`robot.toml`. Manual capture records the chassis attitude while disarmed. Auto
capture is an explicit `HOME_CMD` mode 1 request while balancing: it averages
every fresh attitude over a continuous 2 s window, so standstill sway cancels
instead of sampling only moments when the wheel correction crosses zero. The
window is rejected if it contains fewer than 100 samples, its pitch standard
deviation exceeds 4.0°, or its mean wheel speed magnitude exceeds 10 rpm. A
stick deflection during the window aborts it. Heartbeat and repeated ARM
frames never request or extend a capture, and routine auto-home refinement does
not start a raw-pitch capture after ARM or commanded motion. Persistent trim
changes happen only through `HOME_CMD`; the HOLD offset described below is
always ephemeral and is never folded into the RAM trim.

In `BALANCE` after the arm settle, the Pico owns an explicit `HOLD` condition.
It is entered when the applied, rate-limited throttle and steer stay inside
`[control] hold_command_deadband` for `hold_settle_ms`, with no active capture
and fresh IMU and mainboard feedback. While active it averages measured forward
wheel speed over `hold_window_ms`; a window closes after `hold_min_samples`,
and a mean magnitude above `hold_speed_deadband_rpm` moves an ephemeral offset
by `-hold_gain_deg_per_rpm_s * mean * window_s`, clamped to `hold_max_step_deg`
per window and bounded by `hold_limit_deg`. The offset is subtracted from
home-relative pitch in the balance controller only; the gains and `speed_ki`
stay unchanged. A command, capture or stale feedback freezes adaptation while
keeping the current offset. Leaving `BALANCE`, changing the home trim, a tilt
fault or disarm resets the offset to zero; resetting a non-zero offset increments
the cumulative rollback counter. Reaching the bound freezes the offset, reports
it, and keeps it until that reset rather than extending it. Current state,
flags, offset, limit and rollback count are reported in `HOLD_STATUS` below;
the active offset is also mirrored in MOTION offset 42.

HOME_BASE payload:

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | flags: bit 0 means `robot.toml` carries a compiled baseline trim; other bits are reserved and must be zero |
| 1 | 2 | compiled `[control] pitch_trim_deg`, `i16`, degrees * 100; meaningless unless flag bit 0 is set |

The host compares the effective trim in HOME with this baseline to show how far
a RAM capture departed from `robot.toml`, and offers a restore when they differ.

SLEEP_CMD payload:

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | mode: 0 awake, 1 sleep; other values are rejected |

The Pico refuses to enter sleep while the chassis is `BALANCE` or `DAMPING`, or
while any authority (console, radio, mission) is armed. A refused request leaves
the state unchanged and the next SLEEP frame still reports awake; the host must
show the confirmed state rather than the last request. Entering sleep drops the
mission and console arm heartbeats, clears every setpoint, holds the indicator
strip dark regardless of motion, faults or link loss, and refuses every later
arm request with rejection code 11. Sleep is RAM only: a Pico reboot wakes the
robot disarmed. The Raspberry Pi and the Pico stay online and keep exchanging
TELEMETRY and SLEEP, so the page can wake the robot again.

Entering sleep also parks the forward ToF: the task calls `stop_ranging()` and
then drives `LPn` low, so the VCSEL stops and the sensor ignores I2C while
`VIN` stays on the 5 V branch. While asleep no ToF frames arrive; the last grid
ages out in telemetry and the forward gate opens on the usual stale timeout.
Waking drives `LPn` high and re-runs the full `Sensor::init()` (variant detect
and microcode upload) plus the 8x8 continuous configuration before frames resume.
Wake never restores an armed session.

SLEEP payload:

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | flags: bit 0 means asleep; other bits are reserved and must be zero |

Sleep does not power off the STM32 mainboard. There is no Pico wire to the
mainboard power latch, and the stock firmware only releases the latch after its
own inactivity timeout; stopping the Pico command frames would power the
mainboard down but leave the physical power button as the only way back. Sleep
therefore keeps sending disabled command frames, so the motors stay off and the
board stays ready for an immediate web wake.

IMU_CALIBRATION payload:

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | flags: bit 0 means a BNO055 calibration status read exists, bit 1 means the active ready calibration is backed by the profile saved in Pico flash, bit 2 means the restored flash profile is supplying the accelerometer calibration while live accelerometer level is below 3; other bits are reserved and must be zero. Bits 1 and 2 require bit 0, and bit 2 requires bit 1 |
| 1 | 1 | packed `CALIB_STAT` levels: bits 7–6 system, 5–4 gyro, 3–2 accelerometer, 1–0 magnetometer, each `0..3` |
| 2 | 2 | age of the calibration status read, `u16`, ms, `0xFFFF` when no read; a present flag with `0xFFFF` is invalid, and an absent read requires zero levels and the sentinel age |

An absent read (flags zero) is the explicit "the IMU task has not read
`CALIB_STAT` yet" state; a present read at level zero is a different state and
must not be folded into it. The magnetometer level is reported but ignored by
the IMUPLUS arm gate; system is informational. BNO055 `CALIB_STAT` reports the
live calibration routine, not the offset registers loaded from flash: after a
verified profile restore the gyro reaches 3 automatically while the live
accelerometer level can sit anywhere below 3 (often 0) as its calibration
routine progresses. Bit 2 keeps the restored profile as the accelerometer
backing while the live level is below 3. Once live gyro and accelerometer
calibration both reach level 3, the firmware reads the active profile once and
keeps bit 2 while it still matches the flash record; only changed offsets
replace the record and clear bit 2 on later frames. A matching restored profile
keeps supplying the backing if the live accelerometer level later falls below
3. IMUPLUS readiness therefore
needs gyro at level 3 and either accelerometer level 3 or bit 2 set with
accelerometer level below 3.

The profile-saved flag (bit 1) is set only for a ready calibration: gyro at
level 3 and either live accelerometer level 3 or restored bit 2. Bit 2 is
rejected unless bit 1 is set and the live accelerometer level is below 3. The
host adds the time since frame arrival to the reported age, so a stalled link
makes the status look older instead of freezing it. Golden vector: present and
saved, system 1, gyro 3, accelerometer 3, magnetometer 0, age 250 ms:

```
03 7C FA 00
```

Restored-profile vector: present, saved and restored, system 0, gyro 3,
accelerometer 0, magnetometer 0, age 250 ms:

```
07 30 FA 00
```

Restored profile with live accelerometer routine at level 1:

```
07 34 FA 00
```

TOF_GRID payload (`0x0E`), offsets relative to the payload start. An 8×8
frame has 64 zones and does not fit the frozen 53-byte mission payload, so it
travels as five chunks, one per 20 ms tick; a complete frame arrives every
100 ms (10 Hz). The sensor captures at up to 15 Hz; `[tof] range_hz` caps it.
`flags` is the only field a host may use before checking the grid; the gate
distance is the closest valid masked zone, so it never reports the floor rows:

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | flags: bit 0 snapshot present, bit 1 forward blocked, bit 2 fresh (inside `[tof] stale_ms`); other bits are reserved and must be zero. Fresh or blocked without present is invalid |
| 1 | 2 | gate distance, `u16`, mm, `0xFFFF` when no masked zone is valid |
| 3 | 2 | frame age, `u16`, ms, `0xFFFF` when no frame has arrived since boot |
| 5 | 1 | frame id, wraps 0..255 |
| 6 | 1 | chunk index, 0..4 |
| 7 | 1 | chunk count, must be 5 |
| 8 | 45 | 15 zones, row-major: distance `u16` little-endian in mm, then the ULD status byte. Chunk `c` carries zones `c*15` through `c*15+14`; chunk 4 carries zones 60–63 and eleven zero padding slots |

Every chunk of a frame repeats the same header. A host starts a fresh assembly
when the frame id or any header field changes, ignores a duplicate chunk index,
and publishes the frame only when all five chunk bits have arrived; a lost
chunk therefore costs only that frame. Zone index = row × 8 + column and row 0
is the top of the frame; when `[tof] flip_180` is true (the default for the
rotated mount), the Pico applies the 180° rotation before publishing, so the
wire, `zone_mask` and dashboard all share the same canonical orientation. Set
`flip_180 = false` for an upright mount; the dashboard `Flip 180°` toggle only
mirrors the overlay drawing and is stored on the mission computer next to the
other ToF overlay settings. Zone status 5 is a valid target, 6 is valid with a
phase wrap, 9 is valid with a low signal and 255 means no target. Every other
value is not trustworthy and the gate ignores the zone. The default
`zone_mask` masks the bottom two rows (zones 48–63) because they see the floor.
Golden vector: frame 42, chunk 0, present and fresh, not blocked, nearest
1234 mm, age 67 ms, zone 0 at 1234 mm with status 5, zones 1–14 at 4000 mm
with status 255:

```
05 D2 04 43 00  2A 00 05  D2 04 05  A0 0F FF  A0 0F FF  A0 0F FF
A0 0F FF  A0 0F FF  A0 0F FF  A0 0F FF  A0 0F FF  A0 0F FF  A0 0F FF
A0 0F FF  A0 0F FF  A0 0F FF  A0 0F FF
```

The legacy `TOF` type (`0x09`) keeps the same 5-byte header and carries 16
4×4 zones at offset 5 in the same three-byte format (row 0 top, zone index =
row × 4 + column), still exactly 53 bytes. The mission service decodes it and
expands each 4×4 zone into its 2×2 block of the 8×8 dashboard grid so an older
Pico image still renders. Its golden vector is present and fresh, nearest
1234 mm, age 67 ms, zone 0 at 1234 mm with status 5, every other zone at
4000 mm with status 255:

```
05 D2 04 43 00  D2 04 05  A0 0F FF  A0 0F FF  A0 0F FF  A0 0F FF
A0 0F FF  A0 0F FF  A0 0F FF  A0 0F FF  A0 0F FF  A0 0F FF  A0 0F FF
A0 0F FF  A0 0F FF  A0 0F FF  A0 0F FF
```

MOTION payload (`0x11`), offsets relative to the payload start. It repeats at
the 50 Hz telemetry cadence so a host can record a time-aligned trace of the
balance loop without changing control behavior. `milli-command` is a normalized
wheel command times 1000, where ±1000 is full scale. Fields owned by an absent
sensor are encoded zero:

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | flags: bit 0 IMU sample present, bit 1 mainboard feedback present, bit 2 IMU fresh, bit 3 feedback fresh, bit 4 ToF fresh, bit 5 ToF blocked, bit 6 explicit HOLD active, bit 7 reserved and must be zero. IMU and feedback freshness use `[time] command_timeout_ms`; ToF freshness uses `[tof] stale_ms`. Fresh implies present, and blocked implies fresh |
| 1 | 1 | state: the TELEMETRY state code (`0..7`) |
| 2 | 1 | authority bits, same layout as TELEMETRY (`0x01` console, `0x02` radio, `0x04` mission) |
| 3 | 1 | controller/profile id: `0` inactive, `1` compiled speed PID cascade; other values are reserved |
| 4 | 2 | pitch, `i16`, degrees * 100 |
| 6 | 2 | roll, `i16`, degrees * 100 |
| 8 | 2 | pitch rate, `i16`, mrad/s |
| 10 | 2 | roll rate, `i16`, mrad/s |
| 12 | 2 | yaw rate, `i16`, mrad/s |
| 14 | 2 | right wheel speed, `i16`, rpm |
| 16 | 2 | left wheel speed, `i16`, rpm |
| 18 | 2 | right motor current, `i16`, A * 100 |
| 20 | 2 | left motor current, `i16`, A * 100 |
| 22 | 2 | battery, `i16`, V * 100 |
| 24 | 2 | ToF gate distance, `u16`, mm; `0xFFFF` when no masked zone is valid |
| 26 | 2 | applied throttle at the controller, `i16`, normalized * 1000, `-1000..=1000` |
| 28 | 2 | applied steer at the controller, `i16`, normalized * 1000, `-1000..=1000` |
| 30 | 2 | reference tilt, `i16`, degrees * 100 |
| 32 | 2 | angle-loop integral term, `i16`, milli-command |
| 34 | 2 | common angle-loop output, `i16`, milli-command |
| 36 | 2 | differential output, `i16`, milli-command |
| 38 | 2 | applied left wheel command, `i16`, milli-command |
| 40 | 2 | applied right wheel command, `i16`, milli-command |
| 42 | 2 | ephemeral HOLD offset, `i16`, degrees * 100 |
| 44 | 4 | right wheel position, `i32`, encoder counts |
| 48 | 4 | left wheel position, `i32`, encoder counts |
| 52 | 1 | mainboard status code, raw; zero while feedback is stale |

Validation is strict: a reserved flag bit, fresh without present (IMU or
feedback), blocked without fresh (ToF), an unknown state, authority bits outside
`0x01|0x02|0x04`, a profile id other than `0` or `1`, throttle or steer outside
`-1000..=1000`, hold active outside `BALANCE`, or non-zero IMU/feedback fields
without their present flag are all invalid. Gate distance `0xFFFF` is the
legitimate "no masked zone" sentinel, not a missing value. Golden vector:
flags present/fresh for IMU and feedback plus ToF fresh and hold active (`0x5F`),
state `BALANCE` (3), mission authority (4), profile 1, pitch 1.25°, roll -0.50°,
pitch rate 120 mrad/s, roll rate -34 mrad/s, yaw rate 0, speeds 12 / -7 rpm,
currents -250 / 400 centiA, battery 4200 centiV, ToF distance 1234 mm, applied
throttle 1000 / steer -250, reference tilt 2.50°, angle integral 125, common
-250, differential 100, left wheel -150, right wheel -350, hold offset -0.75°,
positions -123456 / 654321 and status 3:

```
5F 03 04 01  7D 00 CE FF 78 00 DE FF 00 00  0C 00 F9 FF 06 FF 90 01 68 10  D2 04
E8 03 06 FF  FA 00 7D 00 06 FF 64 00  6A FF A2 FE  B5 FF  C0 1D FE FF  F1 FB 09 00
03
```

HOLD_STATUS payload (`0x12`), offsets relative to the payload start. It repeats
at the 50 Hz telemetry cadence beside `MOTION`, so HOLD bounds, freezes and
rollbacks line up with the motion trace without changing the 53-byte MOTION
payload:

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | flags: bit 0 active (a HOLD is engaged), bit 1 frozen (adaptation paused or at bound), bit 2 at bound; bits 3..7 reserved and must be zero. `at_bound` requires `frozen`; `active` with `frozen` is valid only together with `at_bound` |
| 1 | 1 | state: the TELEMETRY state code (`0..7`); active/frozen/at_bound flags and a non-zero offset are invalid outside `BALANCE` (3) |
| 2 | 2 | ephemeral HOLD offset, `i16`, degrees * 100, magnitude at most the limit |
| 4 | 2 | configured `[control] hold_limit_deg`, `u16`, centidegrees; must be non-zero |
| 6 | 4 | cumulative rollback counter, `u32` little-endian; increments when a reset discards a non-zero offset |

Validation is strict: unknown flag bits, `at_bound` without `frozen`, `active`
with `frozen` without `at_bound`, an unknown state, zero limit, an offset
outside the limit, or active/frozen/at_bound/non-zero offset outside `BALANCE`
are rejected. Golden vector: active, frozen and at bound, state `BALANCE` (3),
offset -3.00°, limit 3.00°, rollback count 2:

```
07 03  D4 FE  2C 01  02 00 00 00
```

A host that does not know type `0x05` through `0x12` ignores it, so the frames
are additive to the existing version 2 mission link.

Losing authority is not a stop. When the last authority (console heartbeat,
radio, or mission heartbeat) goes away, the Pico drops every setpoint but stays
in `BALANCE` or `DAMPING`: cutting the bridges mid-balance makes the robot fall.
Only `MISSION_FLAG_DISARM`, the console `DISARM` command, or a radio disarm
leaves for `IDLE`.

Mission arm rejection codes:

| Code | Meaning |
|---|---|
| 0 | none |
| 1 | balance gains are absent |
| 2 | equilibrium pitch is not recorded |
| 3 | state is not idle |
| 4 | radio already armed |
| 5 | operator consent required |
| 6 | IMU data is stale |
| 7 | mainboard data is stale |
| 8 | tilt limit exceeded |
| 9 | mission computer already armed |
| 10 | console already armed |
| 11 | sleep mode is active |
| 12 | IMU calibration is incomplete |
| 13 | chassis is still moving |

Validation order is mandatory and must not be reordered: length → version →
CRC → sequence → flags → age → range. Age is the receiver's own clock since
the last accepted frame; `timestamp_us` is the sender's uptime and is diagnostic
only, so mismatched Raspberry Pi and Pico clocks cannot extend a frame's life.
A frame older than the mission authority window (`robot.toml`) is not applied.
`NaN` and infinity are rejected before any value is applied. Rejected frames are
counted, not logged per frame.

The service and the serial link both restart their 16-bit sequence at zero, so
the "newer than the last" rule applies only inside a session: a frame that
arrives after the authority window has elapsed with no accepted frame starts a
new session and is accepted at any sequence. Inside the window the sequence must
still advance, which keeps duplicated or reordered arm frames out.

### Mission bench commands

`BENCH_MOTOR_CMD` and `BENCH_TUNE_CMD` mirror the USB console `MOTOR` and
`TUNE` commands over the authenticated mission link. The mission service is the
consent evidence for these frames; the Pico still accepts them only in `IDLE`,
awake, with valid payloads and the same range checks. `BENCH_MOTOR_CMD` also
requires fresh IMU and mainboard samples and pitch inside `tilt_limit_deg`, and
its demand must be refreshed within `[bench] motor_hold_ms` or the drivers are
disabled. `BENCH_TUNE_CMD` only installs the six-gain override for the next ARM;
it leaves the current armed controller untouched and `TUNE OFF` (or a Pico
reboot) restores the compiled gains. Invalid payloads, range errors and
non-finite gains are rejected and counted as CRC failures, like other malformed
mission frames. Mission `STOP`, leaving `IDLE` and sleep clear the bench motor
demand; a mission link loss clears the service demand and the Pico times it out.

The mission service exposes the same commands behind the web session cookie:

| Request | Body | Effect |
|---|---|---|
| `POST /api/bench/motor` | `{"throttle": f32, "steer": f32}` in `-1..=1` | Refresh the open-loop demand; requires fresh telemetry in `IDLE` with no authority, then emits `BENCH_MOTOR_CMD` every 50 ms control period; returns `204` |
| `POST /api/bench/motor/off` | none | Drop the demand, emit a bounded `BENCH_MOTOR_CMD` off burst, and return the snapshot |
| `POST /api/bench/tune` | `tiltKp`, `tiltKi`, `tiltKd`, `speedKp`, `speedKi`, `speedKd` in `0..=1` | Validate and queue a `BENCH_TUNE_CMD` apply repeated over three control periods; return the snapshot |
| `POST /api/bench/tune/off` | none | Queue three `BENCH_TUNE_CMD` off frames and return the snapshot |

The Settings **Bench** card refreshes the motor demand at 10 Hz only while its
hold control is down and releases it on pointer release, blur, hidden view,
navigation away, STOP, disarm, sleep or logout. The service also expires a
demand whose last refresh is older than `[bench] motor_hold_ms`, queues an off
burst, and clears it on leaving `IDLE`, authority, sleep or link loss.

Golden vector (version 2, SETPOINT, flags 0, seq 1, timestamp 0, empty payload):

```
header: 02 01 00 01 00 00 00 00 00
crc16:  66 dc
frame:  02 01 00 01 00 00 00 00 00 66 dc
cobs:   03 02 01 02 01 01 01 01 01 03 66 dc 00
```

Golden vector (version 2, SETPOINT, flags 1, seq 1, timestamp 0, throttle 1000,
steer -250):

```
header: 02 01 01 01 00 00 00 00 00
payload: e8 03 06 ff
crc16:  d5 22
cobs:   03 02 01 02 01 01 01 01 01 07 e8 03 06 ff d5 22 00
```

Golden vector (DETAIL payload, heading 359.5 deg, gyro 1200 / -340 / 0 mrad/s,
IMU 24.5 C and 18 ms old, mainboard absent, positions -123456 / 654321,
currents -1.20 / 3.40 A, board 41.2 C, status 3, charging, last fault
`tilt_cutoff`, counters `imu_timeout` 17, `mainboard_link_lost` 2,
`crc_failure` 340, `radio_failsafe` 0):

```
payload: 6e 8c b0 04 ac fe 00 00 92 09 12 00 ff ff
         c0 1d fe ff f1 fb 09 00 88 ff 54 01 9c 01 03 01 02
         11 00 00 00 02 00 00 00 54 01 00 00 00 00 00 00
```

## USB console text protocol

Debug only, never part of the control path. One command per line, ASCII,
newline terminated. The firmware accepts CR or LF as the terminator and caps a
line at 128 characters. Replies are one line each.

| Command | Effect |
|---|---|
| `PING` | Reply `PONG` |
| `STATUS` | Reply `STATE <name> FAULTS <n> IMU_MS <n> LINK_MS <n> BRIDGE_BYTES <n> LINK_ERRS <n> CRC_ERRS <n> ARM <0\|1> CONSOLE_ARM <0\|1>` |
| `TELEM ON` / `TELEM OFF` | Enable or disable the legacy compact telemetry line; either reply also clears any selected sections, so `TELEM OFF` silences everything |
| `TELEM CORE` / `TELEM IMU` / `TELEM MB` / `TELEM ALL` | Select structured telemetry sections; reply `OK` |
| `LOG ON` / `LOG OFF` | Stream the deferred console log; reply `OK` |
| `LOG DUMP` | Emit every retained log line once; reply `OK` |
| `OPERATOR ON` / `OPERATOR OFF` | Explicit consent for debug setpoints and console arming; `OFF` also disarms; reply `OK` |
| `SET <throttle> <steer>` | Setpoints in `-1..=1`, accepted only while operator consent is active; the setpoint lapses after `[timing] command_timeout_ms`, so a driver re-sends it; reply `OK` or `REJECTED` |
| `MOTOR <throttle> <steer>` | Open-loop bench demand in `-1..=1`, scaled by `[bench] motor_speed_limit`; accepted only in `IDLE` with consent and fresh IMU/mainboard data; reply `OK` or `REJECTED` |
| `MOTOR OFF` | Stop the bench motor test immediately; reply `OK` |
| `TUNE <tilt_kp> <tilt_ki> <tilt_kd> <speed_kp> <speed_ki> <speed_kd>` | Bench-only gain override in `0..=1`, accepted only with operator consent; it takes effect at the next arm and leaves the other `[control]` values unchanged; reply `OK` or `REJECTED` |
| `TUNE OFF` | Drop the bench gain override and return to the compiled `robot.toml` gains; reply `OK` |
| `ARM` | Console arm start, then the heartbeat that keeps it alive; reply `OK` or `REJECTED: <reason>` |
| `DISARM` | Drop console authority immediately; reply `OK` |
| `CLEAR` | Clear a `FAULT` latch and return to `IDLE`; reply `OK` or `REJECTED: no fault latched` |
| `FAULTS` | Reply `FAULTS IMU <n> LINK <n> TILT <n> WDOG <n> BATT <n> RADIO <n> CRC <n>` |
| `RADIO` | Reply `RADIO CH <ch1> ... <ch8> ARM <0\|1> THR_C <0\|1> STEER_C <0\|1> STEER <f> THROTTLE <f> AGE <ms>` with the latest raw 11-bit channels, the raw arm switch, the two launch-interlock conditions, the normalised axes and sample age; reply `RADIO NONE` before the first RC frame |
| `RADIO LINK` | Reply `RADIO_LINK RSSI <dbm> LQ <pct> SNR <db> ANT <n> MODE <n> PWR <n> AGE <ms>` from the latest `0x14` frame; reply `RADIO_LINK NONE` before the first sample |
| `LED BLUE` / `LED RED` / `LED OFF` | Bench override of the indicator pixel: a steady blue, red or dark pixel regardless of measured motion; reply `OK <mode>` |
| `LED AUTO` | Drop the override and return the pixel to the measured-motion and status policy; reply `OK AUTO` |

`BRIDGE_BYTES` is reserved: the right-cable debug bridge is not wired, so the
firmware always reports zero and no byte contract is defined for it.

`LED` is display-only bench state, never part of the control path. The override
lives in RAM, so a reboot returns to `LED AUTO`, and it still obeys
`[indicator] enabled`: with the indicator disabled the pixel stays dark whatever
the command asks. The forced colours are steady rather than blinking, so a
wiring check does not have to catch the off phase.

`RADIO` is the channel monitor used to calibrate `[radio]` in `robot.toml`: the
eight raw channels cover the transmitter's full assignment, `ARM` is the decoded
threshold result, `THR_C`/`STEER_C` are the launch-interlock conditions, and
`STEER`/`THROTTLE` show the values after the endpoint mapping and deadband. Both
axes are signed: `STEER 0.00 THROTTLE 0.00` is a released stick, up on the
vertical axis is positive forward and down is negative reverse. `RADIO LINK`
shows the receiver's own link
statistics. Both are display-only: they never arm, disarm or change a setpoint,
and an absent receiver simply answers `RADIO NONE`.

Operator consent is session state on the Pico. `OPERATOR OFF` clears any stored
setpoint, stops the bench motor test and drops console authority. Consent never
bypasses the safety evidence, and no firmware command replaces a pack
disconnect. Every setpoint axis is
normalised to `-1..=1`: the radio decoder clamps its channel mapping, the
mission decoder clamps its payload, and `SET` refuses out-of-range values with
`REJECTED: setpoint must be within -1..=1` instead of silently clamping them.
Accepted setpoints are stored latest-value in firmware runtime state and expire
from arbitration after `command_timeout_ms`.

### Console arming

`ARM` makes the USB console an additional arming authority; the RC transmitter
remains an optional second one. The first `ARM` is accepted only when the
firmware is `IDLE`, `[control]` gains are present, `[control] pitch_trim_deg`
records the measured equilibrium, `OPERATOR ON` is active, IMU and mainboard
data are fresher than `command_timeout_ms`, the BNO055 reports accelerometer
and gyro calibration level 3, the home-relative pitch rate is within
`[control] arm_still_rate_deg_s`, and the chassis is inside
`[control] arm_tilt_limit_deg` (10° from home).
The console, mission and radio arm paths share this self-check. Every later
`ARM` is a heartbeat that refreshes `console_arm_timeout_ms` (300 ms); a gap,
`DISARM`, `OPERATOR OFF`, a lost USB link, leaving `BALANCE`/`DAMPING` for
another state, or any critical fault disarms. `STATUS` reports the union as `ARM` and the console source as
`CONSOLE_ARM`. Refusals name the missing piece, for example
`REJECTED: balance gains are absent` or
`REJECTED: equilibrium pitch is not recorded`.

Only an armed session turns `SET` into motion: the outer speed loop turns
wheel-speed error into a tilt reference, the inner angle PID turns tilt error
and gyro pitch rate into a common wheel-speed command, and steering adds a
differential: positive `steer` speeds the left wheel and turns the chassis
right. Throttle sets the target speed; the outer loop is proportional only, so
the lean it asks for is bounded and a centred stick commands the braking lean
without stored integral. The common command is capped by
`[control] speed_limit`. Arming from the radio keeps its own edge behaviour and
is not cancelled by an idle transmitter while the console holds authority.

Every balance session starts with both wheel commands held at zero for
`[control] arm_settle_ms`: the mainboard enables its bridges only while both
commanded speeds are below 50 units, so moving straight from `IDLE` to a live
command would leave the motors disabled. After settling, the explicit `HOLD`
condition corrects residual standstill creep with an ephemeral bounded offset
(see `HOME_CMD` above); it is never folded into the RAM trim and auto-home does
not run a raw pitch capture automatically. Leaving `BALANCE` clears the
controller state and rolls any non-zero HOLD offset back to zero, so a later
session cannot inherit accumulated integral or compensation.

Post-arbitration ramp: every setpoint that reaches the balance controller from
mission/navigation, console or radio passes through a linear slew limiter at
`[control] setpoint_ramp_throttle_per_s` and `setpoint_ramp_steer_per_s`.
Missing or stale authority, `STOP`/`DISARM`, tilt cutoff and leaving `BALANCE`
bypass the ramp and zero immediately; the forward ToF gate snaps only the
forward throttle component to its clamped value while steering stays ramped,
and reverse remains allowed.

`MOTOR` is a bench-only open-loop test, not arming: it is refused unless the
firmware is `IDLE`, operator consent is on, an IMU sample newer than
`command_timeout_ms` keeps the chassis inside `tilt_limit_deg`, and mainboard
feedback is equally fresh. The demand is scaled by `[bench] motor_speed_limit`
and must be refreshed at least every `motor_hold_ms`, otherwise the drivers are
disabled. The first `motor_settle_ms` of a test enable the motors with zero
command, because the mainboard only enables while both inputs sit near centre.
`MOTOR OFF`, `OPERATOR OFF`, leaving `IDLE` and a console disconnect all stop
the test. The demands are deliberately not part of the setpoint arbitration and
never reach the balance controller.

While `TELEM ON`, the firmware emits one line per configured telemetry period
(`console_telemetry_period_ms` in `robot.toml`):

```
TELEM <timestamp_us> <state_tag> <roll_rad> <pitch_rad> <speed_rpm> <voltage_v> <fault_count>
```

All numbers are decimal ASCII; angles are radians, speed is rpm, voltage is V.
`state_tag` is the stable numeric form of `xbot_core::state::State`:
`0` Boot, `1` SelfTest, `2` Idle, `3` Balance, `4` Damping, `5` Fault,
`6` Shutdown, `7` EStop. The host tool validates field count and rejects
non-finite values before storing a sample.

### Structured telemetry sections

The compact line above stays for compatibility. For full inspection the
firmware emits one section per tick, cycling through the enabled sections at
the configured period. Every field is decimal ASCII; a missing value is never
invented — a section is emitted only from data that has been received. Emission
runs on its own deadline, not on inbound traffic, so a 10–20 Hz command stream
cannot starve it; with all three sections enabled each one arrives once per
three periods, which is why bench diagnosis lowers
`console_telemetry_period_ms`.

```
TELEM CORE <state_tag> <fault_count> <imu_age_ms> <link_age_ms> <bridge_bytes> <arm_attempts> <operator> <has_setpoint> <throttle> <steer> <setpoint_age_ms>
TELEM IMU <roll_rad> <pitch_rad> <heading_rad> <gyro_x_rad_s> <gyro_y_rad_s> <gyro_z_rad_s> <temp_c>
TELEM MB <cmd1> <cmd2> <speed_r_rpm> <speed_l_rpm> <pos_r> <pos_l> <current_r_centi_a> <current_l_centi_a> <battery_v> <board_temp_c> <status_code> <charging>
```

`state_tag` is the mapping listed above. `operator`, `has_setpoint` and
`charging` are `0` or `1`. `bridge_bytes` is reserved and always zero because
the debug bridge is not wired. Setpoint values are `0.0` when no setpoint is stored.
`pitch_rad` is home-relative: the firmware subtracts the recorded
`[control] pitch_trim_deg`, so a chassis standing at its equilibrium reads
zero, and with the key absent the raw sensor angle is reported.
`MB` fields mirror the 30-byte mainboard feedback frame field for field. Raw
integer units are kept for position and current; the host divides `board_temp_c`
by 10, because the wire value is tenths of a degree Celsius (the pinned
mainboard source labels the same value `TEMP` as `°C *10`).

### Deferred console log

`defmt` RTT is not reachable from a remote browser, so the console keeps a
bounded ring of deferred log lines. `LOG ON` streams new entries; `LOG DUMP`
emits the retained ring once. Logging never runs in the balance task or an ISR.

```
LOG <seq> <level> <message...>
```

`seq` is monotonic `u32`, `level` is one of `E`, `W`, `I`, `D`, and `message` is
the remaining text on the line. The host keeps the newest entries and rejects
a malformed or non-monotonic line. `D` entries include every received console
command; the indicator writes one `I` line, `indicator RRGGBB`, for each policy
or override colour change, so the log shows whether the firmware asked for light
at all. The boot sweep runs before the console attaches and is not logged.

`xbot-console` is the host front end: it opens the CDC-ACM port, sends these
commands, shows replies, keeps the full latest state of every section and the
log ring, and records telemetry and operator actions as CSV.

## Command arbitration

Latest value only; commands are never queued and stale setpoints are never
replayed. Order of precedence once the robot is armed by either authority:

1. Not armed by the console, the radio or the mission computer → zero
   setpoints, balancing continues.
2. Radio stick deflection above the deadband (`robot.toml`) → radio for
   `radio_reassert_ms` (`robot.toml`) after the last deflection. A human stick
   always wins over the always-fresh mission stream.
3. Fresh valid arm-flagged mission frame within the authority window → mission
   setpoints, clamped by the Pico.
4. Valid USB debug command → console setpoints, explicit operator flag.
5. Radio link up → radio.
6. Neither link → zero setpoints, keep balancing.

The console, the radio and the mission computer are the three arming
authorities. The console needs a 10 Hz `ARM` heartbeat, the radio uses its own
switch edge, and the mission computer needs an arm-flagged SETPOINT frame inside
`mission_authority_window_ms`. The mission arm still passes the same gains,
home, sensor and tilt gate as the console, and refuses while another authority
is already armed. Releasing one authority only disarms when no other authority
still holds the robot. Tilt cutoff overrides every source.

Semi-managed degraded control is mission-side only and does not change the Pico
wire byte: after the first accepted browser tick, a gap past
`[time] command_timeout_ms` makes the service keep sending arm-flagged SETPOINT
frames at the control period with the last accepted manual command scaled
toward `[mission] degraded_speed_fraction`, while the Pico
forward ToF gate stays active. An engaged navigation route keeps its fresh
autonomous follower setpoints at normal speed because the task, not the stalled
page, refreshes them. The Pico therefore still sees a fresh authority
heartbeat, and the page reports the degraded cause until ticks resume and ramp
the manual scale back to full. The startup lease before the first accepted tick still
expires at the ARM acknowledgement deadline. Explicit `DISARM` and sleep
release mission authority immediately, as do stale telemetry, link loss and
Pico authority loss. Web `STOP` zeroes every setpoint, clears the navigation
route and latches manual and navigation commands until the next ARM, while
continuing arm-flagged zero frames so the Pico holds `BALANCE`.
