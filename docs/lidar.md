# LiDAR — STL-27L (D800)

Single source of truth for the spinning LiDAR: sensor facts, its wire protocol,
mounting, angle convention and the host driver. Pin and cable facts that touch
the robot are in [`wiring.md`](wiring.md); numbers that are deployment settings
belong in `robot.toml`; the mission wire format in [`protocol.md`](protocol.md).
Work packages are N1–N7 in [`plan.md`](plan.md).

## 1. Role and authority

The LiDAR is perception only. It connects to the Raspberry Pi Zero 2 W mission
computer and never to the Pico. It cannot arm, cannot raise a limit and is not in
the balance path: losing it leaves the robot exactly as safe as losing the
dashboard. Navigation commands still travel through the mission lease and the
Pico's gate.

The sensor also does not see the floor close to the robot: the scan plane sits
around 0.5 m, so the forward ToF on the Pico remains the low-obstacle assist.

## 2. Sensor

| Parameter | Value |
|---|---|
| Model | LDROBOT STL-27L (D800), 360° direct-ToF |
| Wavelength | 905 nm, class 1 |
| Range | 0.03–25 m; about 10 m on 4 % reflectivity |
| Accuracy | ±15–30 mm depending on range and target |
| Angular resolution | 0.167° (2160 points per revolution at 10 Hz) |
| Measurement rate | 21 600 samples/s, 12 points per 47-byte frame |
| Rotation | 6–13 Hz, nominal 10 Hz (3600 °/s) |
| Interface | one-way UART, 921 600 8N1, no flow control |
| Supply | 4.5–5.5 V; current not stated by the vendor, measure it (N1) |
| Enclosure | IP5X, 54 × 46 × 29 mm, 45.8 g, −10…+50 °C |

Payload is 1800 frames/s × 47 bytes ≈ 84.6 kB/s. With 10 bits per byte on 8N1
the 921 600 baud line carries 92.2 kB/s, so the stream already uses about 92 % of
it: roughly 8 % headroom, no room for pauses. The reader must drain the port
continuously in its own task; a stall shows up as CRC errors and dropped frames,
not as a slower stream. That load is also why CRC errors here mean a bad cable,
a bad adapter or a starved supply rather than "noise".

## 3. Connector and adapter

The sensor's own connector is ZH1.5T-4P (1.5 mm pitch):

| Pin | Signal | Direction | Meaning |
|---|---|---|---|
| 1 | TX | out, 3.3 V | Data to the host at 921 600 |
| 2 | PWM | in | Motor speed control; not driven by the CP2102 adapter |
| 3 | GND | — | Return |
| 4 | P5V | in | 4.5–5.5 V supply |

The kit adapter carries a CP2102 (USB↔UART) only. Sensor data goes from pin 1
straight to the CP2102 receiver; nothing on the adapter drives the PWM pin 2 or
generates a motor control signal. The adapter has no motor control channel over
USB: `"0"`/`"1"` bytes written to the serial port reach the CP2102 transmitter
but are not connected to the LiDAR PWM input. The LiDAR therefore runs from its
internal speed regulation at 10 Hz while pin 2 is held low.

The adapter enumerates as `10c4:ea60`. Its 5 V comes from the Pi's USB VBUS, so
the USB ground is inside the same supply domain; the star-point rule is not
violated. Never power the robot and plug the adapter into a laptop at the same
time — that creates the second return path `wiring.md` forbids.

## 4. Wire protocol

Every frame is 47 bytes, little endian, exactly as the vendor SDK defines it
(`lipkg.h`, `LiDARFrameTypeDef`):

| Offset | Size | Field | Unit |
|---|---|---|---|
| 0 | 1 | Header, `0x54` | — |
| 1 | 1 | Version/length, `0x2C` | — |
| 2 | 2 | Rotation speed | degrees/s (3600 = 10 Hz) |
| 4 | 2 | Start angle | 0.01° |
| 6 | 36 | 12 × (distance, intensity) | mm, 0–255 |
| 42 | 2 | End angle | 0.01° |
| 44 | 2 | Timestamp | ms, wraps every 65.536 s |
| 46 | 1 | CRC-8 over bytes 0–45 | — |

Rules the driver relies on:

- **CRC-8** is the vendor table: MSB-first, polynomial `0x4D`, initial value 0.
  `app/xbot-lidar/src/crc.rs` implements it bitwise and its tests compare against
  the whole vendor table, so a transcription error cannot slip in.
- **Angles grow clockwise** from the 0° mark (the small arrow) on the housing.
- The 12 points are linearly interpolated between `start_angle` and
  `end_angle`; a frame spans about 2° at 10 Hz.
- A CRC-valid frame whose span exceeds `speed × 12 / 21600 × 1.5` is rejected:
  the vendor uses the same bound to drop frames from a stopped or starting motor,
  where all 12 points would otherwise land on one angle.
- `timestamp` is only good for deltas inside one revolution. The driver stamps
  each completed revolution with the host monotonic clock instead.

The CP2102-only adapter cannot start, stop or control the motor over USB: its
serial transmit path is not wired to pin 2, and the motor runs from internal
speed regulation at 10 Hz while PWM is low. External speed control needs a
3.3 V square wave on pin 2. The vendor documents disagree on the signal:
Development Manual v0.2 requires 20–50 kHz (30 kHz recommended) with a duty
cycle inside (45 %, 55 %) for at least 100 ms to latch external control, which
persists until the LiDAR supply is cycled; datasheet v04 lists 0.5–1.5 kHz and
15–80 % duty. The exact trigger frequency, stop duty and running duty must be
measured on the bench before relying on external control.

The mission service still writes legacy rotation bytes `"1"` on open and every
5 s and `"0"` on shutdown; on the assembled CP2102-only adapter these bytes are
inert and do not start or stop the motor.

## 5. Angle convention

The sensor reports clockwise angles from its 0° mark. Robotics expects
counter-clockwise angles in a right-handed frame, so the scan builder mirrors by
default (`360 − raw`) and then adds `[lidar] mount_yaw_deg`. With the mirror on
the map is not left-right reversed; with the mount yaw right, bin 0 faces robot
forward. The assembled robot has the sensor arrow pointing to the robot's
**right**, so `robot.toml` sets `mount_yaw_deg = -90.0`: bin `i` of a 720-bin
scan is centred on `i × 0.5°` counter-clockwise from robot forward. Re-measure
that yaw when the mast is remounted.

Mounting rules:

- **Rigid**, no foam. A compliant mount moves the sensor relative to the base and
  no calibration survives it; chassis pitch is compensated from the IMU, not by
  softening the mast.
- Scan plane above the wheels and the top plate, with the mast outside the plane
  or a static mask sector documented. On the assembled robot the scan plane is
  0.375 m above the floor, the highest point of the robot; the beam is roughly
  0.035 m above the BNO055 (approximate mounting note, not a calibrated lever
  arm).
- Record where the 0° arrow points (this robot: robot-right) in `robot.toml`
  `[lidar] mount_yaw_deg`. The LiDAR-to-`base_link` transform (x, y, z, yaw) is
  measured, not assumed zero: it is the N2 calibration value, and the yaw is the
  value the scan builder rotates bins by. The scan plane height above the floor
  is `[lidar] mount_z_m = 0.375`; the fleet keeps `x = 0`, `y = 0` over the drive
  axle midpoint and uses `mount_z_m` for tilt-compensated projection and
  floor-hit rejection.
- 0.167° is finer than a 5 cm map needs. Decimating to 0.5° cuts CPU and Wi-Fi
  traffic by a factor of three with no visible map change.

Tilt compensation uses the BNO055 chassis pitch/roll sampled from telemetry at
about 50 Hz. The BNO055 runs in `IMUPLUS` (accelerometer and gyro); `heading_deg`
is fused IMU yaw used for yaw deskew, not a magnetometer compass, because motor
current corrupts the magnetometer (`docs/hardware.md`). The mission state keeps
a 0.5 s sample history only so the revolution window always has a preceding
sample. When a revolution closes, the measured interval between revolution
stamps, clamped to 20–200 ms with a 100 ms nominal fallback, drives two views of
the same samples: a time-weighted revolution average and a per-bin attitude
timeline stamped relative to the scan stamp. Each sample is held until the next
sample. A fixed 0.5 s average damped and lagged the chassis's ~1.15 Hz sway
instead of following the scan plane: on recorded 50 Hz runs its pitch error was
0.7–3.6° mean and up to 5–10° peak, while a ~100 ms revolution window was
about 0.3–0.9° mean. A newest sample older than 250 ms, a fresh DETAIL frame
whose `imu_age_ms` is above 250 ms, or a non-finite value makes the attitude
missing, and consumers fall back to the old level 2D plane instead of
projecting with stale tilt.

Each bin is assigned its own measurement time from its angle fraction and the
actual revolution period, using `mirror` and `mount_yaw_deg`; the scan has no
per-point stamps, so this is an angle-derived time rather than a sensor
timestamp. The mission state and `xbot-map` replay feed that time to
`project_scan_timed`, which looks up the chassis attitude at the same instant
and the odometry pose at the same instant. The point is transformed into the
end-of-revolution frame by the relative SE(2) pose (translation and rotation),
with the relative yaw capped at 60°, and then tilted in that frame. This removes
both turning smear and forward-motion smear and applies tilt at the bin's
measurement time instead of one revolution-wide average. If the odometry sample
history cannot cover the revolution, projection falls back to yaw-only deskew
at the midpoint gyro rate; if the recording has no attitude timeline, it falls
back to the single averaged `attitude`. The individual attitude and the timeline
are stored in the live scan slot and scan record, so wheel mapping, navigation,
bench mapping and `xbot-map` replay use the same per-bin projection. Projection
rotates `(r cosθ, r sinθ, mount_z_m)` by `Ry(pitch) · Rx(-roll)` with chassis
pitch positive nose-down and chassis roll positive with the left side down;
returns at or below `0.03 m` above the floor are dropped as floor hits.

## 6. Driver

`app/xbot-lidar` is the I/O-free part: bytes in, one polar scan out. It owns

| Type | Responsibility |
|---|---|
| `crc` | Vendor CRC-8, verified against the vendor table |
| `Frame`, `decode` | One 47-byte frame, angle interpolation, plausibility |
| `FrameParser` | Byte-stream resynchronisation and health counters |
| `Scan`, `ScanBuilder` | Revolution assembly, mirroring, mount-yaw rotation, binning, range filter |
| `ParserStats`, `ScanStats` | CRC errors, skipped bytes, implausible frames, coverage |

The builder yields a scan when the reported start angle wraps past zero. A bin
keeps the **nearest** valid return, so a table leg in front of a wall survives;
zero means "no return". Defaults are 720 bins, 30 mm minimum and 8 m maximum;
the maximum is deliberately below the sensor's 25 m so windows, mirrors and the
floor at a tilted scan plane do not become walls.

Opening the port belongs to the mission service, which already owns the async
runtime and the serial stack:

```text
xbot-mission (tokio, src/lidar.rs)
  open /dev/xbot-lidar at 921600 8N1, no flow control
  write "1"                 # legacy rotation byte; inert on the CP2102 adapter
  read 4 KiB chunks  ──────► FrameParser ──► ScanBuilder ──► latest Scan
  write "0" on shutdown     # legacy; does not stop the motor
```

A dedicated task, not the 50 ms control task: the mission loop must never wait
for a serial read. The task reopens with backoff (0.5 s doubling to 4 s), keeps
every counter across reopens and marks the driver closed until the port answers.
The legacy rotation byte is re-sent every 5 s and on every reopen; on the
CP2102-only adapter it does not control the motor. A decoded frame clears the
last open error, so a stale message cannot outlive the condition it described.
The parser and builder are pure, so the same code replays a recorded byte stream
on a laptop.

Health counters are mandatory in the dashboard: `crc_errors`, `skipped`,
`implausible`, frames per second and revolution coverage. The page reads them
from `/api/state`; the scan itself stays in shared state for navigation and
recording. A scan older than `scan_stale_ms` or with poor coverage must be
treated as "no scan" by anything that consumes it. `robot.toml [lidar]` owns the
bin count, the range limits, the mirror flag, the mount yaw, the scan-plane
height `mount_z_m` and that window; the device path is a deployment fact in
`mission.toml`.

Recovery is a test, not a claim. The retry loop takes the port from a closure,
so a test replugs a duplex pipe where the robot replugs a USB adapter, and the
suite covers the paths that only a pulled cable exercises: a lost port reopened
with the legacy rotation byte re-sent and every counter kept, that byte
re-asserted on the 5 s tick with the port still open, a half
revolution before the unplug that must not merge into the next scan, a shutdown
while the device is missing, an open port delivering garbage that is reopened,
and the backoff that doubles from 0.5 s to 4 s read off a paused clock. A regression in the failure path is therefore caught on the
host, with the sensor lying in a drawer.

## 7. Failure policy

| Condition | Response |
|---|---|
| Port missing at boot | Keep the mission service up; retry with backoff; LiDAR tile shows `NO DEVICE` |
| Replug or device reset | Reopen, resend legacy `"1"`, reset parser state; counters keep growing |
| Port open but no valid frame for 6 s | Reopen with backoff instead of staying open on a mis-framed or silent stream |
| CRC errors rising | Report, keep the last good scan briefly, then treat as stale |
| No revolution for `scan_stale_ms` | Consumers must produce zero motion |
| Pi reboot | LiDAR restarts in internal 10 Hz mode; driver reopens and sends legacy `"1"` |

None of these may disarm the robot or stop the balance loop. Conversely, no
consumer may drive on a scan that fails these checks.

## 8. Calibration

| Value | How |
|---|---|
| Mount transform | Measure x, y, z from the drive axle midpoint and yaw from the 0° mark; set yaw in `robot.toml [lidar] mount_yaw_deg` and height in `mount_z_m`. Measured: x = 0, y = 0 (centred over the drive axle midpoint), z = 0.375 m (scan plane, highest point of the robot), yaw = -90° (`mount_yaw_deg`) |
| Angular offset | Drive a straight line past a flat wall; rotate the scan by any residual left after `mount_yaw_deg` |
| Range bias | Compare a 1 m and a 3 m wall against a tape; correct in the map layer, not in the driver |
| Time offset | Compare scan timestamps against the telemetry clock; keep residual under 20 ms |

The transform and the wheel calibration (`wheel_radius_m`, `ticks_per_rev`,
`wheelbase_m`) must be recorded together; a replay with wrong wheel geometry
looks like a SLAM bug.

## 9. Recording for offline SLAM

A recording carries scans, odometry, the calibration block and the health
counters on one monotonic clock. The format is decided: JSONL, one record per
line, written by `xbot-record`; shape, volume and replay rules are in
[`navigation.md`](navigation.md). The service writes a run when
`mission.toml [recording] enabled = true`, and every file carries the odometry
inputs as well as the scans.

## 10. Bench acceptance (N1)

The parsing cost is measurable before the sensor is plugged in:
`cargo run -p xbot-lidar --release --example soak -- 30` folds thirty seconds of
synthetic stream (300 revolutions, 2.5 MB) through the production parser and
builder at the wire rate, exits non-zero if a turn is lost or a counter moves,
and prints the CPU time one second of the stream costs. On a development host
that is 0.4 ms, 0.04 % of one core; the Zero 2 W figure is the one that answers
"under 5 % of one core" and belongs in the acceptance record.

1. **Laptop, robot unpowered.** Raw capture shows 47-byte frames, 1800 frames/s,
   clean CRC, 2160 points per revolution at 10 Hz. Stop here if it does not.
2. **Pi alone** (no Pico, no motors). Thirty-minute soak: zero CRC errors, zero
   missed revolutions, hot-plug recovers, the LiDAR tile reads `SCANNING` with
   full coverage, load under 5 % of one core.
3. **Robot, motors off.** Same soak with the mission service running: the tile
   stays `SCANNING` and no mission-link counter moves.
4. **Motors spinning, wheels lifted.** CRC errors must not grow; check XR1 RSSI
   and link faults with the LiDAR spinning.
5. Record the measured supply current and add it to the power budget.

Only after these steps does `/scan` feed a map. Every powered step follows
[`safety.md`](safety.md): wheels lifted, the pack disconnect within reach,
explicit approval.

## 11. Open items

- Supply current is not documented; measure it (N1) and confirm the 2 A branch
  fuse still covers Pi peak plus LiDAR.
- The adapter's USB connector type must be matched with the correct OTG cable
  when the hardware arrives.
- Motor control on the assembled CP2102-only adapter: pin 2 is not driven over
  USB, so the LiDAR spins at internal 10 Hz whenever powered. External control
  needs a 3.3 V PWM source on pin 2 (candidate: Pi GPIO12/PWM0 through
  100–220 Ω, with 10 kΩ to GND); the trigger frequency and stop/run duty must
  be measured on the bench because the vendor documents conflict.
- The udev match is the generic CP2102 VID/PID pair (`10c4:ea60`); it becomes a
  serial-number match if a second CP2102 ever shares the Pi.
