# Navigation: pose, odometry and recordings

This document owns the pose convention, the odometry model and the on-disk
recording format. Sensor facts are in [`lidar.md`](lidar.md); authority and the
supervisor are in [`safety.md`](safety.md).

The navigation engine never sees a serial port. It consumes a pose, a scan and a
goal and proposes a velocity; the mission service holds the operator lease and
the Pico arbitrates, so a lost Wi-Fi link stops autonomous motion without any
special code on the robot.

## 1. Frame and conventions

- Floor plane, `x` forward at start, `y` to the left, `yaw` counter-clockwise.
- `yaw = 0` means the robot faces `+x`. This matches the mirrored LiDAR scan:
  bin 0 is forward and bins grow counter-clockwise.
- Lengths are metres, angles are radians in code and degrees only at the wire
  and in the UI.
- Distances are positive forward for both wheels. The mainboard reports an
  accumulated hall position per wheel; if a wheel counts negative when pushed
  forward, the sign is corrected once, where the protocol is decoded, never in
  the pose math.

## 2. Odometry

`xbot-nav-core::Odometry` integrates wheel positions into a pose. Two modes:

| Mode | Distance | Heading | Used when |
|---|---|---|---|
| `drive(left, right)` | wheels | wheel difference | gyro missing or distrusted |
| `drive_with_yaw(left, right, yaw_delta)` | wheels | gyro | normal running |

The differential mode integrates the exact arc, so a step with a large turn and
a real distance lands on the circle the robot actually followed. The mixed mode
translates along the mean heading and takes the whole heading change from the
gyro: wheel slip cannot rotate the pose, and gyro bias cannot stretch the
distance.

`Odometry` takes no clock and no config file. The caller passes tick deltas and
the yaw delta of the same interval; the pose carries no timestamp of its own.
Bias and scale calibration of the gyro are bench numbers and stay outside this
type.

### Calibration values

`robot.toml` owns them:

| Key | Meaning | How it is measured |
|---|---|---|
| `[geometry] wheel_radius_m` | tyre radius under load | tape from the axle centre to the floor |
| `[geometry] ticks_per_rev` | hall counts per wheel revolution | lift the wheels, mark the tyre, turn it exactly 10 times by hand, divide the `pos_l`/`pos_r` delta by 10 |
| `[geometry] wheelbase_m` | distance between wheel contact patches | spin the robot through exactly one full turn, then `b = (Δr − Δl) · meters_per_tick / 2π`; a tape measure is the sanity check |

A straight 3 m run must then report `path_m ≈ 3.00 ± 0.03`; a full turn must end
within 2° of the start heading. Record both numbers in `robot.toml` before a run
is used to build a map.

## 3. Recording format

A run is one JSONL file: one record per line, appended, never rewritten. The
codec is `xbot-record`; the mission service is its only writer.

| Kind | Rate | Content |
|---|---|---|
| `meta` | once, first line | format version, creation time, scan config, odometry calibration (may be incomplete), source version |
| `scan` | 10 Hz | `stamp_ms`, lidar timestamp, frames, points, ranges and intensities |
| `odom` | 10 Hz (per DETAIL frame) | `stamp_ms`, accumulated `pos_l`/`pos_r`, `gyro_z_dps` |
| `health` | ~1 Hz | CRC, skipped, implausible, frames per second, revolutions, coverage |
| `event` | on change | arming, fault, replug |

Rules:

- Every line states `v`. A reader refuses a version it does not know instead of
  guessing at the fields.
- All `stamp_ms` come from one monotonic clock inside the mission service, the
  same one the scan builder stamps with. `meta.created_ms` is wall clock and is
  used only for file names.
- Odometry is recorded as raw inputs, not as a pose. Replay recomputes the pose
  with the same model, which is the point of keeping the calibration in the
  header.
- A torn last line is end of file: the writer may have died mid-line. A
  malformed line that ends with a newline is an error, not something to skip.

### Volume

A 720-bin revolution is about 5.7 kB of decimal JSON, so a live run costs about
57 kB/s, roughly 200 MB per hour including odometry. That is 2.5 times a packed
binary layout, and it buys grep-able files, a crash-safe tail and no dependency
on a container library. Packing the arrays into base64 halves the volume; it is
a deliberate later change, not a tuning knob.

## 4. Status

- `xbot-nav-core`: odometry only. Scan matching, occupancy grid, planning and
  the supervisor follow in N3 and N4.
- The mission service integrates DETAIL into a pose with the same model. Until
  `[geometry] ticks_per_rev` and `wheelbase_m` are measured the pose reports
  `calibrated: false` and stays at the origin; the raw wheel positions are still
  recorded.
- `[recording] enabled = true` writes one file per service start: `meta` first,
  then one `scan` per revolution, one `odom` per DETAIL frame, `health` about
  once per second and `event` on every operator-visible transition. A full queue
  drops records and counts them instead of stalling the LiDAR read loop.
- Still open for N2: the two bench measurements, the drift run on a known path
  and a replay tool that recomputes the pose from a file.
