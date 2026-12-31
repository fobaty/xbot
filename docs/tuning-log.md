# Bench tuning log

This is the history of balance and drive-speed tuning and the quick
resynchronisation checklist for a mismatch between `robot.toml`, the flashed
Pico image, the running mission service and the active `TUNE` gains.
`robot.toml` remains the only owner of numeric values; this file records why
they have their current values and which experiments were tried and rejected.

Any new gain change, firmware build/flash, mission deploy or powered drive run
still needs explicit operator approval. Keep wheels lifted and the pack
disconnect within reach for bench work.

## Fixed working point (2026-12-22)

| Setting | Value |
|---|---|
| `tilt_kp` | `0.012` |
| `tilt_ki` | `0.07` |
| `tilt_kd` | `0.0006` |
| `speed_kp` | `0.01` |
| `speed_ki` | `0.0` |
| `speed_kd` | `0.0` |
| `drive_speed_limit_rpm` | `60.0` |
| `drive_tilt_limit_deg` | `10.0` |
| `standstill_speed_scale` | `0.4` (outer speed-loop gain fraction at centred throttle, added 2026-12-26) |
| `standstill_speed_blend_throttle` | `0.6` (smoothstep back to full drive gain, added 2026-12-26) |
| `speed_limit` | `0.5` |
| `arm_tilt_limit_deg` | `10.0` |
| `pitch_trim_deg` | `0.81` (coarse manual baseline; persistent RAM trim changes only through an explicit `HOME_CMD` capture or restore in the current tree; the ephemeral HOLD offset is never folded in) |
| ToF movement gate | enabled (`[tof] enabled = true`, `stop_mm = 400`, `clear_mm = 600`, masked rows 6-7) |

The six gains, the 60 rpm speed limit, the 10° arm window and the coarse home
baseline are baked into the Pico image; the mission service embeds the same six
gains and `drive_speed_limit_rpm` from `robot.toml`. No runtime `TUNE` override
is needed. The arm window was raised from 5.0° to 10.0° on 2026-12-26 so the
operator can arm from a larger lean; rebuild and flash the Pico image to pick
up the new gate. The image verified on 2026-12-22 for the previous 5.0° point was
`firmware/pico2w/fw/target/thumbv8m.main-none-eabihf/release/xbot-fw`,
sha256 `f32f51260b17f26f1555df5576ccc9fdfdbb76bb5e551e9c205436d14f41854e`,
flashed over SWD with write and verify success. Later firmware commits
changed the image and auto-home was reworked on 2026-12-24. The current flashed
image has sha256
`57be82179433d4045e602c80a4c0ee24fac8f5df55ca89b60a4617599e373d6a`, was
flashed and verified over SWD on 2026-12-27, and includes the forward-pull fix,
the forward ToF movement gate, the equilibrium-hold sections below and the
quiet-confirmed hold-fold refinement that replaces repeated raw-pitch
recaptures. The previous image (`92c6bba2…`, flashed 2026-12-27) captured raw
pitch after one quiet hold window with a 0.8 s centred wait, a 2 s window, a
2 rpm hold deadband and a repeat after motion or a 0.10° hold offset with a
4 s cooldown; recordings from mission `0.1.78` on 2026-12-27 showed those
repeated 2 s recaptures were phase-biased and pulled the robot, and the
replacement image removes that automatic recapture. The 2 s explicit auto
capture still exists for a `HOME_CMD` mode 1 request with the 10 rpm mean-speed
gate. The earlier low-correction 3.0° guard described in the older capture
history below no longer applies. The current tree on `main` goes further than
the flashed `57be8217…` image: it removes that quiet-confirmed hold fold and
implements explicit `HOLD`, the post-arbitration ramp limiter and P7
`HOLD_STATUS` telemetry (`motion.md` §4.4). That tree is unit-tested only and
has not been flashed or powered-verified; until it is flashed, the old image
still performs the fold behavior described in the history below.
The mission service live on the robot is version `0.1.79` (confirmed by
`/api/state` after the 2026-12-27 deploy to `pi@xbot.local`, binary sha256
`dff5dc5315b4c18bc11f2515cfe81a17a473dc138f82edfdfe5f4d698ad1f5a8`) with
`limits.driveSpeedLimitRpm = 60.0`, `limits.commandTimeoutMs = 250`,
`tuning.tofGateEnabled = true`,
`control.degradedSpeedFraction = 0.25` and the observe-only runtime counters
(`diagnostics.runtime`) reporting host telemetry/tick gaps and relocalize
timing.

Bench result after fixing this point: the operator reports stable driving on
smooth linoleum/laminate. In the capture with these gains, full-stick forward
held 0.276 ± 0.019 m/s with wheels at ±2.2 rpm and 0.05° high-frequency pitch
residual, while reverse sway dropped well below the earlier tuned point. A
gentle ~1.15 Hz standstill sway (pitch roughly ±5–7°) remains; there is still
headroom to investigate more speed/power, but no higher limit has been tried or
approved yet.

## Persistence across power loss, Pi reboot and Pico flash (2026-12-22)

| State | Owner and storage | Survives | Notes |
|---|---|---|---|
| Gains, limits, `arm_tilt_limit_deg = 10.0`, `[tof] enabled = true`, baseline `pitch_trim_deg = 0.81`, HOLD/ramp thresholds | `robot.toml`, compiled into the Pico image at build time | Pico reset, power loss, SWD flash, Pi reboot | Rebuild and flash the image from the committed tree; the current flashed 2026-12-27 image (`57be8217…`) bakes `arm_tilt_limit_deg = 10.0`, the enabled forward ToF gate and the old quiet-confirmed hold-fold auto-home refinement. The unflashed current tree removes the fold and adds explicit `HOLD`, `SetpointRamp` and `HOLD_STATUS`; reflash is required to pick those up. |
| Per-session home trim | Pico RAM only; changed only by an explicit `HOME_CMD` capture or baseline restore in the current tree | Does not persist across Pico reset/power loss by design; survives disarm/rearm in RAM | After a reboot the effective trim is the `0.81` baseline. In the current tree the ephemeral HOLD offset is never folded into the trim; persistent trim changes happen only through explicit `HOME_CMD` (verified captures on older builds: `−0.75°`, `−0.20°`, `+0.29°`). The flashed `57be8217…` image still auto-folds until reflashed. |
| Zero-command HOLD offset | Pico RAM only, owned by `HoldController` in the balance task; explicit HOLD after centered applied setpoint settle, 1.5 s speed window, 0.5 rpm deadband, `0.02°/rpm-s`, at most `0.4°`/window, bounded by `hold_limit_deg = 3.0°` | Does not persist; freezes on command/capture/stale feedback; resets with rollback count when `BALANCE` ends, trim changes, tilt fault or disarm; bound is sticky until reset | Offset is never folded into trim; reported with flags, offset, limit and cumulative rollback count in `HOLD_STATUS` (`0x12`), `/api/state` `holdStatus`, recorded motion JSONL and `xbot-metrics`; also mirrored in MOTION offset 42. Code and unit tests exist in the current tree; the flashed `57be8217…` image still uses the older `EquilibriumHold` fold behavior. Powered checks on 2026-12-24 converged a post-drive stand to `+1.0 rpm` mean; the new HOLD/ramp behavior still needs a wheels-lifted check and powered 50 Hz recording. |
| BNO055 calibration profile | Last 4 KiB Pico flash sector `0x103FF000..0x10400000`, CRC-8; `memory.x` caps the image at 4092 KiB | Pico reset, power loss, SWD/ELF image flash, Pi reboot | Current live state reports `profileSaved = true`. The SWD writer erases only sectors covered by the image, so a reflash does not touch the profile. A whole-chip erase or a mechanical change needs recalibration. |
| Mission service | `/usr/local/bin/xbot-mission` (source and deployed `0.1.79`), `/etc/xbot/mission.toml`, systemd unit `xbot-mission.service` (`enabled`, `Restart=always`) | Pi reboot, power loss, reflash of the Pico | `server.version = 0.1.79`, `driveSpeedLimitRpm = 60.0`, `commandTimeoutMs = 250`, `tofGateEnabled = true` and `degradedSpeedFraction = 0.25` were confirmed from `/api/state` after the 2026-12-27 deploy to `pi@xbot.local` (binary sha256 `dff5dc53…`, service active, link open, `IDLE`). |
| Dashboard/ToF overlay settings | `/var/lib/xbot/ui-settings.json` (systemd `StateDirectory=xbot`) | Pi reboot, power loss, mission deploy | Current file: `enabled=true`, `floorFilter=false`, `flip180=false`, `x=0`, `y=21.5`, `scaleX=scaleY=100`. |
| Runtime `TUNE` | Pico RAM only | Not persistent by design | Live `/api/state` confirmed `bench.tune = null`; no experiment depends on it. |

A Pico reset or power loss clears any runtime `TUNE` override and restores the
compiled values from `robot.toml`; the BNO055 profile restores from flash; the
compiled `0.81°` baseline returns and the ephemeral HOLD offset starts from zero
on the next arm. The mission Pi keeps its service configuration and
`/var/lib/xbot` state across a reboot; only `/tmp` is wiped (recording tools in
the checklist below must be copied again).

To verify after a reset, Pi reboot or reflash: check `systemctl is-enabled
xbot-mission` and `is-active`, read `/var/lib/xbot/ui-settings.json`, then read
`/api/state` and confirm `IDLE` disarmed, `home.baselineTrimDeg = 0.81`,
`imuCalibration.profileSaved = true`, `bench.tune = null`,
`limits.driveSpeedLimitRpm = 60.0` and ToF `present/fresh`. After the robot is
armed on the floor, `home.phase` should go `capturing → applied` and
`home.trimDeg` should update from `0.81`; `baselineTrimDeg` must stay `0.81`.

## Problems and rejected experiments

### Earlier control experiments (before 2026-12-22)

- The reference angle-loop gains failed because the mainboard runs `SPD_MODE`
  (a velocity-source plant). Stability requires `V * tilt_ki > g`, so `tilt_ki`
  must stay above about `0.05` per degree; the reference 0.0014 was far below
  that and every armed hold fell.
- Large pitch-rate gains are destabilising on this plant: the reference 0.014
  and a later 0.004 limit-cycled the chassis at ~6 Hz and shook the battery
  mount off. A value around 0.001 was later used to damp the residual ~1.6 Hz
  sway.
- `tilt_kp = 0.016` was an unvalidated bench test and made residual sway worse;
  it was rolled back to 0.012.
- The outer speed loop is P-only (`speed_kp = 0.01`, `speed_ki = 0`,
  `speed_kd = 0`). The integral wound up while the tether held the robot and
  released a surge when the stick centred; the 19–21.12 experiments with
  speed gain/cap changes (including `speed_kp = 0.015` at 60 rpm, which made
  the outer loop hunt at full speed), standstill/carpet integrals, slew
  limiting and speed-error clamping were all rolled back after persistent
  jerking.
- The ToF gate was disabled for those earlier bench runs (`[tof] enabled =
  false`); it is enabled in the current working point above.

### 40 rpm cap and the move to 60 rpm (2026-12-22)

The 40 rpm cap held only about 0.15–0.20 m/s at full stick against floor drag.
`drive_speed_limit_rpm` was raised to 60 in `robot.toml`, the mission version
was bumped `0.1.48` → `0.1.49` and redeployed so the UI limit matched, and the
Pico was rebuilt and flashed. The first 60 rpm drive reached about 49–55 rpm
forward (0.42–0.47 m/s) and 24–35 rpm reverse (0.21–0.30 m/s), with only mild
residual fine jitter reported.

A matched-speed control run with runtime `TUNE` `tiltKp 0.012, tiltKi 0.06,
tiltKd 0.0005, speedKp 0.01, speedKi 0, speedKd 0` isolated the remaining
problem:

- about 24 rpm forward was relatively smooth;
- about 14 rpm forward showed a clear ~5.5 Hz pitch/speed oscillation
  (pitch −1.1…+1.6°, speed 0.056…0.203 m/s, wheels ±4 rpm);
- full-stick reverse on that floor reached only about 14 rpm and lurched at
  ~1.3 Hz and ~5.9 Hz (pitch −9.9…+2.4°, speed crossing through zero), unlike
  the earlier reverse segment — likely a different surface/drag condition.

### Gain trials on 2026-12-22

All trials used the 60 rpm image and were applied and recorded through bench
`TUNE` before being fixed:

| Trial | Change | Result | Verdict |
|---|---|---|---|
| 1 | `tiltKd` `0.0005` → `0.00025` (with `tiltKi 0.06`) | Chassis swung like a pendulum at ~1.6 Hz even at zero throttle: pitch ±15–20° (peak ±20.8°), speed ±0.6 m/s, wheels ±40 rpm | Rejected; restored `tiltKd 0.0005`. Damping below ~0.0005 is unstable |
| 2 | `tiltKi` `0.06` → `0.07` (with `tiltKd 0.0005`) | Low-speed ~5.5 Hz chatter reduced and steady forward cleaner (pitch 2.55 ± 0.46°, speed 0.277 ± 0.027 m/s), but slow ~1.1–1.7 Hz sway grew: idle pitch −4.6…+5.4°, reverse pitch −13.4…+4.2° | Kept `tiltKi 0.07`; needed more damping |
| 3 | `tiltKd` `0.0005` → `0.0006` (with `tiltKi 0.07`) | Reverse pitch spread −2.83 ± 3.44° → −4.01 ± 1.01°, 1.5 Hz band 2.60° → 0.47°, speed scatter 0.123 → 0.075 m/s; forward full stick 2.52 ± 0.31° / 0.276 ± 0.019 m/s, wheels ±2.2 rpm, 0.05° high-frequency residual; gentle ~1.15 Hz standstill sway remains | Fixed in `robot.toml`, flashed and verified |

### Home trim after a power cycle (2026-12-22)

After a power disconnect the BNO055 profile restored from Pico flash but the
operator saw renewed jerks and weak thrust. The runtime `TUNE` override was
already absent and the compiled gains matched the working point; the difference
was the RAM-only home trim. With the old restored profile, auto home produced
negative trims (`−0.30°`, `−2.86°`, `−0.87°`) against the compiled `0.0°`
baseline. A fresh BNO055 accelerometer+gyro calibration (live `3/3`) followed by
manual home on the reassembled chassis measured `+4.93°`; the earlier negative
captures belonged to the old profile. After the robot was disassembled and
reassembled, the saved BNO055 profile was cleared via SWD, the pack was power
cycled, and the sensor was recalibrated live to `accel/gyro 3/3`. Manual home
at equilibrium then measured `+0.81°`; repeated captures that still held the
chassis by hand varied with stance, so only a still capture at the balance
point is trusted. `pitch_trim_deg` was written to `robot.toml` as `0.81`, the
Pico was rebuilt and flashed over SWD, and `/api/state` reports
`home.trimDeg ≈ 0.81°`, `home.baselineTrimDeg ≈ 0.81°`, `bench.tune = null`,
`IDLE` disarmed, and the newly calibrated IMU profile saved. ToF overlay
settings are persisted on the Pi in `/var/lib/xbot/ui-settings.json`; the
earlier loss was from browser-local storage before mission `0.1.49`/`2e7cb79`.

A later reverse-stick test with the fixed `0.81°` baseline and auto-home
disabled still pulled forward: reverse throttle averaged `+0.04 m/s` forward
speed (up to `+0.63 m/s`), confirming that one hand-held manual capture is not
a substitute for per-session equilibrium. Auto-home after ARM was therefore
restored with a 3.0° sample-spread guard, and `arm_tilt_limit_deg` was raised
from `3.0` to `5.0` so a small stance or stale-home error can arm and recover.
The image above was rebuilt and flashed; `/api/state` after reset reports
`IDLE` disarmed, `home.trimDeg = home.baselineTrimDeg = 0.81°`, IMU live
`gyro 3/3`/`accel 3/3` with profile saved, ToF `present`/`fresh`, and no active
fault.

The first 50 Hz ride capture on the restored auto-home image (~118 s, 5920
snapshots) recorded an auto capture that applied `trimDeg = -0.75°` against
the `0.81°` baseline. Reverse throttle now moved backward: mean pitch `-3.24°`,
forward speed `-0.128 m/s` (range `-0.445..+0.609`), mean forward wheel speed
`-14.8 rpm`. Forward throttle averaged `+0.273 m/s` at `+2.38°` and `+31.6 rpm`.
Zero throttle still had a small forward bias: mean `+0.048 m/s`, `+5.6 rpm`
with pitch `-0.69°`, and occasional recovery swings remain, but the earlier
large forward pull under reverse is gone. The operator reported the chassis no
longer jerks or shakes and only drifts slightly forward. The capture is kept at
`.opencode-tmp/xbot-state-record.jsonl`.

### Command timeout trial (2026-12-24)

After the replacement Pi was restored from the old SD card, driving was
compared against the good 2026-12-22 capture (mission `0.1.50`). Two captures
at 50 Hz showed that the direct cause of the new jerks was browser tick jitter
crossing the mission service's 100 ms `command_timeout_ms`, not a gain or
trim change:

| Metric during armed capture | Good 2026-12-22 | 2026-12-24 before trial |
|---|---|---|
| Armed duration | 92.2 s | 39.5 s |
| Tick gaps >100 ms (all / active throttle) | 24.1 / 8.5 per minute | 68.3 / 53.1 per minute |
| Largest tick gap | 300 ms | 400 ms |
| Auto-home trim | -0.75° | -0.83° / -1.21° (one capture rejected) |
| BNO055 `gyro`/`accel` | 3/3, `profileRestored = false` | 3/1, `profileRestored = true` |

Every gap over 100 ms made the mission send a zero setpoint for one control
period and then restore throttle on the next tick. The gains and limits were
unchanged; the Pico streams SETPOINT to the mainboard every balance cycle, so
the mainboard's fixed 100 ms timeout was never involved.

Trial: raise `robot.toml` `command_timeout_ms` from 100 to 250 ms, keeping it
below `console_arm_timeout_ms = 300` and `mission_authority_window_ms = 600`.
`command_timeout_ms` also bounds Pico sensor, console and radio freshness, so
both targets were rebuilt from the current tree and deployed/flashed together.
Mission version bumped `0.1.55` -> `0.1.56`; the Pico ELF sha256 is
`9da9ccc3fd2b66f9afb595286b5305b6d742bd80a9e89d63970691c60ea4a60f` (wrote and
verified over SWD; includes the later ToF sleep, clippy and charger-interlock
removal commits). `docs/protocol.md` now states that the mainboard's fixed
100 ms timeout is independent of `robot.toml` `command_timeout_ms`.

Post-flash state verified: `IDLE` disarmed with no authority,
`server.version = 0.1.56`, `commandTimeoutMs = 250`,
`driveSpeedLimitRpm = 60.0`, baseline/trim `0.81°`, `bench.tune = null`, ToF
present/fresh, no active fault. The BNO055 reports live `gyro/accel 3/3` with
`profileSaved = true`, `profileRestored = false` after the flash, matching the
good-run live-calibration state.

First powered capture after the trial (54.2 s armed, forward throttle only;
`.opencode-tmp/xbot-state-record-20261224-timeout250.jsonl`): setpoint zeroing
from tick gaps over the timeout dropped from 54.6 to 7.7 per minute (the good
2026-12-22 run had 11.7 per minute), with no active fault, CRC stable at 89 and
`mainboardLinkLost = 0`. Wi-Fi jitter remained high (77.5 gaps >100 ms per
minute, 9 gaps >250 ms, maximum 500 ms), so 300-500 ms spikes can still zero
one control period. Auto-home trim was `-0.88°`. The operator reported it
"maybe better" and noted a possible room slope toward the north; full-stick
forward averaged only 0.198 m/s at 22-24 rpm, 0.57 A and +3.53° pitch against
0.287 m/s, 32 rpm, 0.11 A and +2.66° in the good run, consistent with added
uphill drag rather than a gain regression. Do not retune gains from this
sloped run; compare north versus south on the same floor first.

Directional follow-up (86.6 s capture,
`.opencode-tmp/xbot-state-record-20261224-timeout250-b.jsonl`) confirmed the
slope. A zero-throttle armed stand in the hard direction drifted backward at
-0.037 m/s (8.3 s, auto-home `-0.19°`). After turning the robot around, full
forward throttle (0.9) averaged 0.332 m/s at 39 rpm and +1.67° pitch against
0.198 m/s, 23 rpm and +3.53° in the north capture, at about the same 0.57 A;
zero throttle before the drive drifted +0.016 m/s. The north/uphill direction
was therefore fighting gravity while the opposite direction ran downhill, not
a control regression. The second session's auto-home was rejected for too few
low-correction samples, so it drove with the `-0.19°` trim from the first
stand; no fault was active. Tick gaps >100 ms stayed frequent (93.8 per minute
during the 21.1 s drive) but only two exceeded 250 ms (maximum 280 ms), causing
one setpoint zeroing. Keep `command_timeout_ms = 250` as the current trial
setting; still do not retune gains from either slope direction.

## Resynchronisation and recovery

Use this when the robot behaves as if gains changed after a reboot, after a
firmware flash, after a mission deploy or when the UI limit disagrees with
`robot.toml`. Work in `IDLE`, disarmed, with no console/radio/mission authority;
never reflash or deploy while armed.

1. **Read the live state.** On the Pi, log in to the mission API and inspect
   `telemetry.stateName`, `control.armed`, `bench.tune`,
   `limits.driveSpeedLimitRpm`, `server.version`, `detail.crcFailureCount`,
   `detail.imuTimeoutCount` and `detail.lastFault`:

   ```sh
   ssh pi@172.20.10.2 'sudo -n python3 - <<"PY"
   import http.cookiejar, json, re, ssl, urllib.request
   cfg = open("/etc/xbot/mission.toml").read()
   pw = re.search(r"(?m)^password\s*=\s*\"([^\"]*)\"", cfg).group(1)
   op = urllib.request.build_opener(
       urllib.request.HTTPSHandler(context=ssl._create_unverified_context()),
       urllib.request.HTTPCookieProcessor(http.cookiejar.CookieJar()))
   op.open(urllib.request.Request("https://127.0.0.1/api/login",
       data=json.dumps({"password": pw}).encode(), method="POST",
       headers={"Content-Type": "application/json"}), timeout=5)
   s = json.load(op.open("https://127.0.0.1/api/state", timeout=5))
   t, c, d = s["telemetry"], s["control"], s["detail"]
   print(t["stateName"], "armed", c["armed"], "tune", s.get("bench", {}).get("tune"))
   print("limit", s["limits"]["driveSpeedLimitRpm"], "version", s["server"]["version"])
   print("crc", d.get("crcFailureCount"), "imuTimeout", d.get("imuTimeoutCount"),
         "lastFault", d.get("lastFault"))
   PY'
   ```

   Expected for the fixed working point: `IDLE`, `armed False`, `bench.tune`
   empty, limit `60.0`, version `0.1.57`, `commandTimeoutMs = 250`,
   `home.baselineTrimDeg = 0.81`,
   `imuCalibration.profileSaved = true`, and no active fault.

2. **Runtime `TUNE` drifted from the compiled image.** A Pico reboot clears any
   runtime override; a runtime override can also be left from an experiment.
   Either clear it back to the compiled image:

   ```sh
   # POST /api/bench/tune/off with the session cookie (three BENCH_TUNE_CMD off frames)
   ```

   or apply the fixed six gains again through the bench card / authenticated
   `POST /api/bench/tune` with:

   ```json
   {"tiltKp":0.012,"tiltKi":0.07,"tiltKd":0.0006,"speedKp":0.01,"speedKi":0.0,"speedKd":0.0}
   ```

   The robot must be `IDLE`, disarmed, with no active authority; re-read
   `/api/state` afterwards and only arm after the shown `bench.tune` matches the
   intended set. Remember that a Pico reset (including the reboot after
   flashing) drops this runtime override and returns to the compiled gains.

3. **Mission limit/version out of sync.** `app/xbot-mission/build.rs` embeds
   `robot.toml` values such as `drive_speed_limit_rpm`, so any change there
   needs both a version bump in `app/xbot-mission/Cargo.toml` and a redeploy:

   ```sh
   ./deploy/mission/build.sh
   ./deploy/mission/update.sh --no-build pi@172.20.10.2
   ```

   Confirm `server.version` in `/api/state` and the service is active. Do not
   push or deploy without explicit approval.

4. **Pico image out of sync.** Confirm `robot.toml` values, rebuild the release
   image and check that the generated `robot_config.rs` carries the same
   `tilt_*`/`speed_*` gains and `drive_speed_limit_rpm`:

   ```sh
   cargo test --manifest-path firmware/pico2w/fw/codec/Cargo.toml
   cargo build --manifest-path firmware/pico2w/fw/Cargo.toml \
     --target thumbv8m.main-none-eabihf --release -p xbot-fw
   shasum -a 256 firmware/pico2w/fw/target/thumbv8m.main-none-eabihf/release/xbot-fw
   ```

   Transfer the ELF to the Pi and flash it over SWD with the persistent script
   at `/home/pi/flash-pico.sh` (repo copy `deploy/swd/flash-pico.sh`):

   ```sh
   scp firmware/pico2w/fw/target/thumbv8m.main-none-eabihf/release/xbot-fw \
     pi@172.20.10.2:/tmp/xbot-fw.elf
   ssh pi@172.20.10.2 'sudo -n /home/pi/flash-pico.sh /tmp/xbot-fw.elf'
   ```

   Wait for OpenOCD `wrote ...` and `verified ...`, then re-read `/api/state`
   and confirm `limits.driveSpeedLimitRpm`, `bench.tune` and disarmed `IDLE`.

5. **Recording tools after a Pi reboot.** `/tmp` is wiped on reboot, so
   `/tmp/xbot-fw*.elf` and the 50 Hz state recorder disappear. Copy the image
   and the recorder again before the next run; the mission API and persistent
   `/home/pi/flash-pico.sh` survive. The recorder source is
   `deploy/mission/record_state.py`:

   ```sh
   scp deploy/mission/record_state.py pi@172.20.10.2:/tmp/record_state.py
   ssh -o ServerAliveInterval=15 -o ServerAliveCountMax=4 pi@172.20.10.2 \
     'sudo -n python3 /tmp/record_state.py'
   # finish the run with:
   ssh pi@172.20.10.2 "sudo -n pkill -TERM -f '^python3 /tmp/record_state.py$'"
   scp pi@172.20.10.2:/tmp/xbot-state-record.jsonl ./.opencode-tmp/xbot-state-record.jsonl
   ```

   The recorder writes `/tmp/xbot-state-record.jsonl` at 50 Hz for up to
   20 minutes and is overwritten on each start.

6. **After any change**, update `robot.toml` (the numeric owner), this log with
   the trial/result/hash, and `docs/getting-started.md` when the documented
   working point or bench record changes. Keep all work on `main`; do not
   commit, push or deploy without explicit approval.

### Auto-home calibration rework (2026-12-24)

The 2026-12-24 captures showed why the fixed one-shot capture was unreliable.
The old auto mode started as soon as `arm_settle_ms` ended (0.3 s after ARM)
regardless of throttle and kept only samples where the wheel command was below
5 % and pitch rate below 8 °/s in a fixed 3 s window. Those samples are the moments the balance loop crosses zero during its
normal standstill sway, not a stationary chassis: in the
`timeout250-b` first stand (3.45–6.53 s) pitch ranged -4.93..+3.25°, wheel speed
reached ±25 rpm, and the selected mean was `-0.19°` while the mean raw pitch
over the whole window was `-0.40°`; a later 5 s span after the same trim
averaged `+0.26°` raw and still drifted at about -3.6 rpm. In the 2026-12-22
reference capture the first post-ARM 4 s window averaged +30 rpm and would have
been rejected as motion, while a later zero-throttle 4 s window averaged
-1.22° with 0.33° spread. Standstill sway itself is ±2–3° pitch with
±10–12 rpm wheel swings and pitch rates of tens of degrees per second, so
per-sample rate/speed gates cannot collect a contiguous 4 s window; the gates
belong at the window level.

That build replaces the sampling rule: auto capture waits
for centre sticks (`|throttle|, |steer| <= 0.05`) for 1.5 s after
`arm_settle_ms`, averages every fresh attitude over a continuous 4 s window,
and rejects the window for fewer than 200 samples, pitch standard deviation
above 4.0°, or mean wheel speed above 10 rpm. A stick deflection aborts the
window. That first build allowed up to three attempts per armed session and at
most one applied trim. The mean raw pitch over the whole window is the new trim,
which cancels the standstill speed bias instead of capturing a transient; unit
tests cover the window average, spread/speed rejection, sample floor and
timeout.

The reworked Pico image was built with sha256
`738e31447aeec1fec979a5b74cd2e184b2e9e0bb65dc9fad78c8cf0ab390a269`, flashed
over SWD with write and verify success, and reset into `IDLE` with `armed =
false`, no console/radio/mission authority, `bench.tune = null`,
`limits.driveSpeedLimitRpm = 60.0`, `limits.commandTimeoutMs = 250`,
`home.trimDeg = home.baselineTrimDeg = 0.81`, no active fault,
`imuTimeout = 0`, and BNO055 live `gyro/accel 3/3` with `profileSaved = true`
and `profileRestored = false`. The mission service was
initially reported at `0.1.56`; the later powered recording reported
`server.version = 0.1.57`, so the display-label change was live during that run.

### Auto-home rework powered capture and equilibrium hold (2026-12-24)

The reworked image was recorded for 177.7 s from `/api/state` at 50 Hz
(`.opencode-tmp/xbot-state-record-20261224-autohome-rework.jsonl`, mission
`0.1.57`). Two armed sessions were captured with no reverse request. The first
session started with the compiled trim `+0.81°`:

- An auto attempt before the recording started was rejected by the quiet gate
  at `40463 ms` mission uptime; the request in flight at the start of the
  recording was aborted at 2.31 s when throttle reached `-0.23`.
- The next attempt started at 7.22 s and was aborted at 9.06 s when steer
  reached `+0.09`. The three-attempt session budget was then exhausted even
  though a `15.2 s` centred stand remained at 28.43–43.65 s with mean speed
  `-0.2 rpm` (raw pitch mean `+0.75°`, relative `-0.06°`). The operator
  reported a slight forward pull in this session; at 0–2 s the zero-throttle
  speed averaged about `+14 rpm` with relative pitch `-1.38°`.
- In `IDLE`, manual capture set trim to `-0.12°` from the held stance. The
  second session armed at 69.87 s; auto capture ran 71.69–75.69 s and applied
  `-0.40°` (raw mean `-0.40°`, std `0.58°`, mean speed `+3.8 rpm`). For about
  the first 1.3 s of that window the held chassis read a constant raw
  `-0.12°` with zero speed; the mean therefore mixed the held stance with the
  subsequent sway.
- Forward drive with throttle about `+0.95` was stable: 86–89 s averaged
  `52.9 rpm` at relative pitch `+0.82°`, and 93–98 s averaged `32.2 rpm` at
  `+2.55°`. A late zero-throttle stand at 101–103.5 s still showed about
  `+2.1 rpm` with trim `-0.40°`; the operator reported that forward drive was
  good and there was still a slight forward pull at zero command. This matched
  the expected P-only speed-loop residual (`speed_rpm ≈ -10 * relative_pitch`
  in the recorded stand windows).

The following build (`0cdf19d`) adds two changes:

- Auto-home counts three attempts per continuous centred-stick hold and resets
  that budget on a stick deflection, so command-aborted captures no longer burn
  the whole session's attempts. One applied trim per armed session remains.
  The balance task also now guards auto-home requests to `BALANCE`; the
  previous rework could queue one in `IDLE` and emit `auto home needs BALANCE`
  at startup.
- `EquilibriumHold` in `xbot-core::calibration` runs a bounded zero-command
  trim offset while balancing with centred sticks and fresh IMU/feedback. It
  averages wheel speed over a 4 s window, ignores drift below `2 rpm`, moves
  the offset by `-0.01°/rpm-s` (at most `0.2°` per window, bounded to `±3°`
  from the home trim), pauses the window while keeping the offset on any
  command/capture/stale feedback, and resets when `BALANCE` ends or the home
  trim changes. The offset is applied only to the controller angle, never to
  the stored home trim or tilt guard, and does not restore `speed_ki`. Unit
  tests cover the window average, deadband, step bound, clamp and reset.

The image was built with sha256
`62489b5837499233612f873a9962ae68054a75da3f593956decddca2bb6c800b`, flashed
over SWD with write and verify success, and reset into `IDLE` with trim
`+0.81°`, no active fault and mission `0.1.57` live.

### Equilibrium hold powered verification (2026-12-24)

A 239.6 s 50 Hz `/api/state` recording
(`.opencode-tmp/xbot-state-record-20261224-hold.jsonl`) covered one armed
session with `0cdf19d`. ARM was accepted at 47.19 s with trim `+0.81°`; after
`arm_settle_ms` and 1.5 s centred the auto capture started at 49.0 s and applied
`-0.20°` at 53.0 s. The capture window averaged raw pitch `-0.20°` with `1.4°`
spread and `+9.2 rpm` mean wheel speed (inside the 10 rpm gate; the robot crept
slowly forward during the window). The follow-up 24 s centred stand at 54–78 s
held a mean speed of `-0.7 rpm` and mean relative pitch `+0.08°`, which the
operator confirmed as standing well in place; the equilibrium hold stayed
inside its deadband with its offset at zero.

During commanded drive with trim `-0.20°` the P-only speed loop settled at:

| segment | throttle | mean speed | mean relative pitch | `57 - 10*pitch` |
| --- | --- | --- | --- | --- |
| forward 79.3–88.6 s | +0.94 | +19.7 rpm | +3.54° | 21.6 rpm |
| forward 94.4–101.5 s | +0.94 | +14.6 rpm | +4.32° | 13.8 rpm |
| reverse 102.8–104.5 s | -0.93 | -43.4 rpm | -2.11° | -35.9 rpm |

The operator reported that forward drive felt heavy and reverse normal. The
recorded forward pitch and speed satisfy the configured P-only relation
(`speed ≈ target - 10 rpm/deg * tilt`): the directional floor slope needed
about +4° of leaning to sustain forward motion, and the proportional speed loop
sacrificed about 40 rpm of its 57 rpm target to hold that lean; reverse only
needed near-zero lean and reached about -57 rpm. The trim was applied (it
shifted zero-command equilibrium by 1.01° from the compiled baseline and made
the standstill centred), but trim cannot remove slope-dependent P-droop and
gains were deliberately left unchanged. The auto-capture retry path was not
exercised in this session because the first capture applied; it remains
covered by unit tests. A 4.5 s late zero-command stand after the reverse run
showed a new local equilibrium at `-5.7 rpm` with `+0.99°` relative pitch; the
first 4 s hold window started moving the ephemeral offset by `+0.2°` just
before disarm, so a longer post-drive stand is still needed to verify the
closed-loop convergence on a slope change.

### Equilibrium hold second powered check (2026-12-24)

A 113.6 s 50 Hz recording
(`.opencode-tmp/xbot-state-record-20261224-hold2.jsonl`) was taken without a
Pico reboot, so the RAM trim started at `-0.20°` from the previous session.
After ARM at 27.95 s the first post-settle centred hold started auto capture at
29.8 s and applied `+0.29°` at 33.8 s; the capture window averaged `+0.29°`
raw pitch with `2.9°` spread and near-zero mean speed, and the robot stood at
the new floor spot. The first zero-command stand after capture (33.8–37.8 s)
averaged `+2.01 rpm`, just over the hold deadband, so the ephemeral hold offset
moved to `-0.08°`.

During the following drive the trim stayed `+0.29°` (home-relative pitch zero at
rest) and the directional slope contribution reversed from the previous run:

- forward at throttle about `+0.95` reached `+44..+47 rpm` with relative pitch
  `+1.4..+1.6°` (settled near the 57 rpm target minus `10 rpm/deg * tilt`);
- reverse at throttle about `-0.95` reached only `-24 rpm` with relative pitch
  `-3.5°`, again matching the P-only droop on the opposite slope direction.

The final zero-command stand (88.7–103.1 s, 14.5 s) verified the equilibrium
hold in closed loop: the first 4 s window averaged `+0.43 rpm` (inside the
deadband), the second averaged `-2.40 rpm` and moved the offset to about
`+0.02°`, and the remaining 96.7–103.1 s held `+1.0 rpm` mean at `-0.01°`
relative pitch with `9.3 rpm` sway std. The offset stayed paused (not reset)
through the commanded segments and reset on disarm. This confirms that trim
calibration is applied during drive while the heavy/light direction follows the
floor slope, not a calibration failure; the auto-capture abort/retry path
remains covered by unit tests only.

### Mapping drive profile raised (2026-12-26)

| Setting | Previous | Current |
|---|---|---|
| `max_throttle` | `0.35` | `0.70` |
| `max_steer` | `0.30` | `0.45` |
| `max_rate_per_s` | `0.6` | `1.2` |
| `max_accel_per_s2` | `1.2` | `2.4` |
| `max_jerk_per_s3` | `6.0` | `10.0` |

A mapping pass on the floor moved briefly and then stalled in both directions
with the earlier `0.35` throttle cap, which limited the wheels to about 21 rpm
of the 60 rpm drive limit, below the static-friction breakaway on that floor.
The raised caps keep the jerk-limited ramp and the Pico balance/speed/tilt
guards unchanged. Explicit STOP, DISARM and stale heartbeats still pass through
immediately; ordinary release and reduction follow the mission-side ramp added
below. The profile still needs a wheels-lifted check followed by a short floor
run before a full mapping pass.

### Manual drive smoothing restored on the mission side (2026-12-26)

The operator reported that smoothness disappeared when releasing the stick or
changing drive direction. Firmware commit `deaba65` (2026-12-22) had removed
setpoint slew limiting and speed-error clamping to restore the fixed working
point, but the mission service only ramped setpoints while a mapping session
was active. On the web/keyboard path, releasing the stick wrote zero directly
and a forward-to-right change wrote the new stick value directly, so the Pico
speed loop saw steps.

The fix is mission-side only; no firmware, balance gain or safety limit
changed. `DriveSmoother` now shapes every manual web/keyboard throttle and
steer setpoint. Throttle uses a third-order (position, rate, acceleration)
state-feedback approach limited by the new `[drive]` caps in `robot.toml`:
`max_rate_per_s = 2.4`, `max_accel_per_s2 = 4.8`, `max_jerk_per_s3 = 20.0`.
Active mapping sessions keep the raised `[mapping]` caps. Normal release,
reduction and reversal ramp through the profile; STOP, DISARM, sleep, lease
expiry, link loss, stale heartbeat and navigation takeover reset to zero
immediately. Navigation following and the console/RC paths do not pass through
this filter. Unit tests cover cap compliance, monotonic release/reversal,
stale/non-finite inputs and immediate resets.

After the first deploy the operator confirmed throttle smoothness had returned
but reported that turns were hard to make small: the third-order steering ramp
took over a second to build and carried a long tail after release, so a short
nudge kept rotating. Steering now uses a finite-time linear slew at
`[drive] steer_rate_per_s = 4.0` (full stick in 0.25 s), matching the removed
firmware `setpoint_slew_per_s = 4.0` response; throttle keeps the third-order
ramp. Hardware validation of the final behavior is still needed: a
wheels-lifted check and a short powered 50 Hz recording should confirm the
smoothness monitor is clean before a floor run.

### Semi-managed degraded control instead of cutting authority (2026-12-26)

A live control drop in the 16:33 recording came from a ~2.11 s browser-to-Pi
tick stall: the last accepted tick was at `16:33:02.847`, the page warned
`web link degraded` at `00:33:03.496Z`, and the old `600 ms + 1500 ms` lease
deadline released mission authority at `00:33:04.957Z`. Pico telemetry and
balance stayed continuous (~50 Hz, max gap 32 ms) throughout. The operator
rejected cutting control on that kind of transient stall. An earlier bounded
zero-thrust grace was therefore replaced rather than tuned.

After the first accepted tick, a browser tick gap past
`[time] command_timeout_ms` (250 ms) now enters semi-managed degraded mode
instead of zeroing or releasing mission authority. The service keeps sending
arm-flagged SETPOINT frames at `[mission] control_period_ms`, holds the last
accepted manual or navigation command at
`[mission] degraded_speed_fraction = 0.25`, and slews that scale with
`MANUAL_DRIVE_MAX_RATE_PER_S` so entry and recovery do not step. Navigation
keeps proposing and is scaled in the same way. The Pico forward ToF gate stays
active: a fresh masked zone at or below `stop_mm = 400` removes forward
throttle while reverse and steering remain available, and stale or missing
frames open the gate. The service waits for ticks to resume, then exits
degraded mode on the next accepted tick and ramps speed back to full without a
centred-stick latch or virtual-stick release. The page reports the degraded
state, cause, tick gap, reduced speed and current ToF gate status, and logs the
entry and restored events. Explicit STOP/DISARM, sleep, stale telemetry, link
loss, Pico authority loss and the startup ARM deadline before any first tick
still release authority; the startup deadline remains `max(600, 2400) = 2400
ms`. The Pico wire format and its own authority window are unchanged. Unit
tests cover degraded entry, held reduced speed, navigation scaling, ramp
recovery, no neutral latch, long-gap authority retention and explicit release,
and the web script passes the syntax check.

Deployment and bench result (2026-12-26): the Pico was rebuilt with
`[tof] enabled = true` (image sha256
`a32e9a455e39ccec4678e8633fec3b0d7080b6b7b57410c4b97ab1d531aabeaa`, flashed
and verified over SWD) and `xbot-mission` was redeployed as `0.1.74`; live
`/api/state` reported `server.version = 0.1.74`, `tofGateEnabled = true`,
`degradedSpeedFraction = 0.25`, `commandTimeoutMs = 250` and
`driveSpeedLimitRpm = 60.0`. On the operator's floor run the link dropped and
recovered repeatedly and the operator reported the drive was better. The
mission journal recorded 55 degraded entries and 54 restored events with arm
authority retained through every stall: tick gaps up to 1185 ms (907 ms in
degraded), 733 ms (442 ms) and 783 ms (510 ms), plus a 292 ms navigation-stall
degraded entry that kept the goal engaged; the last degraded entry ended with
an explicit STOP rather than a restore. Explicit STOP and DISARM still released
authority immediately. The ToF gate was enabled and ToF telemetry was
present/fresh; no obstacle stop was logged during this session. One ARM attempt
expired the 2400 ms startup lease
because the first tick arrived at 2421 ms, which is the designed bound before
any command exists and remains a candidate for a larger acknowledgement window
if late first ticks recur after ARM.


### Standstill oscillation root cause and gain schedule (2026-12-26)

Five recent 50 Hz motion recordings in `.opencode-tmp/runs/` isolated the
strong centred-stick jerk to the Pico balance loop, not the mission-side drive
ramp: with sticks centred the mission setpoint is zero, yet pure zero-command
windows showed pitch standard deviation 1.7-4.3°, peak excursions of roughly
±5-8.5°, wheel speed standard deviation 7.5-15 rpm and a dominant component at
1.0-1.8 Hz. The offline analyzers reported `monitor.balance_hold` pitch RMS
3.23° (peak 7.23°) and `monitor.oscillation` at 1.2 Hz, 3.43° RMS, 14.18°
peak-to-peak. During commanded drive at 0.6-0.9 throttle the same recordings
held pitch within a few tenths of a degree, so the drive ramp was not the
source and the full-gain drive response did not need to change.

Spectral analysis of 24 standstill windows (N = 256, 50 Hz) found high coherence
around 1.0-1.5 Hz with speed-to-lean gain near `drive_tilt_limit_deg *
speed_kp = 0.1 deg/rpm`, placing the outer speed-loop feedback near the
positive real axis at the ~1.2 Hz crossover. A refined linear model
(`h = 0.06 m`, wheel plant `tau = 0.13 s`, `K = 380 rpm/unit`, 10 ms command
delay and 40 ms feedback delay) reproduced exponential growth at the current
gains and stayed unstable for measured-speed low-pass time constants of
0.05-0.6 s. Lowering `speed_kp` to 0.005-0.006 (effective gain 0.05-0.06) gave
margin across the fitted parameter variants, while lowering only `speed_kp`
globally would halve full-stick launch lean or require doubling
`drive_speed_limit_rpm`; raising `drive_tilt_limit_deg` while lowering
`speed_kp` leaves the loop gain unchanged and does not stabilise it.

The implemented fix schedules the outer speed-loop output by commanded
throttle only, never by measured speed. At centre the loop is scaled to
`standstill_speed_scale = 0.4`, giving effective `0.04 deg/rpm` (stable in the
fitted model and well below the marginal range). A smoothstep over
`|throttle|` to `standstill_speed_blend_throttle = 0.6` restores the validated
gain before the 0.6-0.9 manual driving range and the 0.7 mapping cap, and the
mission-side ramp makes the release transition continuous. This is a compiled
Pico configuration change; the six-gain `TUNE` wire contract is unchanged and
`TUNE` keeps the compiled schedule. `robot.toml` remains the numeric owner;
unit tests cover the centre scale, half-blend midpoint, unchanged drive gain at
and above the threshold, reverse symmetry and invalid-configuration rejection.

The mission service version in this tree is `0.1.72` because the `robot.toml`
hash changed. On 2026-12-26 the service was cross-built, deployed to
`pi@xbot.local` and confirmed active at version `0.1.72`, limit `60.0`,
`IDLE`, disarmed, `bench.tune = null`. The Pico image was rebuilt from the
current tree (sha256
`b13cb0e4a460b295ae6ff8f054c8fdc41a642bc95aa9143a219c8d580f160568`), flashed
over SWD with write and verify success, and reset into `IDLE` disarmed with
baseline/trim `0.81°`, `profileSaved = true`, no active fault and no
imu timeout. A 33.6 s floor run followed; see the next section for the
standstill result and the remaining forward pull.


### Zero-command forward pull and auto-home/hold coordination (2026-12-26)

The first floor run after the standstill schedule (33.6 s, 1648 frames,
48.95 Hz, mission `0.1.72`, recording `motion-1798322209638.jsonl`) confirmed
the oscillation fix but exposed a remaining centered-stick forward pull. The
initial zero-command hold pitch RMS fell to `0.95°` (peak `3.06°`) from `3.23°`
(peak `7.23°`) and the old sustained ~1.2 Hz limit cycle did not return, but
measured speed rose from 0 to `+34 rpm` over ~10 s at zero throttle with pitch
about `-1.2°` and reference `-1.5°`. The 40 % standstill speed loop leaves the
P-only outer loop with `0.04 deg/rpm`; against this run's floor and trim error
that produced roughly `25 rpm` of creep per degree of effective trim error.

The original equilibrium hold could not keep up with that creep: its 4 s window
and `0.01°/rpm-s` gain moved the offset by at most `0.2°` per window, while
auto-home started its 4 s capture after only a 1.5 s centred-and-settled wait.
The first auto capture (`1.81-5.86 s`) averaged about `20-25 rpm` and was
rejected by the 10 rpm mean-speed gate; the second hold ran `5.79-7.31 s`, and
the next capture started around `7.31 s` but was aborted when the operator began
reversing at about `9.8 s`. `holdOffsetDeg` remained `0.0°` and `holdActive`
never lasted a complete capture-free window, so the hold and auto-home
deadlocked each other.

This tree makes the hold responsive enough to remove the creep before
auto-home captures and couples the two: the hold window is 1.5 s, its gain is
`0.02°/rpm-s` with at most `0.4°` per window (offset bound remains `±3°`), and
auto-home now requires two consecutive completed hold windows inside the 2 rpm
deadband before requesting its 4 s capture. Against the measured ~25 rpm/deg
droop the per-window loop gain is about 0.75; the hold still pauses on any
command, capture or stale feedback and resets on `BALANCE` exit or trim change.
When the capture applies, the recorded raw pitch already reflects the held
standstill, so resetting the ephemeral offset leaves the same effective trim in
the session home trim. `EquilibriumHold` tracks the completed-window quiet
sequence for this gate, and unit tests cover the new window, step, deadband
sequence and pause reset. All host and firmware quality gates pass and the
Pico release image was flashed and verified over SWD on 2026-12-26.

Bench validation after the flash (two lifted-wheel 50 Hz recordings on the same
day, then a short floor run inside the second recording):

- `motion-1798324397601.jsonl` (17.5 s, 853 frames, 48.8 Hz): the hold removed
  the zero-command creep, offset converging to `-1.27°` and zero-command mean
  speed resting at `+5.1 rpm` with pitch RMS `1.29°` (peak `3.56°`). Auto-home
  still rejected its capture at 16.9 s (`standstill was not quiet enough`)
  because the operator started moving before two quiet windows completed.
- `motion-1798324432059.jsonl` (45.1 s, 2199 frames, 48.7 Hz): the hold
  converged to `+0.42°` with zero-command speeds near zero, auto-home captured
  on the quiet standstill and applied `trimDeg = -0.36°` at 30.75 s, and the
  post-capture zero-command mean speed stayed at `-0.6 rpm` (hold offset only
  `±0.5°`, ending near zero). The operator then drove forward/reverse at up to
  full stick and disarmed cleanly at 45.1 s; live `/api/state` showed
  `phase = applied`, `reject = 0` and calm standstill pitch. The first floor
  run after the earlier standstill fix is the recording analyzed above.

Other findings from the same recording, not changed here: reverse throttle
`-0.87` reached only `-11.2 rpm` against `-52 rpm` commanded on the floor slope,
six abrupt mission setpoint steps peaked at `12.1/s`, one 605 ms web-link
degradation recovered inside the 1.5 s grace, and the Pico fault counters showed
`crc_failure +60` and `mainboard_link_lost +1` near 16.2 s despite
`feedbackFresh = 100%`.

### Arm lean gate raised to 10° (2026-12-26)

The operator asked to arm from a larger lean after `WARNING: ARM refused: tilt
limit exceeded`; the gate was `arm_tilt_limit_deg = 5.0` since `e3f39ad`.
`robot.toml` now sets `arm_tilt_limit_deg = 10.0` (still below the global
`tilt_limit_deg = 30.0` cutoff) so the balance loop can recover from a larger
starting lean. The mission version was bumped to `0.1.73` because the
`robot.toml` hash changed. Both targets were rebuilt and deployed to
`pi@xbot.local` on 2026-12-26: the Pico image (sha256
`948f810dacea7b8b28b4f76a64091070f59ed574bd26d88b2d820b3dcddfc33e`) was
written and verified over SWD, and the mission service was replaced and
restarted. `/api/state` afterwards reported `IDLE`, disarmed, `bench.tune =
null`, `server.version = 0.1.73`, `armTiltLimitDeg = 10.0`,
`driveSpeedLimitRpm = 60.0`, `home.baselineTrimDeg = 0.81`,
`imuCalibration.profileSaved = true`, no active fault and no IMU timeout.

### Mission stall isolation and runtime diagnostics (2026-12-27)

Recording showed recurring ~1.3 s mission-runtime stalls that made telemetry
look stale and released the mission arm at 09:59:48. The root cause was the
synchronous global relocalization sweep running inline on a Tokio worker during
weak-pose navigation. `MapLocalizer` now shares its distance field so a sweep
can run as one off-thread `spawn_blocking` job; an existing anchor skips the
sweep entirely, and stale or replaced-map results are discarded. The serial
link and 50 Hz writer moved to a dedicated runtime with separate read/write
tasks, and camera event work binds to the main runtime. The Live diagnostics
snapshot now carries observe-only runtime counters (host telemetry/control-tick
gaps, host stalls, relocalize attempts and last/max sweep duration) and the
latest arm release classified as `host_stall`, `link_pico` or another cause;
the same timing suffix is appended to telemetry-stale release events.

Mission `0.1.76` was cross-built and deployed to `pi@xbot.local` on
2026-12-27 (binary sha256
`f07a1a4cea9d61df6352e9136b8b27f3be6d24d50ed258e048d094baefb62415`,
service active, link open and telemetry fresh). Live `/api/state` confirmed
`IDLE`, no authority, `server.version = 0.1.76`, `diagnostics.runtime`
populated and no active fault. No Pico or STM32 firmware change was needed:
the only `robot.toml` addition is the host-only navigation `match_rms_m` key.

### Navigation tick race fixed (2026-12-27)

The navigation run at 14:06 engaged a route and then stayed in degraded mode
at 25% speed until DISARM. The motion trace showed throttle held at 0.090-0.096
for 132 s with only local jitter. The page kept sending manual payload ticks
until `/api/nav/goal` returned; a tick that reached the service after route
ownership was granted got `409 NavigationActive`, which the old tick handler
treated as a fatal control error and stopped all ticks. `/api/state` therefore
saw a stalled tick channel and held the navigation command at the degraded
fraction. Mission `0.1.77` keeps the heartbeat alive and switches the next
tick to the navigation payload on that refusal, and synchronises `navEngaged`
from the ARM snapshot before the first tick. Cross-built and deployed to
`pi@xbot.local` on 2026-12-27 (binary sha256
`23c6cdb7ea73f18d6ff717dde682e97e60c301e50d1023bf2185e416713c7d96`,
service active, link open, `IDLE`, no authority, `server.version = 0.1.77`).
No Pico or STM32 change and no `robot.toml` change.

### Navigation stall and repeatable auto-home (2026-12-27)

The navigation trace `motion-1798410908052.jsonl` showed the robot move only at
the start at `~0.38` throttle, then stall after repeated browser tick gaps
entered degraded mode. The 25% scale dropped the navigation throttle to
`~0.096`, and the pure-pursuit follower's 0.25 heading and 0.2 approach floors
still allowed a crawl. When the robot stopped, the P-only outer speed loop could
not break static floor friction and restart at the lowered lean reference;
recovered throttle `~0.38` merely rocked the wheels in place for ~150 s.
Mapping history also showed `0.35/0.30` stalling where `0.70/0.45` drove.

This tree addresses both causes without changing the Pico balance gains:

- Navigation now cruises at `drive_mps = 0.36` (~0.70 throttle, the validated
  mapping drive cap) with a `min_drive_mps = 0.30` floor below the follower's
  heading/approach slowdown; `turn_mps = 0.25` doubles the weak in-place turn.
- Mission `0.1.78` keeps autonomous navigation at full follower speed during a
  browser tick stall because the navigation pump still produces fresh
  setpoints; only a stale held manual command is scaled by
  `[mission] degraded_speed_fraction`. The degraded log event names the
  navigation exemption, and the state tests assert full speed for navigation on
  a tick gap.
- Auto-home shortens the centred wait to 0.8 s and the capture window to 2 s
  (100-sample minimum), captures after one quiet hold window, and schedules a
  fresh capture after commanded motion stops or the hold offset reaches 0.10°,
  with a 4 s cooldown after an applied capture so capture noise cannot thrash
  the trim. The pure `AutoHomeGate` owns the per-session retry budget, pending
  capture and stale-baseline rules so motion, aborts, rejections and hold folds
  are unit-tested in `xbot-core`. The hold still pauses during commands and
  captures; a successful capture resets it to zero.

Host workspace fmt/check/test/clippy, the firmware core tests, the `thumbv8m.main-none-eabihf`
release build and clippy were run before deployment. Mission `0.1.78` was
cross-built and deployed to `pi@172.20.10.2`; `/api/state` confirmed
`server.version = 0.1.78`, navigation ready and no degraded/engaged route. The
Pico image (`92c6bba2…`) was flashed over SWD on 2026-12-27 with write and
verify success; after reset `/api/state` showed Pico telemetry fresh (age 7 ms),
`IDLE`, no authority, `home.trimDeg = home.baselineTrimDeg = 0.81`,
`imuCalibration.profileSaved = true` and `profileRestored = true`. The
navigation changes and reworked auto-home are **not yet powered-verified**;
that run still requires operator approval and wheels-lifted/bench precautions.

### Auto-home recapture bias and quiet-confirmed hold fold (2026-12-27 follow-up)

Two 50 Hz motion recordings on the flashed `0.1.78` image (`92c6bba2…`) showed
why auto-home still left a forward pull despite applying trims. In
`motion-1798422360065.jsonl` an auto capture at `646.7–648.6 s` averaged the raw
pitch over its 2 s window and set `trim = -0.59°`; the standstill pitch sway at
~1 Hz makes a 2 s window mean phase-biased by roughly 0.2–0.4° depending on
where the window starts. The post-capture stand then held a mean forward speed
near `-1.2 rpm` with `holdOffsetDeg = 0` for 5.7 s because the 2 rpm hold
deadband treated that creep as quiet, and later reached `+2.0 rpm` mean before a
single hold step. In `motion-1798422198049.jsonl` a second capture at
`519.4–521.4 s` averaged relative pitch `-0.435°` and moved the trim from
`-0.77°` to `-1.20°` while the frozen hold offset was `-0.22°`; the next stand
settled around `-4.2 rpm` with trim and offset decoupled. The capture gate also
accepted up to 10 rpm mean speed over the window and the hold only acted when
the 1.5 s window mean exceeded 2 rpm, so a small wrong trim could persist and
compound through repeated 4 s-cooldown recaptures.

This tree fixes the mechanism without changing the balance gains or the
standstill speed schedule:

- Remove the automatic raw-pitch recapture after ARM, commanded motion and
  hold-offset build-up, and remove `AutoHomeGate`; an auto capture remains an
  explicit `HOME_CMD` request while balancing (`2 s` window, 100-sample minimum,
  `4.0°` spread and `10 rpm` mean-speed guards, aborted by stick deflection).
- Lower the equilibrium-hold deadband from `2 rpm` to `0.5 rpm` so a visible
  slow creep is corrected rather than ignored. The `1.5 s` window, `0.02°/rpm-s`
  gain, `0.4°` per-window step and `±3°` bound are unchanged.
- When the accumulated hold offset reaches `0.20°` and the latest completed
  window confirms mean speed inside the deadband, fold it neutrally into the
  RAM home trim (`trim += offset`, clear the offset) and record phase `applied`,
  mode `auto`. The effective trim and controller angle `pitch - trim - offset`
  are unchanged by the fold; `speed_ki` stays zero. Sub-threshold corrections
  remain ephemeral, so only a significant quiet-confirmed drift rewrites the
  trim. `HomeCalibration::record_hold_fold`, `EquilibriumHold::fold_ready` and
  `RuntimeState::fold_home_trim` own the status, evidence and range checks.

Regression tests cover the tighter deadband, threshold-plus-quiet fold gating,
neutral fold arithmetic, zero-mean sway never requesting a fold, and status
updates not disturbing a running capture. Host workspace quality gates pass.
The firmware image (`57be8217…`) was flashed and verified over SWD on 2026-12-27;
after the reset `/api/state` showed Pico telemetry fresh, `IDLE`, link open,
`home.trimDeg = home.baselineTrimDeg = 0.81` (the previous live trim was `−1.08°`
from the replaced recapture policy), `imuCalibration.ready = true`,
`profileSaved = true` and `link open`. Mission `0.1.79` was cross-built and
deployed to `pi@xbot.local` the same day (binary sha256 `dff5dc53…`, service
active, `server.version = 0.1.79`, link open, `IDLE`, no authority); the
uncommitted mapping/live-tracking work is included in this deployment. The
follow-up is **not yet powered-verified**; a balance run still requires
operator approval and wheels-lifted/bench precautions.


### Explicit HOLD, Pico ramp limiter and HOLD_STATUS telemetry (2026-12-30, code only)

The unflashed current tree implements P2/D18 and P7 in code without changing
balance gains, `robot.toml` hard limits or arming authority:

- `HoldController` replaces `EquilibriumHold`: explicit `HOLD` enters after the
  applied post-ramp setpoint stays inside `hold_command_deadband` for
  `hold_settle_ms` in `BALANCE` after arm settle, with no capture and fresh IMU
  and mainboard feedback. Adaptation uses the existing 1.5 s window, 0.5 rpm
  deadband, `0.02°/rpm-s` gain, `0.4°` per-window step and `3.0°` bound.
  Commands/captures/stale feedback freeze the offset; leaving `BALANCE`, trim
  changes, tilt fault or disarm reset it and increment the cumulative rollback
  counter when it was non-zero; the bound is sticky and reported until reset.
  The offset is never folded into RAM trim. Persistent trim changes happen only
  through explicit `HOME_CMD`.
- `SetpointRamp` runs after arbitration for mission/navigation, console and
  radio using `[control] setpoint_ramp_throttle_per_s = 2.4` and
  `setpoint_ramp_steer_per_s = 4.0`. Missing/stale authority, `STOP`/`DISARM`,
  tilt cutoff and leaving `BALANCE` reset the ramp and zero immediately; the
  forward ToF gate snaps the forward throttle axis while steering stays ramped
  and reverse stays available.
- `HOLD_STATUS` (`0x12`, 10 bytes) is emitted at 50 Hz beside `MOTION` with
  active/frozen/at-bound flags, state, offset, configured limit and rollback
  count; strict validation rejects contradictory flags and out-of-limit or
  outside-`BALANCE` values. `xbot-mission` decodes it, exposes `holdStatus` in
  `/api/state`, shows it in the motion recording card and writes an optional
  `holdStatus` snapshot on each motion JSONL frame. `xbot-metrics` validates
  and reports status/frozen/at-bound samples, limit and maximum rollback count.
- Unit tests cover the HOLD state machine, bound/rollback/freeze behavior,
  ramp transitions and payload golden/rejection vectors. Host workspace gates,
  firmware tests/clippy and the `thumbv8m.main-none-eabihf` build are run for
  this change; no flash, deploy or powered run was done. A wheels-lifted check
  and powered 50 Hz before/after recording with the jitter statement remain
  required before this behavior is treated as bench-verified.
