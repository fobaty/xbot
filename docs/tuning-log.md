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
| `speed_limit` | `0.5` |
| ToF movement gate | disabled (`[tof] enabled = false`) |

The six gains and the 60 rpm speed limit are baked into the Pico image and the
mission service; no runtime `TUNE` override is needed. The verified image for
this working point is `firmware/pico2w/fw/target/thumbv8m.main-none-eabihf/release/xbot-fw`,
sha256 `1803386061480ae6139242468c88db4aadf632880d61e3d2dffffb2975dfa0bb`,
flashed over SWD with write and verify success. Mission service version is
`0.1.49` with `limits.driveSpeedLimitRpm = 60.0`.

Bench result after fixing this point: the operator reports stable driving on
smooth linoleum/laminate. In the capture with these gains, full-stick forward
held 0.276 ± 0.019 m/s with wheels at ±2.2 rpm and 0.05° high-frequency pitch
residual, while reverse sway dropped well below the earlier tuned point. A
gentle ~1.15 Hz standstill sway (pitch roughly ±5–7°) remains; there is still
headroom to investigate more speed/power, but no higher limit has been tried or
approved yet.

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
- The ToF gate is disabled for bench running (`[tof] enabled = false`).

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

   Expected for the fixed working point: `IDLE`, `armed False`, all six tune
   values equal to the table above, limit `60.0`, version `0.1.49`, and no
   active fault.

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
