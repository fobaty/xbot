# Safety model

This file owns the state machine, watchdog chain and fault taxonomy. Numeric
limits are owned by `robot.toml`; pin and cable facts by `docs/wiring.md`;
control bytes by `docs/protocol.md`.

## State machine

```
BOOT → SELF_TEST → IDLE → BALANCE → DAMPING → FAULT → SHUTDOWN
                                          ↘ E_STOP (latched)
```

| State | Entry condition | Exit condition |
|---|---|---|
| `BOOT` | Power applied | Clock, ADC and links initialised |
| `SELF_TEST` | `BOOT` complete | All self-tests pass → `IDLE`; failure → `FAULT` |
| `IDLE` | `SELF_TEST` passed, disarmed | Console, radio or mission arm request, gains present, healthy links → `BALANCE` |
| `BALANCE` | Arm request accepted | Disarm → `IDLE`; tilt cutoff → `DAMPING`; fault → `FAULT` |
| `DAMPING` | Tilt cutoff | Tilt back in range → `BALANCE`; timeout → `FAULT` |
| `FAULT` | Any latched fault or E-stop | Fault cleared and explicit recovery → `IDLE` |
| `SHUTDOWN` | Commanded shutdown | Power removed |
| `E_STOP` | Latched E-stop event | Latched; cleared only by explicit reset |

The state machine reserves a latched `E_STOP` state, but no kill switch is
fitted or wired on the current build, so the event has no hardware source.
Removing power means disconnecting the pack. Tilt cutoff overrides every
setpoint source.

Before any authority can arm, the same measured self-check runs for the
console, radio and mission paths: the BNO055 gyro must be at level 3 and the
accelerometer must be either live at level 3 or supplied by the verified flash
profile restored at boot (live accelerometer level below 3); the home-relative
pitch rate must be inside `[control] arm_still_rate_deg_s` (so setting the
chassis down or pushing it is refused); IMU and mainboard data must be fresh;
and the tilt must be inside `arm_tilt_limit_deg`. A refusal reports the specific
rejection code (8 for excessive lean, 12 for incomplete IMU calibration, 13 for
chassis motion) and
leaves the robot disarmed. The 22-byte BNO055 calibration profile is stored in
the last 4 KiB sector of Pico flash, checked by readback when restored at boot,
and ignored when missing, corrupt or non-matching so the sensor calibrates
again. A verified restored profile supplies the accelerometer backing while
the gyro reaches level 3 and the live accelerometer stays below 3; once live
accelerometer and gyro both reach level 3, the firmware compares the active
profile with the flash record, keeps the restored fallback when they match, and
writes only changed offsets over the record while clearing the fallback. A new
profile is also written to flash when live accelerometer and gyro are both
ready and no verified profile was restored. SWD image flashes preserve the
sector because `memory.x` keeps the firmware below it; only a whole-chip erase
or a mechanical change requires recalibration.

## Arming authorities

Arming needs the `[control]` gains to be present; without them the firmware
creates no balance controller and refuses every arm request. The values in
`robot.toml` are the reference cascade expressed per degree and per rpm, and they
are a starting point to tune, not a measurement for this chassis. Arming also
needs a home pitch: the firmware subtracts it from every IMU pitch, so "home"
reads zero and the tilt guard measures lean from vertical rather than from a
mounting offset. The boot value comes from `[control] pitch_trim_deg`; the web
`Calibrate manual home` in the `Settings → IMU calibration (BNO055)` card can
replace it in RAM until reboot. That card shows the compiled baseline and the
deviation of a RAM capture, and `Restore robot.toml trim` drops the capture in
`IDLE` without a reboot. Without either source the console answers
`REJECTED: equilibrium pitch is not recorded`.

Manual capture requires `IDLE` and no bench motor demand. An explicitly
requested auto capture requires `BALANCE` and averages every fresh attitude
over a continuous 2 s window; fewer than 100 samples, a pitch standard deviation
above 4.0°, or a mean wheel speed magnitude above 10 rpm is a rejection, and a
stick deflection aborts the window. Routine auto-home refinement does not run a
raw-pitch recapture after ARM or motion, and the HOLD offset is never folded
into the RAM trim; persistent trim changes happen only through an explicit
`HOME_CMD` capture or baseline restore. Instead, the Pico balance task owns an
explicit `HOLD` condition with an ephemeral bounded offset. After the arm
settle, centred applied throttle and steer for `[control] hold_settle_ms` with
fresh IMU and mainboard feedback enter HOLD; a full `hold_window_ms` with
`hold_min_samples` and mean speed above `hold_speed_deadband_rpm` moves the
offset with `hold_gain_deg_per_rpm_s`, clamped to `hold_max_step_deg` per
window and bounded by `hold_limit_deg` (robot.toml currently 0.5 rpm,
0.02°/rpm-s, 0.4°, ±3°). A command, capture or stale feedback freezes the
window and keeps the offset; leaving `BALANCE`, changing the home trim, a tilt
fault or disarm resets the offset to zero and increments the cumulative
rollback counter when it was non-zero. Reaching the bound freezes the offset,
reports it in `HOLD_STATUS` until reset and logs a warning; it never extends or
rewrites the trim. Neither capture mode overrides the tilt limit, and an arm,
disarm, tilt cutoff, E-stop or watchdog event cancels a capture in progress.

Gains alone do not make an arm safe. The loop's sign comes from three bench
checks in `docs/getting-started.md` §9 — the pitch sign, the wheel command
direction and the measured speed sign — and a wrong sign turns the controller
into positive feedback. Do those checks before the first armed run.

- **Console** — `ARM` over USB. Accepted only in `IDLE`, with `OPERATOR ON`,
  fresh IMU and mainboard data, a calibrated BNO055, a still chassis (pitch
  rate inside `[control] arm_still_rate_deg_s`), and a tilt inside
  `arm_tilt_limit_deg`. It is a
  deadman: the console repeats `ARM` at 10 Hz and the firmware disarms after
  `console_arm_timeout_ms` without one. `DISARM`, `OPERATOR OFF`, a USB
  disconnect, a critical fault or `E_STOP` stop it immediately.
- **Radio (optional)** — the transmitter arms with its own switch edge;
  an idle transmitter does not cancel a console session. An arm edge is accepted
  only with the right stick centred on both axes, so arming never adds a speed
  or turn step; a refused edge needs the
  switch lowered and raised again. A link loss drops radio authority, zeroes its
  setpoints and keeps the robot balancing; when frames return, the switch must be
  released and raised again before radio input can command. A switch held high
  through the gap cannot re-arm the robot.
- **Mission computer (web)** — the Raspberry Pi service asks for mission
  authority with flag bit 0 on each SETPOINT frame. The Pico applies exactly the
  same gains, home, fresh-sensor and tilt gate as the console, and additionally
  refuses while the radio or the console already holds authority. The web login
  plus the explicit ARM click is the consent evidence. Arming is a deadman twice
  over: the browser refreshes the service lease while the page is visible, and
  the service sends a new arm-flagged frame every control period; the Pico
  expires mission authority after `mission_authority_window_ms` without one.
  The first tick after ARM gets the arm-acknowledgement window so `/api/arm`
  response latency cannot consume the startup deadline before the page starts
  ticking; after that every accepted tick refreshes the service lease, but the
  lease no longer releases authority on a tick gap. A browser tick gap past
  `[time] command_timeout_ms` enters semi-managed degraded mode instead: the
  service keeps sending arm-flagged SETPOINT frames every control period,
  holds the last accepted manual command at
  `[mission] degraded_speed_fraction` with the drive-rate slew, and leaves the
  Pico forward ToF gate active, while the page reports the degraded state, its
  cause, tick gap, reduced speed and ToF gate status. An engaged navigation
  route keeps its fresh autonomous follower setpoints at their normal speed
  because the task, not the stalled page, refreshes them. A returning tick ends
  degraded mode immediately and ramps a held manual command back to full; the
  page does not need to release its virtual stick and no centred-stick latch is
  used. Web
  `STOP` zeroes every setpoint, clears the navigation route and latches manual
  and navigation commands until the next explicit ARM click. It keeps the
  arm-flagged zero setpoint stream alive so the Pico holds `BALANCE` instead of
  dropping the chassis. The service releases mission authority on an explicit
  `DISARM`, sleep, stale telemetry, mission-link or UART loss, Pico authority
  loss, or an expired startup deadline before the first tick. A service crash
  or UART loss also stops the arm-flagged stream, so the Pico expires mission
  authority on its own, and the Pico keeps balancing: cutting the bridges
  mid-balance makes the robot fall. Only an explicit `DISARM` (flag bit 1,
  console `DISARM`, or radio disarm) leaves `BALANCE` for `IDLE`. The service
  repeats the disarm bit as a short burst until telemetry confirms `IDLE`, so
  it stops a balancing robot without cancelling a console or radio session on
  every later frame.
- **Sleep (web)** — the night mode from the same page. It is accepted only while
  the chassis is disarmed and outside `BALANCE`/`DAMPING`; entry releases the
  mission lease and holds the indicator strip dark through every status code,
  including fault and link loss. While sleep is confirmed, the Pico refuses
  console, radio and mission arm requests with rejection code 11 and drops every
  setpoint. Raspberry Pi, Pico and the mission link stay awake, so the page can
  wake the robot; after a wake it is still disarmed and needs an explicit ARM.
  Sleep is RAM only (a Pico reboot wakes it) and never powers off the STM32
  mainboard, which keeps receiving disabled commands. It also parks the forward
  ToF by stopping ranging and driving `LPn` low while `VIN` stays on the 5 V
  branch; no fresh ToF frame arrives while asleep, so the gate opens on the
  usual stale timeout. Wake drives `LPn` high and re-runs the full microcode
  upload and 8x8 configuration before ranging resumes.

Automation and the application catalog are not an arming authority. A version 1
task may only log, wait and publish mission events; a definition that names a
motion, LED, audio or camera step is rejected. Any future motion capability is
allowed only inside an operator-held mission lease, with the same Pico gate,
operator takeover, STOP and pack-disconnect rules. The design and its review
gate are in [`apps.md`](apps.md) §11. A task fault releases its lease and never
leaves a stale setpoint.

Releasing the last authority drops every setpoint but keeps the state, so a
heartbeat gap removes thrust without removing stability. An explicit stop from
the console or the mission link still goes to `IDLE` when no other authority
holds the robot; a console `DISARM` must not cut a radio session, and vice
versa. A Pico fault or `E_STOP` always wins and clears every source.

A disarmed robot still reports telemetry, and `MOTOR` remains the only
open-loop way to energise the motors while disarmed. The web STOP is not an
emergency stop: it zeroes mission setpoints, clears the navigation route and
latches commands until the next ARM, while `DISARM` leaves `BALANCE` and the
pack disconnect remains the only emergency path.

## Post-arbitration ramp and HOLD safety boundary

Every setpoint that reaches the balance controller from mission/navigation,
console or radio passes through the Pico `SetpointRamp` linear slew limiter
(`[control] setpoint_ramp_throttle_per_s`, `setpoint_ramp_steer_per_s`). The
limiter only bounds normal transitions (start, stop, reversal, profile change);
it never widens a hard limit, adds authority or overrides a safety stop.
Missing or stale authority, `STOP`/`DISARM`, tilt cutoff and leaving `BALANCE`
reset the ramp and zero the command immediately. The forward ToF gate snaps
only the forward throttle axis to its clamped value while steering remains
ramped and reverse stays available. HOLD compensation is added only as a small
bounded pitch offset inside the balance controller, is frozen under command,
capture or stale feedback, is rolled back on exit/fault/trim change, and is
reported with its configured limit and rollback count in `HOLD_STATUS`; it
cannot arm, change gains, alter limits or write persistent trim.

## Forward obstacle assist

The forward ToF is an assist, not a safety-rated interlock. While a fresh frame
shows a masked zone at or below `[tof] stop_mm`, the balance task clamps the
forward component of the arbitrated setpoint to zero. Steering and reverse stay
available so the operator can escape, the bridges stay enabled and balancing is
never disabled. Forward motion returns only after every masked zone stays beyond
`clear_mm` for `release_hold_ms`. A forward block snaps the throttle axis
through the ramp limiter immediately while steering ramps normally and reverse
remains allowed.

Sensor loss cannot stop the robot: a missing or stale frame (older than
`[tof] stale_ms`) opens the gate, because losing the assist must not leave a
balancing robot without forward authority. The gate runs after arbitration and
before the controller, so it applies equally to console, radio and mission
authority and can never add motion, raise a limit or arm the robot. It is
enabled in `robot.toml`; setting `[tof] enabled = false` would keep the frame
in telemetry but turn the clamp off entirely. The bottom two grid rows are
masked by default because they see the floor; the mask lives in `[tof]
zone_mask` and is adjusted after bench measurement.

## Watchdog chain

1. The Pico watchdog starts on the first armed cycle and is fed only after a
   healthy balance step (period in `robot.toml`), a fresh BNO055 sample and a
   valid mainboard feedback frame in the same cycle. Outside `BALANCE` it stays
   fed: a started RP2350 watchdog cannot be stopped, and a normal disarm must
   not reset the board. `FAULT` already zeroes the command, so it is fed too.
2. STM32F103 has an independent serial timeout that zeroes the wheel command on missing
   commands, plus its own IWDG.
3. A missed feed drives `FAULT` and safe command zero; it does not retry
   silently.

## Motion indicator

The pixel on GP6 is a convenience display, not a safety indicator. It shows a
latched fault, a low pack, a lost mainboard link, measured motion, the armed-still
state and the disarmed state, in that priority order, and it is driven by its own
task outside the control path. Nothing it shows changes a state, a limit or an
arm decision, and its absence proves nothing: a dark or wrong pixel may mean a
disabled indicator, an unplugged strip or a failed data line. The Pico state and
the console state remain the authority.

Because the codes are learned patterns rather than measurements, their timings
(80/120 ms fault pulse, 2 s pack tick, 1 s link pulse) are fixed in
`xbot-core::indicator` and documented in `wiring.md`. Only the motion threshold,
blink period and brightness come from `[indicator]` in `robot.toml`.

## Pack gauge

The BQ34Z100-G1 on the mission computer's I2C1 bus is a monitor, not a safety
device. Its voltage, current, state of charge and flags never gate an arm
request or a setpoint, never raise or lower a limit, and never replace the BMS
or the Pico voltage thresholds in `robot.toml`. A missing, stale or failed gauge
leaves balance and mission control unaffected; only the header readout, Settings
card, history chart and journal energy totals lose their source. The gauge
details are in [`bq34z100.md`](bq34z100.md).

## Faults

Every fault carries a severity, a fault code and a monotonic timestamp.
Rejected frames increment a counter instead of emitting repeated log entries.
The latest code travels in every DETAIL frame (`0xFF` when none, values above 7
reserved), so the mission page and its archive can name the cause of a `FAULT`
state without the Pico console; the Pico's own ring keeps the earlier faults.

| Severity | Meaning | Example |
|---|---|---|
| `INFO` | Recoverable, no command change | Rejected frame counted |
| `WARN` | Degraded authority | Weak battery, stale mission frame |
| `CRITICAL` | Motor command must be zeroed | IMU timeout, mainboard link loss, tilt cutoff |
| `LATCHED` | Requires explicit recovery | E-stop, watchdog bite, self-test failure |

Fault codes are enumerated in `xbot-core` so both firmware and host tools use
the same set.

## Limits

All numeric limits — balance period, IMU rate, voltage thresholds, tilt range,
command timeouts, wheel speed, motor current, deadband and authority window —
are defined only in `robot.toml`. No firmware module may hard-code a copy. The
indicator code timings are patterns, not limits, so they stay fixed in
`xbot-core::indicator`.

## Bench rules

- No powered run without explicit approval.
- Wheels lifted and the pack disconnect within reach for every bench step.
- Console arming is the bench path. The radio arm switch and the web mission
  authority are equivalent paths: both need `[control]` gains, a home pitch
  (compiled or captured) and fresh sensors, and the page also needs the explicit
  ARM click. A captured home is RAM only and is lost on reboot, but the
  compiled `robot.toml` baseline returns and the ephemeral HOLD offset starts
  from zero each session and rolls back on exit or fault. Every run
  starts with `[control] speed_limit` well below full authority. Each session
  begins with `[control] arm_settle_ms` of zero wheel command, because the
  mainboard enables its bridges only while both commands are below 50 units.
- A console-armed run keeps USB attached for the heartbeat, so it must not add a
  second ground path: use a USB isolator or a battery-powered host with no
  charger connected.
- The open-loop `MOTOR` test is the only way the console or the mission web
  page energises the motors while disarmed. It runs only in `IDLE`, only with
  console `OPERATOR ON` or an authenticated mission session, holds for at most
  `motor_hold_ms` without a refresh, stops on `MOTOR OFF`/`OPERATOR
  OFF`/leaving `IDLE`/disconnect/link loss, and its demand is capped by
  `[bench] motor_speed_limit`. The mission page's hold control is a deadman:
  it releases on pointer loss, blur, hidden view or navigation away. `TUNE`
  only replaces the six balance gains for the next ARM and takes effect only
  in `IDLE`; it does not bypass any arm guard. Neither test feeds the balance
  controller while disarmed.
- Connect or disconnect the XR1 only with the robot powered down. Hot-plugging
  the receiver glitches the STM32 link: an observed plug with the robot armed
  produced a `mainboard_link_lost` gap, latched `FAULT` and dropped the SWD
  debug port until the next power cycle. Arming is refused in `FAULT` from every
  authority, not just the radio.
- Regeneration is expected when leaning back; keep regen current limited and
  start runs near the configured charge limit.
- Never introduce a second ground path through USB while powered.
- The Pico and the mission computer share one LM2596HVS 5 V output. It is not
  redundant: a Raspberry Pi load spike or brownout is also a Pico supply event,
  so keep the Pi's peak loads inside the measured budget and respect W1/W2 in
  [`plan.md`](plan.md).
