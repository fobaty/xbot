# Motion profiles, hold and adaptive driving

This document owns the design and delivery plan for condition-dependent motion:
zero-command hold, smooth ramps, soft ToF braking, surface profiles, docking,
and bounded parameter adaptation. It does not own numbers or wire facts:
tunable values live in [`robot.toml`](../robot.toml), the state machine and
safety rules in [`safety.md`](safety.md), wire bytes in
[`protocol.md`](protocol.md), and pins and cables in
[`wiring.md`](wiring.md). Task status and milestones are tracked in
[`plan.md`](plan.md) section P.

Nothing in this document is implemented yet unless a status section or the plan
says otherwise. It is a design contract and an ordered backlog.

## 1. Starting point

The current chassis and control path set the constraints:

- The Pico 2 W is the only real-time and safety authority. It owns the balance
  cascade, arbitration, watchdogs and arm gates; the mission computer only
  proposes setpoints.
- The STM32F103 mainboard runs `SPD_MODE`, a velocity-source plant. The Pico
  commands wheel speed, not torque, so "more power" or "different motion" is a
  bounded change to speed targets, ramps, lean references and authority, never
  a direct motor-current command.
- The six balance gains are compiled into the Pico image from `robot.toml`.
  The only runtime gain override is the bench `TUNE` path, accepted in `IDLE`
  only. There is no per-surface gain set.
- The outer speed loop is P-only (`speed_ki = speed_kd = 0`) because an
  integrator wound up against a restraint and released as a surge. The working
  point drives on smooth linoleum/laminate, with a slow standstill sway and a
  measured zero-command creep (`+0.048 m/s`, `+5.6 rpm` in the 50 Hz ride
  capture recorded in `tuning-log.md`).
- The forward ToF gate is implemented in `xbot-core` and enabled in
  `robot.toml`, including during degraded web-link control. It only removes
  the forward component of the arbitrated setpoint with hysteresis; it does
  not brake progressively.
- The LiDAR navigation stack plans and follows at a single configured cruise
  speed and turns in place. Every refusal already becomes zero wheel speed.
- `xbot-sim` designs and checks the inverted-pendulum balance gains from a
  measured plant. It does not model longitudinal friction, slope, slip,
  actuator delay or surface transitions.

## 2. Principles

1. **No online learning inside the balance loop.** The Pico executes validated
   profiles and hard envelopes. Learning runs offline or on the mission
   computer and produces candidate parameters for review.
2. **Three separate layers.** Hard safety limits (never adapted), selectable
   motion profiles (bounded parameter sets), and slow compensation (small,
   clamped trim/bias adaptation with rollback).
3. **Perception and the mission computer may only remove motion, select a
   validated profile or supply bounded profile values inside compiled
   envelopes.** They never arm the robot, widen a limit or add authority. The
   Pico validates and clamps every runtime profile value. The same rule
   already governs the ToF gate and navigation supervisor.
4. **Profiles are numbers, not code.** A profile is a named set of values from
   `robot.toml` or from a bounded runtime proposal, validated and clamped on
   the Pico at runtime. It cannot introduce a new control structure.
5. **Every behaviour change has evidence.** A profile or adaptation is accepted
   only with a recording, an acceptance check and a documented rollback.
6. **Start with parameterised control, not a neural network.** Learned models
   are considered later as advisors or condition classifiers, never as the
   control authority.

## 3. Motion profile model

A profile selects values for a bounded subset of motion parameters. The exact
TOML key names are chosen when the schema is implemented; the symbol names
below are the contract for this design.

| Parameter | Purpose | Hard-limit relationship |
|---|---|---|
| `max_speed_rpm` / `max_speed_mps` | Configurable travel ceiling for the condition | Must not exceed the chassis speed limit |
| `accel_rpm_s`, `decel_rpm_s` | Ramp rates for smooth start and stop | Clamped; no step changes |
| `drive_tilt_limit_deg` | Lean reference authority used by the speed loop | Must not exceed the global drive tilt limit |
| `speed_kp`, `steering_gain` | Outer-loop and steering response for the condition | Only inside a pre-validated stability range |
| `creep_comp_rpm` | Narrow zero-command friction/creep compensation | Bounded, frozen while moving, reverted on anomaly |
| `kick_rpm`, `kick_ms` | Short bounded start/threshold burst | Only from standstill, with timeout and tilt guard |
| `slip_limit` | Wheel-slip threshold at which the profile backs off | Backoff only; never lowers a safety trip |
| `tof_brake_profile` | Choice of progressive stop behaviour | Still stop-only |
| `surface_tag` | Condition label for selection and audit | Descriptive only |

Rules:

- Balance gains `tilt_kp`, `tilt_ki`, `tilt_kd` stay common across profiles
  until a bench test proves a different set is stable with margin. Changing
  them per surface is not part of the first implementation because the plant
  is a velocity source and small gain changes already caused limit cycles.
- `speed_ki`/`speed_kd` remain zero unless a separate bench effort replaces
  the P-only outer loop under the same anti-windup evidence.
- A profile may be more conservative than the baseline, never less safe. The
  absolute limits from `robot.toml` are applied after profile selection.
- A profile change while moving is allowed only between profiles that share
  the active speed ceiling or lower it; selecting a higher-ceiling profile
  requires standstill or `IDLE` with operator approval.
- Runtime numeric profile values from the mission computer (D14) are
  validated field by field against compiled hard limits and per-parameter
  safe envelopes. The Pico clamps or rejects invalid values, applies the same
  transition rules, reports the active parameters in telemetry and the
  mission journal, and reverts to the compiled default on invalid input,
  stale authority or reboot. Hard limits and balance gains remain compiled
  from `robot.toml` and cannot be changed at runtime.
- The profile in force, its version and any fallback reason appear in
  telemetry and the mission journal.

### 3.1 Selection sources

A profile is selected by one of:

1. the operator (console or web card), explicitly;
2. the mission/navigation layer for a planned leg, using compiled profile
   identifiers or runtime numeric profile parameters inside the compiled
   envelopes (D14);
3. an advisory classifier on the mission computer, which proposes a profile
   for operator confirmation or within a mission plan already approved by the
   operator.

The Pico rejects an unknown identifier, an out-of-envelope value, or a change
that violates the transition rules, and keeps the current profile.

## 4. Zero-command hold and smooth ramps

### 4.1 Why the robot creeps

The zero-command drift is not a single bug. Contributors are the auto-home trim
capturing a stance or floor slope, residual friction and stiction asymmetry,
the P-only speed loop having no steady-state action at zero, and the slow
standstill sway. Adding `speed_ki` back is not the fix: it already wound up and
released as a surge when the robot was restrained. The reworked auto-home and
bounded HOLD compensation below reduces the residual-creep part; it does not
turn the P-only loop into an integrator or erase a real slope.

### 4.2 Decided behaviour (P2/D18)

- The Pico owns an explicit `HOLD` condition: it is entered when the arbitrated
  setpoint stays inside the deadband for a configured settle time. `HOLD`
  targets zero wheel speed with a bounded lean/speed trim correction, not a
  permanent integrator. Its thresholds live in `robot.toml`.
- The zero-command compensation offset is ephemeral and owned by the Pico
  balance task. It is never folded automatically into the RAM home trim;
  persistent trim changes happen only through an explicit `HOME_CMD`. A slope
  is never absorbed silently into the baseline trim.
- Freeze the compensation while a command or capture is present and while
  feedback is stale, keeping the current offset; reset it to zero on leaving
  `BALANCE`, trim change, tilt fault, disarm or fault. Losing command authority
  while `BALANCE` continues drops the setpoint to zero and leaves the robot
  balancing and holding. Resetting a non-zero offset increments a cumulative
  rollback counter reported in telemetry.
- Bound the compensation so it cannot hide a wrong sign, a stuck wheel or a
  mechanical change. A value that reaches its bound freezes, is reported in
  telemetry and rolls back to zero on exit or fault rather than extending.
- The Pico rate-limits every normal setpoint transition (start, stop, reversal,
  profile switch) after arbitration for all sources (mission, navigation,
  console, radio). Ramp parameters live in `robot.toml`. Safety stops (`STOP`,
  `DISARM`, tilt cutoff, stale authority, leaving `BALANCE`) bypass the ramp
  and zero immediately; the forward ToF gate snaps the forward throttle
  component to zero while steering stays ramped and reverse remains allowed.

### 4.3 Acceptance

- On a level smooth floor, zero command keeps the robot inside a configured
  drift bound over a timed hold, with no new oscillation in pitch or wheel
  speed.
- On a deliberate slope, the robot either holds within the bound or reports
  the condition and moves to a slope profile; it does not slowly corrupt the
  baseline trim.
- Before/after 50 Hz recordings show the pitch and speed distributions, and
  the control-path change carries the jitter statement required by
  `architecture.md`.

### 4.4 Implemented: explicit HOLD, ramp limiter and P7 telemetry (2026-12-30)

The Pico balance task implements the D18/P2 behaviour in code; powered bench
validation is still required. The earlier automatic hold-fold refinement is
removed, and persistent trim changes happen only through an explicit `HOME_CMD`
capture or baseline restore.

- **Explicit home capture.** Manual (`HOME_CMD` mode 0) records the chassis
  attitude while disarmed in `IDLE`. Auto (`HOME_CMD` mode 1) is an explicit
  request while balancing: it averages every fresh raw pitch sample over a
  continuous 2 s window, rejected with fewer than 100 samples, pitch standard
  deviation above 4.0°, or mean wheel speed magnitude above 10 rpm; a stick
  deflection aborts a running capture. The firmware never starts a raw-pitch
  capture at ARM, after motion or from a hold offset.
- **Explicit HOLD.** After the arm settle, when the applied post-ramp throttle
  and steer stay inside `[control] hold_command_deadband` for `hold_settle_ms`
  with no active capture and fresh IMU and mainboard feedback, `HoldController`
  enters HOLD. It averages measured forward wheel speed over `hold_window_ms`;
  a window closes after at least `hold_min_samples`. A mean magnitude above
  `hold_speed_deadband_rpm` moves the ephemeral offset by
  `-hold_gain_deg_per_rpm_s * mean * window_s`, clamped to `hold_max_step_deg`
  per window and bounded by `hold_limit_deg`. The offset is subtracted from
  home-relative pitch in the balance controller only; gains and `speed_ki`
  stay unchanged (zero).
- **Freeze, reset and rollback.** A command leaving the deadband, a capture or
  stale IMU/mainboard feedback freezes the offset and window. Leaving
  `BALANCE`, changing the home trim, a tilt fault or disarm resets the offset
  to zero; resetting a non-zero offset increments the cumulative rollback
  counter. Reaching the bound makes the bound sticky, freezes adaptation and
  reports it until reset; the offset is never folded into the RAM trim. A
  warning is logged when the bound is reached and offset changes of at least
  0.1° log once.
- **Post-arbitration ramp.** Every selected setpoint from mission/navigation,
  console or radio passes through a linear slew limiter (`SetpointRamp`) using
  `[control] setpoint_ramp_throttle_per_s` and `setpoint_ramp_steer_per_s`.
  Missing or stale authority resets the ramp and zeroes both axes immediately;
  `STOP`/`DISARM`, tilt cutoff and leaving `BALANCE` do likewise. A ToF forward
  stop snaps the throttle axis while steering remains ramped and reverse stays
  available. Separate host-side `[drive]` shaping in §4.5 still smooths manual
  web sticks before they reach the canvas.
- **P7 telemetry.** The Pico emits `HOLD_STATUS` (`0x12`) at 50 Hz beside
  `MOTION` with active/frozen/at-bound flags, state, offset, configured limit
  and cumulative rollback count (`protocol.md`). `xbot-mission` decodes it
  strictly, exposes `holdStatus` with freshness in `/api/state`, shows the HOLD
  status in the motion recording card and records an optional `holdStatus`
  object on each motion JSONL frame. `xbot-metrics` validates it and reports
  status/frozen/at-bound sample counts, maximum rollback count and configured
  limit alongside the MOTION offset. Unit tests cover the HOLD state machine,
  freeze/reset/rollback and bound behaviour, ramp transitions and safety resets,
  wire golden/rejection vectors, host decoding and metrics validation; a
  wheels-lifted check and powered 50 Hz recording remain required.

Earlier 2026-12-24 50 Hz recordings verified trim application on new floor spots
and a hold that converged a post-drive stand; the 2026-12-26 standstill schedule
fixed the large oscillation, and the 2026-12-27 recordings showed the remaining
pull came from phase-biased recaptures at 0.8 s/2 s and a 2 rpm hold deadband
that accepted a 1–2 rpm creep (`docs/tuning-log.md` has the data). Directional
floor slope still produces a forward/reverse P-droop mismatch during commanded
drive (`speed ≈ target - 10 rpm/deg * tilt`); trim calibration is applied
throughout the drive and is not the cause, and gains were not changed.

### 4.5 Implemented subset: mission-side manual drive ramp (2026-12-26)

`xbot-mission` shapes manual web/keyboard throttle and steer before they enter
the control state. Throttle follows the requested target through a third-order
critically damped state-feedback filter under rate, acceleration and jerk caps
from `[drive]`; release, reduction and reversal ramp through the same filter
rather than stepping to zero or directly to a new stick value. Steering uses a
finite-time linear slew at `[drive] steer_rate_per_s` (matching the removed
firmware `setpoint_slew_per_s` response) so small turn corrections reach the
target promptly and release stops the turn without a long exponential tail.
While a mapping session is active both axes use the capped `[mapping]` profile.
The Pico balance loop, gains, speed/tilt guards, authority windows and
navigation/console paths are unchanged by this host-side shaping; the Pico now
also applies its own post-arbitration ramp limiter to every source (§4.4).

STOP, DISARM, sleep, startup lease expiry, telemetry or link loss, a stale
setpoint and navigation takeover reset both axes to zero immediately. ARM,
mapping start/stop and stale or non-finite input also reset the ramp, and a
wall-clock gap is capped at 0.2 s so a stalled tick loop cannot turn into a
step. A browser tick stall past `[time] command_timeout_ms` enters degraded mode
instead of resetting the ramp: the last manual command is held at
`[mission] degraded_speed_fraction`, the scale slews with the manual drive rate
cap, and speed ramps back to full when ticks resume; an engaged navigation
route keeps its fresh autonomous follower setpoints at full speed. Unit tests cover the
profile caps, throttle release/reduction/reversal, steering slew
responsiveness, degraded hold and recovery, and the safety resets; a
wheels-lifted check and a powered 50 Hz recording remain required.

### 4.6 Implemented subset: standstill outer-loop gain schedule (2026-12-26)

The centred-stick oscillation traced to the Pico outer speed loop: the
speed-to-lean gain (`drive_tilt_limit_deg * speed_kp = 0.1 deg/rpm`) puts the
~1.2 Hz velocity-source loop close to the positive real axis, so the P-only
outer loop amplifies disturbances at standstill. Lowering the gain globally
would also cut full-stick launch lean, while filtering measured speed alone
left the mode unstable in the fitted model. The balance controller now scales
its outer-loop output by a smoothstep of commanded throttle: 0.4 at centre,
returning to the validated full gain by 0.6 throttle so manual driving and
mapping keep their existing authority. The schedule depends on commanded
throttle rather than measured speed, never changes the wire format or `TUNE`
gains, and is compiled from `robot.toml`. Unit tests cover the schedule; a
wheels-lifted 50 Hz recording and a floor comparison remain required.

## 5. Forward ToF soft braking

The ToF remains a stop-only assist: it may remove forward motion, never arm,
never raise a limit and never disable balancing. Soft braking changes how the
forward component is removed, not what the sensor is allowed to do.

Design:

- Two stages. A slowdown zone begins progressively reducing the forward
  setpoint with the configured deceleration limit when a masked zone is inside
  the warning distance. A stop zone holds the forward setpoint at zero when a
  masked zone reaches the stop distance. Distances scale with measured forward
  speed so the robot begins slowing early enough at cruise speed.
- Hysteresis and release stay as they are: forward motion returns only after
  every masked zone stays beyond `clear_mm` for `release_hold_ms`.
- Steering and reverse stay available so the operator can escape, and the
  balance loop stays active throughout. The gate never commands a reverse
  setpoint on its own.
- A stale or missing frame keeps the current fail-open behaviour for the
  assist, with a visible warning; the Pico's other guards are unchanged.
- If the slowdown stage cannot meet the deceleration target inside the tilt
  limit, the gate falls back to the existing stop clamp rather than exceeding
  the balance envelope.

Prerequisites: close T3/T7 in `plan.md`. The mounted sensor's floor mask,
mounting view and real range must be verified with the wheels lifted and on
the floor. The stop-only clamp is enabled in `robot.toml` now; soft braking
must not replace it until those checks pass.

Acceptance: braking from cruise speed stays inside the tilt guard and does not
induce a fall or sustained oscillation; stopping distance is measured per
profile; a sensor failure leaves balance intact; golden tests cover both
stages, hysteresis, staleness and the envelope fallback.

## 6. Condition and surface profiles

Profiles are introduced one at a time. Each has a reproducible test condition,
a recording, a pass criterion and a documented fallback to the baseline.

| Profile | Intent | Main levers | Main risk to control |
|---|---|---|---|
| `dock` | Slow approach and departure at a charging station | Low speed and ramps, tight ToF/LiDAR handling | Contact, overshoot, charging-contact shutdown interaction |
| `carpet` | Higher rolling resistance | Higher allowed speed-loop authority within the validated range, slip/stall checks | Sustained lean, motor heating |
| `uphill` | Compensate gravity along the slope | Lean/feed-forward bias and speed ceiling | Confusing slope with trim error |
| `downhill` | Controlled descent without runaway | Lower speed ceiling, braking/regen awareness | Regen limit, over-speed, pitch overshoot |
| `step` | Cross a small threshold from standstill | Short bounded kick, tilt guard, progress timeout | Tipping, wheel slip, repeated failed attempts |
| `sand` | Low traction, high drag | Low speed, gentle ramps, slip backoff | Sinking, stall, slip-induced fall |
| `grass` | Uneven drag and small bumps | Low speed, moderate ramps, slip backoff | Bump-induced pitch disturbances |

Order of delivery: `dock`, `carpet`, `uphill`/`downhill`, `step`, then
`sand`/`grass`. A later profile does not start until the earlier ones hold
their acceptance checks and the baseline profile remains stable.

## 7. LiDAR and docking

LiDAR remains a perception source on the mission computer. The navigation
supervisor already turns a stale scan, refused match or missing path into zero
wheel speed; this work adds condition-aware motion on top of that contract.

- The navigation follower gains a speed envelope per leg and approach phase:
  cruise, approach, final creep and in-place turn each map to a validated
  profile with its own speed and deceleration ceiling.
- The mission computer may reduce speed and stop for mapped obstacles or dock
  geometry. The Pico's ToF gate and balance guards remain the last line.
- A docking profile uses the lowest validated speed and ramps. The approach
  ends at zero and reports success only when the docking condition is met.
- The docking design must define how station detection and charging contact
  interact with `SHUTDOWN`; it must not assume an interlock that is not part of
  the design.

## 8. Analysis, virtual environment and adaptation

The learning loop is deliberately split so that no unverified parameter reaches
the motors.

### 8.1 Recording and features

The Pico emits a 50 Hz `MOTION` (`0x11`) frame with the motion-relevant
telemetry: state, authority, active profile, IMU attitude and rates, mainboard
speed/current/voltage, ToF gate distance, applied setpoint, controller terms,
hold offset and wheel positions (see [`protocol.md`](protocol.md)). `xbot-mission`
decodes it into the snapshot and a runtime-toggled recorder in the web UI writes
a bounded JSONL run under `[motion_recording] directory` (default
`/var/lib/xbot/motion-runs`, one `motion-<created_ms>.jsonl` file per start).
This archive is separate from the startup `[recording]` SLAM run and its `REC`
chip. Starting or stopping it never arms, changes a setpoint or blocks the link:
frames enter a bounded non-blocking queue, a slow card increments a visible drop
counter, and stopping flushes and syncs the file. Each run stops at
`max_file_mb` or `max_duration_s` and old files are pruned to `max_files`.

The Settings card can also set **Auto-activate on ARM**, persisted server-side
in `ui-settings.json` so it does not depend on an open browser. A confirmed
mission-arm transition starts a run automatically when enabled and no run is
active; releasing arm authority, disarming, stopping, link loss, startup lease
expiry or sleep stops an auto-started run, while manually started runs stay
under operator control.

When any run finishes, the mission service analyzes it in the background with
the `xbot-metrics` library and compares its findings and feature summary with
the previous `motion-*.jsonl` run in the same directory. The Motion recording
card shows the resulting metrics, findings, per-rule and per-severity deltas,
and any parse error; analysis is observe-only and never blocks recording or
control.

A run begins with a `meta` record carrying the schema version, a hash of the
`robot.toml` used to build the service, compiled gains, geometry (including
missing `wheelbase_m`/`ticks_per_rev` as null), IMU mount, active profile,
drive and wheel speed limits, ToF/LiDAR configuration. Each following `motion`
record is one 50 Hz frame with the same camelCase field names as the snapshot
and an optional LiDAR reference (scan age, coverage, point count and forward
clearance); `event` records carry mission events with timestamps. Every line is
versioned, the first record must be `meta`, and a crash-torn final line is
ignored while a malformed complete line is an error.

`xbot-metrics` is the offline extractor for these runs. It derives per-run
features: frame timing, sensor freshness, authority/profile transitions with
fallbacks, hold activity and offset plus P7 HOLD_STATUS flags, stale samples,
configured limit and maximum rollback count, pitch/reference tracking error and rates,
commanded versus measured wheel speed, estimated longitudinal slip, ToF gate
blocked episodes, LiDAR clearance, pack voltage/current and event counts. The
measured forward wheel speed follows the mainboard's mirrored wheel signs,
`(left - right) / 2`, and wheel imbalance is `|left + right|`; a profile
fallback is counted only when an active profile is lost while still in
`BALANCE`, not when leaving `BALANCE` clears it to inactive. Its
output is a human-readable report and a machine-readable candidate set that
lists the observed compiled profile with the evidence and explicit notes for
missing geometry or disabled ToF. It never assigns surface labels, applies
pass/fail thresholds, edits `robot.toml`, firmware or a recording, and its
candidate set is evidence for offline comparison, never a firmware change.

### 8.2 Offline optimiser and simulator

`xbot-sim --replay RUN.jsonl` is the first offline longitudinal check. It
predicts forward wheel speed from each recorded throttle and pitch trace using
an explicit first-order motor time constant, actuator transport delay, rolling
friction, linear drag, signed slope bias, pitch coupling, bounded traction
acceleration and speed measurement quantization. The recording's
`driveSpeedLimitRpm` converts throttle to commanded rpm. Every model parameter
and the allowed RMS speed error are supplied on the command line, and the
replay reports `trusted` only when the RMS error stays inside the tolerance.

`xbot-sim --calibrate RUN.jsonl --model MODEL.json --bounds BOUNDS.json
--tolerance-rpm E` runs deterministic bounded coordinate pattern search over
that recording. The initial model and an inclusive min/max range for every
parameter are explicit JSON inputs (`--rounds` caps the search); the tool owns
no defaults or robot numbers and produces the same result for the same inputs.
The report includes initial and calibrated models, initial and calibrated RMS
and maximum speed error, evaluation count, rounds, bounds and `trusted`;
`--model-out PATH` writes the calibrated model JSON. Exit code is 0 only when
the calibrated RMS stays within tolerance. `xbot-sim --filter
CANDIDATE_SET.json --limits LIMITS.json` reads an `xbot-metrics` candidate set
and explicit envelope limits for pitch stability, pitch rate, maximum pitch,
forward speed, wheel imbalance, tracking error, slip, current and profile
fallbacks. Every continuous metric is multiplied by the limits file's
`modelErrorMarginFraction` before comparison, exposing candidates that pass the
raw envelope only because modelling or measurement error is ignored; each
candidate is accepted or rejected with reasons.

Replay, calibration and filtering are evidence only: they never edit a
recording, `robot.toml`, firmware or a control path. A trusted trace, a
calibrated model or an accepted candidate is necessary but not sufficient for
robot trust, and no threshold in the filter is proof of safety; only the
physical acceptance run is.

### 8.3 Bounded online adaptation

The only online adaptation considered for the Pico is the slow, clamped
zero-command compensation of §4, inside a narrow corridor. Any adaptive value
is frozen while moving, reset on disarm/fault/authority change, reported in
telemetry and reverted to the compiled default when its bound is reached or a
monitor trips. Safety limits are not part of the adaptive state.

The mission computer may adapt selections (which validated profile to propose),
never the contents of the envelope on the Pico.

### 8.4 Neural networks and learned models

A learned model is a later option, not a prerequisite:

- a condition classifier on the mission computer that labels surface/slope/slip
  from recorded features and proposes a validated profile;
- an offline advisor trained in the calibrated simulator and checked against
  recorded runs.

Neither may sit in the balance loop, arm the robot, alter hard limits or
replace the ToF stop gate. Any future learned controller requires a separate
safety review and the same bench evidence as a hand-written controller.

### 8.5 Simulator-only Simplex supervisor

Before any learned controller is considered, `xbot-sim` provides a
simulator-only runtime-assurance (Simplex) harness. It is host code, owns no
robot numbers and has no firmware, Pi, serial or arming path.

The contract is:

- the real `BalanceController` computes the baseline command every step in
  shadow, even while a proposal is active;
- an untrusted `Proposer` returns a residual torque and its age, or no value
  for a missed deadline;
- the supervisor clamps the residual to `trust_region_torque`, rejects
  missing, stale, non-finite or out-of-envelope proposals, and returns to the
  baseline immediately on a rejection decision;
- a residual slew limit bounds every change so engagement and return are
  bumpless; a recovery envelope with an inner release envelope provides
  hysteresis against chatter;
- the report lists assisted and rejected steps, fallback episodes,
  trust-region clamps, maximum residual step, fallback return latency, peak
  tilt, tilt rate and torque.

The built-in fault proposer injects constant bias, spikes, NaN, missing
frames, stale samples and opposing-sign residuals. The harness also carries a
tiny-MLP residual proposer (`--simplex residual`): three normalized inputs
(tilt / 10°, tilt rate / 100°/s, baseline torque / torque limit), 16 tanh hidden
units, and a scalar tanh output scaled to at most 0.02 torque. Its weights are
trained deterministically offline by `residual::train_residual`, imitating a
bounded linear teacher on rollouts of the ideal plant, and are embedded for the
nominal example plant. The policy still returns age-zero proposals into the
same supervisor clamp, rejection and slew path. With the embedded weights the
simulated integrated tilt² drops by about 30% at 1° and 4% at 5° initial tilt
versus the baseline. Passing the harness means only that the supervisor logic
and this demo policy behave as specified on the ideal inverted-pendulum plant;
it does not model friction, actuator delay, wheel slip or speed, and it is not a
safety case or permission to put a learned controller in the balance loop. Any
future learned controller requires the separate safety review and bench
evidence described in §8.4 and `safety.md`.

### 8.6 Offline condition advisor

The optional P8 condition classifier exists as the host-only `xbot-advisor`
crate. It runs offline on recorded `motion-*.jsonl` files, has no firmware,
mission-service, serial or arming path, and never edits `robot.toml`, firmware
or a recording.

- One sidecar `<stem>.label.json` (`schemaVersion` 1, `run`, `condition`,
  `notes`) records the operator's condition label for a run. Conditions are
  `smooth_floor`, `carpet`, `uphill`, `downhill`, `step`, `sand` and `grass`,
  matching the profile conditions in §6; the run file is only read. Writing a
  sidecar checks that the run yields the model feature vector, refuses to
  overwrite without `--force`, and `dataset` loading rejects missing, orphaned
  or mismatched sidecars and malformed complete recording lines.
- The feature vector is fixed and versioned in the model: mean and standard
  deviation of pitch, RMS pitch rate, RMS speed tracking error, mean slip
  estimate, mean absolute forward speed, mean wheel imbalance, mean throttle,
  mean motor current and hold-active fraction, all derived by `xbot-metrics`.
  Missing or non-finite features refuse the run instead of being imputed.
- Training is a deterministic full-batch softmax linear classifier with L2
  regularization on the fixed feature vector; identical labeled runs produce
  byte-identical model JSON. The model document carries its schema version,
  feature names, conditions, normalization, weights, biases and training
  metadata. Loading validates shapes, uniqueness, finite values and metadata
  consistency.
- Prediction emits the condition, class probabilities and only a profile
  proposal that already exists in the compiled profile set. The current
  compiled set contains only `speed_cascade`, so a `smooth_floor` prediction
  proposes profile 1 and every other condition proposes no profile; a future
  mission runtime-parameter path still requires Pico validation under D14. It
  applies no confidence threshold, never switches a profile, and is advisory
  only:
  the Pico keeps balance, arming, hard limits and the ToF gate, and the
  operator must confirm any change.
- `xbot-advisor evaluate RUN_DIR --model MODEL.json` classifies a separately
  labeled directory and reports example and correct counts, accuracy, confusion
  cells and per-run results. It applies no pass/fail threshold; generalization
  is checked by evaluating a directory that was not used for training, where
  any expected condition absent from the model counts as a mismatch.

No labeled surface runs exist yet, so no trained model is checked in and P8
remains partial. A model may be considered validated only after labeled runs
from the §9 fixtures and an independent hold-out evaluation; even then it stays
an offline advisor behind the §3.1 operator-confirmation boundary.

## 9. Physical validation track

Each condition has a marked, repeatable route or fixture:

- smooth floor: hold, ramp, stop and reversal checks;
- carpet, grass and sand: measured straight runs with slip/tracking metrics;
- uphill and downhill: a fixed slope with start, stop and hold points;
- step: one fixed threshold profile from standstill;
- dock: a repeatable approach and departure with a stop condition.

Runs start with the wheels lifted for sign and direction checks, then proceed
at reduced speed with the operator present and the pack disconnect within
reach. Every run is bounded by tilt, tilt-rate, slip/stall, timeout, ToF and
link/authority loss, and any trip falls back to the baseline profile or zero
motion. Powered runs require explicit operator approval under the bench rules
in `safety.md`.

## 10. Safety invariants and failure behaviour

The following are non-negotiable and outrank every profile:

1. The Pico is the only authority over balance, arming and limits.
2. Absolute limits (speed, current, tilt, timeouts, authority window) stay in
   `robot.toml`, are compiled in and cannot be widened by a profile, the
   mission computer or adaptation.
3. Assistive sensors and condition classifiers may only reduce motion or
   select an approved profile.
4. Profile changes are allowed only under the transition rules of §3; higher
   ceilings require standstill or `IDLE` with operator approval.
5. A profile, sensor or adaptation failure falls back to the baseline profile
   or zero motion with a named telemetry reason; balancing is never disabled
   as a fallback.
6. Every stored parameter set carries a version/hash, its evidence record and
   a rollback path. No parameter change is written silently.

## 11. Delivery phases

Phase IDs match the P-tasks in [`plan.md`](plan.md) section P:

- **P1 — Diagnostics and profile contract.** Telemetry fields, profile schema,
  analysis of the existing captures and the design record in this file.
- **P2 — Hold and smooth ramps.** Zero-command hold with bounded compensation
  and rate-limited setpoint transitions. Explicit `HOLD`, the Pico
  post-arbitration ramp limiter and removal of the automatic trim fold are
  implemented in code and unit-tested (§4.4); powered bench evidence remains.
- **P3 — ToF soft braking.** Sensor mask verification, two-stage slowdown/stop
  and acceptance runs.
- **P4 — Surface profiles.** `dock`, `carpet`, slope, `step`, then
  `sand`/`grass`, each with its own acceptance run.
- **P5 — LiDAR speed envelope and docking.** Leg/approach speed profiles and
  the dock detection/interlock contract.
- **P6 — Analysis pipeline and simulator extension.** Offline reports,
  longitudinal model calibration and candidate filtering. Explicit-parameter
  replay, bounded deterministic calibration and envelope/margin filtering are
  implemented (§8.2).
- **P7 — Bounded online adaptation.** Narrow zero-command compensation with
  reporting and rollback. Bounded compensation, freeze/reset/rollback,
  `HOLD_STATUS` bound telemetry, host decoding/recording and metrics features
  are implemented and unit-tested (§4.4); powered bench evidence remains.
- **P8 — Learned advisor (optional).** Condition classifier or offline advisor
  behind the same authority boundary. Host-only label/train/predict tooling is
  implemented (§8.6); labeled surface runs and held-out validation remain.

## 12. Decisions

These are tracked as D14–D18 in [`plan.md`](plan.md):

- **D14 decided:** mission may change numeric profile parameter values at
  runtime. The Pico validates and clamps each value against compiled hard
  limits and per-parameter envelopes, enforces the §3 transition rules,
  reports active parameters and reverts to the compiled default on invalid
  input or stale authority. Hard limits and balance gains remain compiled.
- **D15 open (later):** dock station detection and contact design, and how it
  maps onto the `SHUTDOWN` state.
- **D16 decided and verified:** the STM32 reports per-side DC-link current
  (`currentR`/`currentL`) and calibrated mainboard temperature (`boardTemp`
  from the internal sensor); there is no separate motor-winding temperature
  sensor. `DETAIL` exposes both and `MOTION` exposes the currents. Load
  protection may use these plus wheel speed, pitch, voltage and the pack
  gauge; STM32 temperature warning/poweroff thresholds remain disabled until
  calibration is validated.
- **D17 decided:** motion telemetry uses the separate 50 Hz `MOTION` (`0x11`)
  frame; `DETAIL` is unchanged.
- **D18/P2 implemented in code:** the Pico balance task owns the explicit
  `HOLD` condition and the ephemeral bounded offset; no automatic fold into RAM
  trim, with persistent trim changes only through explicit `HOME_CMD`. The
  offset freezes on command/capture/stale feedback, resets on `BALANCE` exit,
  trim change, tilt fault or disarm, and freezes with a telemetry report at
  bound. Pico enforces the ramp limiter after arbitration for all sources;
  safety stops bypass it. `HOLD_STATUS` (`0x12`) reports flags, offset, limit
  and rollback count; powered bench evidence is still required.

## 13. Status

P1 diagnostics are in place: the Pico emits the 50 Hz `MOTION` (`0x11`) frame
and the mission service decodes it, exposes the latest frame and freshness in
`/api/state`, and records runtime-toggled bounded JSONL runs from the web UI.
`xbot-metrics` reads those runs and emits the feature report and candidate set
from §8.1. `xbot-advisor` provides the offline label sidecar, deterministic
model training, hold-out evaluation and advisory profile proposal from §8.6;
no labeled surface data or trained model is committed. `xbot-sim --replay`
provides the offline longitudinal speed replay from §8.2; `--calibrate` runs
deterministic bounded calibration from an explicit initial model and bounds,
and `--filter` checks an `xbot-metrics` candidate set against explicit envelope
limits and a model-error margin. The explicit `HOLD` condition, Pico
post-arbitration ramp limiter, P7 `HOLD_STATUS` bound/rollback telemetry and
removal of the automatic trim fold of §4.4, plus the mission-side manual drive
ramp of §4.5, are implemented in code with unit tests; powered bench evidence
for the new firmware remains outstanding. Soft ToF braking and the surface
profile schema do not exist yet; implementation continues with P3 in
`plan.md` (D15 stays open for later). Missing geometry and the disabled forward
ToF stay visible as extractor notes rather than being inferred.
