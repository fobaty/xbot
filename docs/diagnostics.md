# Diagnostics: entity catalog, offline findings and live monitoring

This document describes the diagnostics layers: a registry of robot-facing
entities, an offline monitor pass over recorded 50 Hz motion runs and an
observe-only live pass in `xbot-mission`. The layers are read-only. They never
edit `robot.toml`, firmware or a recording, and they never arm, clear faults,
change setpoints or command the robot.

## Layers

| Layer | Where | Purpose |
|---|---|---|
| Catalog | `app/xbot-metrics/src/catalog.rs` | Stable IDs and diagnostic contracts for states, faults, refusals, errors, frames, parameters, commands, links, actions and monitors |
| Offline findings | `app/xbot-metrics/src/findings.rs` | Evidence-bearing findings computed from a recorded motion run and its events |
| Live monitors | `app/xbot-mission/src/diagnostics.rs` | Same rules over the 50 Hz `MOTION` stream, shown in the UI and appended to a bounded JSONL journal |
| Post-run analysis | `app/xbot-mission/src/motion_record.rs` | Runs the offline analyzer and previous-run comparison after a motion recording completes |
| Reactions | catalog `reaction` field | Highest automatic reaction a future live consumer may request for that entity |

The reaction field is a contract ceiling, not an active controller: offline
and live monitors only observe. Existing bounded firmware mechanisms
(explicit zero-command HOLD with ephemeral bounded compensation, post-arbitration
setpoint ramp and explicit `HOME_CMD` trim capture) remain the only runtime
adaptations, and the Pico keeps ownership of faults, arming and balance.

## Catalog

`xbot-metrics --catalog` prints the catalog as JSON. Every entry has an `id`,
a `kind`, a repository `source`, a `summary`, an optional precondition,
postcondition, observable signal, a reaction ceiling, and an `adaptable` flag
for parameters. Entity IDs use a stable dotted prefix:

| Kind | ID shape | Example |
|---|---|---|
| `state` | `state.<name>` | `state.balance` |
| `fault` | `fault.<label>` | `fault.tilt_cutoff` |
| `refusal` | `refusal.arm.<variant>` | `refusal.arm.tilt_limit` |
| `error` | `error.<variant>` | `error.out_of_range` |
| `frame` | `frame.<type>` | `frame.motion` |
| `flag` | `flag.mission.<flag>` | `flag.mission.arm` |
| `parameter` | `param.<section>.<key>` | `param.control.tilt_kp` |
| `command` | `cmd.console.<VERB>` or `cmd.http.<method>.<path>` | `cmd.console.ARM`, `cmd.http.post./api/arm` |
| `link` | `link.<name>` | `link.mainboard` |
| `action` | `action.<name>` | `action.zero_command_hold` |
| `monitor` | `monitor.<rule>` | `monitor.command_response_divergence` |

Catalog contents are derived from the existing sources of truth where
possible instead of being copied by hand:

- states and faults from `xbot-core` enums in `firmware/pico2w/core/src/state.rs`;
- arm refusal codes and labels from `firmware/pico2w/core/src/arm.rs`;
- core errors from `firmware/pico2w/core/src/error.rs`;
- protocol frame types and mission flags from
  `firmware/pico2w/core/src/protocol.rs`;
- every leaf key of `robot.toml`, with its compiled value;
- console verbs from the parser in
  `firmware/pico2w/fw/codec/src/console.rs`;
- HTTP routes and methods from the router in
  `app/xbot-mission/src/server.rs`.

`cargo test -p xbot-metrics` enforces completeness: a new state, fault,
rejection, protocol frame, parameter, console verb or HTTP route appears in the
catalog automatically, and curated contracts are checked to reference existing
IDs. A curated override that names a removed entity fails the same tests.

### Adaptive parameters

`robot.toml` stays the only owner of tunable numbers and host tools never edit
it. `adaptable` marks parameters that existing bounded runtime mechanisms may
adjust in RAM. The current set is `param.control.pitch_trim_deg`, owned only
by an explicit `HOME_CMD` capture; the HOLD compensation offset is ephemeral
and never modifies the trim. `HOLD_STATUS` (`0x12`) carries its flags, offset,
configured limit and cumulative rollback count; the metrics report and catalog
expose the bound/rollback fields alongside `MOTION`.

## Findings

`xbot-metrics <motion-run.jsonl> --format findings` prints a `FindingSet` JSON
document with `schemaVersion: 1`, the run metadata and an ordered list of
findings. Each finding carries:

- `rule`: catalog ID of the monitor;
- `severity`: `info`, `warn` or `critical`;
- `startMs`, `endMs`, `samples`: the evidence window in run uptime;
- `summary`: one-line human explanation;
- `related`: catalog IDs of entities involved, such as the refusal reason;
- `evidence`: typed measurements that produced the finding.

Every finding rule and every `related` ID is checked against the catalog in
tests. A finding is a review prompt, not a pass/fail grade and not a safety
decision.

### Offline monitors

All monitors are deterministic rules over recorded fields. Thresholds are
offline heuristics, not `robot.toml` limits and not safety guards.

| Rule | Detects | Window and threshold |
|---|---|---|
| `monitor.command_response_divergence` | sustained high throttle with measured wheel speed below half the commanded speed in the same direction | `\|throttle\| >= 0.8`, `measured / commanded < 0.5`, at least 50 samples; evidence includes speed trend, battery sag, peak current and full-scale command fraction |
| `monitor.oscillation` | periodic pitch oscillation in `BALANCE` | 1 s windows, pitch AC RMS `>= 0.75 deg`, interpolated mean-crossing frequency `0.5..=12 Hz`; adjacent flagged windows merge into one episode |
| `monitor.balance_hold` | leaning or swaying during zero-command hold in `BALANCE` | `\|throttle\| <= 0.05` for at least 25 samples; pitch RMS `>= 0.5 deg` or peak absolute pitch `>= 2.0 deg` |
| `monitor.power_sag` | pack voltage drop under load in `BALANCE` | 2 s windows, sag `>= 1.5 V` with peak current `>= 2 A` or mean `\|throttle\| >= 0.5` |
| `monitor.smoothness` | abrupt applied throttle or steer steps in `BALANCE` | step `>= 0.1` and rate `>= 5.0` per second between adjacent frames |
| `monitor.arm_refusal` | arm request refused by the arm gate | rejected events grouped by reason; matched refusal labels link to `refusal.arm.*` |

The ARM refusal monitor records expected safety behavior as `info` and links
the refusal to its catalog precondition. For example, a tilt-limit refusal
while the chassis is leaning is not a malfunction; it tells the operator which
precondition blocked arming.

### Example

```sh
cargo run -p xbot-metrics --release -- --catalog
cargo run -p xbot-metrics --release -- motion-run.jsonl --format findings
cargo run -p xbot-metrics --release -- motion-run.jsonl --format findings --out findings.json
```

## Batch analysis and before/after comparison

`--findings-dir DIR` treats every `*.jsonl` file directly in `DIR` as a motion
run, summarizes each run (samples, duration, pitch RMS, pitch-rate RMS, speed
tracking error RMS, minimum battery voltage, finding counts) and aggregates
finding counts by rule and severity. Unreadable files are listed as failures
instead of aborting the summary.

`--compare BASE CANDIDATE` runs the same summary on two directories or single
run files and reports per-rule and per-severity deltas, plus rules that are new
or resolved. Both commands render a text report by default and JSON with
`--format json`; `--format findings` is only valid for a single run.

```sh
# Pull recorded runs from the mission computer into ./runs/<campaign>.
./deploy/mission/pull-runs.sh pi@xbot.local runs/before

# Summarize one campaign.
cargo run -p xbot-metrics --release -- --findings-dir runs/before
cargo run -p xbot-metrics --release -- --findings-dir runs/before --format json

# Compare after a tuning or firmware change.
./deploy/mission/pull-runs.sh pi@xbot.local runs/after
cargo run -p xbot-metrics --release -- --compare runs/before runs/after
```

The comparison is count-based: it answers whether a change added, removed or
shifted findings, not whether an individual capture is "good". Review the
individual findings for any rule that moves.

## Live monitoring

`xbot-mission` runs an observe-only engine over every decoded `MOTION` frame
and mission event:

- `/api/state` includes a `diagnostics` snapshot; `/api/diagnostics` serves the
  same snapshot directly and requires a logged-in session.
- The same snapshot carries observe-only runtime counters: maximum/last host
  telemetry and 50 Hz control-tick gaps, host stall count, relocalize attempt
  count and last/max off-thread sweep duration, plus the latest arm release
  with its timing-classified cause (`host_stall`, `link_pico`, `link`, `pico`,
  `operator`, `arm_gate` or `web`). These never feed a safety decision; they
  explain whether a release followed a host stall or a link/Pico loss.
- The web console's Live diagnostics card shows the ARM refusal, ARM release,
  and runtime gap/relocalize counters, plus a `DIAG LIVE` / `DIAG STALE` /
  `DIAG OFF` badge in its header with sample age and rate. The card keeps the
  summary line, the last ARM refusal, active findings and recent findings
  visible in two columns; the diagnostic event tail, JSONL journal status and
  monitor notes sit in a collapsed details panel.
- Findings are mirrored with the offline rules, thresholds, evidence fields
  and catalog IDs: command response divergence, oscillation episodes, balance
  hold, power sag, smoothness and grouped ARM refusals. Streaming state is
  bounded (1-2 s window buffers, recent findings, event tail and oscillation
  episode length); a 50 Hz frame does not accumulate unbounded history.
- Local arm-gate refusals and Pico rejection events both normalize to the same
  reason and `refusal.arm.*` catalog ID. Mission protocol labels such as
  `robot is not idle (press DISARM first)` map to the firmware label
  (`state is not idle`) so live and offline findings group identically.
- Diagnostic records (`kind: "finding"`, `event: "started"` or `"resolved"`)
  are JSONL objects with `v: 1`, sequence number, uptime, rule, severity,
  window, summary, related IDs and evidence. They are written by a background
  thread through a bounded queue next to the motion recordings at
  `<motion_recording.directory>/diagnostics.jsonl`; the queue drops instead of
  stalling the link, and the file rotates to `diagnostics.jsonl.1` at 2 MiB.

Live and offline parity is covered by `cargo test -p xbot-mission`: crafted
frame and event runs must produce the same findings as `xbot-metrics`, and all
rule and refusal IDs are checked against the catalog.

## Host device and gauge link diagnostics

The Settings **Raspberry Pi devices** card reports the host's I2C, 1-Wire, USB
and UART inventory without entering the control path. Authenticated
`POST /api/devices/scan` enumerates sysfs and devfs and compares configured
endpoints from `mission.toml` (BQ34Z100-G1, LiDAR adapter/port and mission
link) against what is present. I2C probing uses SMBus quick address writes;
UART endpoints are only checked for existence, never opened. Authenticated
`POST /api/devices/gauge-stability` repeats a bounded set of voltage-register
reads against the configured gauge and reports success rate, latency, grouped
errors and a `stable`/`unstable`/`no-link`/`disabled` verdict. Both are
observe-only: they never change polling, setpoints, the Pico link or any
device register, and concurrent probes are serialised.

## Wi-Fi channel diagnostics

The full-width Settings page **Wi-Fi channel diagnostics** card and
`GET /api/network/diagnostics` expose an observe-only view of the channel used
by the `wlan0` station uplink or the `uap0` access point. The mission service
runs bounded `iw` queries and reads sysfs/netlink counters, keeping the
previous sample in memory so RX/TX byte and packet rates are deltas between
polls. It reports radios, link bitrates and counters, station dumps with
IP/hostname identity and per-poll RX/TX byte and packet rate deltas for clients
of our own access point and the uplink peer, channel survey busy/noise data,
nearby BSSs from the merged `wlan0`/`uap0` scan cache (BSSID, channel/width/
centre, security, PHY generation, last-seen age, local/random MAC flag),
interface traffic deltas, interference/quality estimates, Bluetooth adapter
availability, passive monitor scan state and findings. The UI groups clients
under their access point: clients from this robot's `uap0` access point and the
uplink station appear under their BSS; observed neighbouring clients from a
monitor scan appear under their BSSID with data/association/authentication frame
counts and last-seen age.
`POST /api/network/diagnostics/monitor-scan` runs one bounded passive capture
(configured by `[wifi_monitor]` in `mission.toml`: optional `interface`, empty
for auto-detection, and `scan_seconds` 1..30, default 8) on an existing
monitor-mode interface and stores only the latest result in memory. Capture
uses Linux `AF_PACKET` directly, parses the Radiotap header and 802.11
addresses, and ignores probe requests, multicast and WDS frames. Only unicast
data frames between an AP and a client plus association/re-authentication and
authentication requests are counted, and the robot's own interface MACs are
excluded. A dedicated monitor adapter can hop over channels ranked from the
active channel and cached scan; a monitor VIF that shares a physical radio with
`wlan0`/`uap0` captures only the current channel and never retunes the radio, so
the uplink and access point are not disrupted. When no monitor interface exists
the diagnostics card reports that state and the capture endpoint returns an
error instead of creating or disrupting interfaces.
Station rate deltas keep the previous station dump counters in memory and drop
entries for stations that disappeared, so a reconnecting client starts a fresh
sample instead of reporting a counter reset as traffic. Channel busy utilization
is shown when the driver survey exposes busy time; otherwise the UI states that
the driver did not report it or that no survey data is available. An empty scan
cache is reported as a finding; only the explicit **Scan** action runs an active
scan and it can briefly interrupt the link. The endpoint is read-only: it never
arms, disarms, changes setpoints or touches the control path. The visibility
limits are physical: a standard `iw` scan lists access points (BSSs), not
clients of other access points, and the single internal radio cannot monitor
arbitrary 802.11 frames while serving the uplink or AP. Neighbouring client
discovery therefore needs an existing monitor-mode interface, normally a
dedicated USB Wi-Fi adapter; on the stock single-radio robot only frames on the
current channel can be observed passively. Bluetooth is disabled by `install.sh`
(`dtoverlay=disable-bt`) to keep the primary UART on GPIO14/15. Non-Wi-Fi
2.4 GHz energy and Bluetooth devices therefore require additional hardware or a
different UART/radio configuration and are not enumerated here.

## Automatic recording and post-run analysis

The Settings → Motion recording card has an **Auto-activate on ARM** checkbox.
The preference is stored server-side in `ui-settings.json`
(`motionAutoActivate`, default off) through `GET`/`POST
`/api/ui/motion-auto-activate`, so it survives restarts, works across devices
and does not need an open browser. It is display/recording-only: it never arms,
changes a setpoint, clears faults or touches the Pico safety state machine.

When the preference is on, a confirmed mission-arm transition (`false -> true`
in the telemetry authority bit) starts a bounded 50 Hz recording if no run is
already active. Releasing arm authority (`true -> false`), DISARM, STOP,
startup lease expiry, link loss or sleep stops the run only if it was started
automatically; a manual recording is never stopped by an arm transition. A
browser tick stall after the first tick keeps arm authority in degraded mode,
so it does not stop an auto-started recording. The auto-started flag
is shown as `motionRecording.auto`.

When a motion run completes, whether by explicit stop or by reaching
`max_duration_s`/`max_file_mb`, `xbot-mission` analyzes the file in a
background thread through the `xbot-metrics` library. It reads the run once,
keeps its findings and asks `diff` to compare it with the previous
`motion-*.jsonl` file in the same directory. The result is exposed as
`motionRecording.analysis` in `/api/state`:

- `status`: `idle`, `running`, `complete` or `error`;
- `runFile`, `previousFile`, `analyzedUnixMs`;
- `summary`: batch summary for the run (samples, duration, pitch RMS,
  pitch-rate RMS, speed tracking error RMS, minimum battery, rule and severity
  counts);
- `findings` and `findingsTotal`: bounded detailed findings list plus the full
  count;
- `diff`: per-rule, per-severity and new/resolved deltas against the previous
  run;
- `error`: analysis or parse failure, shown without affecting recording or
  control.

The Motion recording card renders the analysis status, metrics, rule counts,
previous-run comparison and findings using the same finding styles as the live
diagnostics card. Analysis failure is reported in the card and never blocks
the link or control path; the same runs can still be pulled and reviewed with
the CLI.

## Review and triage workflow

1. Record a run with the Settings → Motion recording card (or enable
   Auto-activate on ARM and arm/disarm normally), and watch the live panel
   during the same scenario.
2. When the run stops, read the automatic post-run analysis and comparison in
   the card. Pull the recording with `deploy/mission/pull-runs.sh` and inspect
   it with `xbot-metrics --format findings` or `--findings-dir` when you need
   the full evidence offline.
3. Label each finding in the review notes as `confirmed`, `expected`,
   `false_positive` or `fixed`. Expected safety refusals (for example a tilt or
   not-idle ARM refusal) should stay `expected`, not be tuned away.
4. For `confirmed` findings, change one gain, limit or command source at a
   time, then record another run and check the automatic comparison or compare
   pulled files with `xbot-metrics --compare`.
5. Keep `false_positive` findings visible as threshold-calibration evidence;
   do not add live reactions until a rule is stable across real scenarios.

## Reaction ceiling ladder

| Reaction | Meaning |
|---|---|
| `observe` | record or report the finding only |
| `advise` | explain the failed precondition or hint at an operator action |
| `bounded_adaptation` | adjust a declared adaptable parameter through an existing bounded mechanism with freeze, clamp and rollback |
| `protective` | reduce motion demand to protect hardware or operator |
| `fault_owned` | Pico safety state machine owns the reaction; no host action |

Monitor ceilings today: `bounded_adaptation` for oscillation and balance hold,
`protective` for power sag, `advise` for arm refusal, `observe` for command
response divergence and smoothness. Safety refusals are never overridden by an
automatic reaction: no host path may arm, clear a latched fault or raise a
limit.

## Next steps

1. Record 3-5 real baseline captures (straight cruise, full stick, sway at
   standstill, expected tilt refusal) with `pull-runs.sh` and the live panel;
   label false positives before calibrating thresholds.
2. Review the live JSONL journal alongside pulled recordings and keep the
   live/offline parity tests green whenever a rule changes.
3. Add live reactions that only observe or advise where useful; keep the
   default observe-only behavior.
4. Enable bounded adaptation or protective reactions one at a time, each with
   evidence, rollback and a recorded before/after run.
