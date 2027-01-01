# Task plan and backlog

This file owns the task list, milestone order and open decisions. It is not a
fact owner: pins live in [`wiring.md`](wiring.md), numbers in
[`robot.toml`](../robot.toml), wire bytes in [`protocol.md`](protocol.md),
inventory in [`hardware.md`](hardware.md), the safety model in
[`safety.md`](safety.md), motion design in [`motion.md`](motion.md), the
automation contract in [`apps.md`](apps.md), and frozen images in
[`releases/`](../releases/README.md).

## Guardrails

- The Pico 2 W is the real-time and safety authority. The mission computer
  proposes setpoints and requests mission arming; it never commands the motors
  and never bypasses a Pico safety gate.
- Arming comes from the USB console heartbeat, the RC transmitter or the web
  mission service. The web path needs an explicit ARM click, a browser deadman
  and the same gains/home/fresh-sensor/tilt evidence as the console. A camera,
  LiDAR or navigation process must not gain arming authority on its own.
- Automation is advisory. A task may log, wait and publish events; it cannot
  arm, open a device or send a setpoint. Motion, LED, audio and camera steps stay
  disabled until the safety review in [`apps.md`](apps.md) §11. The contract is
  owned by [`apps.md`](apps.md), not by this list.
- No powered run, flash, push, publish or deploy without explicit approval. Bench
  work starts with wheels lifted and the pack disconnect within reach.
- A task is done only when its code, tests and source-of-truth documents are
  updated together. No stubs presented as implemented.
- Every task that changes bytes, pins or numbers updates the owning document in
  the same change.

## Baseline v0.01

The pair in [`releases/pico2w/v0.01/`](../releases/pico2w/v0.01/MANIFEST.md) and
[`releases/stm32f103/v0.01/`](../releases/stm32f103/v0.01/MANIFEST.md) is the first
minimally working release. The robot balances and drives from the USB console.
The Pico image already contains the CRSF radio task and the mission-link codec,
but neither has been verified against hardware. At that freeze the Raspberry Pi,
camera, LiDAR, web UI and power management did not exist yet; the mission
milestones below track what has landed since.

| Area | State at v0.01 | Evidence |
|---|---|---|
| Balance and console drive | Working on the bench | [Pico manifest](../releases/pico2w/v0.01/MANIFEST.md), [STM32 manifest](../releases/stm32f103/v0.01/MANIFEST.md) |
| Radio / CRSF | Code present, hardware unverified | `firmware/pico2w/fw/app/src/radio.rs`, `fw/codec/src/crsf.rs` |
| Pico ↔ RPi mission link | Codec and Pico task present; host transport missing | `fw/app/src/mission.rs`, `app/xbot-node/` |
| Mission computer | Not integrated at the freeze | `deploy/mission/` now installs the service and page |
| Network, web UI | Not started at the freeze | M5–M8 now run the service and page on the Pi |
| Camera, LiDAR | Not selected or owned | [`bom.md`](bom.md) |
| Power for mission hardware | Single LM2596HVS 5 V rail; no mission switch | [`hardware.md`](hardware.md) §5 |
| Firmware release process | Frozen pair v0.03 | [`releases/README.md`](../releases/README.md) |

## Current v0.03

The pair in [`releases/pico2w/v0.03/`](../releases/pico2w/v0.03/MANIFEST.md) and
[`releases/stm32f103/v0.03/`](../releases/stm32f103/v0.03/MANIFEST.md) keeps the
working balance, console drive and runtime home calibration of `v0.02`, fixes
the watchdog re-arm path and grows `DETAIL` to 47 bytes so the host can name the
counter-only guards. The STM32 image is byte-identical to `v0.02`, so only the
Pico half changes. Mission service `v0.1.7` introduced the 47-byte frame and
rejects the old 31-byte one; `v0.1.8` clears that rejection once frames decode
again instead of keeping the prompt on screen.

`main` is ahead of that frozen pair. It adds the SWD and mainboard diagnostics in
the mission service (source and deployed `0.1.79`, with semi-managed degraded
web-link control and the forward ToF gate enabled), the forward ToF assist
described in section T, the motion indicator in section L, a bounded I2C access
in the BNO055 task with boot-time bus recovery and a persistent 22-byte
calibration profile restored across resets, the explicit zero-command `HOLD`
condition with bounded compensation, post-arbitration setpoint ramp and P7
`HOLD_STATUS` bound/rollback telemetry (`motion.md` §4.4), the
read-only BQ34Z100-G1 pack
gauge in section B, the unified mission journal with gauge history, the
capture-only audio and noise log in [`voice.md`](voice.md), HTTPS with a local
CA, and the Rust FOC port beside the C tree. None of that is in a frozen release
yet.

## Milestones

| Milestone | Outcome | Depends on |
|---|---|---|
| G0 | Decisions below are closed | — |
| G1 | Radio controls the robot without the USB console, failsafe verified | R1–R6, R8 |
| G2 | RPi runs the mission service on a dedicated power rail | W1–W3, M1–M4 |
| G3 | AP+STA network and responsive web dashboard/control | M5–M8 |
| A | Scheduled tasks, audit and a validated app catalog run locally without gaining control authority | M6–M8 |
| G4 | Camera stream integrated in the dashboard | C1–C4 |
| G5 | LiDAR mapping and waypoint navigation with manual takeover | N1–N7 |
| G6 | Mission sleep/wake and power-cut resilience | W4–W6 |
| G7 | Compute upgrade decision if Zero 2 W is saturated | N4, N7 |
| G8 | Pack gauge monitor in the header and Settings, multi-day history (30 days by default) and journal energy totals | B1–B4 |
| G9 | Condition-aware motion: zero-command hold, soft ToF braking, validated surface profiles and bounded adaptation | G5, T7 |

## R — Radio control

Goal: the transmitter drives and arms the robot with a verified channel map and
failsafe, without the USB console. The code path already exists; most tasks are
hardware verification, configuration and safety proof.

| ID | Task | Status | Done when |
|---|---|---|---|
| R1 | Bind the LiteRadio 3 Pro and XR1 on the same ELRS major version; record firmware versions and binding method | done: TX 3.3.2 / RX 3.5.2, FCC both ends, bind by button, no bind phrase; minors differ | Link is bound, `FAULTS RADIO` does not grow with the TX on, and CRSF frames decode |
| R2 | Move channel indices out of the codec constants or explicitly justify a compile-time map; validate unique, in-range channels | done | Channel assignment is owned by `protocol.md`; indices live in `[radio]`, the build and codec reject duplicates/out-of-range, and tests decode a remapped frame; the assembled link decodes the compiled map (CH1/CH3/CH5) live on the Settings → Radio card |
| R3 | Calibrate `[radio]` endpoints and the throttle window from the TX channel monitor | done | The `RADIO` console monitor and the web Settings → Radio card show raw channels, the decoded arm gate, the launch interlock, the normalised axes, the compiled `[radio]` map and receiver UART/CRC diagnostics; centre, half-span, arm threshold and throttle window are measured; a missing/wrong map is rejected at boot |
| R4 | Add arm-switch edge semantics, a rearm inhibit and a throttle-down interlock | done | A held arm switch cannot rearm after a fault; low→high is required; an edge with the throttle up or the steer off-centre is refused and needs a fresh cycle; tests cover it (`ArmLatch` in `fw/codec/src/radio.rs`); the refusal and the fresh-cycle arm were exercised on the bench |
| R5 | Configure and test the transmitter failsafe | done | TX power-off zeroes setpoints, balancing continues, and the fault counter records the loss once; verified on the assembled link, see step 5 of `getting-started.md` §8 |
| R6 | Decide radio-vs-mission precedence and update arbitration | decided: radio reasserts for `radio_reassert_ms` | Radio stick deflection can interrupt an autonomous setpoint within `radio_reassert_ms`; the arbitration tests cover it |
| R8 | Range, antenna placement and EMC check | planned | Usable range is recorded; CRC/link faults do not rise at the expected distance |
| R9 | CRSF telemetry back to the transmitter (battery, state, link quality) | done | Battery `0x08` (voltage, current, consumed mAh, voltage-estimate percent) and state text `0x21` are sent on UART1 TX every `[radio] telemetry_period_ms`, documented in `protocol.md` and covered by host tests; the handset discovers and displays `RxBt` and `FM` on the assembled link (`getting-started.md` §8 step 6). Link quality stays the receiver's own `0x14` |
| R10 | Reverse from the transmitter | done | The two driving axes share the sprung right stick: vertical is a signed speed command (centre zero, up forward, down reverse) and horizontal steers. The arm interlock moved from the old bottom stop to "right stick centred", so reverse no longer costs the launch check, and a released stick always commands zero. Bench-verified 2026-12-13 with arm and a reverse deflection on the lifted wheels (`getting-started.md` §8 step 7); the web and console setpoints keep their own reverse range |
| R11 | Clear a latched fault without the USB console | planned | A latched `FAULT` blocks arming from every authority, but only the console `CLEAR` or a power cycle returns it to `IDLE`; an observed hot-plug latched `mainboard_link_lost` while the radio was the only input, and the web could not recover it. Decide between a radio/web clear gated on the fault source being healthy again and keeping the reboot rule, then record it in `safety.md` |

Radio link-loss policy (D7): a lost transmitter while radio-armed leaves the
robot balancing with zero setpoints. Returning frames require a fresh arm-switch
edge with the right stick centred before radio authority
resumes; a switch held high through the gap cannot re-arm the robot. No link-loss
timer enters `DAMPING`/`FAULT`; cutting the bridges mid-balance would make the
robot fall. This is recorded in `safety.md` and `protocol.md`, and R5 verified it
on the assembled link: cutting the transmitter while radio-armed kept the state
in `BALANCE` with zero setpoints and counted one `radio_failsafe`.

## M — Mission computer

Goal: a Raspberry Pi Zero 2 W runs a local mission service, network and web UI,
and proposes setpoints inside the existing authority window. The Pico remains
the only arming and motor authority.

| ID | Task | Status | Done when |
|---|---|---|---|
| M1 | Define the RPi ↔ Pico harness: UART cross-connect, ground, power-enable and shutdown handshake pins | planned | Pins are recorded in `wiring.md` before wiring; the RPi cannot backfeed the Pico |
| M2 | Build a reproducible headless Raspberry Pi OS image with read-only root or overlayfs, SSH keys only, no default password | in progress | Provisioning and first-boot scripts exist; cold-boot and power-cut durability still need an image-level test |
| M3 | Implement the mission transport in `xbot-mission`: COBS + CRC-16, UART, sequence/age/range validation, reconnect and systemd unit | implemented, bench soak pending | 30-minute soak has no CRC errors; unplug/replug recovers; stale frames are rejected |
| M4 | Extend mission telemetry for the dashboard and navigation | implemented, hardware check pending | Pico sends continuous telemetry even without a fresh setpoint; fields and golden vectors are in `protocol.md` |
| M5 | Network script/service: AP and STA concurrently, DHCP/DNS, NAT/firewall, fallback when either side fails | implemented, driver matrix pending | Test matrix passes: no network, known router, AP client, both, wrong password, router loss |
| M6 | Web server in Rust with embedded assets, cookie authentication, polling telemetry and a deadman setpoint API | implemented, bench check in progress | After the first accepted tick, a browser tick stall enters degraded hold at reduced manual speed with arm authority retained and the Pico ToF gate active, while autonomous navigation keeps fresh follower speeds, then ramps back when ticks resume; stale telemetry, mission UART link loss, Pico authority loss, sleep and explicit STOP/DISARM release authority; endpoints are documented |
| M7 | Responsive dashboard and control UI | implemented, device check pending | Works at phone and desktop widths; the horizon and compass share one row above the stick; touch targets, reconnect and release-on-blur are tested |
| M8 | Service operations: logs, health, restart policy, bounded storage, firewall review | implemented, firewall review pending | Service survives reboot and crash; open ports and credentials are documented |
| M9 | Radio setup in the app: channel roles and stick/switch calibration | planned | The Settings → Radio card gains a guided pass that walks each control, captures raw extremes, and proposes the `[radio]` block (`steer_channel`, `throttle_channel`, `arm_channel`, `center`, `half_span`, `arm_threshold`, `arm_stick_window`) with the same validation the codec applies; the operator copies it into `robot.toml` and rebuilds, because the map stays compile-time and is never rewritten at runtime. The page stays display-only: it never arms, disarms or commands a setpoint, and proposed values are shown, not applied |

Authority rule for M6/M7: the web UI may request mission authority with an
explicit ARM click, but the Pico applies the same gains, home, fresh-sensor and
tilt gate as the console and refuses while another authority is armed. The web
tick path and the Pico authority window are independent deadmen. After the
first accepted tick, a browser tick stall enters degraded mode: the mission
service keeps arm authority and the last manual command at a reduced speed
fraction while the Pico forward ToF gate stays active, then ramps back when
ticks resume; autonomous navigation keeps its fresh follower setpoints at full
speed.
STOP/DISARM, sleep, stale telemetry, link loss, Pico authority loss and a
startup deadline before the first tick still release authority. The web UI must
not present STOP as an emergency stop; the pack disconnect remains the
emergency path. The automation layer in § A inherits the same rule and adds no
new arming path.

Radio setup note for M9: the `0x0A` frame already carries all 16 raw channels,
so calibration needs no protocol change. The guided pass takes `center` and
`half_span` from the throttle's measured stops, `arm_threshold` from the midpoint
of the switch's two levels, and `arm_stick_window` from the slop around centre, then
checks the result against the codec rules (distinct in-range channels,
`center >= half_span`, `center + half_span <= 2047`, `arm_threshold > center`,
`0 < arm_stick_window < 2 * half_span`). The proposed block is text for
`robot.toml`; applying it means a rebuild and a flash, so a page mistake cannot
desynchronise the running firmware.

Network policy: the manager joins the last saved uplink, then any other saved
network in range, and keeps that station link. On a dual-vif radio (Zero 2 W,
Pi 4/5) it also serves the access point on `uap0` beside the uplink; on a
single-vif radio (Pi 3B, Pi Zero W) the two roles are exclusive, because that
radio drops every client when an access point runs beside a station. With no
saved network it serves the access point on `uap0` or `wlan0`. The AP is
WPA2-PSK with CCMP only, PMF disabled and pinned to the station channel when one
exists (channel 7 otherwise); NetworkManager's default WPA2/WPA3 transition mode
with a TKIP group cipher is rejected by clients. A failed activation recycles the
radio once and retries. The
watchdog samples the uplink every 10 s and starts the hotspot after 60 s
without one, but never reruns the manager while an AP is active, so the AP BSSID
stays stable. NAT and forwarding are explicit (`iptables`/`nft`,
`ip_forward=1`, `FORWARD` accept rules) so AP clients keep internet when another
firewall owns the policy; the AP subnet is `192.168.11.0/24`. `install.sh`
prepares NetworkManager, writes `/etc/xbot/network.conf`, enables both units and
starts them. The implementation is independent and no sibling project is a build
dependency.

## B — Battery gauge (BQ34Z100-G1)

Goal: a TI BQ34Z100-G1 coulomb counter reports pack voltage, current, state of
charge, temperature and flags from the mission computer, without entering the
control or safety path. The BMS still protects the pack and the Pico still owns
the voltage thresholds in `robot.toml`. Facts are owned by
[`bq34z100.md`](bq34z100.md), pins by [`wiring.md`](wiring.md), and inventory by
[`hardware.md`](hardware.md) and [`bom.md`](bom.md).

The gauge is monitor-only: no reading may arm the robot, gate a setpoint or
raise/lower a limit. A missing or failed gauge leaves balance and mission
control unaffected.

| ID | Task | Status | Done when |
|---|---|---|---|
| B1 | Wire the gauge to Pi I2C1 `0x55` with the 1 MΩ / 22 kΩ divider and the salvaged 5 mΩ low-side shunt and filter | done | `i2cdetect -y 1` answers `0x55`; pin, divider, shunt and decoupling rows are recorded in `wiring.md` and `bom.md` |
| B2 | Configure Data Flash for 10s2p (4400 mAh, 158 W·h, Qmax, voltage divider, CC gain/delta), calibrate voltage and current, and seal | done: voltage and current calibrated after the divider and shunt re-solder; full-range and SOC validation pending | Readback matches Section 5.1 of `bq34z100.md`; `Control(0x0000)` reports sealed; voltage tracks a multimeter at two no-load points and current tracks a known load |
| B3 | Read the gauge in the mission service and show it in the header and Settings card through `GET /api/gauge` | done | Voltage, current, average current, SOC, remaining/full capacity, temperature and decoded flags appear; a missing gauge reports an error without affecting control |
| B4 | Keep a configurable multi-day voltage/current history (30 days by default) with separate charged and discharged totals and embed a fresh gauge reading in the unified 1 Hz mission journal | done | `GET /api/gauge/history` downsamples the ring to 900 points and reports charged/discharged mAh and Wh per selected period, reconciling Pi-off gaps from remaining capacity; the ring persists through `[gauge] history_file` across restarts; `GET /api/log/history` reports per-mode energy and charge only while the reading is fresh; the mission log retains 64 MiB × 32 archives by default |
| B5 | Validate full-charge voltage, the BMS charge path, full-range current, shunt temperature and SOC/capacity accuracy | planned | A 42 V full-charge reading matches a multimeter; charge current flows through the shunt or the bypass is documented; a ≤20 A load is within tolerance and the shunt stays inside its thermal rating |
| B6 | Power the gauge from its own 3.3 V LDO directly from the battery instead of the Pi 3V3 rail | planned | Gauge supply is independent of the Pi rail; `wiring.md` and `hardware.md` drop the temporary wording |
| B7 | Decide whether gauge SOC enters Pico telemetry as a monitor value | backlog | The decision is recorded in `protocol.md` and `safety.md`; any such value stays display-only and never gates an arm request or setpoint |

B1–B4 are implemented and host-tested; B5 is the remaining bench evidence. B7
is not a control-path task and must not create a second battery authority.

## A — Mission automation and application catalog

Goal: the mission service can store, schedule and audit small procedures and
register validated applications, without gaining any control authority. The
design contract, schemas and safety rules are owned by [`apps.md`](apps.md);
this section tracks implementation and evidence only.

| ID | Task | Status | Done when |
|---|---|---|---|
| A1 | Data root and file store: `apps/`, `tasks/`, `runs/`, permissions, atomic writes, corrupt-file quarantine | planned | Restart preserves tasks and scheduler anchors; an interrupted write leaves the old or the new file; corrupt definitions are quarantined and reported |
| A2 | Domain model `Task`/`Trigger`/`Step`/`Run` with strict validation | planned | Unknown fields, kinds and limits are rejected; round-trip and validation tests cover every documented rule |
| A3 | Scheduler: interval and five-field schedule, durable anchors, no catch-up burst, one active run per task | planned | Tests cover due/not-due, overlap, downtime, clock jump and restart; a slow run cannot queue a burst |
| A4 | Executor: `log`, `wait`, `emit`, cancellation, timeout, global concurrency cap, dry-run | planned | Tests cover cancel during `wait`, timeout, cap, dry-run with no side effects, and a refused unknown step |
| A5 | Audit history: bounded JSONL, in-memory tail, `interrupted` recovery | planned | Partial last line is discarded; rotation is bounded; a run active at shutdown is marked `interrupted` |
| A6 | `/api/v1` task and run API with session auth and documented errors | planned | HTTP tests cover 400/401/404/409/429/503; no endpoint accepts a shell command, device or raw setpoint |
| A7 | Tasks card in the web UI: list, create, edit, enable, run, cancel, history | planned | Phone and desktop widths work; validation errors are shown inline; the editor has no motion fields |
| A8 | Application registry: scan `apps/*/app.toml`, validate manifest and capabilities, expose `GET /api/v1/apps` | planned | Invalid or over-privileged manifests are rejected and reported; version 1 does not execute `entry` |
| A9 | Safety review for motion, LED, audio and camera steps | decision | `safety.md` defines the operator lease, takeover, obstacle stop and expiry; limits are in `robot.toml`; tests are agreed before any motion code |
| A10 | Rhai scripting host behind the capability boundary | backlog | A script can call only granted capabilities; operation, memory and wall-clock limits are tested; filesystem, network and device access are denied by default |

The first usable slice is A1–A7. A8 may land beside it because it is read-only.
A9 must close before any step beyond `log`, `wait` and `emit` is accepted. No
item in this section creates a second arming path.

## W — Power, sleep and wake

Goal: every module has a measured, protected rail; the mission computer can be
powered down and woken without risking the balance authority or the SD card.

| ID | Task | Status | Done when |
|---|---|---|---|
| W1 | Measure idle and peak current for Pico, XR1, BNO055, ToF, RPi, camera, LiDAR and hub | planned | Budget is recorded in `hardware.md`/`bom.md`; peak has margin |
| W2 | Harden the shared LM2596HVS 5 V rail and split a fused mission branch: load switch, TVS and reverse-polarity protection | planned | RPi boots from the pack; Wi-Fi/camera/LiDAR peaks do not brown out the Pico |
| W3 | Implement the mission power handshake: Pico enables the rail, RPi reports alive and requests shutdown, Pico cuts after a grace timeout | planned | 100 power cycles without SD corruption; a hung RPi can be cut; the Pico is unaffected |
| W4 | Define sleep policy and wake sources | planned | Armed state never sleeps; idle timeout, wake latency and false-wake behaviour are documented |
| W5 | Battery and thermal policy: warning, derate, graceful mission shutdown, quiescent drain and storage procedure | planned | Mission shuts down before the BMS cutoff; temperatures and drain are measured |
| W6 | EMC and grounding check with the full mission load | planned | No new CRC faults, brownouts or ground loops; antenna placement is recorded |
| W7 | STM32 mainboard sleep and wake | planned | Baseline keeps the stock board powered with disabled command frames so web wake stays immediate, and wake still requires an explicit ARM. A real STOP/STANDBY path is added only with a recorded Pico→STM32 park/wake line in `wiring.md` and STM32 firmware changes; verify that inactivity poweroff and the physical power button are not bypassed, and never sleep while armed or in `BALANCE`/`DAMPING` |
| W8 | ToF rail shutdown and wake cost | planned | `LPn` parking (`stop_ranging()` then `LPn` low, `VIN` stays on 5 V; wake re-runs `Sensor::init()` and the 8x8 configuration) is already implemented. Measure parked drain and decide whether a load switch on `VIN` is worth losing fast wake; record the wake latency to the first fresh frame and a stale gate on the way down |

The Zero 2 W has no suspend-to-RAM. The practical low-power state is a rail cut
with a cold boot on wake. Wake sources are the console, radio activity, a
physical button, a schedule or the Pico's future microphone; a sleeping RPi
cannot wake itself from the web. Voice capture on the Pi today is
[`voice.md`](voice.md) V1; the microphone is verified but wake is not
implemented, so the sleep policy is unchanged. Do not sleep the
Pico while armed. Pico dormant mode is a later optimisation and needs
measurement, not an assumption.

## C — Camera

| ID | Task | Status | Done when |
|---|---|---|---|
| C1 | Select the CSI camera and mount it rigidly with vibration isolation | planned | Part is owned and in `bom.md`; FOV and focus are recorded |
| C2 | Capture and stream pipeline on Zero 2 W: hardware H.264/WebRTC with MJPEG fallback | partial: on-demand MJPEG via `rpicam-vid`/`rpicam-still` is implemented and host-tested with fake commands; hardware H.264/WebRTC and on-hardware 720p measurement pending | 720p at a usable frame rate with measured CPU and temperature |
| C3 | Dashboard tile, snapshot and optional explicit recording with a storage cap | partial: Drive tile, manual/opt-in event snapshots, quota pruning, idle stop, viewer detach/reattach across reload/Settings/hidden tab and advisory vision are implemented; automatic restart after a capture-process error and explicit bounded recording pending | Viewer reloads and returns reattach while the backend is active; a capture error stays in `error` until restart; no recording by default; event snapshots off until enabled; storage is bounded |
| C4 | CPU/thermal/latency verification with the mission service and LiDAR running | planned | Camera does not starve telemetry or navigation; latency and throttle behaviour are recorded |

Camera is read-only perception. It must never feed the balance loop or hold
arming authority. The implemented path is described in [`camera.md`](camera.md).

## N — LiDAR and navigation

Goal: a 360° LiDAR on the mission computer feeds an own Rust navigation stack.
Perception and safety stay on the robot; SLAM and planning may run on the robot
or on a command post over Wi-Fi, because the navigation engine only sees scans,
odometry and a goal — never a serial port.

The authority model does not change. The engine proposes `cmd_vel`; the mission
service holds the operator lease; the Pico arbitrates and expires mission
authority on its own; the radio stick always wins. A lost Wi-Fi link therefore
stops autonomous motion without any special code on the robot.

Sensor facts, wire format, mounting and angle convention: [`lidar.md`](lidar.md).
The I/O-free driver core is `app/xbot-lidar`; the live transport is a task inside
`xbot-mission`; the navigation engine is an I/O-free `xbot-nav-core`, and the
mission service pumps it in-process. N6 adds `xbot-command`, which runs the
same maths on a command post over the robot's authenticated HTTPS service.
Recordings are JSONL through `xbot-record`. Pose convention, odometry model,
calibration steps and the record schema are in [`navigation.md`](navigation.md).

| ID | Task | Status | Done when |
|---|---|---|---|
| N1 | LiDAR driver: USB transport, frame parser, CRC, revolution builder, health counters | partial: recovery, backoff and a portable soak harness covered without the sensor; the 30-minute hardware soak, supply current and Pi figures pending | Thirty-minute soak: zero CRC errors and missed revolutions, hot-plug recovers, the dashboard tile shows the counters; parser and scan tests green |
| N2 | Odometry from wheel ticks and gyro yaw, calibration values in `robot.toml`, one monotonic clock for scan, pose and recording | partial | Drift is measured on a known path; scan and odometry stamps agree within 20 ms; a recorded run replays through the same parser |
| N3 | Scan matching on a distance field, keyframes and pose output | implemented, CPU measurement pending | Synthetic room: pose within ±2 cm and ±1°; CPU measured on the Zero 2 W |
| N4 | Occupancy map, localization, path planning, pure-pursuit control and supervisor | partial: algorithms, service wiring and mapping tool complete; room run pending | A room map is saved/loaded and the robot reaches three waypoints; stick takeover and link loss produce zero |
| N5 | Loop closure and pose-graph optimisation | implemented | A 20 m loop closes within 0.2 m; one-room maps work without it |
| N6 | Command post: the same navigation binary on a PC or second Pi, robot only executes | code complete, robot run pending | Mapping and planning run over Wi-Fi; the robot still balances without the host |
| N7 | Field runs, map reuse and the compute decision | planned | An apartment map is reused on a later run; G7 picks a larger Pi only if measured CPU or RAM demand it |

N1's software side is now closed without the sensor. The retry loop takes the
port from a closure, so the suite replugs a duplex pipe and checks what a pulled
cable actually produces: a reopen with the motor command re-sent and the
counters kept, a half revolution dropped across the gap, a shutdown while the
device is missing, and a backoff that doubles from 0.5 s to 4 s. The parsing cost
is measurable on any host with
`cargo run -p xbot-lidar --release --example soak -- 30`, which folds thirty
seconds of synthetic full-rate stream through the production parser and fails on
a lost turn or a moved counter. What remains is the adapter, its supply current
and the same numbers on the Zero 2 W.

N2 is code-complete without hardware: the service integrates DETAIL into a pose
(`xbot-nav-core`), the pose stays explicitly uncalibrated until the bench
geometry exists, and `[recording]` writes scans, raw odometry and health into one
JSONL file per start. `xbot-map` replays a file through the same odometry model
and reports the end pose. The bench geometry is now measured in `robot.toml`
(see its `[geometry]` comments); what remains is the drift run on a known path.

N3 is code-complete without hardware: `match_scan` aligns a scan against a
keyframe distance field, `KeyframePolicy` decides when the reference scan must
advance, and the synthetic room holds the pose within 2 cm and 1° in the tests.
What remains is the Zero 2 W run of
`cargo run -p xbot-nav-core --release --example scan_match_timing`; the host
figure is not a substitute. The mission service navigation loop is covered
under N4; it now has calibrated wheel geometry to feed the matching prior.

N4's algorithms are code-complete without hardware. `OccupancyMap` accumulates
per-cell log odds from ray-traced beams, classifies cells at configured
thresholds and encodes to a versioned, checksummed file format; `MapLocalizer`
rasterises the occupied cells once and aligns each live scan to the saved map
from the odometry prior; `plan_path` runs A* over the passable cells and
shortens the result by line of sight, with unknown cells blocked by default and
an optional clearance margin; `Follower` turns a path and pose into wheel speeds
and rotates in place when the target is behind; `Supervisor` drives only from a
fresh scan, a trusted match and a path, and every refusal is zero wheel speeds;
`Navigator` runs the loop over a saved map with distance-based replanning and a
rate-limited retry for a refused goal. The tests cover a synthetic room,
occlusion, out-of-grid returns, the evidence clamp, every damaged-file case, a
scan localised on a map built from three revolutions, a path around the only
gap, a refused diagonal squeeze, a corridor narrower than the clearance, a
closed-loop drive along a straight path and around a wall with the odometry
model, each supervisor hold, and a full loop from a deliberately wrong prior to
arrival at the goal. The mission service now pumps that loop in-process when
`[navigation]` is enabled: the map is loaded once, the page posts a goal and
keeps the arm lease alive with a `nav` heartbeat, and every hold reaches the
wheels as zero. `xbot-map` closes the other half: it replays a recording with
the same odometry policy, integrates each revolution and writes the checksummed
map file, refusing a run without the bench geometry and a scan whose bins
disagree with its meta line. A `--goal` on the same command replays the map the
robot would load and asks the same planner about a waypoint, so a refused goal
is visible before the wheels move. What remains is the room run on the robot.

N5 is code-complete: `xbot-nav-core` owns an I/O-free SE(2) pose graph with a
dense Levenberg–Marquardt solver and anchor node 0, plus a loop detector that
gates keyframe candidates by node gap, distance and heading, matches the new
keyframe points against an older keyframe's distance field and accepts a loop
edge only inside the convergence, RMS, inlier and correction trust gates.
`xbot-map`'s wheel replay modes retain integrated scans, add keyframes, optimise
when a loop edge exists and rebuild the occupancy map from corrected poses;
without a loop edge the existing map is kept. The replay test closes a 20 m loop
and asserts final pose and rebuilt-map consistency within 0.2 m. The mapping
snapshot, saved-map metadata and `xbot-map` output now report keyframes, loop
closures and graph corrections.

N6 is code-complete with tests on both sides: `xbot-remote` defines the
versioned observation feed and setpoint request; `xbot-mission` serves
authenticated `GET /api/remote/observation` and `POST /api/remote/setpoint`,
refuses remote setpoints unless `[navigation] remote = true` and the arm lease,
sleep, STOP and local navigation gates allow them, keeps manual non-zero ticks
off while remote owns the wheels, and expires silent remote motion to zero
without releasing the Pico arm heartbeat. `xbot-command` adds the local-CA TLS
client, feed timeline, remote map and navigation sessions, and the `map` and
`navigate` CLI modes; it posts zero on failures/exit, derives navigation
constants from `robot.toml` at build time and never arms the robot. What remains
is the Wi-Fi command-post run on the robot.

Order matters: N4 gives "drives around one room" without loop closure, N5 makes
larger maps consistent, N6 moves the heavy part off the robot. The first three
steps are identical whether SLAM later runs on the robot or on the command post,
so the same maths is reused on both hosts.

The Zero 2 W has 512 MB RAM and no PCIe. A full ROS 2 Nav2/SLAM stack is not a
safe assumption; the Rust stack is sized to fit, and G7 chooses a larger Pi or
compute module if measurements say otherwise — the same binary, a bigger host.

## T — Forward ToF (VL53L5CX)

Goal: a forward-facing multizone ToF gives the Pico a local obstacle-distance
source, so a radio- or mission-driven robot can stop before a wall even when the
Pi link is down. The final home is the Pico: radio control never traverses the
mission computer, so a Pi-only sensor cannot protect a radio-driven robot. The
Pi is a bring-up and dashboard consumer only.

The shipped grid is 8×8: 64 zones travel as five 15-zone chunks in
`TOF_GRID` (`0x0E`), one chunk per 20 ms tick, so a complete frame reaches the
dashboard at 10 Hz while the sensor captures at up to its 15 Hz 8×8 maximum.
The legacy 4×4 `TOF` frame (`0x09`) stays decodable for an older Pico image
and expands to the 8×8 display grid. The gate already works on 64-zone
slices.

The sensor is an assist, not a safety-rated interlock. It may only remove
forward motion; it never arms, never raises a speed limit and never replaces the
pack disconnect. Sensor loss is a warning, not a fault that disables the robot,
unless the safety review decides otherwise.

| ID | Task | Status | Done when |
|---|---|---|---|
| T1 | Identify the received module: supply and I/O voltage, `LPn`/`PWR_EN`/`INT`, factory address `0x29`; record it in `hardware.md` and `bom.md` | partial | Photos show `VIN GND SCL SDA INT LPn` and a 5-pin LDO; measure the LDO output and idle SDA/SCL before the first 5 V feed |
| T2 | Assign a dedicated Pico I2C bus and the exposed `LPn`; record in `wiring.md` before wiring | done | I2C0 on GP21 SCL / GP20 SDA, `LPn` on GP18, `INT` optional on GP19, all in one contiguous header block; BNO055 stays alone on I2C1 |
| T3 | Bring the module up on the Pi with ST ULD: 8×8, real range, FoV, current, floor false positives | planned | Range, current, FoV and a floor-zone mask recommendation are recorded; module firmware version is logged |
| T4 | Pico task: pinned pure-Rust `vl53-8x8` driver on I2C0, boot-time upload off the balance path, latest-value snapshot and retry logging | code complete, hardware unverified | Boot never waits for the sensor; 8×8 at the configured rate up to 15 Hz; I2C errors retry without touching the control loop; the balance-step timing is unchanged |
| T5 | Host-tested obstacle gate in `xbot-core`: masked zones, enter/clear hysteresis, staleness; applied after arbitration and before the controller | done | Tests cover trigger, hysteresis, floor mask, invalid target status and a stale sensor; the gate zeroes the setpoint, never the bridges |
| T6 | `TOF_GRID` mission frame `0x0E` (chunked 8×8 distance and status) plus an 8×8 dashboard tile; legacy `TOF 0x09` stays decodable; no `DETAIL` change | done | Golden tests on both sides; unknown-type hosts ignore it; the tile shows all 64 zones, frame age, nearest zone and the blocked flag |
| T7 | Safety review: trigger semantics, reverse escape, sensor-loss policy and radio interaction | in review | `safety.md` defines the gate; operator takeover and the pack-disconnect rule are unchanged; `[tof] enabled` stays one flip away |

T3 is a temporary bench step. It de-risks the module and the microcode upload but
does not create a second control path.

## P — Motion profiles and adaptive driving

Goal: condition-aware motion built from validated, bounded profiles without
adding a second authority. The Pico keeps ownership of balance, arming and
limits; profiles select numbers from `robot.toml` or bounded runtime mission
values that the Pico validates and clamps; sensors and the mission computer
may only reduce motion or select bounded profiles inside compiled envelopes.
Design contract, principles, profile model and safety invariants are in
[`motion.md`](motion.md).

| ID | Task | Status | Done when |
|---|---|---|---|
| P1 | Motion diagnostics and profile contract: telemetry fields, analysis of existing 50 Hz captures, proposed `robot.toml` profile schema and protocol changes | done | The 50 Hz `MOTION` (`0x11`) frame is documented in `protocol.md` and emitted by the Pico; `xbot-mission` decodes it and records runtime-toggled bounded JSONL runs from the web UI; `xbot-metrics` extracts drift, tracking, slip, ToF/LiDAR and profile-fallback features into a report and candidate set; `robot.toml` and schema changes are recorded in the owning documents |
| P2 | Zero-command hold and smooth ramps: explicit `HOLD` condition, bounded compensation, rate-limited setpoint changes | implemented in code and unit-tested, powered bench pending: Pico-owned `HOLD`/`HoldController`, post-arbitration `SetpointRamp` for all sources, auto-fold removed, persistent trim only through `HOME_CMD`, safety stops bypass ramp, P7 `HOLD_STATUS` telemetry/rollback (`motion.md` §4.4); a wheels-lifted check, powered 50 Hz before/after recording and jitter statement remain | On a level floor zero command stays inside the drift bound with no new oscillation; a slope is not absorbed into the baseline trim; before/after recordings and the jitter statement exist |
| P3 | Forward ToF soft braking: verify the mounted sensor mask, add two-stage slowdown/stop with speed-scaled warning distance and envelope fallback | planned | T3/T7 evidence lands; braking from cruise stays inside the tilt guard; stopping distance is measured; sensor loss leaves balance intact; golden tests cover stages, hysteresis, staleness and fallback |
| P4 | Surface profiles: `dock`, `carpet`, `uphill`/`downhill`, `step`, then `sand`/`grass` | planned | Each profile has a marked test condition, a recording, an acceptance result and a documented fallback; the baseline profile remains stable; no profile changes balance gains without separate evidence |
| P5 | LiDAR speed envelope and docking: per-leg/approach profiles, final creep, dock detection and shutdown contract | planned | Navigation slows smoothly for approach and stops on dock condition; a lost scan/match/path holds zero; the dock interaction with `SHUTDOWN` is recorded in `safety.md`; departure is repeatable |
| P6 | Offline analysis and simulator extension: feature reports, longitudinal friction/slope/slip model calibrated from recordings, candidate filtering | done: `xbot-sim --replay` checks a recorded speed trace against an explicit longitudinal model within a stated tolerance; `--calibrate` runs deterministic bounded coordinate search from explicit model and bounds JSON; `--filter` accepts/rejects `xbot-metrics` candidates against explicit envelope limits and a model-error margin (`motion.md` §8.2); all host-tested and offline-only | The model reproduces a recorded speed trace within a stated tolerance; candidate profiles are accepted/rejected offline with stability margins and envelopes; outputs are candidate sets, never firmware edits |
| P7 | Bounded online adaptation: narrow zero-command compensation with freeze, reset, bound reporting and rollback | implemented in code and unit-tested, powered bench pending: `HOLD_STATUS` (`0x12`) carries active/frozen/at-bound flags, offset, limit and cumulative rollback count; host decode/snapshot/recorder/metrics consume it (`motion.md` §4.4); powered bench recording and evidence remain | Adaptation is inert while moving and after disarm/fault; bounds are reported in telemetry; a tripped monitor restores the compiled default; tests cover freeze, clamp and rollback |
| P8 | Learned advisor (optional): condition classifier or offline advisor proposing a validated profile | partial: host-only `xbot-advisor` labels runs, trains a deterministic model, evaluates labeled hold-out runs and emits advisory proposals (`motion.md` §8.6); real labeled surface runs and any mission-service integration remain | The model only labels or proposes inside the approved profile set; it has no control-path or arming handle; any learned controller needs a separate safety review |

P1 and P2 come first because zero-command creep and hard setpoint steps limit
every later profile. P3 is independent after the ToF mask is verified. P4
starts with `dock` and `carpet`; `sand` and `grass` are last. P6 and P7 are
only useful once P2–P4 produce recorded runs to calibrate and validate
against. P8 does not gate any earlier phase.

## L — Motion indicator (WS2812B)

Goal: one pixel shows what the robot is doing without a cable or a browser.
Direction comes from measured mainboard feedback, not from the commanded
setpoint, so a wheel held still by hand shows the armed blink instead of a motion
colour. The pixel is display-only: it never feeds arbitration, the gate or the
controller, and it never delays the balance tick because it runs as its own 20 ms
task.

The colour codes are fixed rather than configurable: an operator learns one
pattern per condition, and only the motion threshold, blink period and
brightness live in `[indicator]`. `wiring.md` owns the code table and the
priority order.

| ID | Task | Status | Done when |
|---|---|---|---|
| L1 | Wire GP6 directly to the pixel `DIN` and feed the strip from the fused 5.0 V branch through a silicon diode, record it in `wiring.md` and `hardware.md` | done | Pin, diode, conductor and power rows are recorded; `bom.md` lists the diode as owned |
| L2 | Host-tested indication policy in `xbot-core`: measured direction, strict priority ladder, fixed status codes and `[indicator]` tunables | done | Tests cover the threshold, the deadband, brightness scaling, blink phase and every code's priority |
| L3 | Pico task: PIO0 SM2 with one DMA channel, 20 ms poll, console override, boot sweep and one log line per colour change | done | Boot sweeps red/green/blue without a console; `LED BLUE`, `LED RED` and `LED OFF` light the pixel |

The diode-reduced level measurement and the live-mainboard code run were dropped
from scope. The bench evidence is the two checks in [`hardware.md`](hardware.md)
§10.4; the level margins in `wiring.md` remain a design estimate.

## V — Firmware versions and rollback

| ID | Task | Status | Done when |
|---|---|---|---|
| V1 | Freeze the first working pair | done | `fw-v0.01` tag and `releases/pico2w/v0.01/` plus `releases/stm32f103/v0.01/` contain both images, hashes and manifests |
| V1b | Freeze the second pair | done | `fw-v0.02` tag and `releases/pico2w/v0.02/` plus `releases/stm32f103/v0.02/` contain both images, hashes and manifests |
| V1c | Freeze the third pair | done | `fw-v0.03` tag and `releases/pico2w/v0.03/` plus `releases/stm32f103/v0.03/` contain both images, hashes and manifests; the STM32 BIN is byte-identical to `v0.02` |
| V2 | Embed a version string in each image and report it over the console | planned | `STATUS` or a dedicated command identifies the flashed version; tests cover it |
| V3 | Add a release checklist and automated artifact hashing | planned | A release cannot be tagged without both targets, checksums and test evidence |
| V4 | Validate and freeze the Rust FOC port | planned | The bench checklist in `r-foc/PORT_PLAN.md` passes; a release pair ships the Rust BIN with size, hash and rollback |
| V5 | Retire the C firmware | planned | A Rust image (the MIT `foc` tree or `r-foc`) is the released one and passes the bench checklist; the STM32 `Makefile`/fork fetch path, `SOURCES.md` and the C references in the release docs are removed |

Until V2 lands, identify a board by the release tag and image hash, not by
`STATUS`.

## Cross-cutting

- Update `wiring.md`, `robot.toml`, `protocol.md`, `hardware.md`, `bom.md` and
  `safety.md` in the same change as the code they govern.
- Host gates: `cargo fmt --all -- --check`,
  `cargo check --workspace --all-targets`, `cargo test --workspace`,
  `cargo clippy --workspace --all-targets -- -D warnings`.
- Firmware gates: the Pico target workspace tests, host and target clippy, and
  the cross-build; the STM32 build is recorded with its size and provenance.
- A change to the control path needs before/after jitter evidence from a spare
  GPIO or a statement that the path is unchanged.
- Every asynchronous bus access is bounded by a timeout. A sensor that holds the
  bus must degrade to a counted fault and a re-probe, never to a task blocked
  forever on an interrupt that will not fire.
- Security: local-only services, no default credentials, no secrets in git,
  bounded logs and a minimal open-port list.

## Open decisions

| # | Decision | Recommendation |
|---|---|---|
| D1 | Human radio stick vs mission setpoint precedence | Radio deflection overrides mission for `radio_reassert_ms`; this is the safer default |
| D2 | Keep Zero 2 W for v1? | Yes: dashboard, camera, LiDAR driver and the Rust navigation core fit; the heavy map work may run on a command post (N6) |
| D3 | Camera and LiDAR models | LiDAR decided: LDROBOT STL-27L on the Pi USB adapter, see `lidar.md`. Camera model still open; it attaches to the Zero 2 W CSI-2 connector (22-pin 0.5 mm, adapter cable for 15-pin modules), see `camera.md` |
| D4 | AP+STA support on the built-in radio | Not usable on the Zero 2 W: a client beside the station link drops within seconds; the manager runs station or AP, never both |
| D5 | Web auth model | Per-robot password plus session token over the local link; no cloud |
| D6 | Mission sleep | Rail cut with cold boot; wake from console, radio or button; never sleep while armed |
| D7 | Lost radio link while armed | Keep balancing with zero setpoints; returning radio input needs a fresh arm-switch edge with the right stick centred. No automatic `DAMPING`/`FAULT` timer |
| D8 | Navigation stack | Own Rust stack (`xbot-lidar`, `xbot-nav-core`, pumped by `xbot-mission`). ROS 2 is not required; a larger Pi buys headroom, not a stack change, and the navigation host may be the command post |
| D9 | Storage for tasks and runs | File-first TOML plus rotated JSONL; `redb` only if queries outgrow a bounded scan, never bundled C SQLite under the Zig/musl cross-build |
| D10 | Automation scripting | Declarative `log`/`wait`/`emit` first; Rhai behind capabilities next; WASM only for third-party code |
| D11 | Automation authority | No autonomous arming and no direct device access; a future motion step proposes only inside an operator-held lease |
| D12 | Task authoring | Structured UI form plus editable TOML; never a free-form shell or raw setpoint |
| D13 | ToF gate while an obstacle is inside the stop distance | Implemented and enabled in `robot.toml`: clamp the forward component to zero, keep steering and allow reverse; release after `clear_mm` holds for `release_hold_ms`; stale or missing sensor opens the gate. Bench sign check remains. Soft braking design is in `motion.md` §5 |
| D14 | Where motion profiles live and how they are selected | Decided: mission may select a compiled profile and change numeric profile parameters at runtime. The Pico validates every value against compiled hard limits and per-parameter safe envelopes, applies the §3 transition rules, reports the active parameters and falls back to the compiled default on invalid input or stale authority. Hard limits and balance gains stay compiled from `robot.toml` and cannot be widened at runtime |
| D15 | Dock detection, contact and shutdown | Planned: lowest validated speed profile, explicit success condition, interaction with docking `SHUTDOWN` recorded in `safety.md`; station hardware still open |
| D16 | Motor current/temperature telemetry for load protection | Decided and verified in firmware: STM32 mainboard feedback carries per-side DC-link current (`currentR`/`currentL`, A * 100) and calibrated mainboard temperature (`boardTemp`, °C * 10 from the internal sensor; no separate motor-winding sensor exists). Pico `DETAIL` exposes both and `MOTION` exposes the currents; mission decodes `board_temp_c` and `current_r_a`/`current_l_a`. STM32 warning/poweroff thresholds stay disabled (`TEMP_WARNING_ENABLE`/`TEMP_POWEROFF_ENABLE = 0`); load protection may use currents, board temperature, wheel speed, pitch, pack voltage and the gauge |
| D17 | Motion telemetry format | Decided and implemented: a separate 50 Hz `MOTION` (`0x11`) frame with a strict 53-byte payload, golden vector in `protocol.md`; legacy `DETAIL` is unchanged |
| D18 | Ownership of `HOLD` compensation vs home trim refinement | Decided and implemented in code (P2/P7), powered bench pending: the Pico balance task owns the explicit `HOLD` condition and ephemeral bounded offset. The ≥0.20° automatic fold is removed; persistent trim changes only through explicit `HOME_CMD`. Compensation freezes on command/capture/stale feedback, resets on `BALANCE` exit, trim change, tilt fault or disarm, and freezes with `HOLD_STATUS` telemetry (offset, limit, rollback count) at its bound. Pico enforces the post-arbitration ramp limiter for all sources; safety stops bypass it. Thresholds and ramp numbers live in `robot.toml` and need powered bench evidence |

## Out of scope for now

- Arming or direct motor control from the mission computer or web UI.
- Full autonomous operation without a human arm authority and a physical pack
  disconnect.
- Remote internet control, OTA updates and any cloud dependency in the control
  path. A future cloud LLM may propose validated intents, but it never gains
  control authority.
- Switching the robot to the Rust FOC port before it passes the bench checklist
  and ships in a frozen pair. The port itself is tracked as V4.
