# Host applications

All crates here are host-side tools. None is part of the real-time control path
and none can bypass the firmware's safety evidence; the console can request a
heartbeat-gated arm.

## `xbot-console`

Desktop bench console built with `eframe`/`egui`. It opens the Pico 2 W
CDC-ACM port, sends the text line protocol from `docs/protocol.md`, and keeps
the latest value of every section: `CORE`, `IMU`, `MB`, the legacy compact line
and the deferred log ring.

The window follows the JBOT console layout: a fixed safety rail with the state,
arm authority and a large STOP button, a top link bar, a left control rail and
a central instrument panel with an artificial horizon, compass, gauge cards,
status chips, 60-second trend sparklines, detail grids, the firmware log and the
operator event log. The drive setpoint comes from a spring-return joystick with
fine trim sliders; releasing the stick sends zero. On the bench this is the
drive control: forward, backward and both turn directions move the chassis, and
releasing the stick leaves it balancing. Keep tether slack in the direction of
travel, because a taut cable can hold the robot in place while the loop leans
against it.

`ARM` requests console authority and then acts as a 10 Hz heartbeat: the
firmware accepts it only with the `[control]` gains and home present, consent and
fresh sensors, and disarms once the window stops repeating it. The RC transmitter
remains an optional second authority. STOP is always available: it sends
`DISARM`, `SET 0 0`, then `OPERATOR OFF`, and clears the local stick. `Esc`
triggers the same stop.

```sh
cargo run -p xbot-console -- --list
# macOS uses /dev/cu.usbmodem… ; Linux uses /dev/ttyACM0
cargo run -p xbot-console -- --port /dev/cu.usbmodemXXXX
cargo run -p xbot-console -- --demo
# Same bench check without a window; exit code 0 means every step passed.
cargo run -p xbot-console -- --check --port /dev/cu.usbmodemXXXX
```

Select the Pico port and press **Connect**. The link thread raises DTR
best-effort, requests `TELEM ALL`, `PING` and `STATUS`, and retries a missing or
re-enumerated port until the operator disconnects. When the old device name
disappears and exactly one Pico-like port is present, the thread adopts that
port automatically; it never guesses between several candidates. A read that
returns end-of-stream is treated as a disconnect, so a Pico restart does not
leave the console stuck on a dead file descriptor.

Operator consent is off by default. `SET` is disabled until `OPERATOR ON` is
sent; consent is dropped, and the stored setpoint zeroed, whenever the link
closes. Setpoints are normalised like the radio and mission paths (`-1.0` full
reverse/left, `1.0` full forward/right) and expire after
`command_timeout_ms`. `ARM` typed into the raw command box sends the same
request as the button and is checked by the firmware. The same box accepts
`LED BLUE`, `LED RED`, `LED OFF` and `LED AUTO` for an indicator wiring check;
they are display-only and change neither a setpoint nor a limit.

Recording writes two CSV files under `csv/` with a shared millisecond clock:
one telemetry row per 100 ms and one action row per operator event. Every
session also appends to `logs/xbot-events.log`.

A **Bench check** panel runs a fixed script against the connected Pico and
grades every step: `PING`/`PONG`, a parsed `STATUS`, all three structured
telemetry sections, IMU and mainboard ages below 100 ms, `cmd1`/`cmd2` zero in
`IDLE`, `SET` refused without consent, `ARM` refused without gains, recorded home
or consent, out-of-range `SET`
refused, and a consented setpoint that appears in `TELEM CORE` and is cleared by
`OPERATOR OFF`. It also fails if a fault counter grows during the run. It
refuses to start unless the firmware reports `IDLE`, and on any failed step or
loss of fresh `IDLE` telemetry it skips the rest and sends `SET 0 0` /
`OPERATOR OFF`, so it never stores authority on a bench it cannot vouch for. It
never arms or commands motion. Each step shows `PASS`, `FAIL`, `running` or
`skip` with the evidence it saw, and the report stays on screen until the next
run or a disconnect.

The **Motor bench** panel holds an open-loop `MOTOR` demand down only while the
button is pressed. It streams at 10 Hz, sends `MOTOR OFF` on release, consent
change, **STOP** and disconnect, and shows the mainboard's echoed `cmd1`/`cmd2`
plus wheel speed. The firmware scales the demand by
`[bench] motor_speed_limit`, refuses it outside `IDLE`, requires operator
consent and fresh IMU/mainboard data, and disables the drivers when a refresh is
late. It is a wiring and feedback check, not arming: the balance controller is
never involved, and arming still needs the `[control]` gains and the recorded
equilibrium pitch.

Parsing, state and recording are pure and host-tested without a port or a
window.

## `xbot-lidar`

I/O-free driver core for the LDROBOT STL-27L (D800) spinning LiDAR. It turns the
921 600 8N1 byte stream into one polar scan per revolution: vendor CRC-8 with a
test against the full vendor table, a resynchronising frame parser, angle
interpolation across the 360-degree wrap, mirroring and mount-yaw rotation so
bin 0 is robot forward and bins grow counter-clockwise, nearest-return binning
and range filtering.

```text
bytes -> FrameParser -> ScanBuilder -> Scan { ranges_mm, intensities, stamp_ms }
```

The crate has no dependencies and opens no device: the mission service owns the
port, writes `"1"` to start rotation, reads chunks in a dedicated task and hands
them to the parser. That keeps the 50 ms control loop independent of a serial
read and lets the same code replay a recording on a laptop. Sensor facts, the
wire layout and the bench checks are in [`docs/lidar.md`](../docs/lidar.md).

Two helpers keep that honest without hardware. `synthetic` is the frame encoder
the tests share, so a test exercises the real parser against the vendor layout.
`examples/soak.rs` folds a synthetic full-rate stream through the parser and
builder and prints what one second of the wire costs in CPU:

```text
cargo run -p xbot-lidar --release --example soak -- 30
```

## `xbot-mission`

Raspberry Pi web service and mission-link transport. It serves an embedded
single-page UI, opens `/dev/serial0` at `[links] mission_baud`, sends a SETPOINT
frame every `[mission] control_period_ms` and decodes continuous TELEMETRY,
DETAIL, MOTION, TOF and chunked TOF_GRID frames into one JSON snapshot. A separate task owns the LiDAR USB port
at `[links] lidar_baud`, publishes scan health into the same snapshot and never
touches the mission link.

- **ARM** asks for mission authority with flag bit 0. The Pico applies the same
  gains, home, fresh-sensor and tilt gate as the console, and refuses while the
  radio or console already holds authority. The page shows the rejection code.
- The browser sends a control tick while the page is visible. The first tick
  after ARM is allowed the arm-acknowledgement window so a delayed `/api/arm`
  response cannot expire the startup lease before the page starts ticking.
  After that first accepted tick, a tick gap past `[time] command_timeout_ms`
  enters degraded mode instead of releasing authority: the service keeps the
  arm heartbeat and the last accepted manual command at
  `[mission] degraded_speed_fraction` while the Pico forward ToF gate stays
  active, waits for ticks to resume, then ramps speed back to full. An engaged
  navigation route keeps its fresh follower setpoints at full speed. The page
  reports the degraded state, cause, tick gap and ToF gate status. A stalled
  HTTP tick is aborted early enough that the next one can retry. The Pico also
  expires mission authority on its own, and keeps balancing: losing authority
  drops thrust, it does not cut the bridges.
- **DISARM** and **STOP** clear the lease, latch web ARM off and send the
  explicit `MISSION_FLAG_DISARM` bit so the Pico leaves `BALANCE` for `IDLE`.
  The bit travels as a short burst retried once per second until telemetry
  confirms `IDLE`; leaving it asserted would cancel any console or radio
  authority on every frame. Neither button is the emergency stop: disconnecting
  the pack remains that path.
- The header has one status chip for the firmware state, arm authority and
  sleep mode; `IDLE` already means disarmed, so only armed and sleep states add a
  label. The `RADIO` chip hides while the XR1 is absent or before the Pico
  link reports channel frames, the Wi-Fi feedback is
  split into `ROUTER` (Pi↔router station uplink), `AP` (access point↔this
  browser when control uses that channel) and `WEB` (browser↔Pi round-trip
  latency).
- The Drive card shows the attitude horizon and the compass rose side by side,
  with the drive stick below them. The left and right wheel speeds are drawn as
  top-view tire gauges beside the stick: the accent tread lug translates against
  the compiled `limits.wheelSpeedLimitRpm`, centred when stopped, forward
  toward the top and reverse toward the bottom. The Chassis card carries the
  state, the battery, the last Pico fault and the pitch/roll/wheel detail.
- The forward ToF card decodes the chunked `TOF_GRID 0x0E` frame into the 8×8
  grid: it shows all 64 zones with distance and sensor status, the nearest
  masked distance, the frame age and whether forward motion is blocked. The
  legacy 4×4 `TOF 0x09` frame is still decoded and expanded into the 8×8 grid
  for an older Pico image. With the floor filter off, all 64 zones draw real
  returns: masked zones use the distance palette with a dashed outline and
  distance label, and never feed the gate. With no sensor it reads `NO SENSOR`
  and the gate is open; a stale frame reads `STALE` and is a warning, not a
  fault. The gate itself lives on the Pico, so a mission host that predates
  these frames only loses the tile, not the assist. The overlay switches, 180°
  flip and alignment sliders are shared from `/var/lib/xbot/ui-settings.json`.
- The Settings **Tuned working point** card shows the compiled gains, limits and
  guards from `/api/state` `tuning`, the active runtime `TUNE` override, active
  RAM trim against the `robot.toml` baseline, auto-home state and the BNO055
  saved profile/live calibration. Compiled values and the saved profile survive
  reset, power loss and SWD reflash; the RAM home trim (changed only by an
  explicit `HOME_CMD` capture or baseline restore) and runtime `TUNE` are RAM
  only, and Pi settings and the ToF overlay live under `/var/lib/xbot`. The
  ephemeral bounded HOLD offset is never folded into the home trim; its
  `HOLD_STATUS` state, flags, offset, limit and rollback count appear under
  `holdStatus` in `/api/state` and beside each recorded motion frame.
- The Drive **Camera & ToF** card lazily activates the MJPEG stream and manual
  snapshot, with an optional browser-local auto-activate checkbox that starts
  the stream while the card is expanded on the Drive view and stops it when the
  card is collapsed; the Settings Camera snapshots & ToF card holds rotation, the
  event-snapshot opt-in, storage and the snapshot library. A reload, Settings
  visit or brief hidden tab releases the viewer and reattaches while the backend
  stream remains active; stop, logout and the idle timeout kill capture. The
  camera card keeps orientation, advisory vision, stream and snapshot state in
  a compact status strip and folds the perception/ToF notes into a collapsed
  details panel. Details are in [`docs/camera.md`](../docs/camera.md).
- The header pack readout and Settings **Battery gauge** card show BQ34Z100-G1
  live voltage, current, power/direction, state of charge, temperature and
  flags plus the persisted multi-day history with separate charged and
  discharged mAh/Wh totals per selected period. The card's **Poll BQ34Z100**
  checkbox pauses and resumes I2C polling and background sampling at runtime,
  persisted across restarts, while existing history stays viewable; the
  Settings **Audio (I2S)**
  card drives
  capture-only clips and the noise log through `arecord`. Both are monitor or
  perception only and never enter the control path.
- The Settings **Raspberry Pi** card polls `GET /api/rpi` every 2 s while the
  page is visible and shows hostname, model, OS, kernel, uptime, load average,
  CPU cores/usage, temperature, memory, swap and root disk space from procfs,
  sysfs and `df`. Its Shutdown button posts to `/api/rpi/shutdown`
  (session-authenticated) and asks systemd to power off the Pi; the service
  refuses while the robot is armed or balancing, navigation is engaged, a
  bench demand is held or fresh telemetry reports a non-IDLE Pico. A closed
  link or missing fresh telemetry is already offline and does not block
  shutdown.
- The Settings **Raspberry Pi devices** card scans I2C, 1-Wire, USB and UART
  through `POST /api/devices/scan` (session-authenticated) and marks the
  configured BQ34Z100-G1, LiDAR adapter/port and Pico mission link present,
  missing or disabled. I2C uses SMBus quick probes; 1-Wire and USB come from
  sysfs; UART ports are listed and expected devices are checked without
  opening them. **Test BQ34Z100** posts to `/api/devices/gauge-stability`,
  repeats bounded voltage-register reads and reports success rate, min/avg/max
  latency, last voltage, errors and a `stable`/`unstable`/`no-link`/`disabled`
  verdict. Both checks are read-only diagnostics and never change gauge
  polling, setpoints or the Pico link.
- Odometry integrates the STM32 wheel positions and gyro Z from DETAIL into a
  pose with the `xbot-nav-core` model. It reports `uncalibrated` until
  `[geometry]` carries the measured `ticks_per_rev` and `wheelbase_m`; a bench
  build never invents a scale.
- `mission.toml [recording]` writes one JSONL run per service start: the scan,
  raw odometry and health records described in
  [`docs/navigation.md`](../docs/navigation.md). Recording is off by default and
  a full queue drops records with a counter rather than slowing the LiDAR task.
- The Settings **Motion recording (50 Hz)** card toggles a separate runtime
  `motion-<ms>.jsonl` run under `[motion_recording] directory`. It records the
  decoded `MOTION` frames, mission events and LiDAR references for offline
  [`xbot-metrics`](#xbot-metrics) analysis; `GET /api/motion-recording` reports
  the state and authenticated `/start` and `/stop` POSTs toggle it. The run is
  bounded by `max_file_mb`/`max_duration_s`, pruned to `max_files`, and feeds a
  bounded non-blocking queue so a slow card increments `dropped` instead of
  stalling the link. It never arms or changes control and is distinct from the
  startup `[recording]` run and its `REC` chip.
- The merged **360° LiDAR & Live map** card keeps the map large and overlays a
  compact translucent readout along its top edge for LiDAR health (scan age,
  coverage, frames per second) and the live bench map (mode, pose, scans,
  occupied and free cells) in two groups; the remaining counters
  (revolutions, CRC errors, skipped bytes, implausible frames, port opens, map
  skipped/outside/rays, height cells/layers/range), mapping mode/grid settings,
  session notes and saved-map status live in the collapsed **LiDAR counters &
  mapping details** panel. The map fills the card width with its height capped to fit the
  viewport and keeps Fit/zoom controls over its bottom-right corner;
  `NO DEVICE` means the adapter is absent and the service is retrying, and
  `STALE` means no revolution arrived within
  `[lidar] scan_stale_ms`. With `[mapping] enabled = true`, the header
  **Start building map / Stop & save map** button next to the status badges
  opens a fresh
  `mapping-<ms>.jsonl` under `[mapping] directory`, clears the preview and
  records scans, raw odometry and health independently of `[recording]`;
  **Stop & save map** flushes the session, replays it in the configured mode,
  validates and writes `map-<ms>.map` beside it with the production occupancy
  thresholds, and shows the session/saved paths, counts or replay error. The
  default `mode = "wheel"` uses calibrated wheel+gyro odometry from the session
  start as the scan-matching prior with per-scan yaw deskew and wall
  protection; `handheld` and `stationary` remain bench modes for an uncalibrated
  rig. The default grid is 960 × 960 cells at 2.5 cm (24 m × 24 m, about 1.8 MB
  before sparse evidence); the card also switches mapping mode and the 12 m or
  24 m grid while idle (12 m is 480 × 480), and remembers the choice in
  `/var/lib/xbot/ui-settings.json`. In the default `wheel` mode
  the odometry-predicted pose is corrected against the growing occupancy map
  after warmup, so long drives do not double walls; the live preview and the
  saved replay run the same tracker. Wheel-mode tracking health is visible
  while mapping: a header badge (`TRACK WARMUP/OK/RETRY/WARN`), matched and
  rejected counters, last match RMS/inliers/correction, odometry offset and a
  status line, with a warning event after five consecutive rejected matches
  and a recovery event on the next accepted match; the saved map status and
  log include the final replay's matched/rejected counts and warn when a
  session rejects at least 30% of ten or more matches. The live preview runs while
  idle and after a session is stopped, uses the same production thresholds as
  the saved map, so one noisy return cannot paint a thick trail around a static
  wall and an occupied cell takes only a quarter of a free update. The card's
  map view auto-fits the known cells and supports Fit, zoom and drag/wheel pan.
  The **3D** button replaces the old 2D height overlay with an interactive
  perspective view: occupied floor cells are projected as tiles and repeated
  2 cm voxels (at least three hits above an occupied cell) are drawn as
  height-coloured points from blue (low) to red (high), with the pose and
  moving-return arrows in the same scene. Drag orbits, shift-drag or middle/
  right drag pans, the wheel and −/+ buttons zoom, and Fit or double-click
  resets the camera. Notes and saved status also show height cells, band count
  and observed range, and the 3D note reports the repeated-voxel total; missing
  attitude or mount height leaves height evidence empty instead of inventing a
  height.
  Authenticated `POST /api/mapping/start`, `/api/mapping/stop` and
  `/api/mapping/config` drive the controls. While a session is active, manual
  stick commands are capped and ramped by `robot.toml [mapping]`; zero and
  reductions stay immediate. The preview marks moving returns orange with
  direction arrows. Neither a scan nor a mapping session affects balancing or
  the mission lease.
- The Navigation card lists saved `.map` files and loads one at runtime
  (`GET /api/nav/maps`, `POST /api/nav/map`) without a service restart; the
  selection is remembered in `/var/lib/xbot/ui-settings.json`, and a missing
  startup map leaves the task alive so the page can pick one.
- The Navigation card posts a goal in map metres and shows the matched pose,
  path length, wheel speeds, holds and the last plan refusal. The card also
  draws the loaded map; a click fills the goal fields with the cell centre under
  the cursor and posts it, so a waypoint can be placed against the walls the
  planner sees. Shift-click fills the initial-pose x/y fields from the map,
  heading is typed in degrees, and **Set pose** (`POST /api/nav/pose`) binds the
  saved map to the current calibrated odometry while navigation is idle; an
  anchorless map refuses local matches until global relocalization confirms an
  anchor or the operator sets this pose. Posting a goal is
  not arming: the navigator only writes through the ordinary mission gate while
  the page's `nav` heartbeat keeps the arm session alive. A manual tick is
  refused while navigation owns the wheels, and **NAV STOP**, DISARM, STOP or
  startup ARM expiry releases them. After the first tick a browser tick stall
  keeps the goal engaged with fresh follower setpoints at full speed until
  ticks resume. Every hold is zero, and a missing map or an uncalibrated
  wheelbase leaves the manual path untouched.
- Every accepted frame and every service event is appended to a rotating JSONL
  archive under `[logging] directory` and mirrored to the **Live tail** in the
  **Mission log** panel; telemetry and detail rows can be hidden there. DETAIL
  is archived every tenth frame (1 Hz at the 10 Hz link rate); the page still
  shows every frame.
- The same archive carries one unified `kind="sample"` journal row per second:
  the current mode (`idle`, `balance`, `navigation`, `damping`, `sleep`,
  `fault`, `e-stop`, `shutdown`, `boot`, `self-test` or `offline`), Pico
  telemetry, DETAIL sensors and the fresh BQ34Z100-G1 reading with its
  integrated energy. A mode is attributed per sample interval, and events also
  carry the mode they happened in. The **Mission log** card charts power,
  forward speed, pitch/roll and battery voltage over a chosen period with mode
  bands, lists the period events and totals energy, charge and average power
  per mode so the energy cost of each operating mode can be compared. The
  period selector offers stored-history presets and a custom local start/end;
  `GET /api/log/history?from=<ms>&to=<ms>` (session cookie required) returns
  those points, segments, events and per-mode totals, and rejects `from > to`
  with `400`. A missing or stale gauge reading contributes no energy rather
  than integrating an old current; discharge is positive and charging is
  negative in the period totals.
- Every card on the drive and Settings pages folds to its header with the
  chevron button or a click on its title. The header keeps its badge and
  embedded controls visible (for example ARM/DISARM/SLEEP and the log filters),
  while the card body is hidden; expanding redraws its canvases from the
  current snapshot. The collapsed set is stored in the browser's
  `localStorage` under `xbot.mission.collapsedCards`.
- The drive cards pack into two equal-width columns when they fit and one on a
  phone; the Settings cards pack into up to three columns. Each column stacks
  its cards independently so a tall card never leaves a hole beside it, and
  expanding or collapsing a card keeps its column so the page does not jump
  under the operator. The drive page leads with the Drive card and the Mission
  log spans the full width below the packed cards; the Network card leads the
  Settings page. The Network card lists
  interfaces, scans and connects through `nmcli`. For `wlan0` and `uap0` it
  shows the role (`station` or `access point`), the SSID it is attached to or
  serves, the channel, frequency and current signal quality; an Ethernet link
  shows its address instead. It also lists the clients associated with the
  access point and the saved station profiles, with actions to switch or delete
  them, plus a join form for a new network.
- The **Wi-Fi channel diagnostics** card is a full-width Settings card and
  renders the active link or access-point channel: channel width, frequency,
  signal, noise/SNR, bitrates, expected throughput, connection uptime,
  retries/failures and the station counter dump. It polls
  `/api/network/diagnostics` every 5 s while Settings is visible and uses
  `iw dev ... info|link|station dump|survey dump|scan dump` plus sysfs counters,
  cached `nmcli` results and DHCP/neighbour tables as read-only inputs. The
  interference block shows overlapping access points, adjacent/co-channel
  interference, the quietest-channel estimate, channel busy/noise estimates
  and findings. The **Access points & clients** block lists every access point
  from the merged `wlan0`/`uap0` scan cache plus this robot's own access point
  and uplink, with BSSID, signal, channel width and centre frequency, security,
  PHY generation, local/random MAC note and last-seen age. Clients of the robot's
  own access point and the robot's uplink are nested under their access point
  with MAC, IP and DHCP hostname identity, signal, bitrates, counters and
  per-poll RX/TX byte and packet rates as deltas of the station dump counters.
  Neighbouring access points state that their clients are not visible without a
  monitor scan instead of implying an empty client list. The **Monitor scan**
  button posts `/api/network/diagnostics/monitor-scan` and runs one bounded
  passive capture on an existing monitor-mode interface (configured by
  `[wifi_monitor]` in `mission.toml`); observed neighbouring clients are nested
  under their BSSID with frame counts and last-seen age. A monitor VIF on the
  robot's own radio captures only the current channel and never hops so the
  uplink and access point stay intact; a dedicated monitor adapter can cover
  several channels. The status label reports the interface, scan age, frame
  count, or why no monitor interface is available. The Radios block reports
  Bluetooth adapter availability, and findings explain when Bluetooth is
  disabled so its 2.4 GHz devices cannot be enumerated. Interface traffic shows
  lifetime counters and per-poll RX/TX byte and packet rates. Channel busy
  utilization appears when the driver survey exposes busy time; otherwise the
  row states that it is not reported or that no survey data is available. The
  card is display-only and never arms or changes a setpoint; its **Scan** button
  reuses `/api/network/scan` and can briefly interrupt the link, while the
  background poll only reads the cached scan. Non-Wi-Fi 2.4 GHz energy and
  Bluetooth devices are not visible to the single internal radio.
- The **Motor (STM32)** card on the Settings page surfaces what the Pico
  receives in the 30-byte feedback frame: the decoded `status_code_mcb_t`
  fault (battery, over-temperature, either rotor feedback input, inactivity)
  with the raw code kept visible when it is unknown, the feedback age against
  `command_timeout_ms` and the link-lost total, the mainboard temperature and
  per-wheel current, the pack voltage with the `robot.toml` thresholds, and the
  accumulated wheel position of each wheel. A non-zero status also turns the
  top-bar `MB` chip into `MB FAULT` and raises the alert banner, so it is
  visible while driving and not only on the Settings page.
- The **Hub SWD (Pico2w)** card on the same page checks the Pico's debug port
  from the Pi's SPI0 link without a shell. It attaches OpenOCD, reports the
  DPIDR, both Cortex-M33 targets with their breakpoint and watchpoint counts,
  the core state from `DHCSR` and the halt reason from `DFSR`, the timer uptime,
  the latched `POWMAN_CHIP_RESET` cause (power-on, brown-out, watchdog,
  debugger) and the reset vector from flash. It never halts, resets or writes
  the Pico, so a wiring fault or a core left halted by another debugger is
  visible before a flash attempt fails. `[swd] device` and `speed_khz` default
  to the wiring in `docs/wiring.md`.
- Sessions use an `HttpOnly`, `SameSite=Strict`, `Secure` cookie over TLS and a
  constant-time password check. The service generates a local CA and leaf
  certificate on first start; the page and API listen on HTTPS. It is intended
  for a local AP or trusted bench LAN, not for internet exposure.

```sh
cargo run -p xbot-mission -- --config deploy/mission/mission.toml.example
# Deployment default is https://<robot-ip> on port 443. For a local test copy
# the example, set bind = "127.0.0.1:8443" and tls_dir = "target/tmp/tls",
# then open https://127.0.0.1:8443 after trusting target/tmp/tls/ca.pem.
```

The example config is documentation only: `install.sh` generates the real
password and writes `/etc/xbot/mission.toml` with mode 0600. Deployment,
first-boot provisioning and the AP/STA fallback are in
[`deploy/mission/README.md`](../deploy/mission/README.md).

Redeploying after a change is one command: `./deploy/mission/update.sh pi@host`
rebuilds the bundle, verifies the sha256 on the Pi and restarts the unit.
`--no-build` reuses the last bundle and is only safe when nothing has changed
since that build; a stale bundle silently keeps an old protocol and an old page.

## `xbot-nav-core`

I/O-free navigation math. It owns the pose convention (`x` forward, `y` left,
`yaw` counter-clockwise) and the odometry model: wheel position ticks and a
gyro delta in, a planar pose out. `drive` integrates the exact differential arc
from the wheel
difference; `drive_with_yaw` takes distance from the wheels and heading from the
gyro, so slip cannot rotate the pose and bias cannot stretch it.

Scan matching aligns a new revolution against a keyframe: the reference endpoints
become a nearest-point distance field (exact squared-distance transform), and a
damped Gauss-Newton step on the point-to-reference residual corrects the
odometry prior, with an eight-step backtracking line search and a capped Huber
cost for outliers/out-of-field probes. `KeyframePolicy` advances the reference
after 0.4 m or 10° by default. The matcher returns the pose together with its
RMS residual, inlier count and convergence flag, so the caller decides whether
to trust it.

`OccupancyMap` accumulates hits and passes in log odds on a fixed grid: the
endpoint cell is occupied evidence, the cells crossed before it are free
evidence, and the clamp keeps a stray return or a moved chair from becoming
permanent. Tilt-projected endpoints with a known height also record sparse
evidence: per-cell height layers (0.25 m bands over 0–4 m) with min/max
millimetres, a sub-cell endpoint-surface centroid for occupied cells, and
repeated 2 cm 3D voxels (at least three hits above an occupied cell), all
cleared when free passes remove the occupied cell. The map encodes to a
versioned, checksummed byte format (v5 uses sparse height, surface and voxel
sections with sorted canonical entries; v1–v4 maps decode with their legacy
data and empty missing evidence) that the caller writes; a damaged map decodes
to an error, never to a map. The planner still uses only the 2D occupancy grid.
`MapLocalizer` rasterises a saved map once and aligns each live scan to it from
the odometry prior. `plan_path` runs A* over the map's free cells, refuses
unknown cells unless the caller allows them, and shortens the cell chain by line
of sight; every segment is checked with the same cell traversal the map uses for
its rays. `Follower` projects the pose onto the path, steers at a point one
lookahead ahead and returns wheel speeds, turning in place when the target is
behind the robot. `Supervisor` gates the result: it drives only from a fresh
scan, a trusted match and a path, and every refusal is zero wheel speeds.
`Navigator` runs the whole loop: scan and prior in, gated wheel speeds out, with
distance-based replanning and a rate-limited retry for a refused goal.

The crate has no dependencies, opens nothing and reads no config; geometry is
passed in from `robot.toml [geometry]`. Conventions, calibration steps and the
recording format are in [`docs/navigation.md`](../docs/navigation.md). The
synthetic room and the timing examples are test and bench material only. The
mission service is what pumps the loop in production; this crate stays free of
I/O so the same code can later run on a command post.

## `xbot-record`

Versioned JSONL recording for offline SLAM: `meta`, `scan`, `odom`, `health` and
`event` lines on one monotonic clock. Every line states its format version and a
reader refuses a version it does not know. The writer appends, so a crash costs
at most the line being written; the reader treats that torn tail as end of file
but reports a malformed complete line as an error.

Odometry is stored as raw tick positions and gyro rate, not as a pose: replay
recomputes the pose with the same model and the calibration in the header, which
is how a recording validates both. Volume is about 57 kB/s at 10 Hz for 720
bins. The format is documented in [`docs/navigation.md`](../docs/navigation.md).

## `xbot-map`

The offline mapping pass. It reads a run, replays the wheel positions and gyro
rate through `xbot-nav-core`'s odometry with the same policy the mission service
uses, and integrates every revolution at that pose into an `OccupancyMap`. The
result is written through the versioned, checksummed map format and decoded
again before it replaces the output file, so a broken map never reaches the
robot.

```
cargo run -p xbot-map --release -- run.jsonl room.map \
    --origin -12 -12 --cells 960 960 --resolution 0.025 --start 0 0 0
```

The CLI defaults to an 800 × 800 grid at 2.5 cm with origin `(-10, -10)`; pass
the mission grid explicitly for a map the robot will load. The default wheel
replay uses per-scan yaw deskew from the recorded gyro rate, carries
tilt-derived heights, surfaces and 2 cm voxels into the map, and reports how
many scan matches the growing map accepted or rejected plus the height cells,
bands used, observed range and repeated voxel total for the 3D view (or that
the recording had no height evidence).
`--matched` corrects the wheel+gyro odometry with scan matching against the
last keyframe inside the prior gate, falling back to odometry on a weak match.
`--handheld` and `--stationary` are bench modes for a rig without calibrated
wheel geometry and ignore recorded odometry.

A run recorded before the bench geometry cannot be mapped: the tool refuses it
instead of inventing a scale. A scan whose bin count disagrees with the meta
line is also refused, because the bin angle would be wrong. Beams that leave the
grid are counted and reported so a cut-off map is visible. Point
`mission.toml [navigation] map` at the saved file.

`--goal X Y` checks a goal on the finished map before the robot moves: the tool
plans from the pose the run ended at with the robot's own planner and rules and
prints the path length, or fails with the refusal. `--clearance M` is the
distance the path must keep from a wall; pass `robot.toml [navigation]
clearance_m` for the same answer the robot would give.

## `xbot-metrics`

Offline feature extractor for a 50 Hz motion recording written by
`xbot-mission`. It reads the versioned JSONL file (meta, motion and event
records), tolerates a crash-torn final line and rejects a malformed complete
line. The report covers frame timing, sensor freshness, authority and profile
transitions with fallbacks, zero-command hold, pitch and reference tracking,
commanded versus measured wheel speed, estimated longitudinal slip, ToF gate
blocked episodes, LiDAR forward clearance and power. `--format json` emits the
machine-readable candidate set with the observed compiled profiles and notes
about incomplete geometry or a disabled ToF. It never assigns pass/fail
thresholds or modifies `robot.toml`, firmware or a recording.

```sh
cargo run -p xbot-metrics --release -- motion-1.jsonl
cargo run -p xbot-metrics --release -- motion-1.jsonl --format json --out candidates.json
```

## `xbot-advisor`

Offline condition classifier and advisory profile proposal for recorded motion
runs, described in [`docs/motion.md`](../docs/motion.md) §8.6. It writes one
`<stem>.label.json` sidecar per labeled run, trains a deterministic softmax
model over ten `xbot-metrics` run features, evaluates it on a separately
labeled hold-out directory, and predicts a condition plus a proposal
restricted to the compiled profile set (currently only `smooth_floor`
proposes `speed_cascade`). It never edits `robot.toml`,
firmware or a recording, has no arming or control path, and applies no
confidence threshold; its output is advisory and requires operator
confirmation. No labeled surface runs or trained model are committed, so a
model built from unlabelled or synthetic data is not robot evidence.

```sh
cargo run -p xbot-advisor -- label runs/motion-1.jsonl --condition smooth_floor --notes "level hallway"
cargo run -p xbot-advisor -- label runs/motion-2.jsonl --condition carpet
cargo run -p xbot-advisor -- train runs --model motion-model.json
cargo run -p xbot-advisor -- predict runs/motion-3.jsonl --model motion-model.json
cargo run -p xbot-advisor -- predict runs/motion-3.jsonl --model motion-model.json --format json --out proposal.json
cargo run -p xbot-advisor -- evaluate holdout --model motion-model.json --format json
```

Conditions are `smooth_floor`, `carpet`, `uphill`, `downhill`, `step`, `sand`
and `grass`. `label` refuses to overwrite an existing sidecar unless `--force`
is passed, and refuses runs that cannot produce the feature vector.
`train` requires a label sidecar for every `*.jsonl` in the directory and
rejects missing, orphaned or mismatched labels. `evaluate` classifies every
labeled run in the hold-out directory and prints counts, accuracy, confusion
and per-run results without a pass/fail threshold; an expected condition the
model never saw counts as a mismatch.

## `xbot-node`

Early Raspberry Pi mission-computer prototype. It maps received channel values
to normalised setpoints with a deadband. It never arms and never emits motor
torque. The binary demonstrates the mapping with values supplied on the command
line. The production transport now lives in `xbot-mission`; `xbot-node` remains
as a host-tested mapping reference.

## `xbot-sim`

> **Torque-mode tool, not the current firmware path.** The mainboard build runs
> `CTRL_MOD_REQ = SPD_MODE`, where the Pico commands wheel speed and the STM32
> closes the speed loop. The firmware now uses the speed-mode cascade described
> in `docs/getting-started.md` §9. `xbot-sim` still models the ideal
> `TRQ_MODE` plant and prints torque-mode gains; **do not paste its block into
> `robot.toml` while `SPD_MODE` is selected.** It is kept for a future
> `TRQ_MODE` build.

Designs torque-mode `[control]` gains from one measured bench number and checks
the result before anything is flashed. The plant is the inverted pendulum
`tilt'' = (g / h) * tilt - K * torque`, where `K` is the angular acceleration
one unit of normalised torque produces, measured with the open-loop `MOTOR`
step. The simulation uses the real `BalanceController` from `xbot-core`, so the
printed gains and the simulated response cannot drift from that controller.

```sh
cargo run -p xbot-sim -- --accel 40 --height 0.20 --omega 7 --zeta 0.7 \
  --torque-limit 0.20 --drive-tilt-deg 6 --steering-gain 0.3 --integral-limit 0.1
```

It prints a block plus a verdict (settles, oscillates, starved by
`--torque-limit`, or diverged) and exits non-zero unless the loop settles. It owns
no robot numbers: every value comes from the command line, which keeps
`robot.toml` the only source of truth. The ideal plant ignores friction,
actuator delay and wheel slip, so a pass here is a precondition for a suspended
bench run, not a substitute for it.

`--simplex PATTERN` runs the same plant through the simulator-only Simplex
supervisor described in [`docs/motion.md`](../docs/motion.md) §8.5. The real
`BalanceController` stays in shadow, while an untrusted proposer adds only a
trust-region-clamped residual. The supervisor rejects missing, stale,
non-finite and out-of-envelope proposals, returns to the baseline through a
residual slew limit, and reports fallback episodes, clamps, return latency and
peak tilt. Built-in fault patterns are `constant`, `spikes`, `nan`, `missing`,
`stale` and `sign-flip`; supervisor knobs (`--trust-region`,
`--max-residual-rate`, `--recovery-tilt-deg`, `--recovery-rate-deg-s`,
`--release-tilt-deg`, `--release-rate-deg-s`, `--max-proposal-age-steps`) are
listed in `--help`. This is host-only simulator evidence; there is no firmware,
Pi or hardware path.

`--simplex residual` replaces the fault injector with the embedded tiny-MLP
residual policy (3 normalized inputs, 16 tanh hidden units, 0.02 torque output
scale). `residual::train_residual` trains those weights deterministically
offline against a bounded linear teacher in the same ideal plant, and the
supervisor still treats the policy as untrusted. On the nominal example plant
the embedded policy reduces integrated tilt² by roughly 4–30% for 1–5° starts.
The weights belong to that nominal plant and are a simulator demo, not a robot
controller.

`--replay RUN.jsonl` checks a recorded 50 Hz motion run against an explicit
longitudinal speed model (`docs/motion.md` §8.2). All model parameters are
required on the command line: first-order motor time constant, actuator delay,
friction and drag, signed slope bias, pitch coupling, traction acceleration cap
and speed quantization, plus `--tolerance-rpm`. The report prints frame counts,
RMS and maximum speed error and a verdict; `--format json` emits the summary and
`--out PATH` writes either form to a file. Exit code is 0 only when the RMS
error is within tolerance. The model owns no robot numbers, never edits a
recording, `robot.toml` or firmware, and a trusted trace is offline evidence,
not robot trust.

```sh
cargo run -p xbot-sim -- --replay runs/motion-1.jsonl --motor-tau-s 0.2 \
  --actuator-delay-ms 20 --friction-rpm-s2 1.5 --drag-per-s 0.05 \
  --slope-rpm-s2 0.0 --pitch-gain-rpm-s2-deg 1.0 --traction-rpm-s2 40 \
  --quantization-rpm 0.1 --tolerance-rpm 2.0 --format json
```

`--calibrate RUN.jsonl --model initial.json --bounds bounds.json
--tolerance-rpm E` searches the same model deterministically inside the
explicit per-parameter min/max bounds and prints the initial/calibrated model,
RMS/max error, evaluations and `trusted`; `--model-out calibrated.json` saves
the calibrated model. `--filter CANDIDATE_SET.json --limits limits.json` checks
an `xbot-metrics` candidate set against explicit envelope limits and scales
continuous metrics by the limits file's model-error margin before accepting or
rejecting each candidate with reasons. Both commands own no robot numbers,
except exit 0 only for a trusted model or an all-accepted non-empty candidate
set, and never edit recordings, `robot.toml` or firmware.

`xbot-console` and `xbot-lidar` are self-contained; `xbot-mission`,
`xbot-node`, `xbot-advisor` and `xbot-sim` depend on `xbot-core` for shared
types and validation, and `xbot-advisor` and `xbot-sim` also depend on
`xbot-metrics` to decode recorded runs. Run all host tests with
`cargo test --workspace`.
