# Navigation: pose, odometry and recordings

This document owns the pose convention, the odometry model, the scan-matching
model and the on-disk recording format. Sensor facts are in
[`lidar.md`](lidar.md); authority and the supervisor are in
[`safety.md`](safety.md).

The navigation engine never sees a serial port. It consumes a pose, a scan and a
goal and proposes a velocity; the mission service holds the operator lease and
the Pico arbitrates, so a lost Wi-Fi link stops autonomous motion without any
special code on the robot.

## 1. Frame and conventions

- Floor plane, `x` forward at start, `y` to the left, `yaw` counter-clockwise.
- `yaw = 0` means the robot faces `+x`. This matches the mirrored and
  mount-yaw-rotated LiDAR scan: bin 0 is robot forward and bins grow
  counter-clockwise.
- Lengths are metres, angles are radians in code and degrees only at the wire
  and in the UI.
- Distances are positive forward for both wheels. The mainboard reports an
  accumulated wheel position for each wheel with mirrored motor signs: the
  right counter decreases on a forward roll while the left increases. The
  mission protocol decoder negates the right wheel once at the protocol edge,
  never in the pose math, so odometry, recordings and the dashboard see
  forward-positive positions for both wheels.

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
| `[geometry] ticks_per_rev` | wheel position ticks per wheel revolution | lift the wheels, mark the tyre, turn it exactly 10 times by hand, divide the `pos_l`/`pos_r` delta by 10 |
| `[geometry] wheelbase_m` | distance between wheel contact patches | spin the robot through exactly one full turn, then `b = (Δr − Δl) · meters_per_tick / 2π`; a tape measure is the sanity check |

The delta is taken in magnitude when calibration is read from raw telemetry
with mirrored wheel signs; decoded mission positions are already normalized.

A straight 3 m run must then report `path_m ≈ 3.00 ± 0.03`; a full turn must end
within 2° of the start heading. Record both numbers in `robot.toml` before a run
is used to build a map.

## 3. Scan matching

`xbot-nav-core::match_scan` aligns a new revolution against a keyframe built
from an earlier scan. The keyframe transforms its endpoints into the floor
frame, rasterises them at `resolution_m`, keeps the centroid of the endpoints
in each occupied cell and precomputes the nearest reference point for every
cell with an exact squared-distance transform (Felzenszwalb & Huttenlocher).

The matcher starts from the odometry prior and runs Gauss-Newton on the
point-to-nearest-reference residual:

- A probe is the scan point transformed by the current pose. The residual is
  its distance to the nearest reference point; the gradient is the unit vector
  from that point to the probe.
- Points between `huber_m` and `max_residual_m` are down-weighted linearly so
  a moved chair or a person crossing the beam cannot drag the pose. Points
  farther than `max_residual_m` (and probes outside the field) are outliers:
  they contribute a constant capped Huber cost to the objective, so a line
  search still sees the benefit of pulling them back inside the gate, but they
  contribute no gradient or normal-equation terms.
- One 3×3 damped normal-equation solve per iteration, each step clamped to
  `max_step_m` and `max_turn_rad`. The proposed step is backtracked, halving it
  up to eight times, until the robust cost decreases and the candidate still
  has at least `min_inliers` points; if no smaller step lowers the cost the
  pose is accepted as converged instead of oscillating across map-cell
  assignment boundaries. Convergence is otherwise a step below
  `translation_tolerance_m` and `rotation_tolerance_rad`.
- Fewer than `min_inliers` points inside the field, a non-finite prior or a
  singular system is an error, never a silent identity match. The line search
  removed all rejected replay matches on the latest 915-scan recording (910
  matched, 0 rejected).

Defaults in `MatchConfig::default()` are 5 cm cells, a 0.05 m Huber boundary,
a 0.3 m cut-off and at most 30 iterations. They are algorithm defaults, not
robot numbers; the timing and accuracy evidence is in §10.

A keyframe covers the endpoints of one scan plus a margin, so a new scan is
matched against the most recent reference. `KeyframePolicy` starts a new
keyframe after 0.4 m of translation or 10° of turn by default: closer than
that, the previous field still constrains the pose, and further apart, the
overlap between the two scans shrinks. The hand-carried tracker holds one
keyframe until that policy asks for another, rejects a match outside the
inlier and RMS gates, and holds the pose when a match moves by less than 2 cm
or 0.5°. Without the hold, a stationary rig integrates noise into its own
reference and the map walks away; without the policy, every scan folds its
noise into the next keyframe.

The field is a nearest-point lookup, not an interpolated scalar. Bilinear
interpolation of a distance cone overestimates distance on diagonals and biases
the matched pose by a fraction of a cell; the nearest-site grid is exact for
the reference cloud and leaves only its own quantisation, one representative
point per cell.

The matcher returns a pose and its evidence (RMS residual, inlier count,
iterations, convergence flag). It does not publish the pose or decide whether
to trust it; that policy and the occupancy map belong to N4.

## 4. Occupancy map

`OccupancyMap` folds scan endpoints and poses into a fixed grid. A beam adds
occupied evidence to its endpoint cell and free evidence to every cell it
crosses first; the cell that contains the sensor is left alone, because the
robot body sits in it. Evidence accumulates in log odds and is clamped to ±4, so
one stray return cannot become a permanent wall, and a moved chair fades back to
unknown instead of sticking for the rest of the run. A cell already classified
occupied takes only a quarter of a free update (`PROTECTED_FREE_SCALE = 0.25`)
instead of the full pass, so pose noise or a tilted scan plane cannot erase a
wall in one revolution; four such passes still outweigh one hit, so a removed
obstacle still fades.

Cells are `i16` hundredths of a log-odds unit: half the memory of `f32` on the
Zero 2 W, and one hundredth is far below the noise of a single update. Defaults
add +0.4 per hit and −0.4 per pass, and classify a cell as occupied at +0.9 or
free at −0.9. That is about three consistent observations, roughly 0.3 s at
10 Hz; range quantisation splits a distant wall between the two cells that
straddle it, so each of them needs its own three hits.

A ray is traced cell by cell from the sensor to the endpoint and stops at the
grid edge. A return outside the grid still clears the visible part of its path
and is counted, so the caller can grow the spec instead of losing the evidence
silently. The grid is fixed size, like the field: the navigation binary chooses
it and decides when the map must move.

The map file is versioned and checksummed: magic, format version, the six
configuration values, resolution, origin, width, height, the cells and an
FNV-1a trailer. Version 2 appends an optional odometry anchor flag and pose, the
service odometry pose that was the map origin when a wheel mapping session
started; version 3 adds the service session tag alongside the anchor pose;
version 4 appends one dense height-evidence record per cell (`u16` layer mask,
`u16` minimum millimetres, `u16` maximum millimetres). Version 5 replaces that
dense array with three sparse sections, each prefixed by a `u32` entry count:

- Height entries (`10` bytes): `u32` cell index, `u16` layer mask of 0.25 m
  bands from 0 m (heights at or above 4 m clamp into the top band), `u16`
  minimum millimetres and `u16` maximum millimetres. Only cells with height
  evidence are stored.
- Sub-cell surface entries (`8` bytes): `u32` cell index for an occupied cell,
  `u8` fractional `x`, `u8` fractional `y` (the centroid of the cell's endpoint
  hits quantised to 1/256 cell with the centre at `127.5`) and `u16` hit
  count. Surfaces clear when the cell stops classifying occupied, so only
  occupied cells keep one.
  `occupied_points()` uses the centroid when present and falls back to the cell
  centre for legacy maps and synthetic cells.
- 3D voxel entries (`14` bytes): `i32` x, y and z in millimetres plus `u16`
  hit count, on a 2 cm grid. Voxels are recorded for tilt-projected returns
  inside the grid and only voxels with at least three hits (`VOXEL_MIN_HITS`)
  above a currently occupied 2D cell are counted, kept in the encoded map and
  exposed in views.

All v5 sections are canonical and deterministic: height and surface entries are
sorted by strictly increasing cell index, voxels by sorted `(x, y, z)` keys,
and the trailer checksum covers the body. `encode` and `decode` validate section
counts and lengths, canonical ordering and evidence ranges. The base grid for
the default 960 × 960 map at 2.5 cm is about 1.8 MB, and the sparse sections
add roughly the observed evidence (a 915-scan recording was about 2.1 MB with
2,808 occupied cells and 16,991 repeated voxels). Version 1–4 files still
decode with no anchor or an untagged anchor as appropriate, v4's dense height
evidence, and empty surfaces/voxels where those versions lack them.
Height evidence is recorded on endpoint hits from tilt-projected returns and
cleared when a cell stops classifying occupied; cells whose projection had no
attitude or mount height simply carry no height layer. `encode` and `decode`
are the only file I/O in the crate and the caller owns the file. A truncated,
foreign, unknown-version, wrong-length, non-finite anchor, mismatched height
slice, malformed or non-canonical section or corrupted map is an error, never a
plausible-looking map.

Localisation uses the saved map as the reference. `MapLocalizer::new` rasterises
the occupied cells on the map's own grid once, at startup, using each cell's
recorded sub-cell surface centroid when present (legacy maps fall back to the
cell centre), and `localize` aligns each live revolution to that field from the
odometry prior with the same matcher as §3. A map with no occupied cells is refused instead of being matched against
an empty field. `Navigator::observe_odometry` converts raw service odometry to
the map frame through the anchor: `anchor.relative_to(odometry)` is
`anchor⁻¹ ∘ odometry`, the motion since the mapping session origin. A wheel
mapping session tags the saved anchor with the service session that produced
it. The mission service resets odometry to zero on restart, so `Navigator`
trusts a stored anchor only when its session tag matches the live service
session; a tag from an earlier run, an untagged v2 anchor, a legacy v1 map or a
map built in a bench mode starts without an anchor and recovers through
confirmed global relocalization or an operator-supplied initial pose instead of
steering from a stale prior.

While the map has no anchor, `Navigator::observe_odometry` refuses the local
match (`MatchError::Unanchored`) and holds with no pose, because the startup
odometry prior `(0,0,0)` is unverified and a plausible local fit from it could
teach a wrong anchor that would suppress global recovery forever.
`MapLocalizer::relocalize` searches the whole map and every heading for a
replacement, rate-limited by `relocalize_period_ms` (1000 ms by default). The
sweep runs as one off-thread job on Tokio's blocking pool; at most one sweep is
in flight, its result is applied only to the navigator/map and scan stamp that
started it, and a stale result from a replaced map or a superseded anchor is
discarded. `Navigator::observe_odometry` stays cheap on the anchored path, so the async
runtime workers never spend their time in the global sweep. The deterministic
coarse sweep scores a 48-point subsample on a 0.5 m by 15° grid against the map
distance field, refines the eight best candidates with the full scan, and
accepts only a
converged match inside the strict relocalization RMS gate (`accept_rms_m`,
default 0.05 m) and the supervisor's inlier gate. The robot's
`[navigation] match_rms_m = 0.15` relaxes only local tracking, where the odometry
prior limits the search basin. It is deliberately not passed to the global
sweep: on a recorded 5 cm map whose local matches measured about 0.10 m p50 and
0.13 m p90, setting the sweep gate to 0.15 m accepted 13 of 15 sampled wrong
global poses and accepted small foreign-room scans at 0.05–0.09 m, while local
tracking at those residuals still drove the follower. An anchorless map may
learn an anchor from global relocalization only after
`relocalize_confirmations` (default 3) consecutive sweeps agree on the implied
anchor within `relocalize_confirm_distance_m` (0.20 m) and
`relocalize_confirm_turn_rad` (10°); a failed or inconsistent sweep resets the
streak. A foreign scan still yields no pose instead of a confident wrong one.

An operator can bind the map deterministically instead:
`Navigator::set_manual_pose` takes the current odometry pose `O` and a supplied
map pose `M`, records the effective anchor `B = O ∘ M⁻¹`, clears any pending
goal and in-flight relocalization streak, and reports its source as `manual`.
The next scan is matched locally from `M`. The source is reported as `none`,
`stored`, `manual` or `relocalized`. Every trusted local match after an anchor
exists refreshes the effective anchor from the same relation, so the map-frame
correction is fed into the next odometry prior instead of letting wheel scale
error and gyro bias accumulate until the local basin is lost; the source keeps
the provenance of the initial lock. Once an anchor exists, global relocalization
never replaces it, and no sweep is started at all: the sweep result would only
be discarded and the robot holds instead of turning a transient local miss into
persistent weak poses.

A map cell's reference point is its recorded sub-cell surface centroid when
present and its centre otherwise, so v5 maps keep surface detail below the cell
grid while legacy and synthetic maps still quantise to half a cell. On the
synthetic room at 5 cm the test holds a scan taken 0.8 m and 0.2 rad away from
the mapping pose within 1 cm and 0.5°. The synthetic suite also covers an
anchorless map with a far-away prior, a stored anchor conversion, an anchorless
map refusing a local match until global relocalization confirms, a manual pose
binding the anchor, and a foreign-scan refusal. A finer map
buys accuracy with memory, not with CPU: the field is built once and each match
costs the same as §3.

## 5. Path planning

`plan_path` answers two questions at once: which cells connect the robot to the
goal, and where the robot can drive in a straight line between them. A* runs on
the map grid with an octile heuristic and eight-connected moves; the resulting
cell chain is then shortened by line of sight, so the follower gets corners
rather than one waypoint per cell.

A cell is passable when the map calls it free. Unknown cells are not passable
unless `PlanConfig::allow_unknown` is set, because driving into unobserved space
is what the map exists to prevent. `min_clearance_m` keeps the path that far
from an occupied cell; the planner subtracts the half-diagonal of a cell,
because the map knows which cell was hit and not where inside it the surface
was. A diagonal step that would squeeze between two blocked cells is refused:
the robot body is wider than a cell even when its centre would fit.

The start cell is the one exception to those rules. The robot is in it, so an
unknown start is accepted and the clearance margin is not applied there; a start
cell that the map calls occupied is refused as a localisation or map
disagreement. If clearance blocks every neighbour of the start cell, the planner
may cross free cells within two clearance margins plus one cell diagonal of the
start as an escape prefix, then full clearance applies to the rest of the path;
a start boxed in by occupied cells still returns `NoPath`. The goal must be
passable: occupied is `GoalBlocked`, unknown is `GoalUnknown` unless unknown
cells are allowed, and inside the clearance margin is `GoalBlocked`. A goal in
the start cell is accepted as a direct step.

Every returned segment is checked cell by cell with the same traversal the map
uses for its rays, so a shortcut cannot cross a cell a beam could not. The path
starts at the pose the planner was given, ends at the requested goal exactly,
and its intermediate points are cell centres. `NoPath` and every other error
mean the follower gets no path; the supervisor turns that into zero motion.

## 6. Path following

`Follower` turns a path and the current pose into wheel speeds. It projects the
pose onto the path, steers at a point one lookahead ahead and uses the pure
pursuit curvature `2 sin a / L`. It slows for a heading error and over the last
lookahead to the goal but never below `[navigation] min_drive_mps`, keeping the
requested speed above the floor static-friction breakaway instead of decaying
into a crawl, and reports `Arrived` inside the arrival radius with both wheel
speeds at zero. `[navigation] drive_mps` sets cruise and `turn_mps` the
in-place turn authority; the old 0.20/0.12 values produced only ~0.39 throttle
and ~14 rpm of steering, which stalled from rest after a slowdown.

When the lookahead target is behind the robot, the follower rotates in place
instead of driving a wide arc: a differential chassis can, and there is no
reason to swing out first. Wheel speeds are metres per second at the wheel,
positive forward, and yaw is counter-clockwise, the same signs as the odometry
model. A negative inner wheel is allowed and is how a tight turn is made.

The follower owns no clock and no limits. The supervisor runs it at the control
rate from a fresh scan, a trusted match and a path, and turns every refusal into
zero motion; the navigation binary maps the result to the mission setpoint and
clamps it to the chassis limits.

## 7. Supervisor

`Supervisor` is the one gate between the navigation pipeline and the chassis. It
is called at the control rate with the mission uptime, the scan stamp, the match
result and the path, and it returns wheel speeds that are already safe: a hold
always carries zero, so there is no way to read a refused tick as motion.

It drives only when the scan is inside the staleness window, the match converged
with an RMS and an inlier count inside the configured limits, and a path exists.
A missing scan stamp, a stamp from the future, a stale stamp, a missing or weak
match and a missing path are each a named hold; a follower error lands in the
same gate. A missing match is not re-localised here: the supervisor only
consumes what the pipeline produced.

The staleness default is the same 300 ms as `[lidar] scan_stale_ms`. The
supervisor's local match RMS gate comes from `robot.toml [navigation]
match_rms_m` (0.15 m on the robot, against the 0.05 m algorithm default for the
synthetic room); global relocalization keeps its own strict 0.05 m gate as
described in §4. The supervisor does not replace the Pico's arbitration. The
Pico still ignores mission setpoints while the RC stick moves and still expires
mission authority, so a link loss stops the robot even if this gate keeps
proposing.

## 8. Navigation loop

`Navigator` is the type the navigation binary pumps. It owns the saved map, the
localiser, the follower and the supervisor, and it is fed, never reading: one
call takes a revolution and an odometry prior, the next returns gated wheel
speeds. Converting the 720 bins into robot-frame points and integrating the tick
counters stay with the caller, so the same loop runs on the robot and on a
command post without knowing a serial port.

The map is the saved reference, not a live one. Mapping and navigation are
separate passes: integrate revolutions while driving slowly, save the map, and
navigate against that file. Wheel mapping closes revisited loops in the pose
graph before saving (section 9), so the saved map is consistent; a navigator
planning on a live map would have two moving references and no way to say which
is wrong.

A tick replans only when the current path is missing, belongs to a different
goal, or was planned from a pose the robot has left by more than
`replan_distance_m` (0.5 m by default). A goal the planner refuses is retried no
more often than `replan_period_ms` (500 ms), because the map does not change
under a navigation run. The refusal is kept in `plan_error` for the page and the
supervisor holds with `NoPath`. With no goal at all the navigator hands the
supervisor no path, so the same hold applies.

A refused localisation clears the stored pose instead of keeping the last one:
the supervisor then holds with `NoPose` and the robot does not drive on a match
the matcher rejected. The scan stamp is kept so the page can tell a weak match
from a missing scan.

### Mission wiring

`xbot-mission` pumps the loop when `mission.toml [navigation] enabled = true`.
It loads the configured `map` at startup, reads the newest revolution and the
calibrated odometry pose at the 20 ms control period, and turns the follower's
wheel speeds into the firmware's two axes. Speeds, clearance and the local
match RMS gate come from `robot.toml [navigation]`; the wheelbase comes from
`[geometry]`. A build without a measured wheelbase logs why and leaves the
manual path untouched.
A missing or corrupt startup map is shown as a map error but does not stop the
task or the manual path: the page can select a saved map at runtime.

Each tick the task projects the newest revolution through the same
`MissionState::project_wheel_scan_timed` path as live wheel mapping and replay:
each bin uses its own measurement time with the odometry pose timeline, the
captured BNO055 attitude timeline, and the same `mount_yaw_deg`, `mirror` and
`mount_z_m` as the wheel mapper. The resulting floor-plane points go to
`Navigator::observe_odometry` together with the odometry prior interpolated at
the scan stamp rather than the current tick pose. When the odometry timeline
cannot cover the revolution the task falls back to yaw-only deskew at the
midpoint gyro rate; without an attitude timeline it falls back to the
revolution-averaged attitude. When
the supervisor asks to drive, the task
calls `MissionState::tick_navigation`; if the mission gate refuses because the
page is unarmed, ARM expired before the first tick, STOP is latched or the
robot is asleep, the task replaces the guard label with an explicit `hold: ...`
reason, writes zero wheels and does not increment `steps`. Holds keep failing
closed.

Navigation is possession, not a second authority. The page posts a single goal
`{x, y}` or an ordered route `{waypoints: [[x, y], ...]}` in map metres with
`POST /api/nav/goal` and keeps its ordinary tick alive with `nav: true`: that
heartbeat refreshes the arm lease without writing axes, and the task writes the
follower's wheels through the same gate as the manual stick. A route holds up
to 256 finite waypoints; the navigator drives each leg in order, zeroes motion
on each arrival tick, then advances to the next waypoint. Every post bumps the
route revision; re-posting the same route while still on its first leg keeps
the current path, while re-posting it after waypoint advancement restarts from
the first waypoint. A manual tick is refused with `NavigationActive` while a
route is engaged,
`POST /api/nav/stop` releases the wheels again, and ARM loss, DISARM or STOP
clears the route on the server. STOP also latches commands at zero until the
next ARM without requesting DISARM, so the Pico keeps balancing. Every hold is
written as zero, so a lost scan, match or path cannot leave the last command on
the wheels. After the
first accepted tick, a browser tick stall does not release mission authority or
clear the goal: the autonomous task keeps following the goal at its normal
follower speeds because it is still producing fresh setpoints, while the Pico
ToF gate stays active. Only a held manual stick is scaled at
`[mission] degraded_speed_fraction` with the drive-rate slew, because a stalled
page cannot refresh that command. Scaling navigation as well made frequent
short browser gaps stall the robot mid-route. Posting a goal does not arm
the robot; ARM remains a separate operator action, and the startup ARM deadline
still bounds the time before the first tick.

The Navigation card is a full-width map workspace: `GET /api/nav/map` returns a
native-resolution bitmap (`MapView::build_full`, one pixel per saved map cell,
so the default 2.5 cm cells keep every LiDAR return) fetched once per map. The canvas
auto-fits the known cells and supports Fit, zoom in/out, wheel zoom and drag
pan; zooming or panning only changes the viewport, never the map data. A click
without a drag posts the nearest cell centre in the planner's own map frame and
fills the exact-value goal fields; Shift-click instead fills the initial-pose
x/y fields with the clicked map point without adding a waypoint, and dragging
pans. The initial-pose row next to the goal inputs carries x, y and heading in
degrees plus **Set pose**, which posts `{x, y, yawDeg}` to `POST /api/nav/pose`
to bind an anchorless or poorly localised saved map to the current
calibrated odometry. Pose binding requires a session, finite values, a loaded
map, calibrated odometry and an idle navigation state; it refuses while a route
is engaged, discards any in-flight global sweep and leaves the next scan to
track locally from the supplied pose. Planned
`pathPoints` are drawn as a polyline with the matched pose/heading, the
odometry prior ring and the goal cross, and the card shows match RMS,
inliers/used, convergence and error, the prior pose, the anchor and its source,
and the relocalization result and attempt count from the ordinary snapshot.
The card header repeats Go, ARM, DISARM and STOP beside the state badge so the
operator can engage the inline route, arm, release or latch a stop without
scrolling back to the Drive or page header; these controls call the same
handlers as the originals. Goal x/y inputs sit beside the Add and Clear list
buttons next to the diagnostics; clicking the map appends a numbered pending
waypoint, Add appends the typed coordinates, Clear list drops the pending
route, and Go posts the pending route (or the typed point) as `waypoints`. The
canvas draws pending waypoints dashed in cyan and engaged waypoints numbered
with the active one highlighted, and the Goal stat shows the active waypoint
and progress (`current/total`). The single STOP zeroes motion, clears the
route and latches commands until the next ARM without requesting DISARM,
replacing the separate NAV STOP button (the `POST /api/nav/stop` endpoint
remains available). The status note names each hold and states the workflow:
add waypoints on the map or type them and press Go, press ARM, and keep this
tab visible for the `nav: true` heartbeat.
A fixed translucent status line along the bottom of the console repeats the
short operator state on every card: ARM authority or stop/sleep, auto or
manual home calibration result, mapping mode and session state, and the
navigation supervisor state. It is display-only and ignores pointer events.

The same card lists saved maps and switches them without a service restart.
`GET /api/nav/maps` returns the `.map` files directly in `[mapping] directory`
(newest first); `POST /api/nav/map` accepts a bare `.map` file name, rejects
directory traversal, refuses while navigation owns the wheels, and reloads
the navigator and preview from the new file. `DELETE /api/nav/map` takes the
same JSON `{name}` body and deletes one idle trial map, returning 204; it
rejects unauthenticated requests, traversal, missing or non-regular files and
the currently active map (409), and refuses while navigation is engaged so an
in-flight task or the persisted restart choice cannot point at a deleted file.
The page adds a Delete button with a confirmation prompt, disables it for the
active map and while engaged/busy, and refreshes the list after deletion. The
selection is persisted in `[ui] settings_file` (`/var/lib/xbot/ui-settings.json`)
and overrides `[navigation] map` on the next service start while that file still
exists. The Navigation card's **3D** button switches the saved-map canvas to the
same interactive orbit/pan/zoom scene, drawing its occupied cells, stored
voxels, planned path, waypoints, pending route and pose; a legacy map without
stored voxels still shows the floor map and route with a note that no 3D
evidence is present.

Mapping is a separate pass from navigation: the robot only ever loads a saved
map and the navigation reference never moves under a plan. For the calibrated
robot path the service records a run, `xbot-map` turns that file into a map,
and the robot loads the result. A live session, `mission.toml [mapping]
enabled = true`, adds a **Start building map / Stop & save map** control to
the header of the combined 360° LiDAR & Live map card next to the LiDAR and
mapping status badges so it stays reachable without scrolling. It defaults to
`mode = "wheel"` on a
24 m × 24 m grid (`origin_m = [-12.0, -12.0]`, `cells = [960, 960]`, 2.5 cm
cells, about 1.8 MB before sparse evidence; the idle 12 m preset is 480 × 480).
Start opens a fresh `mapping-<ms>.jsonl` in
`[mapping] directory` independently of `[recording]`, clears the preview and
records scans, raw odometry and health while the task folds the newest
revolution into the fixed-size map and publishes it on `GET /api/mapping/map`
when the revision moves. Stop closes and flushes the session file, replays it
with the configured mode into a validated `map-<ms>.map` beside it using the
production occupancy thresholds, and shows the session and saved paths, scan
and cell counts, or the replay error. The same controls are exposed as
authenticated `POST /api/mapping/start` and `POST /api/mapping/stop`; neither
drives the navigator or control. While idle, the card also switches mapping
mode (`wheel`, `handheld`, `stationary`) and the square grid preset (12 m or
24 m) through `POST /api/mapping/config`; the choice is remembered in
`[ui] settings_file` and overrides `[mapping]` on the next start, while the
directory and resolution remain deployment facts. A running session refuses
mode or grid changes until it is stopped and saved.

In `mode = "wheel"` the service takes the calibrated odometry pose at session
start as the origin, stores that pose as the session-tagged v3 odometry anchor
on the saved map, and predicts each revolution at the relative wheel+gyro pose
interpolated to the scan timestamp and per-bin deskewed. The prediction is then
tracked against the growing occupancy map by the shared `MapTracker`: after five
warmup scans, each revolution is aligned against a distance field built from
the occupied cells and rebuilt every five scans. A match is accepted only when
it converges with RMS at most 0.10 m, at least 60 inliers, at least one third of
the used points as inliers, and a correction within 0.25 m and 10° of the
odometry prediction. An accepted match replaces the predicted pose; a rejected
or weak match falls back to the prediction, so a single bad revolution or a
transient obstacle cannot tear the map. On the recorded 176 s run the
incremental match removed about 0.8 m of accumulated drift and kept revisited
walls single. Start fails with `"wheel mapping needs calibrated wheel geometry"`
when `[geometry]` is not calibrated. A map is saved by replaying the same
session through `ReplayMode::Wheel`, so the preview and the saved file share
the timestamp interpolation, deskew, map tracking and occupancy policy.


Two bench modes cover a rig without calibrated wheel geometry.
`mode = "handheld"` reuses the consecutive-scan matcher as
`xbot-map --handheld`, ignoring recorded odometry and skipping weak or partial
scans; `mode = "stationary"` integrates every revolution at `(0, 0, 0)`. Both
are bench aids and never feed `[navigation]`.

Recent DETAIL wheel+gyro samples are buffered so a scan can be placed at its
own stamp rather than at the most recent sample: between two samples the
wheel distance and gyro heading interpolate linearly, and a scan arriving
after the newest sample is extrapolated across at most 250 ms at the last
step's velocity before the newest pose is held. Replay waits for the next
sample to bracket a scan, then interpolates; a final unbracketed revolution
holds the newest pose. The buffered window covers at least a full revolution so
each bin can be placed at its own measurement time. The actual period between
revolution stamps is clamped to plausible spin gaps, 20–200 ms, with a 100 ms
nominal fallback; `mirror` and `mount_yaw_deg` turn a bin index into the
fraction of the revolution remaining before the stamped end. Each bin is
transformed into the end-of-revolution frame by the relative SE(2) pose from
the odometry timeline (translation and rotation), so a turning or driving robot
does not smear a wall across a revolution, and the relative yaw credited to one
scan is capped at 60°. If the odometry history cannot cover the revolution,
projection falls back to yaw-only deskew by the midpoint gyro rate as for a
legacy recording. Bench modes stay at one pose but still use the per-bin
attitude timeline for tilt.

#### Tilt compensation and height-layered mapping

The Pico's BNO055 reports chassis pitch and roll at telemetry rate, and the
`docs/tuning-log.md` record shows a gentle ~1.15 Hz standstill sway of several
degrees, so a tilted scan plane is real. The measured mount transform is
`x = 0`, `y = 0` over the drive axle midpoint, `mount_z_m = 0.375 m` above the
floor, `mount_yaw_deg = -90°`; the beam is roughly `0.035 m` above the BNO055
(an approximate mounting note, not a calibrated lever arm).

Implemented per-scan tilt compensation:

- `MissionState` retains 0.5 s of BNO055 pitch/roll telemetry samples so the
  current revolution always has a preceding sample. Over the revolution window
  only (the measured interval between revolution stamps clamped to 20–200 ms,
  with a 100 ms nominal fallback) it produces both a time-weighted revolution
  average and a per-bin attitude timeline relative to the scan stamp. Each
  sample is held to the next sample and weighted by the time it covers. A fixed
  0.5 s average damped and lagged the ~1.15 Hz standstill sway (0.7–3.6° mean
  error, 5–10° peak on recorded 50 Hz runs, versus about 0.3–0.9° mean at a
  ~100 ms window). A newest sample older than 250 ms, a fresh DETAIL frame with
  `imu_age_ms > 250 ms`, or a non-finite value yields no attitude and the old
  level-plane projection is used instead. The BNO055 runs in `IMUPLUS`
  (accelerometer and gyro); `heading_deg` is fused yaw used for yaw deskew,
  while magnetometer heading is not used because motor current corrupts it
  (`docs/hardware.md`).
- The captured attitude is attached to the live scan and to the `scan` record
  (`attitude { pitch_rad, roll_rad }` for the revolution average and
  `attitude_timeline [{ offset_ms, pitch_rad, roll_rad }, ...]` for the per-bin
  timeline); `meta.scan.mount_z_m` records the mount height. Older recordings
  without these fields, or with an empty timeline, read as no tilt or reuse the
  single `attitude`, and a missing `mount_z_m` reads as zero height, so replay
  keeps the legacy 2D conversion.
- `project_scan_timed` places each bin at its angle-derived measurement time:
  the relative SE(2) pose from the odometry timeline puts it in the
  end-of-revolution frame and `attitude_timeline` supplies pitch/roll at that
  same time. It rotates `(r cosθ, r sinθ, mount_z_m)` by
  `Ry(pitch) · Rx(-roll)` using the firmware chassis signs: pitch positive
  nose-down, roll positive with the left side down (lean right is negative). It
  keeps the horizontal `(x, y)` and `z` height of every surviving return and
  drops any return at or below `0.03 m` above the floor as a floor hit instead
  of painting a phantom wall. `project_scan` remains the legacy single-rate,
  single-attitude helper. `ProjectedScan::heights_m` stays aligned with
  `points`; returns projected without attitude or mount height carry `None`.
- `OccupancyMap::integrate_with_heights` stores sparse height evidence per cell
  with a 16-bit mask of 0.25 m bands over 0–4 m plus the minimum and maximum
  observed height in millimetres, a sub-cell endpoint centroid for occupied
  cells, and 3D voxels on a 2 cm grid. Voxels become visible in views only
  after at least three repeated hits and only above a currently occupied 2D
  cell; surfaces clear when a cell stops being occupied. The ordinary 2D
  occupancy cell remains the planner's source of truth. `MapView` exposes the
  voxels (`voxel_resolution_m`, `voxel_total`, capped `voxels`) plus the
  height summary counts for the dashboard, and the live mapping card shows
  the height-cell/layer/range readout with a **3D** toggle that draws the
  floor tiles and height-coloured voxels in an orbitable perspective view.
- Wheel mapping, navigation and `xbot-map` replay use the recorded attitude
  timeline, pose timeline and height identically, so the live preview matches
  the saved map. Bench mapping modes also apply per-bin tilt from the timeline
  but stay at one pose and do not deskew translation or rotation, matching
  their replay.

Limitations:

- Scans have no per-point timestamps; bin time is inferred from angle fraction
  and the actual revolution period, so a non-constant scan rate within one
  revolution is not modelled. Odometry history that does not cover the whole
  revolution falls back to yaw-only deskew at the midpoint gyro rate, and a
  recording without an `attitude_timeline` falls back to the average attitude.
  The BNO055 is sampled at telemetry rate, so tilt faster than that is held
  between samples. The pivot is approximated at the wheel contact point under
  the axle centre.
- Evaluation on the recorded run: high-tilt scans (`|pitch|` 4–8°) aligned
  better to the tilt-built map with compensation than without (median endpoint
  residual 0.023 m vs 0.031 m; 81% of scans improved), but at the common 2–3°
  tilt the paired difference was sub-centimetre because cell resolution and
  map drift dominated. Tilt projection improves scan-plane consistency; the
  sparse height evidence and repeated 2 cm voxels expose where returns were
  observed vertically and give an interactive 3D inspection view, but they are
  still a sparse evidence cloud rather than a closed surface mesh.
- The mapping default was raised from 5 cm to 2.5 cm cells (24 m grid is
  960 × 960, about 1.8 MB before sparse evidence) so walls retain more detail
  at the cost of a larger map and slightly more CPU per cell. The 3D view is
  capped per refresh (4,000 preview voxels, 20,000 saved-map voxels) and keeps
  the full total in `voxelTotal`.
- The saved format now carries sparse height, surface and voxel evidence, but
  the planner and navigation remain 2D: height masks and voxels are for
  inspection and offline checks, and overhead clearance, low obstacles within a
  cell and multi-level occupancy are not planned. A 2.5D planner would need
  explicit layer rules rather than silently consuming this diagnostic evidence.
- Sign/axis handling and height propagation are covered by synthetic tests
  (nose-down shifts forward points down, roll shifts the low side down, floor
  hits are dropped, level or missing attitude is unchanged, height layers
  accumulate, persist in format v5 sparse sections and clear with free space);
  real bench validation with the assembled tilted robot is still required.

While a mapping session is active, the mission service also ramps manual stick
commands through `robot.toml [mapping]`: `max_throttle`, `max_steer`,
`max_rate_per_s`, `max_accel_per_s2` and `max_jerk_per_s3` bound the approach
to a stick command. Zero, any reduction, STOP, DISARM, arm loss or session end
is written immediately with no ramp delay. The Pico balance controller and its
safety limits are untouched. The profile is a bench-tunable starting point and
must be validated with the wheels lifted before a floor run; the current
`0.70` throttle / `0.45` steer caps were raised from `0.35` / `0.30` after the
floor test crept briefly and stalled below the drive breakaway.

### Mapping pass

`xbot-map` is the other half of the file contract. It reads a recording,
recomputes the pose from the raw wheel positions and gyro rate with the same
odometry policy the service uses, interpolates the pose to each revolution's
timestamp while waiting for the wheel sample that brackets it, integrates the
revolution and writes the checksummed map. Translation comes from the wheels
and heading from the gyro; a lost-link gap or an impossible step is rejected
and re-baselined, never spread over one interval.

```
cargo run -p xbot-map --release -- run.jsonl room.map \
    --origin -12 -12 --cells 960 960 --resolution 0.025 --start 0 0 0
```

The CLI defaults are an 800 × 800 grid at 2.5 cm with origin `(-10, -10)`;
pass the mission grid explicitly for a map the robot will load. The reported
cell counts also include the repeated 2 cm voxel total when 3D evidence exists.

The default `ReplayMode::Wheel` matches the live wheel mapper: the interpolated
wheel+gyro pose is the prediction and `MapTracker` corrects it against the
growing occupancy map with the warmup, rebuild, RMS, inlier and correction gates
above. `--matched` remains available for comparing a calibrated run with
`ReplayMode::WheelMatched`: the same interpolated wheel+gyro odometry is the
prior, and scan matching against the last keyframe corrects it inside the prior
gate. It is a diagnostic mode and is not used by live wheel mapping.
`--handheld` and `--stationary` are the bench modes for a rig without
calibrated wheel geometry; both need no wheel geometry in the meta line,
ignore recorded odometry, and cannot be combined with `--matched` or each
other.

The same three policies are available live in `xbot-mission` behind
`mission.toml [mapping]` for a session that cannot wait for a recording. The
task integrates the newest revolution as it arrives, counts skipped scans and
out-of-grid beams, and publishes a preview bitmap plus its 3D voxel sample (up
to 4,000 repeated voxels, most observed first) at most four times a second.
The live preview also runs while idle and after a session is stopped, so moving
returns stay visible without recording. Starting from the card records the walk
in a dedicated `mapping-<ms>.jsonl` under `[mapping] directory`; stopping closes
and flushes that file, replays it with the configured mapping mode into
`map-<ms>.map` in the same directory, validates the encoded map and publishes
the saved path and counts. The saved
map and the live preview both use the production occupancy thresholds on the
mapping grid: three consistent hits turn a cell occupied, so one noisy return
or a body crossing a beam cannot paint a thick trail around a wall. A cell
already classified occupied takes only a quarter of a free update, and a
stationary noise gate on the handheld pose keeps a fixed rig from jittering the
cells between revolutions.

Wheel mode also exposes scan-matching health so a mapping pass can be checked
while it runs. The snapshot `mapping.tracking` object carries cumulative
`matched` and `rejected` counts, `consecutiveRejected`, `degraded` (true from
five consecutive rejected matches), the last candidate's RMS, inliers and used
points, the applied correction, `lastReason`, and `odomOffsetM` /
`odomOffsetDeg` (the difference between the corrected pose and raw wheel
odometry). The card shows a `TRACK ...` header badge, the values in the
collapsed details and a status line. While a session is active, reaching the
rejection threshold records one warning event and the next accepted match
records one recovery event, so the mission log shows both the problem and its
resolution without flooding. Bench modes publish `tracking = null`. The saved
map reports `savedMatchedScans` and `savedRejectedMatches` from the final
wheel replay; when at least ten matches were attempted and at least 30% were
rejected, stopping the session also records a warning that the saved map may
be misaligned. `xbot-map` prints the same matched/rejected counts after a wheel
replay.

The preview also highlights moving returns. Endpoint cells that have not yet
been hit on `PERSISTENT_HITS` scans are clustered in 8-connected groups; a
cluster of at least four cells is tracked by nearest centroid, and its
velocity is measured over a half-second window. Cells of a track moving faster
than 0.12 m/s are painted orange and an arrow at the centroid points along the
velocity, so a walking person or a carried object stands out from the white
static walls. A body that stops long enough accumulates hits and becomes part
of the static map; noise specks below the cluster size are ignored. The live
map endpoint serves the moving mask (`motion`) and arrows beside the map
bitmap, and the card's legend names them. The grid comes from `origin_m`,
`cells` and `resolution_m` in that section and must contain the start pose;
the card refreshes the view at most twice a second and only when
`view_revision` changed. The map view auto-fits the known cells by default and
offers Fit, zoom in/out and drag/wheel pan; zooming or panning only changes the
viewport, never the stored grid.

`MapView` also carries `voxelResolutionM`, `voxelTotal` and the capped sorted
`voxels` list (`xMm`, `yMm`, `zMm`, `hits`), alongside the height-cell, layer
and range summary; `MapView` no longer emits the old 2D `heightPixels` overlay.
The live card's **3D** button switches the live canvas to an interactive 3D view of
the occupied floor cells as projected tiles plus the repeated 2 cm voxels
coloured blue (low) to red (high), with the pose, motion cells and arrows in
the same scene. Drag orbits yaw/pitch, shift-drag (or middle/right drag) pans
in the ground plane, the wheel and −/+ buttons zoom, and Fit or double-click
resets the camera. `LiveMapView` flattens the same map fields and adds
`motion` and `arrows`. The live map is a bench aid and is never loaded by
`[navigation]`.

In the default wheel mode the tool refuses a run whose meta line has no
complete wheel geometry, a scan whose bin count disagrees with the meta line,
and a file without complete scans. The encoded map is decoded before it
replaces the output, so a map that cannot be read back never reaches the robot.
`--origin`, `--cells` and `--resolution` bound the grid; beams that leave it
are counted and reported so a cut-off map is visible, not silent. `--start`
places the recording's first pose, with yaw in degrees.

The same command answers the question before the wheels move. `--goal X Y`
plans from the pose the run ended at through the finished map, with the
planner, the passability rules and the code the robot will use, and prints the
path length and waypoint count:

```
cargo run -p xbot-map --release -- run.jsonl room.map \
    --goal 2.4 -1.0 --clearance 0.15
```

A refused goal is a failure of the command, so a scripted check stops here
instead of after the first wall. `--clearance M` is the distance the path must
keep from an occupied cell; pass `robot.toml [navigation] clearance_m` to check
what the robot would accept. The map is written before the check runs, so a
refusal costs a diagnosis, not the mapping pass. The check starts where the
recording stopped, which is where the robot will start.

## 9. Loop closure and pose graph

Larger maps need the trajectory to be consistent when it returns to a visited
place. `xbot-nav-core` owns an I/O-free SE(2) pose graph (`pose_graph.rs`) and
the keyframe loop detector (`loop_closure.rs`):

- Node 0 is the fixed anchor. The first keyframe is node 1 tied to that anchor;
  later keyframes add sequential edges to the previous keyframe. A walk that
  never produces keyframes leaves the graph unused.
- A new keyframe becomes a loop candidate when an older node is at least
  `min_gap_nodes` (6) away and within `max_distance_m` (1.5 m) and
  `max_heading_rad` (45°) of the prediction. The candidate's robot-frame points
  are scan-matched against the older keyframe's distance field from the
  odometry prediction.
- A match is trusted only when it converges with RMS ≤ 0.08 m, at least 60
  inliers, at least 40% inlier fraction, and a correction within 1.0 m and 25°
  of the prediction. One loop edge at most is added per keyframe, with a higher
  information weight than the sequential edges.
- `optimize()` runs dense Levenberg–Marquardt on the graph and reports
  iterations, convergence, cost, and the largest translation and heading
  corrections. Repeat optimisation or adding keyframes after optimisation is
  refused because the per-keyframe fields are stale.

`xbot-map` integrates loop closure into `ReplayMode::Wheel` and
`ReplayMode::WheelMatched`: every integrated wheel scan is retained so the map
can be rebuilt from corrected keyframe poses. On finish, if a loop edge was
accepted, the graph is optimised and a fresh `OccupancyMap` is rebuilt from the
corrected keyframe poses; without a loop edge the existing incremental map is
kept unchanged, so single-room maps behave as before. The replay report and
`xbot-map` output include keyframe count, loop-closure count, graph iterations
and convergence, and the largest correction. The acceptance test closes a 20 m
loop within 0.2 m.

## 10. Command post

`xbot-command` runs mapping and navigation on a PC or second Pi over the
robot's HTTPS service; the robot keeps balance, the arm lease, STOP, sleep and
the Pico ToF gate. Both sides share the protocol crate `xbot-remote`
(`PROTOCOL_VERSION = 1`):

- `GET /api/remote/observation?after_scan_ms=&after_odom_ms=` returns a
  versioned camelCase `ObservationFeed`: robot monotonic `nowMs`, odometry
  `session`, `calibrated`, recording metadata, the newest scan after the cursor
  and odometry samples after the cursor. It is read-only and authenticated with
  the ordinary session cookie.
- `POST /api/remote/setpoint` accepts `{leftMps, rightMps}`. The robot refuses
  it unless `mission.toml [navigation] remote = true`, the page holds an ARM
  lease, and the robot is not asleep, STOP-latched or locally navigating. A
  non-zero manual browser tick is refused with `RemoteActive` while remote owns
  the wheels; a browser zero tick still refreshes the arm lease without
  touching remote axes. Remote setpoints expire after `command_timeout_ms` and
  zero the wheels, while the Pico keeps balancing without the host.

`xbot-command map` polls the feed, runs `xbot-map`'s replay session locally and
writes a map file; `xbot-command navigate` loads a saved map, runs the same
`xbot-nav-core` planner/follower/supervisor loop against the feed, and posts
wheel speeds. Its navigation constants are generated from `robot.toml` at build
time. It writes zero setpoints on observation or apply failures and on exit,
and never arms the robot. Enabling `[navigation] remote = true` disables the
robot's in-process navigator so only the command post owns planning; the
command post speaks the same TLS service with the robot's local CA certificate.

## 11. Recording format

A run is one JSONL file: one record per line, appended, never rewritten. The
codec is `xbot-record`; the mission service is its only writer.

| Kind | Rate | Content |
|---|---|---|
| `meta` | once, first line | format version, creation time, scan config, odometry calibration (may be incomplete), source version |
| `scan` | 10 Hz | `stamp_ms`, lidar timestamp, frames, points, ranges, intensities, optional captured `attitude` (pitch/roll radians) and `attitude_timeline` (`offset_ms` relative to the scan stamp plus pitch/roll) |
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
- `meta.scan` records the bin count, range limits, mirror flag,
  `mount_yaw_deg` and `mount_z_m`. Stored ranges are already in the robot frame;
  recordings made before `mount_yaw_deg` was recorded read the field as zero and
  keep the unrotated legacy frame. Recordings made before `mount_z_m` or scan
  `attitude` read them as zero/absent and disable tilt compensation; a scan
  without `attitude_timeline` falls back to its single `attitude`. All three
  fields are optional within format version 1, so older readers that ignore
  unknown fields remain compatible and older files still decode.
- A torn last line is end of file: the writer may have died mid-line. A
  malformed line that ends with a newline is an error, not something to skip.

### Volume

A 720-bin revolution is about 6.0 kB of decimal JSON including the optional
attitude timeline, so a live run costs about 60 kB/s, roughly 215 MB per hour
including odometry. That is 2.5 times a packed
binary layout, and it buys grep-able files, a crash-safe tail and no dependency
on a container library. Packing the arrays into base64 halves the volume; it is
a deliberate later change, not a tuning knob.

## 12. Status

- `xbot-nav-core`: odometry, distance field, scan matching, keyframes, the
  occupancy map, map localisation, the planner, the pure-pursuit follower, the
  supervisor and the navigation loop. The mission service pumps the loop
  in-process behind `[navigation]`; `xbot-map` builds the saved map from a
  recording.
- `xbot-map` replays a recording into a map with the service's odometry policy.
  The tests cover a straight step, a gyro turn, a rejected long gap, a scan
  integrated at the replayed pose rather than the origin, a wrong bin count, an
  uncalibrated or unusable meta line, ignored health/event lines, a full
  revolution that marks a ring of walls occupied while the centre stays free,
  and the two bench modes: handheld matching advances without wheel geometry
  and ignores odometry, stationary mode keeps every scan at the start pose, and
  handheld mode skips a scan with too few returns or a partial first
  revolution. The tests also cover gyro-rate deskew timing and sign, the 60°
  deskew cap, per-bin translation deskew, per-bin attitude timeline dropping
  only the tilted bins while level bins survive, tilt-compensated replay
  dropping tilted floor returns while a level scan keeps the wall, `--matched`
  correcting a small odometry error, and
  the protected-occupied occupancy hysteresis, and wheel replay correcting
  accumulated wheel bias against the growing map while an unmapped warmup keeps
  raw odometry. A synthetic run through the binary
  wrote and re-read an 80 × 80 map with the expected counts.
  The live bench mapper shares that matcher: stationary mode integrates every
  revolution at the start pose, handheld mode skips a weak scan and advances on
  a match, wheel mode predicts the session-relative calibrated odometry pose and
  tracks each revolution against the growing occupancy map, falling back to the
  odometry prediction on a weak or out-of-gate match; the task publishes a view
  and counters through the service state. A started session
  opens a fresh mapping recording, resets the preview and records scans and raw
  odometry independently of `[recording]`; stopping replays the file into a
  validated `.map`, reports saved counts and rejects an empty session, while a
  start without a running mapper fails fast and wheel start fails without
  calibrated geometry.
- The mission wiring is tested through the service state: a navigation setpoint
  needs an engaged goal and a live arm session, a manual tick is refused while
  navigation owns the wheels, navigation stops cleanly, and a disabled section
  refuses a goal. The wheel-speed conversion is tested on its own: equal wheels
  give throttle without steer, an in-place turn keeps throttle at zero, both
  axes clamp, and a non-finite or unusable scale yields zeros. The mapping
  drive smoother is unit-tested for jerk, acceleration and rate caps, immediate
  release and reversal through zero, non-finite inputs, broken compiled limits
  and capped stalled-loop steps; it applies only while a mapping session is
  active and resets on every arm, stop or navigation transition.
- N4 evidence so far: a synthetic 6 m × 4 m room scan marks the walls occupied,
  the floor free and leaves the far side of a wall unknown; a map survives an
  encode/decode round trip byte for byte, and every damaged-file case is a
  named error in the tests. A scan from a neighbouring pose localises on a map
  built from three revolutions within 1 cm and 0.5°. The planner finds a
  straight path in an open room, bends around a wall through the only gap,
  refuses an unknown band unless the caller allows unknown cells, refuses a
  diagonal squeeze, refuses a corridor narrower than the clearance margin and
  reports every bad input as its own error. The release example
  `cargo run -p xbot-nav-core --release --example plan_timing` reports 0.06 ms
  per plain plan and 0.59 ms with a 0.2 m clearance on a 140 × 100 cell map on
  the development host; the clearance run includes building the map distance
  field. The Zero 2 W figure is still pending: run the same example there.
- The follower is tested in closed loop with the odometry model at the 20 Hz
  control period: a straight path and a path around a wall are both driven to
  the goal within 8 cm without entering an occupied cell, and a target behind
  the robot produces an in-place turn with opposite wheel signs. The wheel sign
  convention is checked against `Odometry`: positive wheel speeds and positive
  `x` agree.
- The supervisor is tested one refusal at a time: no scan, a stale stamp, a
  stamp from the future, no match, a weak match (RMS, inliers or convergence),
  no path and arrival each return zero wheel speeds with their own state, and a
  fresh scan, a good match and a path pass the follower's speeds through. A
  relaxed local `match_rms_m` does not relax global relocalization: the
  navigation loop test keeps a foreign scan refused with no unconfirmed anchor
  even when local tracking uses the real-map 0.15 m gate.
- The navigation loop is tested end to end on the synthetic room: a map built
  from three revolutions, a goal across the room, and a pose prior that is
  deliberately wrong by 4 cm / 3 cm / 3° on every tick. The matcher corrects the
  prior, the planner runs once, and the robot reaches the goal within 8 cm
  without entering an occupied cell. No scan, a stale scan, a refused match, a
  goal outside the map and a cleared goal each hold with zero wheel speeds, and
  a refused goal is retried once per `replan_period_ms`, not once per tick.
- The odometry-anchor path is covered separately: v3 session-tagged anchors
  round-trip, v2 anchors decode without a tag while legacy v1 maps decode
  without one, an earlier-session anchor is not trusted, a stored anchor
  converts a service odometry pose into map metres, a far-away prior on an
  asymmetric synthetic room recovers after three agreeing global sweeps and
  learns the effective anchor, a stored anchor tracks trusted local corrections
  while keeping its source, a conflicting global sweep does not replace a
  stored anchor, an anchorless map refuses a local match and holds with
  `Unanchored` until global relocalization confirms, a manual pose binds the
  anchor with source `manual` and the next scan tracks from it, and a scan from
  a foreign room is refused instead of producing a confident wrong pose.
  The native navigation map view keeps one pixel per saved map cell (2.5 cm by
  default) past the preview cap, and the mission task reports a refused
  setpoint as a hold with zero wheels.
- N3 evidence: a synthetic 6 m × 4 m room, 720 beams, 1 cm range noise. From a
  15 cm / 3.4° prior the tests require and get the pose within 2 cm and 1°; the
  result is typically sub-millimetre. The release example
  `cargo run -p xbot-nav-core --release --example scan_match_timing` reports
  0.42 ms per match (10 iterations) on the development host. The Zero 2 W
  figure is still pending: run the same example there.
- The mission service integrates DETAIL into a pose with the same model. With
  `[geometry] ticks_per_rev` and `wheelbase_m` compiled in, the pose is
  calibrated and feeds the `[navigation]` prior; without them it reports
  `calibrated: false` and stays at the origin. Wheel positions are still
  recorded as `odom` lines for a replay on a calibrated build. The live mapper
  predicts the calibrated odometry pose and tracks it against the growing
  occupancy map in default wheel mode, and uses the same hand-carried loop in
  handheld mode. The map tracker is covered by unit and replay tests: warmup
  keeps raw odometry, a mapped room pulls a drifted pose back inside the
  correction gate, odometry steps accumulate from the last corrected pose, a
  weak or out-of-grid observation falls back to odometry, an unmapped grid holds
  the previous pose, and a straight drive with a 50% wheel over-report finishes
  within 5 cm of truth with a single clean wall. Tracker tests pin the per-call
  diagnostics (warmup, accepted match RMS/inliers/correction, rejection reason,
  non-finite odometry) and the live mapper tests cover cumulative matched and
  rejected counters, consecutive-rejection degradation and recovery, the
  odometry offset, one warning/recovery event edge, and replay counter
  propagation. The navigation task and live
  wheel mapper share `MissionState::project_wheel_scan_timed`; regression tests
  pin per-bin pose-history projection, its scan-stamp prior, and the yaw-only
  midpoint-rate fallback without pose history so both stay aligned with replay.
  The navigator's anchor tracking is covered by a driving test where a 20%
  wheel-scale error and gyro over-report are corrected every tick instead of
  accumulating into the prior.
  Saved-map deletion is covered at the file helper and HTTP layers: traversal,
  non-map files, missing maps, the active map and engaged navigation are
  refused, and an idle trial map is removed and disappears from the list.
- Tilt capture and projection are covered by tests for timestamp-weighted hold
  averaging over the actual revolution window, per-bin timeline hold lookup,
  stale/absent IMU fallback, and the saved `attitude`/`attitude_timeline`
  fields; the sign, floor-rejection and per-return height cases are covered by
  `project_scan` and `project_scan_timed` tests. Sparse height, surface and
  voxel accumulation, format v5 round-trip and canonical-section validation
  with v1–v4 legacy decoding, the 3-hit voxel threshold and preview cap,
  occupied-point sub-cell fallback, replay stats, map view voxel payload and
  the live mapper report are also tested. The matcher's capped outlier cost and
  eight-step backtracking line search are covered by workspace tests and the
  recorded replay (910 matched, 0 rejected). Real bench validation with the
  assembled tilted robot remains open.
- `[recording] enabled = true` writes one file per service start: `meta` first,
  then one `scan` per revolution, one `odom` per DETAIL frame, `health` about
  once per second and `event` on every operator-visible transition. A full queue
  drops records and counts them instead of stalling the LiDAR read loop.
- Still open for N2: the drift run on a known path with the measured geometry.
  `xbot-map` already replays a file through the same odometry model and reports
  the pose it reaches.
