# Camera — mission-computer CSI capture

Read-only perception on the Raspberry Pi Zero 2 W: an on-demand live MJPEG
stream, manual snapshots, opt-in bounded event snapshots and an advisory vision
heuristic. Nothing in this path arms the robot, sets a setpoint, feeds the
balance loop or holds authority. Losing the camera leaves the robot exactly as
safe as losing the dashboard.

Work packages are C1–C4 in [`plan.md`](plan.md). Numbers live in `robot.toml`;
deployment facts and commands live in `mission.toml`; the HTTP surface is
described here and implemented in `app/xbot-mission/src/server.rs`.

## 1. Hardware

The camera attaches to the Zero 2 W CSI-2 connector (22-pin, 0.5 mm pitch).
Standard 15-pin camera modules need the 15-to-22-pin adapter cable. The camera
model is still open (decision D3 in [`plan.md`](plan.md)); once one is owned its
part row and FOV/focus measurements belong in [`bom.md`](bom.md) and
[`hardware.md`](hardware.md).

The capture path uses the Raspberry Pi `libcamera` userspace tools from
`rpicam-apps`: `rpicam-vid` writes an MJPEG stream to stdout and `rpicam-still`
writes one JPEG to stdout. Both names are configurable so a different image or a
test fixture can supply substitutes.

## 2. Configuration

`mission.toml [camera]` holds deployment facts:

| Key | Default | Meaning |
|---|---|---|
| `enabled` | `false` | Enables the camera endpoints; still no process starts at boot |
| `device` | `"0"` | libcamera camera index passed as `--camera` |
| `still_command` | `"rpicam-still"` | One-shot still capture binary |
| `video_command` | `"rpicam-vid"` | Live MJPEG capture binary |
| `directory` | `"/var/lib/xbot/recordings/camera"` | Absolute snapshot directory |
| `rotation` | `0` | Default capture rotation in degrees, `0` or `180` |
| `max_files` | `256` | Newest snapshot JPEGs retained (1–1024) |
| `max_total_mb` | `128` | Total snapshot size retained (1–4096 MB) |

When `enabled = true` the config parser rejects an empty device or command, a
relative directory, a rotation other than `0` or `180`, and out-of-range
quotas. When disabled, the commands and directory are never touched.

The operator can flip the orientation from the page. The choice is stored as
`.camera-orientation.json` in `directory`; when that file exists it overrides
`rotation` from `mission.toml`, so the setting survives a service restart. It
is passed to `rpicam-still` and `rpicam-vid` as `--rotation 180` only when the
capture is flipped; at `0` no flag is passed.

`robot.toml [camera]` holds compile-time numbers read by the mission service
`build.rs`:

| Key | Current value | Meaning |
|---|---|---|
| `width`, `height` | `640`, `480` | Stream and still geometry |
| `fps` | `10` | Stream frame rate |
| `quality` | `75` | JPEG quality for stills and stream |
| `snapshot_timeout_ms` | `4000` | Hard kill bound for one still capture |
| `stream_idle_ms` | `15000` | Stop the stream when no viewer remains this long |
| `advisory_interval_ms` | `500` | Minimum spacing between advisory samples |
| `advisory_grid` | `16` | Advisory luma grid is grid × grid cells |
| `motion_threshold` | `6.0` | Mean absolute cell luma delta for `motion` |
| `scene_threshold` | `24.0` | Delta for `scene_change` |
| `dark_luma` | `16.0` | Mean luma below which the frame is `dark` |
| `event_cooldown_ms` | `5000` | Collapse a burst of warn/error events into one snapshot |

## 3. Lazy behaviour

Constructing the camera in `MissionState::new` starts no task, opens no device
and creates no directory. A child process exists only while:

- the operator activates the live stream on the Drive view (or opens
  `/api/camera/stream.mjpg`);
- a manual snapshot runs and no live stream is active (`rpicam-still`, bounded
  by `snapshot_timeout_ms`);
- event snapshots are explicitly enabled and a mission `warn` or `error` event
  requests one while no stream is active.

When a live stream is running, manual and event snapshots reuse the newest
stream frame, so `rpicam-still` never competes with `rpicam-vid` for the CSI
device.

Stopping is explicit and automatic:

- `POST /api/camera/stop` kills the stream process and clears activation.
- Changing rotation or the event-snapshot opt-in persists the choice in
  `.camera-orientation.json`; changing rotation restarts an active stream so
  the new orientation applies immediately, and no process starts if the camera
  was idle.
- The browser detaches its stream viewer and posts stop when logging out; a
  reload, Settings visit or hidden tab only releases the viewer slot, so the
  supervisor ends the process after `stream_idle_ms` unless a viewer returns.
- Returning to the Drive view while the backend is still active reattaches the
  live preview automatically.
- With no viewer for `stream_idle_ms` the supervisor kills the process itself.
- If the capture process exits with an error the status moves to `error` with a
  truncated stderr tail; telemetry and mission control are unaffected.

No continuous recording runs by default and no recording endpoint exists yet.
Explicit bounded clip capture remains part of C3 and is not presented as done.

## 4. Stream framing and advisory vision

`rpicam-vid` stdout is split into JPEG frames on SOI `FF D8` / EOI `FF D9`, with
an 8 MiB per-frame bound. Frames are broadcast to viewers and served as
`multipart/x-mixed-replace; boundary=frame`; a lagged viewer skips frames rather
than stalling the broadcaster.

Advisory vision samples at most one frame per `advisory_interval_ms` on a
blocking worker, decodes it with `zune-jpeg`, and reduces it to a grid of mean
luma cells. The classification is advisory only:

| State | Condition |
|---|---|
| `idle` | No stream or no advisory sample yet |
| `warming` | First good sample, no previous grid to compare |
| `dark` | Mean luma below `dark_luma` |
| `scene_change` | Mean cell delta at or above `scene_threshold` |
| `motion` | Mean cell delta at or above `motion_threshold` |
| `steady` | Above dark and below `motion_threshold` |

Status exposes brightness, motion delta, sample count and sample age. The
heuristic is an operator cue, never a safety input or obstacle detector.

## 5. Storage and event snapshots

Manual snapshots are saved as `snap-<unix_ms>-<seq>.jpg`; event snapshots are
saved as `event-<unix_ms>-<seq>.jpg` with a `.json` sidecar holding the event
level and text. Event snapshots are off by default and stay off until the
operator enables them in Settings (`POST /api/camera/events`); the opt-in
persists next to rotation in `.camera-orientation.json` and an older file
without the flag keeps them off. When enabled, mission warn/error events
request one snapshot per `event_cooldown_ms`; info events and disabled cameras
do nothing. Capture failures are logged and reported in status, never raised
into the control path.

After each save the directory is pruned oldest-first to `max_files` and
`max_total_mb`; a deleted snapshot removes its sidecar too. Snapshot names are
validated to generated prefixes and safe ASCII characters, so the read and
delete endpoints cannot traverse outside the configured directory.

## 6. HTTP API

Every route requires the normal web session cookie and returns `401` without
one. A disabled camera returns `503` on action routes while status still reports
`enabled: false, state: "disabled"`.

| Method | Path | Result |
|---|---|---|
| `GET` | `/api/camera` | Status: enabled, state, viewers, geometry, rotation, eventSnapshots, frames, errors, advisory |
| `POST` | `/api/camera/start` | Lazily starts the live stream process |
| `POST` | `/api/camera/stop` | Stops the stream process |
| `POST` | `/api/camera/rotation` | Sets persisted rotation (`0` or `180`), restarts active stream |
| `POST` | `/api/camera/events` | Sets the persisted event-snapshot opt-in (`{"enabled": true|false}`), default off |
| `GET` | `/api/camera/stream.mjpg` | Live `multipart/x-mixed-replace` MJPEG stream |
| `POST` | `/api/camera/snapshot` | Captures and saves one snapshot, returns its info |
| `GET` | `/api/camera/snapshots` | Bounded list of saved snapshots, newest first |
| `GET` | `/api/camera/snapshots/:name` | JPEG bytes for viewing or download |
| `POST` | `/api/camera/snapshots/:name/delete` | Deletes one snapshot and its sidecar |

## 7. Dashboard and Settings

The Drive view places the Camera card beside the joystick, replacing the
Navigation card in the top row: activate/stop, snapshot buttons and an
auto-activate checkbox at the top, live MJPEG image, ToF overlay,
last-snapshot link, orientation, advisory state, stream detail and error text.
The browser-local auto-activate checkbox (off by default) starts the stream
automatically whenever the card is expanded on the Drive view; collapsing the
card stops an active camera immediately, and a manual stop stays stopped until
the card, checkbox or view is toggled again. Navigation
follows the sensor cards. The
Settings view has a Camera snapshots & ToF card: status, format, stream state,
orientation row and rotate button, the event-snapshot opt-in checkbox,
advisory, storage directory, refresh, snapshot button and the snapshot/event
library with thumbnail, event text, view and delete. Both views poll status; the snapshot list refreshes only while
Settings is open or after a save/delete. Rotating while the stream is live
reconnects the preview to the restarted capture process.

The ToF overlay on the camera image draws the 8×8 returns as a distance-coloured
point cloud with nearest/stop rings and labels on the nearest, stopping and
masked cells. With the floor filter on, zones excluded by `[tof] zone_mask` are
hidden. With it off, all 64 zones are drawn from their real returns: masked
floor zones keep the distance palette and gain a dashed outline and distance
label, but they still never feed the Pico gate. The overlay switch, floor
filter, 180° flip and alignment sliders persist on the mission computer in
`[ui] settings_file` (`/var/lib/xbot/ui-settings.json`).

## 8. Verification status

Host tests cover config defaults and validation, lazy construction with fake
commands, MJPEG framing and chunked input, stream activation/subscription and
stop, rotation and event-opt-in persistence, command flags and live restart,
snapshots reusing a live frame, quota pruning, default-off event snapshots and
cooldown, snapshot name validation, advisory classification and session auth
on every camera route. Tests use a
fake executable script and an embedded JPEG fixture because no camera is
present in the build environment.

On-hardware C1–C4 verification, H.264/WebRTC streaming, explicit bounded video
recording and CPU/thermal/latency measurements remain open. Fit the camera and
install `rpicam-apps` before setting `enabled = true`.
