# Mission automation and application catalog

Status: design proposal. No automation code is implemented yet.

This document owns the task/trigger/run schema, the application manifest, the
data-root layout and the automation API contract. It does not own numeric robot
limits (`robot.toml`), wire bytes (`protocol.md`), pins (`wiring.md`), the safety
state machine (`safety.md`) or task status and ordering (`plan.md`).

## 1. Purpose

The mission service already owns the web UI, the UART transport, the browser
deadman and the durable event log. The next layer lets the robot do something
without a human holding a stick: scheduled checks, repeatable procedures and
small applications that react to events.

The design keeps three separate concerns:

| Layer | Owner | May do |
|---|---|---|
| Real-time and safety | Pico 2 W | Balance, motor command, arming gate, hard stop |
| Mission | `xbot-mission` | Tasks, triggers, runs, app registry, audit, LiDAR scans, maps, navigation, UI |
| Cognition | Pi or external host | Camera, audio, LLM, planning proposals, command-post navigation |

Automation lives in the mission layer. It is not a fourth arming authority.

## 2. Authority boundary

- The Pico remains the only arming and motor authority. An application cannot
  set an arm flag, open a UART, toggle a GPIO or drive a motor directly.
- Arming still requires an explicit operator action: the console heartbeat, the
  radio switch or the web ARM click. A task does not arm the robot.
- Version 1 tasks are side-effect free apart from the mission event log. The
  allowed steps are `log`, `wait` and `emit`. There is no motion step yet.
- A future motion capability is exercised only inside an operator-held mission
  lease. The operator can take over or stop at any moment; the Pico gate and the
  physical pack disconnect stay above every task.
- A task or application fault releases its lease and writes an audit record. It
  never leaves a stale setpoint behind: Pico authority expiry and the service's
  degraded-mode heartbeat are evaluated independently. A transient browser tick
  stall slows the held command instead of cutting mission authority.
- The web STOP remains a mission stop, not an emergency stop. It zeroes mission
  setpoints, clears the navigation route and latches commands until the next
  ARM without requesting DISARM, so the Pico keeps balancing.

## 3. Data root

Writable state lives under the systemd `StateDirectory` (`/var/lib/xbot` on the
image). Binaries and read-only examples stay in `/opt/xbot` and the repository.

```
/var/lib/xbot/
  apps/
    patrol/
      app.toml            # manifest: identity, capabilities, limits
      main.rhai           # reserved for the scripting phase
      assets/
  tasks/
    morning-check.toml    # one task definition per file
    .invalid/             # quarantined definitions, never executed
  runs/
    history.jsonl         # append-only audit, rotated by size
    scheduler.json        # durable trigger anchors
  maps/
    <map-id>/             # meta.json plus occupancy data
  recordings/             # audio clips and camera snapshots, bounded by quota
  models/                 # wake-word, STT or local model files
  logs/                   # existing telemetry and event JSONL archive
```

Rules:

- The repository ships example apps and tasks; the installer copies them only
  when the destination does not already exist. Operator edits are never
  overwritten by an upgrade.
- The data root is `0750`; files are `0640`. The service must not store
  credentials, API keys or session tokens there.
- `maps/` is written by `xbot-map` and read by `mission.toml [navigation]`;
  `recordings/` holds bounded audio clips (`recordings/noise`, `recordings/audio`)
  and camera snapshots (`recordings/camera`); `models/` remains reserved for
  future model work. None of them belongs to the automation foundation.
- Backup is a copy of `tasks/`, `apps/`, `maps/` and `scheduler.json`. The
  history is diagnostic and may be rotated away.

## 4. Task model

A task is a named, bounded procedure with exactly one trigger.

### 4.1 Fields

| Field | Type | Rules |
|---|---|---|
| `id` | string | `[a-z0-9][a-z0-9-]{0,63}`, unique, immutable after creation |
| `name` | string | 1–80 printable characters |
| `enabled` | bool | disabled tasks never fire from a trigger; manual run is refused |
| `timeout_ms` | integer | 100–3 600 000; bounds the whole run |
| `trigger` | table | exactly one, see below |
| `steps` | array | 1–64 steps, executed in order |

A task file is at most 64 KiB. Unknown fields, unknown step kinds and unknown
trigger kinds are rejected rather than ignored, so a typo cannot silently
disable a safety-relevant check.

### 4.2 Triggers

| Kind | Fields | Semantics |
|---|---|---|
| `manual` | — | Runs only through the API or the UI |
| `interval` | `every_s` (10–86 400) | Due after the previous run finishes plus the interval |
| `schedule` | `cron` (five fields, local time) | Calendar schedule; missed occurrences are skipped |

`interval` anchors on the completion time, not the start time, so a slow run
cannot queue a burst of catch-up runs. After downtime the task runs at most once
immediately, then re-anchors to the current time and records the gap.

`schedule` uses the Raspberry Pi local clock and does not replay occurrences
missed while the service was down. A clock jump is detected and re-anchors the
schedule instead of firing a batch. DST follows the host timezone: an ambiguous
local time fires once, a skipped local time is skipped.

### 4.3 Steps (version 1)

| Kind | Fields | Effect |
|---|---|---|
| `log` | `message` (1–512 chars) | Writes a task event to the mission log |
| `wait` | `ms` (0–timeout) | Sleeps, checking cancellation at least every 50 ms |
| `emit` | `topic` (`[a-z0-9][a-z0-9.-]{0,63}`), optional `payload` (≤512 chars) | Publishes an in-process event and records it in the run |

No other step exists in version 1. A definition that names `setpoint`, `led`,
`speak`, `shell` or an unknown kind fails validation. Motion, audio, LED and
camera steps are added only after the safety review in §11.

### 4.4 Example

```toml
id = "morning-check"
name = "Morning check"
enabled = true
timeout_ms = 30000

[trigger]
kind = "interval"
every_s = 3600

[[steps]]
kind = "log"
message = "hourly check started"

[[steps]]
kind = "wait"
ms = 1000

[[steps]]
kind = "emit"
topic = "check.finished"
payload = "hourly"
```

### 4.5 Validation

Validation happens before a task is stored, before it is loaded at startup and
again before a run starts. A file that fails validation is moved to
`tasks/.invalid/`, the service records a warning and continues with the remaining
tasks. A stored task is never partially applied.

## 5. Runs and audit

A run is one execution of a task.

| Field | Meaning |
|---|---|
| `id` | Monotonic run id, unique for the service lifetime and in the history |
| `task_id` | Source task |
| `trigger` | `manual`, `interval`, `schedule` or `api-dry-run` |
| `started_at` / `finished_at` | Local wall clock plus monotonic uptime |
| `status` | `running`, `succeeded`, `failed`, `cancelled`, `timed_out`, `interrupted` |
| `steps` | Per-step result: index, kind, started/finished, status, message |
| `error` | First fatal error, if any |
| `actor` | `schedule` or `web`; never a session token or password |

Every transition is appended to `runs/history.jsonl` and to the mission event
log. The in-memory tail keeps the newest 200 runs for the UI. The file is rotated
at `history_max_mb` and keeps `history_max_files` archives, mirroring the
telemetry archive policy. A run that was active when the service stopped is
marked `interrupted` on the next start; it is never resumed automatically.

## 6. Execution semantics

- The scheduler ticks once per second (bounded 250–5000 ms). It evaluates
  triggers, starts at most one run per task and never overlaps two runs of the
  same task.
- A scheduled trigger that becomes due while the task is still running is
  skipped and audited. A manual run request while the task is running returns
  `409 Conflict`.
- The global concurrency cap is 4 runs. A scheduled trigger beyond the cap is
  skipped and audited; a manual request returns `429 Too Many Requests`.
- A run is cancelled cooperatively. `wait` checks the cancel flag at least every
  50 ms; between steps the executor checks before starting the next one.
- The task timeout bounds the whole run. Expiry cancels the current step, marks
  the run `timed_out` and releases every capability the run held.
- A dry run validates the definition and returns the resolved plan and estimated
  duration. It does not sleep, publish events or write a run.
- Shutdown cancels active runs, marks them `interrupted` and flushes the
  scheduler anchors. Startup loads tasks, validates them and computes the next
  due time from the persisted anchors.
- All times are computed from a monotonic clock for durations; wall-clock time is
  used only for cron and audit rendering.

## 7. Storage and durability

The first implementation is file-first:

- `tasks/<id>.toml` is the human-editable source of truth.
- Writes use a temporary file in the same directory, `fsync`, then `rename`, so
  a power cut leaves either the old or the new definition.
- `runs/history.jsonl` is append-only. A partial last line is discarded on load.
- `runs/scheduler.json` is rewritten at most once per minute when dirty, and on
  shutdown, to bound SD-card writes.
- Reads never block the control path. File I/O runs on a blocking task pool.

An embedded database is not required for the first version: the working set is
small, operators benefit from editable files and the cross-build stays free of C
dependencies. If run queries grow beyond a bounded scan, `redb` is the preferred
pure-Rust replacement. `rusqlite` with a bundled C SQLite is not used because the
deployment cross-build links with Zig/musl.

## 8. Application catalog

An application is a directory with a manifest. Version 1 only registers and
validates applications; it does not execute scripts yet. The declarative task
engine is the first automation path.

```toml
id = "patrol"
name = "Patrol"
version = "0.1.0"
enabled = false

# Reserved for the scripting phase. Version 1 rejects a non-empty entry.
entry = ""

[capabilities]
log = true
events = ["run.finished"]

[limits]
max_runtime_s = 60
max_memory_kb = 512
```

Manifest rules:

- `id` matches the directory name and the task id pattern.
- `version` is a semantic version string.
- Unknown capabilities, unknown fields and a missing `app.toml` are rejected.
- An app that requests a capability the service cannot enforce is rejected, not
  downgraded silently.
- `entry` must be empty until the scripting host exists, so an operator cannot
  believe a script is running when it is not.

### 8.1 Capabilities

Default deny. Capabilities are enforced by the mission service, not by the
script.

| Capability | Grants | Version 1 |
|---|---|---|
| `log` | Write task events | Available to tasks; app execution arrives with A10 |
| `events` | Publish the listed topics | Available to tasks; app execution arrives with A10 |
| `motion` | Propose setpoints inside an operator lease | Not grantable until §11 |
| `led` | Set status or effect | Not implemented |
| `audio` | Speak or record | Not implemented; the mission service has a capture-only path outside the app runtime (meter, clips, noise log), see [`voice.md`](voice.md) |
| `camera` | Snapshot or stream | Not grantable: the app runtime is not built. The mission service has a read-only camera path outside the app runtime (live MJPEG, manual/event snapshots, advisory vision), see [`camera.md`](camera.md) |
| `storage` | Read/write a named subdirectory | Not implemented |
| `net` | Call an allowlisted host | Not implemented |

`safety.*`, `control.arm`, `uart.*`, `gpio.*`, `shell` and a raw setpoint
endpoint are never capabilities. An app cannot acquire them by manifest.

## 9. HTTP API version 1

The existing `/api` endpoints keep their current contract. Automation adds a
versioned surface so external tools and apps have a stable target.

| Method | Path | Result |
|---|---|---|
| `GET` | `/api/v1/tasks` | All tasks with trigger summary |
| `POST` | `/api/v1/tasks` | Create; `201`, `409` duplicate id, `400` invalid |
| `GET` | `/api/v1/tasks/{id}` | One task; `404` |
| `PUT` | `/api/v1/tasks/{id}` | Replace; the id in the body must match |
| `DELETE` | `/api/v1/tasks/{id}` | Delete; `409` while a run is active |
| `POST` | `/api/v1/tasks/{id}/run` | Body `{ "dryRun": false }`; `202` with the run, or `200` with a preview |
| `GET` | `/api/v1/runs?task={id}&limit=50` | Newest first, bounded |
| `GET` | `/api/v1/runs/{run}` | One run |
| `POST` | `/api/v1/runs/{run}/cancel` | `202`, or `409` when finished |
| `GET` | `/api/v1/apps` | Validated app registry |

Rules:

- Every endpoint requires the existing `xbot_session` cookie. There is no
  unauthenticated read path.
- Mutating `/api/v1` requests require `Content-Type: application/json`; form
  posts are refused. With `SameSite=Strict` cookies this is the CSRF boundary.
- Errors keep the existing body shape `{ "error": "..." }` with `400`, `401`,
  `404`, `409`, `429` or `503`.
- No endpoint accepts a shell command, a device path, a raw setpoint, a GPIO
  number or an arbitrary URL.
- `503` means automation storage is disabled or unavailable. The rest of the
  mission service keeps serving telemetry and control.

## 10. Web UI

A new Tasks card on the existing page:

- lists tasks with name, id, trigger summary, enabled state and last result;
- allows run, cancel, enable/disable and delete;
- shows the newest runs with per-step status and the failure reason;
- creates and edits a task through explicit fields, not a free-form shell;
- validates before saving and shows the server error next to the field;
- works at phone and desktop widths and does not require hover.

The UI never exposes a motion step. A task editor that could arm the robot would
contradict §2.

## 11. Safety review before motion

Motion, LED, audio or camera steps are a separate change with its own review.
Before any motion step is enabled:

1. `safety.md` defines the operator lease, takeover, obstacle-stop source and
   expiry behaviour for automation.
2. The task schema gains `max_throttle`, `max_duration_s` and an explicit
   `require_armed_session` flag; the defaults are the smallest usable values.
3. The operator can see which task holds the lease and can revoke it with STOP.
4. The Pico still applies its own gate; an app cannot widen a limit in
   `robot.toml`.
5. Tests cover lost engine heartbeat, cancellation mid-run, operator takeover,
   Pico refusal and stale telemetry.
6. A bench run with wheels lifted and the pack disconnect within reach precedes
   any powered run.

Until then, a task that names a motion step is rejected at validation.

## 12. Rollout

Task ids, order and status are owned by `plan.md` § A. This document defines the
target contract those tasks implement. The intended order is:

1. data root and file store with audit;
2. task/trigger/run model and validation;
3. scheduler and executor with cancellation and timeout;
4. `/api/v1`, UI and app registry;
5. safety review and motion capability;
6. scripting host and richer capabilities.

## 13. Future work

- Rhai scripts inside a sandbox with operation, memory and wall-clock limits;
  no filesystem, network or device access by default. Declarative tasks stay the
  readable default; scripts are added only when a task needs branching.
- Waypoint tasks that post a navigation goal, after the motion safety review.
  The manual Navigation card already drives against a saved map, but no
  automation step may post a goal or hold the arm lease.
- Camera and audio steps after those devices exist, still advisory.
- LLM integration returns validated intents, never free text to an actuator.
  Cloud and local backends sit behind the same intent schema and allowlist.
- App signing and provenance if third-party apps are ever installed.
- Resource accounting per app so one task cannot starve telemetry.

## 14. Open decisions

| # | Decision | Recommendation |
|---|---|---|
| A-D1 | File store or embedded database for tasks and runs | File-first in version 1; `redb` only if query needs outgrow a bounded scan |
| A-D2 | Cron implementation | A small, tested five-field parser or a pure-Rust crate; no shelling out to `cron` |
| A-D3 | Scripting language | Declarative tasks first; Rhai next; WASM only if third-party code becomes a requirement |
| A-D4 | Can automation ever hold mission authority | No. It may only propose inside an operator-held lease |
| A-D5 | Task authoring surface | Structured form in the UI plus TOML files; no free-form shell |
| A-D6 | History retention | Same policy shape as telemetry: bounded size, bounded file count |
