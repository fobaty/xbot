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
| `IDLE` | `SELF_TEST` passed, disarmed | Console arm heartbeat or radio arm, gains present, healthy links → `BALANCE` |
| `BALANCE` | Arm request accepted | Disarm → `IDLE`; tilt cutoff → `DAMPING`; fault → `FAULT` |
| `DAMPING` | Tilt cutoff | Tilt back in range → `BALANCE`; timeout → `FAULT` |
| `FAULT` | Any latched fault or E-stop | Fault cleared and explicit recovery → `IDLE` |
| `SHUTDOWN` | Charger detected or commanded shutdown | Power removed |
| `E_STOP` | Kill switch asserted | Latched; cleared only by explicit reset with kill switch released |

The kill switch is hardware-independent of firmware. The charger interlock and
tilt cutoff override every setpoint source.

## Arming authorities

Arming needs the `[control]` gains to be present; without them the firmware
creates no balance controller and refuses every arm request. The values in
`robot.toml` are the reference cascade expressed per degree and per rpm, and they
are a starting point to tune, not a measurement for this chassis. Arming also
needs `[control] pitch_trim_deg`, the pitch measured when the chassis stands at
its mechanical equilibrium: the firmware subtracts it from every IMU pitch, so
"home" reads zero and the tilt guard measures lean from vertical rather than
from a mounting offset. Without the key the console answers
`REJECTED: equilibrium pitch is not recorded`.

Gains alone do not make an arm safe. The loop's sign comes from three bench
checks in `docs/getting-started.md` §9 — the pitch sign, the wheel command
direction and the measured speed sign — and a wrong sign turns the controller
into positive feedback. Do those checks before the first armed run.

- **Console** — `ARM` over USB. Accepted only in `IDLE`, with `OPERATOR ON`,
  fresh IMU and mainboard data, and a tilt inside `tilt_limit_deg`. It is a
  deadman: the console repeats `ARM` at 10 Hz and the firmware disarms after
  `console_arm_timeout_ms` without one. `DISARM`, `OPERATOR OFF`, a USB
  disconnect, a critical fault or `E_STOP` stop it immediately.
- **Radio (optional, later)** — the transmitter arms with its own switch edge;
  an idle transmitter does not cancel a console session.

A disarmed robot still reports telemetry, and `MOTOR` remains the only
open-loop way to energise the motors while disarmed.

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

## Faults

Every fault carries a severity, a fault code and a monotonic timestamp.
Rejected frames increment a counter instead of emitting repeated log entries.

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
are defined only in `robot.toml`. No firmware module may hard-code a copy.

## Bench rules

- No powered run without explicit approval.
- Wheels lifted and kill switch reachable for every bench step.
- Console arming is the bench path until the radio is bound; it requires
  `[control]` gains and home in `robot.toml`, `OPERATOR ON` and a live 10 Hz
  heartbeat, and every run starts with `[control] speed_limit` well below full
  authority. Each session begins with `[control] arm_settle_ms` of zero wheel
  command, because the mainboard enables its bridges only while both commands
  are below 50 units.
- A console-armed run keeps USB attached for the heartbeat, so it must not add a
  second ground path: use a USB isolator or a battery-powered host with no
  charger connected.
- The open-loop `MOTOR` test is the only way the console energises the motors
  while disarmed. It runs only in `IDLE`, only with `OPERATOR ON`, holds for at
  most `motor_hold_ms` without a refresh, stops on `MOTOR OFF`/`OPERATOR
  OFF`/leaving `IDLE`/disconnect, and its demand is capped by `[bench]
  motor_speed_limit`. It never feeds the balance controller.
- Regeneration is expected when leaning back; keep regen current limited and
  start runs near the configured charge limit.
- Never introduce a second ground path through USB while powered.
