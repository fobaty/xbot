# Host applications

Both crates here are host-side tools. Neither is part of the real-time control
path and neither can arm the robot.

## `jbot-consol`

Development-only USB debug console for commands, monitoring, telemetry capture
and logging. It opens the Pico CDC-ACM port, sends the text line protocol from
`docs/protocol.md`, prints replies and keeps the latest value of every section:
`CORE`, `IMU`, `MB`, the legacy compact line and the deferred log ring.

```sh
jbot-consol --list
# macOS uses /dev/cu.usbmodem… ; Linux uses /dev/ttyACM0
jbot-consol --port /dev/cu.usbmodemXXXX --operator --log telem.csv --dump state.json
```

`SHOW` prints a full snapshot of every populated section; `LOGS` prints the
retained log ring. `--dump` writes the same state as JSON, `--log` writes the
legacy telemetry stream as CSV. `--operator` sends `OPERATOR ON`, which only
permits debug setpoints; `ARM` is rejected and counted. `--stdin` runs the
parser without hardware. All models, parsers and CLI behaviour are host-tested.

## `xbot-node`

Raspberry Pi mission-computer service. It maps received channel values to
normalised setpoints with a deadband. It never arms and never emits motor
torque. The binary demonstrates the mapping with values supplied on the command
line; the PIO UART transport is added at build step 6.

Both crates depend on `xbot-core` for shared types and validation. Run their
tests with `cargo test --workspace`.
