# Host applications

All crates here are host-side tools. None is part of the real-time control path
and none can arm the robot.

## `jbot-consol`

Development-only USB debug console for commands, monitoring, telemetry capture
and logging. It opens the Pico CDC-ACM port, asserts DTR (the Pico's Embassy console task
waits for DTR before it starts), sends the text line protocol from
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

## `xbot-ui`

Desktop bench UI built with `eframe`/`egui` and `egui_plot`. It opens the same
Pico CDC-ACM port as `jbot-consol`, asserts DTR, and reuses that crate's parsers.
The window shows live attitude, gyro and drive plots, battery and board
temperature, a setpoint/radio panel and the event log.

```sh
cargo run -p xbot-ui
```

Select the Pico port and press **Connect**. Operator consent is off by default;
`SET` is disabled until it is enabled, and there is no ARM control — arming stays
exclusively with the RC transmitter. Raw CRSF channels are not part of the USB
console protocol, so the radio panel shows only the setpoint values the firmware
publishes in `TELEM CORE`.

## `xbot-node`

Raspberry Pi mission-computer service. It maps received channel values to
normalised setpoints with a deadband. It never arms and never emits motor
torque. The binary demonstrates the mapping with values supplied on the command
line; the PIO UART transport is added at build step 6.

`jbot-consol` and `xbot-node` depend on `xbot-core` for shared types and
validation; `xbot-ui` reuses `jbot-consol`'s parsers. Run all host tests with
`cargo test --workspace`.
