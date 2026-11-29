# Host applications

Both crates here are host-side tools. Neither is part of the real-time control
path and neither can arm the robot.

## `jbot-consol`

Development-only USB debug console for commands, monitoring, telemetry
visualisation and logging. The library implements the text line protocol from
`docs/protocol.md` and a fixed-capacity telemetry store. `ARM` is rejected.
The binary currently parses lines from standard input; the USB CDC transport is
added with the Pico firmware at build step 4.

## `xbot-node`

Raspberry Pi mission-computer service. It maps received channel values to
normalised setpoints with a deadband. It never arms and never emits motor
torque. The binary demonstrates the mapping with values supplied on the command
line; the PIO UART transport is added at build step 6.

Both crates depend on `xbot-core` for shared types and validation. Run their
tests with `cargo test --workspace`.
