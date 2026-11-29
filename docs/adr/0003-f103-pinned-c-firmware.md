# ADR 0003 — Pinned C firmware on the STM32F103 during bring-up

- Status: Accepted
- Date: 2026-11-29

## Context

The STM32F103 power stage and FOC/current loop are proven in a third-party
patched C firmware configured for a self-balancing hoverboard. A Rust FOC
rewrite is the intended end state but is not ready.

## Decision

Vendor the firmware as two read-only trees under `firmware/stm32f103/`:
a pristine upstream snapshot (`eferu-foc/`) and the only build target
(`xbot-fork/`). The difference is recorded as patches under
`firmware/stm32f103/patches/`: the
pinned patoGarces control/speed/feedback changes, then the XBOT limits and
feedback-checksum changes. Run the build tree in speed/`SPD_MODE`
configuration with the command timeout and limits defined in `robot.toml`.
Do not change pins or protocol without a new ADR. The Rust rewrite starts only
after the robot balances, using measured timer topology, ADC/DMA alignment,
dead time, hall/phase mapping and current scales as golden vectors.

## Consequences

The frame layout is now sourced from a pinned tree and frozen in ADR 0005, and
the mainboard baud rate is recorded in `robot.toml`. Physical facts still need
bench verification before a powered run; the build tree has been compiled but
not flashed.
