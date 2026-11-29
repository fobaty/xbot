# ADR 0003 — Pinned C firmware on the STM32F103 during bring-up

- Status: Accepted
- Date: 2026-11-29

## Context

The STM32F103 power stage and FOC/current loop are proven in a third-party
patched C firmware configured for a self-balancing hoverboard. A Rust FOC
rewrite is the intended end state but is not ready.

## Decision

Vendor that firmware as a read-only snapshot with one documented patch file.
Run it in speed/`SPD_MODE` configuration with the command timeout defined in
`robot.toml`. Do not change pins or protocol without a new ADR. The Rust
rewrite starts only after the robot balances, using measured timer topology,
ADC/DMA alignment, dead time, hall/phase mapping and current scales as golden
vectors.

## Consequences

The vendor snapshot is deferred in this commit by operator decision. Hardware
facts that depend on it (notably the mainboard baud rate) stay unverified.
