# ADR 0005 — STM32F103 command and feedback frames

- Status: Accepted
- Date: 2026-11-29

## Context

`docs/protocol.md` describes a 9-byte command and a 30-byte feedback frame on
the left cable, but their field offsets were marked `UNVERIFIED` because the
vendor snapshot was absent. The pinned patoGarces branch supplies both structs:
`SerialCommand` and `SerialFeedback` in `Inc/util.h` of
`firmware/stm32f103/xbot-fork/`.
Its feedback checksum omitted the two 32-bit position fields and its `main.c`
truncated those fields to 16 bits when assigning them, so the canonical frame
could not be used as-is.

## Decision

Freeze the layouts documented in `docs/protocol.md`: `0xABCD` start, little
endian fields, `u16` XOR checksum over every preceding byte, no sequence field.
In `firmware/stm32f103/xbot-fork/` the position fields are assigned as `i32`
and included
in the checksum on both USART2 and USART3 feedback paths. Command and feedback
structs remain packed and are 9 and 30 bytes respectively. No other field
semantics are changed.

## Consequences

A Pico decoder must compute the XOR over bytes 0..27 of a feedback frame and
over bytes 0..6 of a command frame; `xbot-core::protocol::xor_checksum` already
provides the primitive. Frame golden vectors from the real mainboard are still
required before the balance link is trusted, and a change to this layout needs
a new ADR.
