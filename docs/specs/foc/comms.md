# USART2 command link — behavioural specification

Scope: reception of the 9-byte command frame on USART2 in the shipped
`VARIANT_USART` build. Out of scope: feedback transmission (`feedback.md`), the
debug console, iBUS, sideboards and USART3.

The byte layout is owned by [`docs/protocol.md`](../../protocol.md). This file
pins the receiver state machine, which that document does not describe.

## Wire contract

Fixed at 230400 baud, 8N1. A frame is 9 bytes and is sent by the Pico every
10 ms while armed.

| Offset | Field | Type | Range |
|---|---|---|---|
| 0 | start | `u16` LE, always `0xABCD` | — |
| 2 | steer | `i16` LE, left wheel setpoint | -1000..1000 |
| 4 | speed | `i16` LE, right wheel setpoint | -1000..1000 |
| 6 | enable | `u8` | 0 or 1 |
| 7 | checksum | `u16` LE | see below |

Checksum is the wrapping 16-bit XOR of four field values, each widened to 16
bits with zero extension:

```text
checksum = (u16)(start ^ (u16)steer ^ (u16)speed ^ (u16)enable)
```

`steer` and `speed` are sign-extended to 16 bits before the XOR; `enable` is
zero-extended. Nothing is complemented, and the checksum is not a byte-wise
XOR of the wire octets.

The link does not validate the setpoint range. The input stage clamps later;
a frame carrying 5000 is accepted and committed as 5000.

## Reception

The UART owns a circular DMA buffer of 64 bytes. The receiver samples the write
position when the peripheral signals idle after a burst:

```text
pos = 64 - remaining_dma_count
```

Position is normalised from 64 to 0 when the DMA counter reaches zero.

A delivery is the number of bytes between the previous sample and `pos`. It is
accepted only when it is exactly 9 bytes, either linearly or wrapped:

| Case | Condition | Result |
|---|---|---|
| No new data | `pos == old_pos` | ignore |
| Linear frame | `pos > old_pos` and `pos - old_pos == 9` | parse |
| Wrapped frame | `pos <= old_pos` and `64 - old_pos + pos == 9` | parse |
| Too short | delta 1..8 | drop the whole delivery |
| Too long | delta 10..63 | drop the whole delivery |
| Two frames in one burst | delta 18 | drop the whole delivery |

There is no byte-by-byte resynchronisation and no partial parse. Dropped bytes
are never reinterpreted. Because the sender emits one frame per 10 ms and the
buffer is only read at idle, the link recovers on the next sender frame; the
worst case is one lost command.

A 9-byte delivery that passes length checks is then validated:

1. `start == 0xABCD`, otherwise the delivery is dropped.
2. checksum matches the field-wise XOR, otherwise the delivery is dropped.

On a valid frame the command snapshot is replaced atomically with all nine
bytes, the timeout counter is reset to zero and the timeout flag is cleared.

On any invalid frame the snapshot, the timeout counter and the timeout flag are
left unchanged. Invalid traffic therefore cannot keep the link alive.

## Line-error recovery

The HAL aborts DMA reception on overrun, noise or framing errors and does not
re-arm it. On that callback the receiver must:

1. clear the overrun flag,
2. restart DMA with the full 64-byte buffer,
3. re-enable the error interrupt,
4. remember the write position at restart as the new baseline, so the first idle
   after the restart is not parsed as a frame.

The baseline is stored per restart, not per boot. A restart does not clear the
command snapshot and does not reset the timeout counter; only a valid frame
does.

## Timeout and safe state

The timeout runs on the 5 ms main-loop pass, once per pass.

- The counter saturates at 20.
- The check is `counter >= 20` and the increment happens before the check
  (post-increment). Consequence: starting from zero after a valid frame, the
  flag is raised on the 21st tick, not the 20th.
- At boot the counter starts at 20, so the flag is raised on the first tick
  before any frame arrives.
- While the flag is set, each tick forces both wheel commands to 0 and forces
  the control mode request to open-loop (zero power). The enable gate still
  applies; this does not arm the motors.
- A valid frame clears the flag and the counter; the following tick passes the
  configured mode request through again.

Measured latency from the last accepted frame to the safe state is therefore
strictly more than 100 ms and at most 105 ms. This tick ordering is the shipped
behaviour and must be preserved; the mainboard timeout is independent of
`robot.toml` `command_timeout_ms`, which bounds Pico and mission freshness.

Invalid frames do not reset the counter.

## Test vectors

### Checksum

| start | steer | speed | enable | checksum (LE wire bytes) |
|---|---|---|---|---|
| `0xABCD` | 100 | -100 | 1 | `0x5434` (`34 54`) |
| `0xABCD` | -1000 | 1000 | 0 | `0x543D` (`3D 54`) |
| `0xABCD` | 0 | 0 | `0xFE` | `0xAB33` (`33 AB`) |

The third row catches a byte-wise or high-half-folded implementation: `enable`
contributes only to the low byte of the checksum.

### Framing

| old_pos | pos | Verdict |
|---|---|---|
| 0 | 9 | accept |
| 10 | 19 | accept |
| 55 | 0 | accept (wrapped: 64 - 55 + 0 = 9) |
| 60 | 5 | accept (wrapped: 64 - 60 + 5 = 9) |
| 0 | 8 | drop |
| 0 | 10 | drop |
| 0 | 18 | drop |
| 5 | 5 | ignore |

### Timeout

| Ticks since valid frame | Flag |
|---|---|
| 0 | clear |
| 19 | clear |
| 20 | clear |
| 21 | set |
| 22.. | set, counter stays 20 |
| first tick after a valid frame | clear, counter 0 |

### Recovery

| Event | Expected |
|---|---|
| Line error | DMA restarted, first idle not parsed |
| First 9-byte frame after restart | accepted, flag cleared |
| Frame with wrong checksum while flagged | flag stays set |
| Two frames in one idle window | both dropped |

## Acceptance

Host tests cover every row above on a pure state machine with a simulated DMA
write position and tick. No HAL type appears in the tested type. The firmware
layer supplies position deltas, tick calls and the error/restart event.
