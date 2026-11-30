# Wire protocols — single source of truth

This file owns every byte on every wire. Link rates, timeouts and control
limits are configuration values in `robot.toml`; pin assignments live in
`docs/wiring.md`. A change to a frozen byte layout must be reviewed here.

## Links

| Link | Physical layer | Frame contract | Status |
|---|---|---|---|
| Pico ↔ STM32F103 | Left cable, USART2, 3.3 V | 9-byte command, 30-byte hall feedback, XOR checksum, no sequence | 230400 from pinned firmware; bench check pending |
| Radio TX ↔ XR1 → Pico | ExpressLRS 2.4 GHz, CRSF on Pico UART1 | CRSF frames, type `0x16` RC channels | Confirm after binding |
| Pico ↔ RPi mission | PIO UART, 8N1, one shared ground | COBS-framed header + payload, CRC-16/CCITT-FALSE | Frozen except field semantics |
| USB console | CDC-ACM | Text line protocol, debug only | Frozen |
| SWD / defmt RTT | Probe | Vendor protocol | Not owned here |

All multi-byte integers are little-endian.

## Pico ↔ STM32F103

Both frames start with `0xABCD` little-endian and use a `u16` little-endian XOR
checksum over all preceding bytes. There is no sequence field. The layout is
frozen from the packed `SerialCommand` and `SerialFeedback` structs in
`firmware/stm32f103/xbot-fork/Inc/util.h`; the position fields are assigned as
`i32` and included in the checksum on both USART2 and USART3 feedback paths.
Physical verification with a logic analyser is still on the bench checklist.

Command, 9 bytes (`SerialCommand` in `Inc/util.h`):

| Offset | Size | Field |
|---|---|---|
| 0 | 2 | start, `0xABCD` |
| 2 | 2 | steer, `i16`, -1000..1000 |
| 4 | 2 | speed, `i16`, -1000..1000 |
| 6 | 1 | enable, `u8`; motors enable only when this is 1 and both inputs are near centre |
| 7 | 2 | XOR checksum over bytes 0..6 |

Feedback, 30 bytes (`SerialFeedback` in `Inc/util.h`), sent every 10 ms:

| Offset | Size | Field |
|---|---|---|
| 0 | 2 | start, `0xABCD` |
| 2 | 2 | cmd1, `i16` |
| 4 | 2 | cmd2, `i16` |
| 6 | 2 | speedR_meas, `i16`, rpm |
| 8 | 2 | speedL_meas, `i16`, rpm |
| 10 | 4 | posR, `i32` hall ticks |
| 14 | 4 | posL, `i32` hall ticks |
| 18 | 2 | currentR, `i16`, A * 100 |
| 20 | 2 | currentL, `i16`, A * 100 |
| 22 | 2 | batVoltage, `i16`, V * 100 |
| 24 | 2 | boardTemp, `i16`, degrees C |
| 26 | 1 | statusCode, `u8` |
| 27 | 1 | isCharging, `u8` |
| 28 | 2 | XOR checksum over bytes 0..27 |

The mainboard zeroes torque after `command_timeout_ms` (`robot.toml`, 100 ms,
implemented as 20 x 5 ms main-loop ticks) without a valid frame. That timeout
is independent of the Pico watchdog. The XOR primitive is implemented and
tested in `xbot-core`; frame encoders for this link belong in the Pico `fw/`
layer and are not implemented yet. Golden vectors from the real mainboard are
still required before the link is trusted.

## Radio: CRSF

Frame layout:

| Offset | Field | Value |
|---|---|---|
| 0 | Sync | `0xC8` |
| 1 | Length | `1 + payload_len` |
| 2 | Type | `0x16` for RC channels |
| 3.. | Payload | `payload_len` bytes |
| last | CRC-8 | Over type and payload bytes |

CRC-8 uses polynomial `0xD5`, initial value `0x00`, no final xor. Golden vector:
CRC-8 of ASCII `123456789` is `0xBC`.

RC channels payload is 22 bytes holding 16 channels of 11 bits each, packed
least-significant-bit first. Channel endpoints follow the CRSF standard and
must be confirmed after binding. Channel assignment:

| Channel | Function | Status |
|---|---|---|
| CH1 | Steering | Confirm after binding |
| CH2 | Throttle | Confirm after binding |
| CH3 | Arm (up = armed) | Confirm after binding |
| CH4 | Mode | Confirm after binding |
| CH5 | Rate limit | Confirm after binding |
| CH6–CH8 | Spare / telemetry | Confirm after binding |

A CRC failure or a `command_timeout_ms` (`robot.toml`) gap zeroes setpoints and
keeps balancing. Failsafe is configured on the transmitter.

## Mission computer: COBS frame

Payload before COBS framing, all little-endian:

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | version (`u8`) |
| 1 | 1 | type (`u8`) |
| 2 | 1 | flags (`u8`) |
| 3 | 2 | seq (`u16`) |
| 5 | 4 | timestamp_us (`u32`) |
| 9 | 0..=53 | payload |
| 9 + payload_len | 2 | CRC-16/CCITT-FALSE over bytes `0..9+payload_len` |

Frame length before COBS is at most 64 bytes. COBS uses a `0x00` delimiter;
the decoder rejects a delimiter inside the encoded block. CRC-16 uses
polynomial `0x1021`, initial value `0xFFFF`, no reflection, no final xor.
Golden vector: CRC-16 of ASCII `123456789` is `0x29B1`.

Message types:

| Type | Name | Payload |
|---|---|---|
| `0x01` | SETPOINT | Normalised throttle/steer values |
| `0x02` | TELEMETRY | State, tilt, speed, voltage, fault counters |
| `0x03` | PING | Empty |

Validation order is mandatory and must not be reordered: length → version →
CRC → sequence → age → range. A frame older than the mission authority window
(`robot.toml`) is rejected. `NaN` and infinity are rejected before any value is
applied. Rejected frames are counted, not logged per frame.

Golden vector (version 1, SETPOINT, flags 0, seq 1, timestamp 0, empty payload):

```
header: 01 01 00 01 00 00 00 00 00
crc16:  22 f1
frame:  01 01 00 01 00 00 00 00 00 22 f1
cobs:   03 01 01 02 01 01 01 01 01 03 22 f1 00
```

## USB console text protocol

Debug only, never part of the control path. One command per line, ASCII,
newline terminated.

| Command | Effect |
|---|---|
| `PING` | Reply `PONG` |
| `STATUS` | Report state, fault count and link health |
| `TELEM ON` / `TELEM OFF` | Enable or disable telemetry lines |
| `SET <throttle> <steer>` | Setpoints only, explicit operator flag required |

`ARM` is not a command. Any attempt to arm over USB is rejected and counted.

## Command arbitration

Latest value only; commands are never queued and stale setpoints are never
replayed. Order of precedence:

1. Radio disarmed → zero torque, no balancing.
2. Fresh valid mission frame within the authority window → mission setpoints,
   clamped by the Pico.
3. Radio stick deflection above the deadband (`robot.toml`) → radio for
   `radio_reassert_ms` (`robot.toml`) after the last deflection.
4. Valid USB debug command → setpoints only, explicit flag, no arming.
5. Radio link up → radio.
6. Neither link → zero setpoints, keep balancing.

Only the radio can arm. Tilt cutoff and charger interlock override every
source.
