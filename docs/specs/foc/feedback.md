# USART2 feedback frame — behavioural specification

Scope: the 30-byte feedback frame transmitted on USART2 in the shipped
`VARIANT_USART` build, and its content. The byte layout is owned by
[`docs/protocol.md`](../../protocol.md); this file pins the values and the
transmit path.

## Producer

The frame is refreshed on every second main-loop pass (10 ms at the 5 ms loop
delay) from a single static buffer. Fields are rewritten in place each time, so
the buffer contents are complete before the checksum is computed.

## Field values

| Offset | Field | Value |
|---|---|---|
| 0 | start | constant `0xABCD` |
| 2 | cmd1 | left setpoint: `input1` command after mapping, `i16` |
| 4 | cmd2 | right setpoint: `input2` command after mapping, `i16` |
| 6 | speedR_meas | right controller measured speed, rpm, `i16` |
| 8 | speedL_meas | left controller measured speed, rpm, `i16` |
| 10 | posR | right controller odometry, wheel position ticks, `i32` |
| 14 | posL | left controller odometry, wheel position ticks, `i32` |
| 18 | currentR | **left** controller DC-link current ×100 A, `i16` |
| 20 | currentL | **right** controller DC-link current ×100 A, `i16` |
| 22 | batVoltage | calibrated battery voltage ×100 V, `i16` |
| 24 | boardTemp | board temperature in tenths of °C, `i16` |
| 26 | statusCode | error code, `u8` |
| 27 | isCharging | 1 while the charger pin reads active, `u8` |
| 28 | checksum | `u16` |

Two asymmetries are intentional and must be preserved:

- The current fields are crossed relative to their names: `currentR` carries the
  left controller's DC current and `currentL` the right one. This is the shipped
  wire behaviour; changing it requires recording the change in
  `docs/protocol.md`.
- The position fields are stored as `i32` but carry only a 16-bit value,
  sign-extended: the main loop reads the 32-bit odometry counters through a
  16-bit declaration, so the frame reports the low half sign-extended. The
  counter itself stays 32-bit. A consumer therefore sees a range of
  -32768..32767 that wraps at the 16-bit boundary. Reproducing this exactly is
  required for parity; widening the range is a separate, recorded decision.

`cmd1`/`cmd2` are the post-mapping commands, so they already include the input
deadband and limits, not the raw `steer`/`speed` wire values.

`isCharging` is active-low at the pin: 1 means charging.

## Status codes

| Value | Meaning |
|---|---|
| 0 | no error |
| 1 | battery empty, poweroff |
| 2 | mainboard over-temperature, poweroff |
| 3 | left rotor feedback error |
| 4 | right rotor feedback error |
| 5 | inactivity, poweroff |

The code is recomputed every loop by the same error chain that drives the beep
pattern. A rotor feedback error disables the motors and holds the code until a loop in
which no error condition fires, at which point the code returns to 0. The
battery, temperature and inactivity branches power the board off and do not
return.

## Checksum

Wrapping 16-bit XOR of the field values in this order:

```text
start ^ cmd1 ^ cmd2 ^ speedR_meas ^ speedL_meas
      ^ posR ^ posL ^ batVoltage ^ boardTemp
      ^ statusCode ^ isCharging ^ currentR ^ currentL
```

`posR` and `posL` participate at full 32-bit width; the accumulator is truncated
to 16 bits for the wire field. Because the positions are sign-extended 16-bit
values, only their low halves affect the result. `cmdLed` (present in the USART3
variant) is not part of this frame and is not XORed.

The checksum is recomputed immediately before each transmit, not when the field
values change.

## Transmit path

- Triggered on every even main-loop counter value, i.e. every 10 ms.
- Transmission is non-blocking (DMA) and may not overlap itself. A new frame is
  started only when the transmit state reports ready.
- If the state does not become ready within 10 ms of the last successful start,
  the transmit is aborted and the timestamp is reset. This recovers from a HAL
  state that would otherwise wedge the link until a power cycle.
- The transmit path never waits or polls inside the control loop.

## Test vectors

Frame with cmd1 = 100, cmd2 = -100, speedR = 200, speedL = -200,
posR = 0x00001234, posL = 0xFFFFEDCC, currentR = -250, currentL = 350,
batVoltage = 2400, boardTemp = 275, statusCode = 0, isCharging = 1:

```text
CD AB 64 00 9C FF C8 00 38 FF 34 12 00 00 CC ED FF FF
06 FF 5E 01 60 09 13 01 00 01 17 A2
```

Checksum `0xA217`, stored little-endian as `17 A2`.

## Acceptance

Host tests construct the frame from typed values and compare the complete byte
image, the checksum for each field toggled individually, the crossed current
mapping, the position sign-extension rule, and the 10 ms cadence state machine
with a simulated ready/busy transmit.
