# Input stage and fixed-point maths — behavioural specification

Scope: the integer helpers, the input-type detection, the raw-to-command map and
the two filters used by the main loop, in the shipped `VARIANT_USART` build.
Control-loop order and motor enable are in `control.md`; flash storage is in
`eeprom-flash.md`.

All arithmetic is integer. Where C relies on implementation-defined behaviour,
this file states the value the shipped GCC build produces.

## Integer helpers

- `clamp(x, low, high)`: `high` if `x > high`, `low` if `x < low`, else `x`.
- `abs(x)`: two's-complement absolute value; `abs(i16::MIN)` stays
  `i16::MIN` after assignment back to a 16-bit cell.
- `map(x, in_min, in_max, out_min, out_max)`:

  ```text
  ((x - in_min) * (out_max - out_min)) / (in_max - in_min) + out_min
  ```

  The division is C integer division: it truncates toward zero, so `-7 / 2` is
  `-3`, not `-4`. The inputs used by the shipped configuration keep the product
  inside `i32`.

## Input type detection

`check_input_type(min, mid, max)` classifies a configured axis using a fixed
threshold of 200 (the ADC path uses 400; this build has no ADC input):

| Condition | Result |
|---|---|
| `min/200 == max/200`, or `mid/200 == max/200`, or `min > max`, or `mid > max` | 0, input disabled |
| otherwise, `min/200 == mid/200` | 1, normal potentiometer |
| otherwise | 2, mid-resting potentiometer |

Division and comparison are on `i16` values with truncation toward zero. A
configured type of 3 means "auto": the type is detected at boot with this
function. A configured type of 0, 1 or 2 is used as is.

## Shipped configuration

| Parameter | Value |
|---|---|
| axis type in config | 3 (auto) |
| axis minimum / middle / maximum | -1000 / 0 / 1000 |
| axis deadband | 0 |
| output range | -1000..1000 |
| filter coefficient | 65535 |
| rate limit | 32767 |
| speed coefficient | 16384 |

Auto-detection classifies both axes as type 2. With these numbers the
raw-to-command map is the identity clamped to -1000..1000: every integer in the
range maps to itself, out-of-range values saturate, and zero stays zero.

The boot code may replace the limits with values stored in flash: see
`eeprom-flash.md`. The deadband always comes from the configuration.

## Raw to command

`calc_input_cmd(input, out_min, out_max)` writes `input.cmd`:

| Type | Condition | Command |
|---|---|---|
| 0 | — | 0 |
| 1 | — | `clamp(map(raw, min, max, 0, out_max), 0, out_max)` |
| 2 | `mid - dband < raw < mid + dband` | 0 |
| 2 | `raw > mid` | `clamp(map(raw, mid + dband, max, 0, out_max), 0, out_max)` |
| 2 | otherwise | `clamp(map(raw, mid - dband, min, 0, out_min), out_min, 0)` |

Both comparisons use strict inequality, so `raw == mid` takes the negative
branch; with the shipped limits that still yields 0. A non-zero deadband
therefore has an open interval: exactly `mid - dband` and `mid + dband` are
mapped, not zeroed.

`raw` is the accepted command field from the link (`steer` for one axis,
`speed` for the other); the link does not clamp, this stage does.

## Rate limiter

`rate_limiter_16(u, rate, y)` keeps a 16-bit fixed-point state with four
fractional bits:

```text
step = (u << 4) - y            (computed in 16 bits, wrapping)
step = clamp(step, -rate, rate)
y = y + step                   (16-bit wrapping)
```

`rate` is 0..32767. The shipped value 32767 is larger than any step the ±1000
range can produce, so the limiter is effectively disabled. The arithmetic is
still reproduced exactly, including the 16-bit wrap of an out-of-range `u`.

## Low-pass filter

`filter_low_pass_32(u, coef, y)` keeps a 32-bit state with sixteen fractional
bits:

```text
tmp = ((u << 4) - (y >> 12)) * coef >> 4   (64-bit intermediate, arithmetic shift)
tmp = clamp(tmp, -2^31, 2^31 - 1)
y   = tmp + y                              (32-bit wrapping)
```

`coef` is 0..65535 and represents `coef / 65536`. The shipped value 65535 is
almost 1.0: the steady state is `y == u << 16`, and one call from zero reaches
`u << 16` minus a small residual (`100` for `u = 100`). The main loop converts
the state back with `y >> 16`.

## Average speed

`calc_avg_speed(left_rpm, right_rpm, speed_coefficient)` produces the average
measured speed and its absolute value:

```text
avg  = left_rpm
avg -= right_rpm             (16-bit wrapping)
avg /= 2                     (truncation toward zero)
if speed_coefficient & 0x10000 != 0: avg = -avg
abs  = abs(avg)              (16-bit)
```

`speed_coefficient` is tested as an integer. The fixdt(0,16,14) range never
sets bit 16, so the flip is unreachable in a valid configuration; the rule is
still reproduced for parity with the source.

Both motors are enabled in the shipped build and neither direction is
inverted. The sign rule exists so a negative speed coefficient flips the
average; the shipped coefficient 16384 has bit 16 clear, so no flip.

The subtraction assumes the two motors report opposite signs when the wheels
roll the same way; it is not a cross-check of direction.

## Order in the main loop

Each pass: read the link outputs, map both axes with `calc_input_cmd`, then rate
limit and filter both commands, then convert the fixed-point states back to
integers with an arithmetic shift by 16 (`state >> 16`). Motor commands are
taken from the filtered values.

## Acceptance

Host tests cover:

- `map` truncation on negative operands and the identity case for the shipped
  range;
- `check_input_type` on the configured limits and on each guard;
- `calc_input_cmd` for types 0, 1 and 2, with and without a deadband, including
  the open-interval edges and saturation;
- the rate limiter's maximum step, sign and 16-bit wrap;
- the filter's one-step response for coefficients 0, 65535 and 32768, and the
  clamp at the `i32` bounds;
- average speed for same-sign and opposite-sign inputs, odd sums, and the
  coefficient sign bit.
