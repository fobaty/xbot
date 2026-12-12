//! Integer helpers and the two loop filters.
//!
//! Contract: `docs/specs/foc/fixmath-input.md`. All functions reproduce C
//! integer arithmetic, including truncation toward zero and fixed-width
//! wrapping; the only deliberate difference is that no call can panic on a
//! valid input.

/// Clamp a 32-bit value.
#[must_use]
pub const fn clamp_i32(x: i32, low: i32, high: i32) -> i32 {
    if x > high {
        high
    } else if x < low {
        low
    } else {
        x
    }
}

/// Clamp a 16-bit value.
#[must_use]
pub const fn clamp_i16(x: i16, low: i16, high: i16) -> i16 {
    if x > high {
        high
    } else if x < low {
        low
    } else {
        x
    }
}

/// Two's-complement absolute value; `i16::MIN` maps to itself.
#[must_use]
pub const fn abs_i16(x: i16) -> i16 {
    x.wrapping_abs()
}

/// Linear map with C integer division (truncating toward zero).
///
/// The caller guarantees `in_max != in_min`.
#[must_use]
pub const fn map(x: i32, in_min: i32, in_max: i32, out_min: i32, out_max: i32) -> i32 {
    (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min
}

/// One step of a 16-bit rate limiter with four fractional bits.
///
/// The state advances by at most `rate` per call. The intermediate step is
/// truncated to 16 bits before clamping, matching the C assignment to a
/// 16-bit local.
pub fn rate_limiter_16(u: i16, rate: i16, y: &mut i16) {
    let step = ((i32::from(u) << 4) - i32::from(*y)) as i16;
    let step = if step > rate {
        rate
    } else {
        let lower = rate.wrapping_neg();
        if step < lower {
            lower
        } else {
            step
        }
    };
    *y = y.wrapping_add(step);
}

/// One step of a 32-bit low-pass filter with sixteen fractional bits.
///
/// `coef` is `coef / 65536`. The intermediate product is 64-bit; the clamped
/// state update wraps in 32 bits, like the C original.
pub fn filter_low_pass_32(u: i32, coef: u16, y: &mut i32) {
    let difference = (i64::from(u) << 4) - (i64::from(*y) >> 12);
    let step = (difference * i64::from(coef)) >> 4;
    let step = step.clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32;
    *y = y.wrapping_add(step);
}
