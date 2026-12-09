//! Fixed-point primitives translated 1:1 from `xbot-fork/Src/util.c`.
//!
//! The C firmware runs on a Cortex-M3 without an FPU, so every controller
//! quantity is fixed point. These helpers keep the exact C integer semantics:
//! 32-bit `int` promotion, truncating division, arithmetic right shifts, and
//! the explicit saturation the C code performs with `CLAMP`. Operations that
//! the C code lets overflow a signed temporary use wrapping arithmetic here so
//! the two's-complement result is identical on every build profile.
//!
//! The golden values in the tests were produced by compiling the C functions
//! verbatim with `cc -fwrapv` and printing their outputs.

/// `CLAMP(x, low, high)` from `defines.h`.
pub const fn clamp_i32(x: i32, low: i32, high: i32) -> i32 {
    if x > high {
        high
    } else if x < low {
        low
    } else {
        x
    }
}

/// `CLAMP` for the 16-bit quantities the C code stores in `int16_t`.
pub const fn clamp_i16(x: i16, low: i16, high: i16) -> i16 {
    if x > high {
        high
    } else if x < low {
        low
    } else {
        x
    }
}

/// Cortex-M3 `SDIV` returns 0 when the divisor is zero, and the C code never
/// guards against it. `INT_MIN / -1` likewise saturates to `INT_MIN`.
pub const fn arm_div_i32(a: i32, b: i32) -> i32 {
    if b == 0 {
        0
    } else if a == i32::MIN && b == -1 {
        i32::MIN
    } else {
        a / b
    }
}

/// `MAP(x, in_min, in_max, out_min, out_max)` from `defines.h`.
///
/// The C macro evaluates the numerator as a 32-bit `int`, so the wrapping
/// multiply keeps the same bits if a caller ever passes an out-of-range input.
pub const fn map_i32(x: i32, in_min: i32, in_max: i32, out_min: i32, out_max: i32) -> i32 {
    let numerator = x
        .wrapping_sub(in_min)
        .wrapping_mul(out_max.wrapping_sub(out_min));
    arm_div_i32(numerator, in_max.wrapping_sub(in_min)).wrapping_add(out_min)
}

/// `filtLowPass32(int32_t u, uint16_t coef, int32_t *y)`.
///
/// ```c
/// tmp = ((int64_t)((u << 4) - (*y >> 12)) * coef) >> 4;
/// tmp = CLAMP(tmp, -2147483648LL, 2147483647LL);
/// *y  = (int32_t)tmp + (*y);
/// ```
///
/// `u << 4` and the subtraction are performed in 32-bit `int` before the cast
/// to `int64_t`, so they wrap; the multiplication and shift are 64-bit.
pub fn filt_low_pass32(u: i32, coef: u16, y: &mut i32) {
    let diff = u.wrapping_shl(4).wrapping_sub(*y >> 12);
    let tmp = (i64::from(diff) * i64::from(coef)) >> 4;
    let tmp = tmp.clamp(i64::from(i32::MIN), i64::from(i32::MAX));
    *y = (tmp as i32).wrapping_add(*y);
}

/// `rateLimiter16(int16_t u, int16_t rate, int16_t *y)`.
///
/// `(u << 4) - *y` is computed in `int` and then truncated back to `int16_t`
/// by the C assignment, so the truncation is reproduced explicitly.
pub fn rate_limiter16(u: i16, rate: i16, y: &mut i16) {
    let q0 = (i32::from(u) << 4).wrapping_sub(i32::from(*y)) as i16;

    let q0 = if q0 > rate {
        rate
    } else {
        // `q1 = -rate` overflows for `rate == i16::MIN`; the C assignment
        // truncates the promoted `int` back to `int16_t`.
        let q1 = rate.wrapping_neg();
        if q0 < q1 {
            q1
        } else {
            q0
        }
    };

    *y = q0.wrapping_add(*y);
}

/// `mixerFcn(int16_t rtu_speed, int16_t rtu_steer, ...)` from `util.c`.
///
/// Returns `(speedR, speedL)`. The coefficients are `fixdt(0,16,14)`; the C
/// code casts them to `int16_t` first, which is what `as i16` reproduces.
pub fn mixer_fcn(
    rtu_speed: i16,
    rtu_steer: i16,
    speed_coefficient: u16,
    steer_coefficient: u16,
    input_min: i16,
    input_max: i16,
) -> (i16, i16) {
    let prod_speed = ((i32::from(rtu_speed) * i32::from(speed_coefficient as i16)) >> 14) as i16;
    let prod_steer = ((i32::from(rtu_steer) * i32::from(steer_coefficient as i16)) >> 14) as i16;

    let tmp_r = clamp_i32(
        i32::from(prod_speed).wrapping_sub(i32::from(prod_steer)),
        -32768,
        32767,
    );
    let tmp_l = clamp_i32(
        i32::from(prod_speed).wrapping_add(i32::from(prod_steer)),
        -32768,
        32767,
    );

    let speed_r = clamp_i16((tmp_r >> 4) as i16, input_min, input_max);
    let speed_l = clamp_i16((tmp_l >> 4) as i16, input_min, input_max);
    (speed_r, speed_l)
}

#[cfg(test)]
mod tests {
    // These tests pin the port to the C oracle, so constant assertions are
    // intentional where they appear.
    #![allow(clippy::assertions_on_constants)]

    use super::*;

    #[test]
    fn clamp_matches_c() {
        assert_eq!(clamp_i32(5, 0, 10), 5);
        assert_eq!(clamp_i32(-5, 0, 10), 0);
        assert_eq!(clamp_i32(15, 0, 10), 10);
        assert_eq!(clamp_i16(-5, -3, 3), -3);
    }

    #[test]
    fn map_matches_c_truncating_division() {
        // 7/2 = 3.5 truncates toward zero in both C and Rust.
        assert_eq!(map_i32(7, 0, 2, 0, 10), 35);
        assert_eq!(map_i32(-7, 0, 2, 0, 10), -35);
        // Division by zero is 0 on Cortex-M3 SDIV, so MAP returns out_min.
        assert_eq!(map_i32(100, 5, 5, -1000, 1000), -1000);
    }

    #[test]
    fn low_pass_matches_c_oracle() {
        let cases: [(i32, i32, u16, i32); 8] = [
            (0, 0, 65535, 0),
            (1000, 0, 6553, 6_553_000),
            (-1000, 0, 6553, -6_553_000),
            (4095, 100_000, 6553, 26_924_705),
            (1000, -100_000, 6553, 6_463_239),
            (32767, i32::MAX, 65535, 2_147_422_207),
            (-32768, i32::MIN + 1, 1, i32::MIN + 1),
            (134_217_727, 0, 65535, i32::MAX),
        ];

        for (index, (u, mut y, coef, expected)) in cases.into_iter().enumerate() {
            filt_low_pass32(u, coef, &mut y);
            assert_eq!(y, expected, "case {index}: filtLowPass32({u}, {coef})");
        }
    }

    #[test]
    fn low_pass_saturates_instead_of_wrapping() {
        // The 64-bit product is clamped to i32 before it is added back, so a
        // large step with the strongest coefficient lands exactly on i32::MAX
        // instead of wrapping.
        let mut y = 0;
        filt_low_pass32(i32::MAX >> 4, u16::MAX, &mut y);
        assert_eq!(y, i32::MAX);
    }

    #[test]
    fn rate_limiter_matches_c_oracle() {
        let cases: [(i16, i16, i16, i16); 8] = [
            (100, 0, 480, 480),
            (-100, 0, 480, -480),
            (100, 0, 32767, 1600),
            (0, 1000, 32767, 0),
            (0, -1000, 32767, 0),
            (2000, 1000, 0, 1000),
            (-2000, 32767, 0, 32767),
            (5, 0, 32767, 80),
        ];

        for (u, mut y, rate, expected) in cases {
            rate_limiter16(u, rate, &mut y);
            assert_eq!(y, expected);
        }
    }

    #[test]
    fn rate_limiter_truncates_like_int16_assignment() {
        // (u << 4) - y = 32767 * 16 = 524272, truncated to int16_t is -16.
        let mut y = 0;
        rate_limiter16(32767, 32767, &mut y);
        assert_eq!(y, -16);
    }

    #[test]
    fn mixer_matches_c_oracle() {
        let cases: [(i16, i16, i16, i16); 10] = [
            (0, 0, 0, 0),
            (1000, 0, 62, 62),
            (0, 1000, -32, 31),
            (500, 500, 15, 46),
            (-1000, 1000, -94, -32),
            (2047, -2047, 191, 63),
            (-2048, 2048, -192, -64),
            (1234, -567, 94, 59),
            (32767, -32768, 1000, 1000),
            (-32768, 32767, -1000, -1000),
        ];

        for (speed, steer, right, left) in cases {
            assert_eq!(
                mixer_fcn(speed, steer, 16384, 8192, -1000, 1000),
                (right, left)
            );
        }
    }

    #[test]
    fn mixer_clamps_to_input_limits() {
        // Full-scale speed and steer saturate both wheels at the input limits.
        let (right, left) = mixer_fcn(32767, -32768, 16384, 8192, -1000, 1000);
        assert_eq!((right, left), (1000, 1000));
        let (right, left) = mixer_fcn(-32768, 32767, 16384, 8192, -1000, 1000);
        assert_eq!((right, left), (-1000, -1000));
    }
}
