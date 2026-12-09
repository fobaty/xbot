//! Index and division helpers emitted by the Simulink Coder runtime.
//!
//! Source of truth: the helper prologue of `xbot-fork/Src/BLDC_controller.c`
//! (`plook_u8s16_evencka`, `plook_u8u16_evencka`, `div_nde_s32_floor`).
//!
//! The C helpers rely on 32-bit `int` promotion, unsigned wrapping in the
//! `uint16_T` prelookup, and Cortex-M3 `SDIV` semantics for the floor division.

/// Cortex-M3 `SDIV`: division by zero yields `0`, and `INT_MIN / -1` yields
/// `INT_MIN` (the hardware result, no trap).
#[inline]
pub const fn arm_div_i32(a: i32, b: i32) -> i32 {
    if b == 0 {
        0
    } else if a == i32::MIN && b == -1 {
        i32::MIN
    } else {
        a / b
    }
}

/// Remainder matching [`arm_div_i32`]. `INT_MIN % -1` is zero.
#[inline]
pub const fn arm_rem_i32(a: i32, b: i32) -> i32 {
    if b == 0 || (a == i32::MIN && b == -1) {
        0
    } else {
        a % b
    }
}

/// `plook_u8s16_evencka(int16_T u, int16_T bp0, uint16_T bpSpace,
/// uint32_T maxIndex)`.
///
/// Evenly spaced breakpoint index with clipping. `u - bp0` is computed in
/// `int` and truncated to `uint16_T` before the unsigned division.
pub fn plook_u8s16_evencka(u: i16, bp0: i16, bp_space: u16, max_index: u32) -> u8 {
    if u <= bp0 {
        0
    } else {
        let fbp_index = u32::from(u.wrapping_sub(bp0) as u16) / u32::from(bp_space);
        let index = if fbp_index < max_index {
            fbp_index
        } else {
            max_index
        };
        index as u8
    }
}

/// `plook_u8u16_evencka(uint16_T u, uint16_T bp0, uint16_T bpSpace,
/// uint32_T maxIndex)`.
///
/// `(uint32_T)u - bp0` wraps in 32 bits before the `uint16_T` truncation.
pub fn plook_u8u16_evencka(u: u16, bp0: u16, bp_space: u16, max_index: u32) -> u8 {
    if u <= bp0 {
        0
    } else {
        let diff = u32::from(u).wrapping_sub(u32::from(bp0)) as u16;
        let fbp_index = u32::from(diff) / u32::from(bp_space);
        let index = if fbp_index < max_index {
            fbp_index
        } else {
            max_index
        };
        index as u8
    }
}

/// `div_nde_s32_floor(int32_T numerator, int32_T denominator)`.
///
/// Truncating division corrected to floor: the `-1` is added when the operands
/// have different signs and the truncating remainder is non-zero.
pub fn div_nde_s32_floor(numerator: i32, denominator: i32) -> i32 {
    let different_signs = (numerator < 0) != (denominator < 0);
    let adjust: i32 = if different_signs && arm_rem_i32(numerator, denominator) != 0 {
        -1
    } else {
        0
    };
    adjust.wrapping_add(arm_div_i32(numerator, denominator))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn s16_prelookup_clips_and_divides() {
        // Evenly spaced table of 181 points over [0, 23040], step 128.
        assert_eq!(plook_u8s16_evencka(0, 0, 128, 180), 0);
        assert_eq!(plook_u8s16_evencka(-5, 0, 128, 180), 0);
        assert_eq!(plook_u8s16_evencka(127, 0, 128, 180), 0);
        assert_eq!(plook_u8s16_evencka(128, 0, 128, 180), 1);
        assert_eq!(plook_u8s16_evencka(23039, 0, 128, 180), 179);
        assert_eq!(plook_u8s16_evencka(23040, 0, 128, 180), 180);
        assert_eq!(plook_u8s16_evencka(i16::MAX, 0, 128, 180), 180);
    }

    #[test]
    fn u16_prelookup_matches_c_wrapping_subtraction() {
        assert_eq!(plook_u8u16_evencka(0, 0, 1311, 49), 0);
        assert_eq!(plook_u8u16_evencka(1310, 0, 1311, 49), 0);
        assert_eq!(plook_u8u16_evencka(1311, 0, 1311, 49), 1);
        assert_eq!(plook_u8u16_evencka(65535, 0, 1311, 49), 49);
    }

    #[test]
    fn floor_division_matches_c() {
        assert_eq!(div_nde_s32_floor(0, 5760), 0);
        assert_eq!(div_nde_s32_floor(5759, 5760), 0);
        assert_eq!(div_nde_s32_floor(5760, 5760), 1);
        assert_eq!(div_nde_s32_floor(-1, 5760), -1);
        assert_eq!(div_nde_s32_floor(-5760, 5760), -1);
        assert_eq!(div_nde_s32_floor(-5761, 5760), -2);
        assert_eq!(div_nde_s32_floor(100, 23040), 0);
        assert_eq!(div_nde_s32_floor(-100, 23040), -1);
    }
}
