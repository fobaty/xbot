//! Input description and command mapping from `xbot-fork/Src/util.c`.
//!
//! `InputStruct` mirrors the C struct field for field, including `typDef`
//! (the configured type) versus `typ` (the auto-detected type). The mapping
//! keeps the C `MAP`/`CLAMP` arithmetic, so deadband, truncation and clamping
//! produce the same integers as the reference firmware.

use crate::config;
use crate::fixmath::{clamp_i32, map_i32};

/// `TYPE` field of `PRI_INPUT*`/`AUX_INPUT*` in `config.h`.
pub const TYPE_DISABLED: u8 = 0;
pub const TYPE_NORMAL_POT: u8 = 1;
pub const TYPE_MID_RESTING_POT: u8 = 2;
pub const TYPE_AUTO_DETECT: u8 = 3;

/// `checkInputType` threshold. `CONTROL_ADC` is not defined in the active
/// `VARIANT_USART` build, so the C code uses 200, not 400.
pub const INPUT_TYPE_THRESHOLD: i16 = 200;

/// `InputStruct` from `util.h`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InputStruct {
    /// Raw input.
    pub raw: i16,
    /// Command after [`calc_input_cmd`].
    pub cmd: i16,
    /// Detected type: 0 disabled, 1 normal pot, 2 mid-resting pot.
    pub typ: u8,
    /// Configured type from `config.h`; 3 means auto-detect.
    pub typ_def: u8,
    pub min: i16,
    pub mid: i16,
    pub max: i16,
    pub dband: i16,
}

impl InputStruct {
    /// Initializer matching the C global `{0, 0, 0, PRI_INPUT1}`: raw, cmd and
    /// the detected type start at zero.
    pub const fn from_config(typ_def: u8, min: i16, mid: i16, max: i16, dband: i16) -> Self {
        Self {
            raw: 0,
            cmd: 0,
            typ: 0,
            typ_def,
            min,
            mid,
            max,
            dband,
        }
    }
}

/// `PRI_INPUT1` / `PRI_INPUT2` from `VARIANT_USART`: auto-detect, full range,
/// no deadband.
pub const PRI_INPUT1: InputStruct = InputStruct::from_config(TYPE_AUTO_DETECT, -1000, 0, 1000, 0);
pub const PRI_INPUT2: InputStruct = InputStruct::from_config(TYPE_AUTO_DETECT, -1000, 0, 1000, 0);

/// `INPUT_MIN` / `INPUT_MAX`, set by `Input_Lim_Init`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InputLimits {
    pub min: i16,
    pub max: i16,
}

/// `Input_Lim_Init` from `util.c`.
///
/// Field weakening widens the input range to `FIELD_WEAK_HI`; otherwise the
/// range is the fixed `[-1000, 1000]`.
pub fn input_limits(field_weak_enabled: bool, field_weak_hi: i16) -> InputLimits {
    if field_weak_enabled {
        InputLimits {
            min: (-1000i16).min(field_weak_hi.wrapping_neg()),
            max: 1000i16.max(field_weak_hi),
        }
    } else {
        InputLimits {
            min: -1000,
            max: 1000,
        }
    }
}

/// The C globals `input1[INPUTS_NR]`, `input2[INPUTS_NR]`, `inIdx`,
/// `inIdx_prev` and `inputEnable`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InputState {
    pub input1: [InputStruct; config::INPUTS_NR],
    pub input2: [InputStruct; config::INPUTS_NR],
    pub in_idx: u8,
    pub in_idx_prev: u8,
    pub enable: bool,
}

impl InputState {
    /// Matches the C initializers `{0, 0, 0, PRI_INPUT1}` and
    /// `{0, 0, 0, PRI_INPUT2}`.
    pub const fn new() -> Self {
        Self {
            input1: [PRI_INPUT1; config::INPUTS_NR],
            input2: [PRI_INPUT2; config::INPUTS_NR],
            in_idx: 0,
            in_idx_prev: 0,
            enable: false,
        }
    }

    /// The `config.h` branch of `Input_Init`: auto-detect resolves `typDef == 3`
    /// with [`check_input_type`], any other configured type is copied as is.
    pub fn detect_types(&mut self) {
        for input in self.input1.iter_mut().chain(self.input2.iter_mut()) {
            input.typ = if input.typ_def == TYPE_AUTO_DETECT {
                check_input_type(input.min, input.mid, input.max)
            } else {
                input.typ_def
            };
        }
    }
}

impl Default for InputState {
    fn default() -> Self {
        Self::new()
    }
}

/// `calcAvgSpeed` from `util.c`.
///
/// Both motors are enabled and neither direction is inverted in this build, so
/// the C body reduces to `(left - right) / 2`, a sign flip when
/// `SPEED_COEFFICIENT` has bit 16 set (never for a 16-bit value), and `abs`.
/// Returns `(speedAvg, speedAvgAbs)`.
pub fn calc_avg_speed(left_n_mot: i16, right_n_mot: i16) -> (i16, i16) {
    // The C code assigns after each `+=`/`-=`, so the sum is truncated to
    // int16 before the division.
    let mut speed_avg = left_n_mot.wrapping_sub(right_n_mot) / 2;

    // `SPEED_COEFFICIENT & (1 << 16)` can never be true for a 16-bit
    // coefficient; kept because the C code contains it.
    if u32::from(config::SPEED_COEFFICIENT) & (1 << 16) != 0 {
        speed_avg = speed_avg.wrapping_neg();
    }

    (speed_avg, speed_avg.wrapping_abs())
}

/// `checkInputType(int16_t min, int16_t mid, int16_t max)`.
///
/// The `CONTROL_ADC`-only protection beep is not part of this build, so the
/// function is pure. Return value matches the C `int`: 0 disabled, 1 normal
/// pot, 2 mid-resting pot.
pub fn check_input_type(min: i16, mid: i16, max: i16) -> u8 {
    let threshold = i32::from(INPUT_TYPE_THRESHOLD);
    let min_q = i32::from(min) / threshold;
    let mid_q = i32::from(mid) / threshold;
    let max_q = i32::from(max) / threshold;

    if min_q == max_q || mid_q == max_q || min > max || mid > max {
        TYPE_DISABLED
    } else if min_q == mid_q {
        TYPE_NORMAL_POT
    } else {
        TYPE_MID_RESTING_POT
    }
}

/// `calcInputCmd(InputStruct *in, int16_t out_min, int16_t out_max)`.
///
/// Normal pot: maps `[min, max]` to `[0, out_max]`.
/// Mid-resting pot: zero inside the deadband, positive above the middle and
/// negative below it, each mapped to its half-range.
/// Any other type (including auto-detect before it has run) yields zero.
pub fn calc_input_cmd(input: &mut InputStruct, out_min: i16, out_max: i16) {
    match input.typ {
        TYPE_NORMAL_POT => {
            let mapped = map_i32(
                i32::from(input.raw),
                i32::from(input.min),
                i32::from(input.max),
                0,
                i32::from(out_max),
            );
            input.cmd = clamp_i32(mapped, 0, i32::from(out_max)) as i16;
        }
        TYPE_MID_RESTING_POT => {
            // The C comparisons promote to int, so compute the deadband edges
            // in i32 to avoid i16 overflow.
            let low_edge = i32::from(input.mid) - i32::from(input.dband);
            let high_edge = i32::from(input.mid) + i32::from(input.dband);
            let raw = i32::from(input.raw);

            if raw > low_edge && raw < high_edge {
                input.cmd = 0;
            } else if raw > i32::from(input.mid) {
                let mapped = map_i32(raw, high_edge, i32::from(input.max), 0, i32::from(out_max));
                input.cmd = clamp_i32(mapped, 0, i32::from(out_max)) as i16;
            } else {
                let mapped = map_i32(raw, low_edge, i32::from(input.min), 0, i32::from(out_min));
                input.cmd = clamp_i32(mapped, i32::from(out_min), 0) as i16;
            }
        }
        _ => input.cmd = 0,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Golden values from the C oracle (`cc -fwrapv`), same case order.
    #[test]
    fn check_input_type_matches_c_oracle() {
        let cases: [(i16, i16, i16, u8); 8] = [
            (0, 0, 4095, 1),
            (0, 2048, 4095, 2),
            (200, 200, 4095, 1),
            (-1000, 0, 1000, 2),
            (-1000, 1000, 1000, 0),
            (1000, 0, 500, 0),
            (0, 0, 100, 0),
            (-150, 0, 150, 0),
        ];

        for (min, mid, max, expected) in cases {
            assert_eq!(check_input_type(min, mid, max), expected);
        }
    }

    #[test]
    fn normal_pot_matches_c_oracle() {
        let cases: [(i16, i16); 4] = [(500, 500), (1500, 1000), (-500, 0), (1000, 1000)];

        for (raw, expected) in cases {
            let mut input = InputStruct::from_config(TYPE_NORMAL_POT, 0, 0, 1000, 0);
            input.typ = TYPE_NORMAL_POT;
            input.raw = raw;
            calc_input_cmd(&mut input, -1000, 1000);
            assert_eq!(input.cmd, expected);
        }
    }

    #[test]
    fn mid_resting_pot_matches_c_oracle() {
        let cases: [(i16, i16); 5] = [(0, 0), (50, 0), (500, 444), (-500, -444), (-1000, -1000)];

        for (raw, expected) in cases {
            let mut input = InputStruct::from_config(TYPE_MID_RESTING_POT, -1000, 0, 1000, 100);
            input.typ = TYPE_MID_RESTING_POT;
            input.raw = raw;
            calc_input_cmd(&mut input, -1000, 1000);
            assert_eq!(input.cmd, expected, "raw {raw}");
        }
    }

    #[test]
    fn disabled_and_auto_types_command_zero() {
        for typ in [TYPE_DISABLED, TYPE_AUTO_DETECT] {
            let mut input = InputStruct::from_config(typ, -1000, 0, 1000, 0);
            input.typ = typ;
            input.raw = 700;
            calc_input_cmd(&mut input, -1000, 1000);
            assert_eq!(input.cmd, 0);
        }
    }

    #[test]
    fn command_is_clamped_to_the_output_range() {
        let mut input = InputStruct::from_config(TYPE_NORMAL_POT, 0, 0, 1000, 0);
        input.typ = TYPE_NORMAL_POT;

        input.raw = 3000;
        calc_input_cmd(&mut input, -1000, 1000);
        assert_eq!(input.cmd, 1000);

        input.raw = -3000;
        calc_input_cmd(&mut input, -1000, 1000);
        assert_eq!(input.cmd, 0);
    }

    #[test]
    fn zero_span_input_maps_to_zero_like_arm_sdiv() {
        // in_max == in_min would divide by zero; Cortex-M3 SDIV yields 0, so
        // MAP returns out_min and the clamp keeps the command in range.
        let mut input = InputStruct::from_config(TYPE_NORMAL_POT, 500, 500, 500, 0);
        input.typ = TYPE_NORMAL_POT;
        input.raw = 900;
        calc_input_cmd(&mut input, -1000, 1000);
        assert_eq!(input.cmd, 0);
    }

    #[test]
    fn pri_inputs_match_config_h() {
        for input in [PRI_INPUT1, PRI_INPUT2] {
            assert_eq!(input.typ_def, TYPE_AUTO_DETECT);
            assert_eq!(input.typ, TYPE_DISABLED);
            assert_eq!(
                (input.min, input.mid, input.max, input.dband),
                (-1000, 0, 1000, 0)
            );
            assert_eq!((input.raw, input.cmd), (0, 0));
        }
    }

    #[test]
    fn input_limits_match_input_lim_init() {
        assert_eq!(
            input_limits(false, 0),
            InputLimits {
                min: -1000,
                max: 1000
            }
        );
        // FIELD_WEAK_HI below 1000 does not narrow the range.
        assert_eq!(
            input_limits(false, 1200),
            InputLimits {
                min: -1000,
                max: 1000
            }
        );
        assert_eq!(
            input_limits(true, 1200),
            InputLimits {
                min: -1200,
                max: 1200
            }
        );
        assert_eq!(
            input_limits(true, 750),
            InputLimits {
                min: -1000,
                max: 1000
            }
        );
    }

    #[test]
    fn detect_types_resolves_auto_inputs() {
        let mut state = InputState::new();
        state.detect_types();
        // PRI_INPUT1/2 are (3, -1000, 0, 1000, 0): min and mid are far apart,
        // so checkInputType reports a mid-resting pot.
        assert_eq!(state.input1[0].typ, TYPE_MID_RESTING_POT);
        assert_eq!(state.input2[0].typ, TYPE_MID_RESTING_POT);
    }

    #[test]
    fn input_state_starts_like_the_c_globals() {
        let state = InputState::new();
        assert_eq!(state.in_idx, 0);
        assert_eq!(state.in_idx_prev, 0);
        assert!(!state.enable);
        assert_eq!(state.input1, [PRI_INPUT1]);
        assert_eq!(state.input2, [PRI_INPUT2]);
    }

    #[test]
    fn average_speed_matches_c_oracle() {
        let cases: [(i16, i16, i16, i16); 6] = [
            (100, 0, 50, 50),
            (0, 100, -50, 50),
            (100, 1, 49, 49),
            (-101, 0, -50, 50),
            (i16::MIN, 0, -16384, 16384),
            (i16::MAX, i16::MIN, 0, 0),
        ];

        for (left, right, expected_avg, expected_abs) in cases {
            assert_eq!(
                calc_avg_speed(left, right),
                (expected_avg, expected_abs),
                "left {left}, right {right}"
            );
        }
    }
}
