//! Host tests for the input stage and fixed-point maths.

use xbot_foc_core::config::{
    input_limits, AXIS_DEADBAND, AXIS_MAX, AXIS_MID, AXIS_MIN, FILTER_COEFFICIENT, INPUT_MAX,
    INPUT_MIN, RATE_LIMIT, SPEED_COEFFICIENT, TYPE_AUTO, TYPE_MID_REST, TYPE_NORMAL,
};
use xbot_foc_core::fixmath::{
    abs_i16, clamp_i16, clamp_i32, filter_low_pass_32, map, rate_limiter_16,
};
use xbot_foc_core::input::{calc_avg_speed, check_input_type, Input};

fn shipped_input() -> Input {
    Input::new(TYPE_AUTO, AXIS_MIN, AXIS_MID, AXIS_MAX, AXIS_DEADBAND)
}

mod helpers {
    use super::*;

    #[test]
    fn clamp_bounds() {
        assert_eq!(clamp_i32(-5, 0, 10), 0);
        assert_eq!(clamp_i32(5, 0, 10), 5);
        assert_eq!(clamp_i32(15, 0, 10), 10);
        assert_eq!(clamp_i16(-5, 0, 10), 0);
        assert_eq!(clamp_i16(15, 0, 10), 10);
    }

    #[test]
    fn map_truncates_toward_zero() {
        assert_eq!(map(-7, 0, 2, 0, 1), -3);
        assert_eq!(map(7, 0, 2, 0, -1), -3);
        assert_eq!(map(-1, -1000, 1000, -1000, 1000), -1);
    }

    #[test]
    fn abs_keeps_i16_min() {
        assert_eq!(abs_i16(i16::MIN), i16::MIN);
        assert_eq!(abs_i16(-5), 5);
    }
}

mod types {
    use super::*;

    #[test]
    fn shipped_limits_are_mid_resting() {
        assert_eq!(
            check_input_type(AXIS_MIN, AXIS_MID, AXIS_MAX),
            TYPE_MID_REST
        );
        let mut input = shipped_input();
        input.resolve_type();
        assert_eq!(input.typ, TYPE_MID_REST);
    }

    #[test]
    fn explicit_types_are_not_detected() {
        for typ in [0u8, 1, 2] {
            let mut input = Input::new(typ, 0, 0, 0, 0);
            input.resolve_type();
            assert_eq!(input.typ, typ);
        }
    }

    #[test]
    fn detection_guards() {
        assert_eq!(check_input_type(10, 20, 50), 0, "all in one bucket");
        assert_eq!(check_input_type(100, 0, 50), 0, "min above max");
        assert_eq!(check_input_type(0, 300, 100), 0, "mid above max");
        assert_eq!(check_input_type(0, 0, 4095), TYPE_NORMAL);
        assert_eq!(check_input_type(0, 100, 1000), TYPE_NORMAL);
    }
}

mod command {
    use super::*;

    #[test]
    fn shipped_map_is_identity_and_saturates() {
        let mut input = shipped_input();
        input.resolve_type();
        for raw in -1000..=1000 {
            input.raw = raw;
            input.map_command(INPUT_MIN, INPUT_MAX);
            assert_eq!(input.cmd, raw, "raw {raw}");
        }
        for raw in [1001, 2000, i16::MAX] {
            input.raw = raw;
            input.map_command(INPUT_MIN, INPUT_MAX);
            assert_eq!(input.cmd, INPUT_MAX);
        }
        for raw in [-1001, -2000, i16::MIN] {
            input.raw = raw;
            input.map_command(INPUT_MIN, INPUT_MAX);
            assert_eq!(input.cmd, INPUT_MIN);
        }
    }

    #[test]
    fn normal_pot_is_unipolar() {
        let mut input = Input::new(TYPE_NORMAL, 0, 0, 4095, 0);
        input.raw = 4095;
        input.map_command(INPUT_MIN, INPUT_MAX);
        assert_eq!(input.cmd, 1000);
        input.raw = 2048;
        input.map_command(INPUT_MIN, INPUT_MAX);
        assert_eq!(input.cmd, 500);
        input.raw = -100;
        input.map_command(INPUT_MIN, INPUT_MAX);
        assert_eq!(input.cmd, 0);
    }

    #[test]
    fn deadband_edges_are_open() {
        let mut input = Input::new(TYPE_MID_REST, -1000, 0, 1000, 100);
        let cases = [
            (0, 0),
            (99, 0),
            (100, 0),
            (101, 1),
            (-99, 0),
            (-100, 0),
            (-101, -1),
            (1000, 1000),
            (-1000, -1000),
        ];
        for (raw, expected) in cases {
            input.raw = raw;
            input.map_command(INPUT_MIN, INPUT_MAX);
            assert_eq!(input.cmd, expected, "raw {raw}");
        }
    }

    #[test]
    fn disabled_type_outputs_zero() {
        let mut input = Input::new(0, -1000, 0, 1000, 0);
        input.raw = 500;
        input.map_command(INPUT_MIN, INPUT_MAX);
        assert_eq!(input.cmd, 0);
    }
}

mod limiter {
    use super::*;

    #[test]
    fn steps_by_at_most_rate() {
        let mut y = 0;
        rate_limiter_16(100, 10, &mut y);
        assert_eq!(y, 10);
        rate_limiter_16(100, 10, &mut y);
        assert_eq!(y, 20);
        let mut y = 0;
        rate_limiter_16(-100, 10, &mut y);
        assert_eq!(y, -10);
    }

    #[test]
    fn unthrottled_step_is_four_bits() {
        let mut y = 0;
        rate_limiter_16(1, RATE_LIMIT, &mut y);
        assert_eq!(y, 16);
    }

    #[test]
    fn odd_input_wraps_like_c() {
        let mut y = 0;
        rate_limiter_16(i16::MAX, RATE_LIMIT, &mut y);
        assert_eq!(y, -16);
    }
}

mod filter {
    use super::*;

    #[test]
    fn zero_coefficient_holds_state() {
        let mut y = 1234;
        filter_low_pass_32(100, 0, &mut y);
        assert_eq!(y, 1234);
    }

    #[test]
    fn full_coefficient_moves_almost_all_the_way() {
        let mut y = 0;
        filter_low_pass_32(100, FILTER_COEFFICIENT, &mut y);
        assert_eq!(y, 6_553_500);
        let target = 100i32 << 16;
        assert_eq!(target - y, 100);
    }

    #[test]
    fn half_coefficient_moves_halfway() {
        let mut y = 0;
        filter_low_pass_32(100, 32768, &mut y);
        assert_eq!(y, 3_276_800);
    }

    #[test]
    fn intermediate_is_clamped() {
        let mut y = 0;
        filter_low_pass_32(i32::MAX, FILTER_COEFFICIENT, &mut y);
        assert_eq!(y, i32::MAX);
    }
}

mod speed {
    use super::*;

    #[test]
    fn opposite_signs_average_the_way_forward() {
        let speed = calc_avg_speed(100, -200, u32::from(SPEED_COEFFICIENT));
        assert_eq!(speed.average, 150);
        assert_eq!(speed.absolute, 150);
        let speed = calc_avg_speed(-100, 200, u32::from(SPEED_COEFFICIENT));
        assert_eq!(speed.average, -150);
        assert_eq!(speed.absolute, 150);
    }

    #[test]
    fn division_truncates_toward_zero() {
        let speed = calc_avg_speed(101, -200, u32::from(SPEED_COEFFICIENT));
        assert_eq!(speed.average, 150);
        let speed = calc_avg_speed(-101, 200, u32::from(SPEED_COEFFICIENT));
        assert_eq!(speed.average, -150);
    }

    #[test]
    fn coefficient_bit_sixteen_flips_the_sign() {
        let speed = calc_avg_speed(100, -200, 0x1_0000);
        assert_eq!(speed.average, -150);
        assert_eq!(speed.absolute, 150);
    }

    #[test]
    fn subtraction_wraps_in_sixteen_bits() {
        let speed = calc_avg_speed(i16::MIN, i16::MAX, 0);
        assert_eq!(speed.average, 0);
        assert_eq!(speed.absolute, 0);
    }
}

mod limits {
    use super::*;

    #[test]
    fn field_weakening_extends_the_range() {
        assert_eq!(input_limits(false, 1500), (INPUT_MIN, INPUT_MAX));
        assert_eq!(input_limits(true, 1500), (-1500, 1500));
        assert_eq!(input_limits(true, 900), (INPUT_MIN, INPUT_MAX));
    }
}
