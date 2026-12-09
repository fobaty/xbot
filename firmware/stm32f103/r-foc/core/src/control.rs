//! Pure arithmetic from the `main.c` control loop.
//!
//! The blocking, hardware-touching parts of the loop live in `fw/src/control.rs`.
//! Everything here is deterministic integer maths translated from
//! `xbot-fork/Src/main.c` and the interactive helpers in `Src/util.c`
//! (`updateCurSpdLim`, `adcCalibLim`), including the C integer promotions and
//! Cortex-M3 division semantics.

use crate::config;
use crate::fixmath::{arm_div_i32, clamp_i16, clamp_i32, filt_low_pass32, rate_limiter16};

/// `ABS(a)` from `defines.h` on a 16-bit value. C integer promotion widens the
/// argument to `int`, so `ABS(-32768)` is `32768`, not `-32768`.
#[inline]
pub fn abs_c(x: i16) -> i32 {
    i32::from(x).wrapping_abs()
}

/// `board_temp_deg_c` from `main.c`.
pub fn board_temperature(board_temp_adc_filt: i16) -> i16 {
    let span = config::TEMP_CAL_HIGH_DEG_C.wrapping_sub(config::TEMP_CAL_LOW_DEG_C);
    let offset = i32::from(board_temp_adc_filt).wrapping_sub(config::TEMP_CAL_LOW_ADC);
    let divisor = config::TEMP_CAL_HIGH_ADC.wrapping_sub(config::TEMP_CAL_LOW_ADC);
    arm_div_i32(span.wrapping_mul(offset), divisor).wrapping_add(config::TEMP_CAL_LOW_DEG_C) as i16
}

/// `batVoltageCalib = batVoltage * BAT_CALIB_REAL_VOLTAGE / BAT_CALIB_ADC`.
pub fn calibrated_battery_voltage(bat_voltage: i16) -> i16 {
    let numerator = i32::from(bat_voltage).wrapping_mul(config::BAT_CALIB_REAL_VOLTAGE);
    arm_div_i32(numerator, config::BAT_CALIB_ADC) as i16
}

/// `left_dc_curr`, `right_dc_curr` and their sum, each truncated to `int16_t`
/// like the C assignments.
pub fn dc_link_currents(left_i_dc_link: i16, right_i_dc_link: i16) -> (i16, i16, i16) {
    let left = arm_div_i32(
        i32::from(left_i_dc_link).wrapping_mul(-100),
        i32::from(config::A2BIT_CONV),
    ) as i16;
    let right = arm_div_i32(
        i32::from(right_i_dc_link).wrapping_mul(-100),
        i32::from(config::A2BIT_CONV),
    ) as i16;
    (left, right, left.wrapping_add(right))
}

/// The safety gate in front of the motor-enable edge.
pub fn motor_enable_allowed(
    enable: bool,
    left_error: u8,
    right_error: u8,
    cmd1: i16,
    cmd2: i16,
    input_enable: bool,
) -> bool {
    !enable
        && left_error == 0
        && right_error == 0
        && abs_c(cmd1) < 50
        && abs_c(cmd2) < 50
        && input_enable
}

/// The `steerFixdt`/`speedFixdt` state plus the two rate limiters.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DriveFilter {
    pub steer_rate: i16,
    pub speed_rate: i16,
    pub steer: i32,
    pub speed: i32,
}

impl DriveFilter {
    pub const fn new() -> Self {
        Self {
            steer_rate: 0,
            speed_rate: 0,
            steer: 0,
            speed: 0,
        }
    }

    /// `steerFixdt = speedFixdt = 0;` from the enable edge.
    pub fn reset(&mut self) {
        self.steer = 0;
        self.speed = 0;
    }

    /// `rateLimiter16` then `filtLowPass32` for both axes, returning the
    /// integer `(steer, speed)` commands.
    pub fn update(&mut self, cmd1: i16, cmd2: i16, rate: i16, filter: u16) -> (i16, i16) {
        rate_limiter16(cmd1, rate, &mut self.steer_rate);
        rate_limiter16(cmd2, rate, &mut self.speed_rate);
        filt_low_pass32(i32::from(self.steer_rate >> 4), filter, &mut self.steer);
        filt_low_pass32(i32::from(self.speed_rate >> 4), filter, &mut self.speed);
        ((self.steer >> 16) as i16, (self.speed >> 16) as i16)
    }
}

impl Default for DriveFilter {
    fn default() -> Self {
        Self::new()
    }
}

/// `inactivity_timeout_counter > (INACTIVITY_TIMEOUT * 60 * 1000) / (DELAY_IN_MAIN_LOOP + 1)`.
pub const fn inactivity_limit() -> u32 {
    (config::INACTIVITY_TIMEOUT as u32 * 60 * 1000) / (config::DELAY_IN_MAIN_LOOP + 1)
}

/// `(CLAMP(speedAvgAbs,10,60) - 10) << 15) / 50` from the disabled electric
/// brake block; kept so the expression is pinned even though the feature is
/// off in this build.
pub fn electric_brake_blend(speed_avg_abs: i16) -> u16 {
    let clamped = clamp_i32(i32::from(speed_avg_abs), 10, 60);
    (((clamped - 10) << 15) / 50) as u16
}

/// Min/mid/max tracker used by `adcCalibLim`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CalibrationTracker {
    pub min: i16,
    pub mid: i16,
    pub max: i16,
}

impl CalibrationTracker {
    /// C: `MIN = MAX_int16_T`, `MID = 0`, `MAX = MIN_int16_T`.
    pub const fn new() -> Self {
        Self {
            min: i16::MAX,
            mid: 0,
            max: i16::MIN,
        }
    }

    pub fn track(&mut self, sample: i16) {
        self.mid = sample;
        if sample < self.min {
            self.min = sample;
        }
        if sample > self.max {
            self.max = sample;
        }
    }
}

impl Default for CalibrationTracker {
    fn default() -> Self {
        Self::new()
    }
}

/// The accept rule in `adcCalibLim`: a detected type is kept when it matches
/// the configured type or the configured type is auto-detect (3); otherwise
/// the input is disabled.
pub fn accepted_calibration_type(detected: u8, typ_def: u8) -> u8 {
    if detected == typ_def || typ_def == crate::input::TYPE_AUTO_DETECT {
        detected
    } else {
        crate::input::TYPE_DISABLED
    }
}

/// The `cur_factor` / `spd_factor` expression from `updateCurSpdLim`.
///
/// `clamp((value_fixdt - (min << 16)) / (max - min), low, 65535)`.
pub fn limit_factor(value_fixdt: i32, min: i16, max: i16, low: i32) -> u16 {
    let numerator = value_fixdt.wrapping_sub(i32::from(min) << 16);
    let divisor = i32::from(max) - i32::from(min);
    clamp_i32(arm_div_i32(numerator, divisor), low, 65_535) as u16
}

/// `rtP.i_max = (I_MOT_MAX * A2BIT_CONV * cur_factor) >> 12`.
pub fn current_limit(cur_factor: u16) -> i16 {
    let product = i32::from(config::I_MOT_MAX)
        .wrapping_mul(i32::from(config::A2BIT_CONV))
        .wrapping_mul(i32::from(cur_factor));
    (product >> 12) as i16
}

/// `rtP.n_max = (N_MOT_MAX * spd_factor) >> 12`.
pub fn speed_limit(spd_factor: u16) -> i16 {
    let product = i32::from(config::N_MOT_MAX).wrapping_mul(i32::from(spd_factor));
    (product >> 12) as i16
}

/// Clamp a drive command the way the C `CLAMP` inside the mixer would; used by
/// the tank-steering path only for the safety check, so it stays explicit.
pub fn clamp_command(cmd: i16, limits: crate::input::InputLimits) -> i16 {
    clamp_i16(cmd, limits.min, limits.max)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn board_temperature_matches_c_expression() {
        // (489-358) * (filt-1655) / (1588-1655) + 358
        let cases: [(i16, i16); 5] = [
            (1655, 358),
            (1588, 489),
            (1620, 426),
            (1700, 271),
            (0, 3593),
        ];
        for (filt, expected) in cases {
            assert_eq!(board_temperature(filt), expected, "filt {filt}");
        }
    }

    #[test]
    fn battery_calibration_matches_c_expression() {
        let cases: [(i16, i16); 4] = [(1503, 3999), (1492, 3970), (0, 0), (1000, 2660)];
        for (bat, expected) in cases {
            assert_eq!(calibrated_battery_voltage(bat), expected, "bat {bat}");
        }
    }

    #[test]
    fn dc_currents_match_c_expression() {
        let cases: [(i16, i16, (i16, i16, i16)); 4] = [
            (0, 0, (0, 0, 0)),
            (50, -50, (-100, 100, 0)),
            (600, 600, (-1200, -1200, -2400)),
            (-100, 25, (200, -50, 150)),
        ];
        for (left, right, expected) in cases {
            assert_eq!(dc_link_currents(left, right), expected);
        }
    }

    #[test]
    fn enable_gate_requires_centred_inputs_and_no_motor_error() {
        assert!(motor_enable_allowed(false, 0, 0, 0, 0, true));
        assert!(!motor_enable_allowed(true, 0, 0, 0, 0, true));
        assert!(!motor_enable_allowed(false, 1, 0, 0, 0, true));
        assert!(!motor_enable_allowed(false, 0, 1, 0, 0, true));
        assert!(!motor_enable_allowed(false, 0, 0, 50, 0, true));
        assert!(!motor_enable_allowed(false, 0, 0, 0, -50, true));
        assert!(motor_enable_allowed(false, 0, 0, 49, -49, true));
        assert!(!motor_enable_allowed(false, 0, 0, 0, 0, false));
        // `ABS(INT16_MIN)` is 32768 after C integer promotion; the motor must
        // stay disabled.
        assert_eq!(abs_c(i16::MIN), 32_768);
        assert!(!motor_enable_allowed(false, 0, 0, i16::MIN, 0, true));
    }

    #[test]
    fn drive_filter_is_transparent_at_full_rate_and_full_filter() {
        let mut filter = DriveFilter::new();
        // RATE = 32767 moves the rate limiter straight to the target. The
        // low-pass coefficient is 65535, not 65536, so the first output is
        // 999 and reaches 1000 on the next update, exactly as the C oracle
        // shows.
        assert_eq!(
            filter.update(500, -400, config::RATE, config::FILTER),
            (499, -400)
        );
        assert_eq!(
            filter.update(500, -400, config::RATE, config::FILTER),
            (500, -400)
        );
    }

    #[test]
    fn drive_filter_trajectory_matches_c_oracle() {
        let mut filter = DriveFilter::new();
        let mut outputs = [(0i16, 0i16); 4];
        for slot in outputs.iter_mut() {
            *slot = filter.update(1000, -1000, config::RATE, 655);
        }
        assert_eq!(outputs, [(9, -10), (19, -20), (29, -30), (39, -40)]);
    }

    #[test]
    fn calibration_tracker_starts_at_the_c_extremes() {
        let mut tracker = CalibrationTracker::new();
        assert_eq!(
            (tracker.min, tracker.mid, tracker.max),
            (i16::MAX, 0, i16::MIN)
        );
        tracker.track(-100);
        tracker.track(400);
        tracker.track(0);
        assert_eq!((tracker.min, tracker.mid, tracker.max), (-100, 0, 400));
    }

    #[test]
    fn calibration_accept_rule_matches_adc_calib_lim() {
        assert_eq!(accepted_calibration_type(2, 2), 2);
        assert_eq!(accepted_calibration_type(2, 3), 2);
        assert_eq!(accepted_calibration_type(2, 1), 0);
        assert_eq!(accepted_calibration_type(0, 0), 0);
    }

    #[test]
    fn limit_factor_matches_c_expression() {
        // input1_fixdt = raw << 16, range [-1000, 1000].
        assert_eq!(limit_factor(1000 << 16, -1000, 1000, 6553), 65535);
        assert_eq!(limit_factor(-1000 << 16, -1000, 1000, 6553), 6553);
        assert_eq!(limit_factor(0, -1000, 1000, 6553), 32768);
        // Zero span divides by zero; Cortex-M3 SDIV yields zero, then clamps.
        assert_eq!(limit_factor(0, 500, 500, 3276), 3276);
    }

    #[test]
    fn current_and_speed_limits_match_c_expressions() {
        assert_eq!(current_limit(65535), 7999);
        assert_eq!(current_limit(6553), 799);
        assert_eq!(speed_limit(65535), 6399);
        assert_eq!(speed_limit(3276), 319);
    }

    #[test]
    fn inactivity_limit_matches_main_c() {
        assert_eq!(inactivity_limit(), 80_000);
    }

    #[test]
    fn electric_brake_blend_matches_main_c() {
        assert_eq!(electric_brake_blend(0), 0);
        assert_eq!(electric_brake_blend(10), 0);
        assert_eq!(electric_brake_blend(35), 16_384);
        assert_eq!(electric_brake_blend(60), 32_768);
        assert_eq!(electric_brake_blend(200), 32_768);
    }
}
