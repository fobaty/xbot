//! Numeric configuration for the active C build.
//!
//! Mirrors `xbot-fork/Inc/config.h` for the only build this port targets:
//! `VARIANT_USART`, `BOARD_VARIANT 0`, `FOC_CTRL`, `SPD_MODE`. Names keep the
//! C spelling so a reviewer can diff this file against `config.h` line by
//! line. The tests pin the values, including the ones `config.h` computes from
//! other macros, so a drift is caught on the host.
//!
//! `robot.toml` stays the robot-level source of truth for the numbers that
//! `config.h` mirrors (`motor_current_limit_a`, `wheel_speed_limit_rpm`).

// ############################### DO-NOT-TOUCH SETTINGS ###############################
pub const PWM_FREQ: u32 = 16_000;
pub const DEAD_TIME: u16 = 48;
pub const DELAY_IN_MAIN_LOOP: u32 = 5;
pub const TIMEOUT: u16 = 20;
pub const A2BIT_CONV: i16 = 50;

pub const ADC_CONV_TIME_1C5: u32 = 14;
pub const ADC_CONV_TIME_7C5: u32 = 20;
pub const ADC_CONV_TIME_13C5: u32 = 26;
pub const ADC_CONV_TIME_28C5: u32 = 41;
pub const ADC_CONV_TIME_41C5: u32 = 54;
pub const ADC_CONV_TIME_55C5: u32 = 68;
pub const ADC_CONV_TIME_71C5: u32 = 84;
pub const ADC_CONV_TIME_239C5: u32 = 252;

pub const ADC_CONV_CLOCK_CYCLES: u32 = ADC_CONV_TIME_7C5;
pub const ADC_CLOCK_DIV: u32 = 4;
pub const ADC_TOTAL_CONV_TIME: u32 = ADC_CLOCK_DIV * ADC_CONV_CLOCK_CYCLES;

// ############################### BOARD VARIANT ###############################
pub const BOARD_VARIANT: u8 = 0;

// ############################### BATTERY ###############################
pub const BAT_FILT_COEF: u16 = 655;
pub const BAT_CALIB_REAL_VOLTAGE: i32 = 3970;
pub const BAT_CALIB_ADC: i32 = 1492;
pub const BAT_CELLS: i32 = 10;
pub const BAT_LVL2_ENABLE: bool = false;
pub const BAT_LVL1_ENABLE: bool = true;
pub const BAT_DEAD_ENABLE: bool = true;
pub const BAT_BLINK_INTERVAL: u16 = 80;

pub const BAT_LVL5: i32 = 390 * BAT_CELLS * BAT_CALIB_ADC / BAT_CALIB_REAL_VOLTAGE;
pub const BAT_LVL4: i32 = 380 * BAT_CELLS * BAT_CALIB_ADC / BAT_CALIB_REAL_VOLTAGE;
pub const BAT_LVL3: i32 = 370 * BAT_CELLS * BAT_CALIB_ADC / BAT_CALIB_REAL_VOLTAGE;
pub const BAT_LVL2: i32 = 360 * BAT_CELLS * BAT_CALIB_ADC / BAT_CALIB_REAL_VOLTAGE;
pub const BAT_LVL1: i32 = 350 * BAT_CELLS * BAT_CALIB_ADC / BAT_CALIB_REAL_VOLTAGE;
pub const BAT_DEAD: i32 = 337 * BAT_CELLS * BAT_CALIB_ADC / BAT_CALIB_REAL_VOLTAGE;

// ############################### TEMPERATURE ###############################
pub const TEMP_FILT_COEF: u16 = 655;
pub const TEMP_CAL_LOW_ADC: i32 = 1655;
pub const TEMP_CAL_LOW_DEG_C: i32 = 358;
pub const TEMP_CAL_HIGH_ADC: i32 = 1588;
pub const TEMP_CAL_HIGH_DEG_C: i32 = 489;
pub const TEMP_WARNING_ENABLE: bool = false;
pub const TEMP_WARNING: i32 = 600;
pub const TEMP_POWEROFF_ENABLE: bool = false;
pub const TEMP_POWEROFF: i32 = 650;

// ############################### MOTOR CONTROL ###############################
pub const COM_CTRL: u8 = 0;
pub const SIN_CTRL: u8 = 1;
pub const FOC_CTRL: u8 = 2;

pub const OPEN_MODE: u8 = 0;
pub const VLT_MODE: u8 = 1;
pub const SPD_MODE: u8 = 2;
pub const TRQ_MODE: u8 = 3;

pub const MOTOR_LEFT_ENA: bool = true;
pub const MOTOR_RIGHT_ENA: bool = true;

pub const CTRL_TYP_SEL: u8 = FOC_CTRL;
pub const CTRL_MOD_REQ: u8 = SPD_MODE;
pub const DIAG_ENA: bool = true;

pub const I_MOT_MAX: i16 = 10;
pub const I_DC_MAX: i16 = 12;
pub const N_MOT_MAX: i16 = 400;

pub const FIELD_WEAK_ENA: bool = false;
pub const FIELD_WEAK_MAX: i16 = 5;
pub const PHASE_ADV_MAX: i16 = 25;
pub const FIELD_WEAK_HI: i16 = 1000;
pub const FIELD_WEAK_LO: i16 = 750;

// ############################## DEFAULT SETTINGS ############################
pub const INACTIVITY_TIMEOUT: u16 = 8;
pub const BEEPS_BACKWARD: bool = false;
pub const ADC_MARGIN: i16 = 100;
pub const ADC_PROTECT_TIMEOUT: u16 = 100;
pub const ADC_PROTECT_THRESH: i16 = 200;
pub const AUTO_CALIBRATION_ENA: bool = true;

pub const DEFAULT_RATE: i16 = 32767;
pub const DEFAULT_FILTER: u16 = 65535;
pub const DEFAULT_SPEED_COEFFICIENT: u16 = 16384;
pub const DEFAULT_STEER_COEFFICIENT: u16 = 8192;

// ############################ VARIANT_USART SETTINGS ############################
/// Priority 0 means "use this input first"; the value is stored but the active
/// build has a single input path.
pub const CONTROL_SERIAL_USART2: u8 = 0;
pub const FEEDBACK_SERIAL_USART2: bool = true;
pub const FLASH_WRITE_KEY: u16 = 0x1002;
pub const TANK_STEERING: bool = true;

/// `INPUTS_NR`: 2 only when both primary and auxiliary inputs are defined.
/// `AUX_INPUT*` is not defined without `DUAL_INPUTS`, so this build has one.
pub const INPUTS_NR: usize = 1;

// ########################### UART SETTINGS ############################
pub const SERIAL_START_FRAME: u16 = 0xABCD;
pub const SERIAL_BUFFER_SIZE: usize = 64;
/// 20 main-loop ticks of 5 ms; the mainboard timeout is fixed and independent
/// of `robot.toml` `command_timeout_ms`.
pub const SERIAL_TIMEOUT: u16 = 20;
pub const USART2_BAUD: u32 = 230_400;

// ############################### APPLY DEFAULT SETTINGS ###############################
pub const RATE: i16 = DEFAULT_RATE;
pub const FILTER: u16 = DEFAULT_FILTER;
pub const SPEED_COEFFICIENT: u16 = DEFAULT_SPEED_COEFFICIENT;
pub const STEER_COEFFICIENT: u16 = DEFAULT_STEER_COEFFICIENT;

#[cfg(test)]
mod tests {
    // These tests pin compile-time constants to the C source on purpose.
    #![allow(clippy::assertions_on_constants)]

    use super::*;

    #[test]
    fn timing_matches_config_h() {
        assert_eq!(PWM_FREQ, 16_000);
        assert_eq!(DEAD_TIME, 48);
        assert_eq!(DELAY_IN_MAIN_LOOP, 5);
        assert_eq!(TIMEOUT, 20);
        assert_eq!(A2BIT_CONV, 50);
    }

    #[test]
    fn adc_clock_plan_matches_config_h() {
        assert_eq!(ADC_CONV_CLOCK_CYCLES, 20);
        assert_eq!(ADC_CLOCK_DIV, 4);
        assert_eq!(ADC_TOTAL_CONV_TIME, 80);
    }

    #[test]
    fn battery_levels_match_the_c_expressions() {
        assert_eq!(BAT_LVL5, 1465);
        assert_eq!(BAT_LVL4, 1428);
        assert_eq!(BAT_LVL3, 1390);
        assert_eq!(BAT_LVL2, 1352);
        assert_eq!(BAT_LVL1, 1315);
        assert_eq!(BAT_DEAD, 1266);
    }

    #[test]
    fn motor_limits_match_robot_toml() {
        assert_eq!(I_MOT_MAX, 10);
        assert_eq!(N_MOT_MAX, 400);
        // The upstream controller requires I_DC_MAX = I_MOT_MAX + 2.
        assert_eq!(I_DC_MAX, I_MOT_MAX + 2);
    }

    #[test]
    fn control_selection_matches_config_h() {
        assert_eq!(CTRL_TYP_SEL, FOC_CTRL);
        assert_eq!(CTRL_MOD_REQ, SPD_MODE);
        assert!(MOTOR_LEFT_ENA && MOTOR_RIGHT_ENA);
        assert!(DIAG_ENA);
        assert!(!FIELD_WEAK_ENA);
    }

    #[test]
    fn variant_usart_inputs_match_config_h() {
        assert_eq!(CONTROL_SERIAL_USART2, 0);
        assert!(FEEDBACK_SERIAL_USART2);
        assert_eq!(INPUTS_NR, 1);
        assert!(TANK_STEERING);
    }

    #[test]
    fn serial_settings_match_config_h() {
        assert_eq!(SERIAL_START_FRAME, 0xABCD);
        assert_eq!(SERIAL_BUFFER_SIZE, 64);
        assert_eq!(SERIAL_TIMEOUT, 20);
        assert_eq!(USART2_BAUD, 230_400);
        assert_eq!(FLASH_WRITE_KEY, 0x1002);
    }

    #[test]
    fn defaults_are_applied() {
        assert_eq!(RATE, DEFAULT_RATE);
        assert_eq!(FILTER, DEFAULT_FILTER);
        assert_eq!(SPEED_COEFFICIENT, DEFAULT_SPEED_COEFFICIENT);
        assert_eq!(STEER_COEFFICIENT, DEFAULT_STEER_COEFFICIENT);
        assert_eq!(SPEED_COEFFICIENT, 16384);
        assert_eq!(STEER_COEFFICIENT, 8192);
    }
}
