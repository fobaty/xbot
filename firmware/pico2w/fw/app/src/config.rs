//! Compile-time view of `robot.toml`.

#![allow(dead_code)]

//!
//! `build.rs` generates the constants below; nothing here owns a numeric
//! literal. `robot.toml` remains the single source of truth.

use xbot_core::config::{
    ControlConfig, HoldConfig, IndicatorConfig, LimitConfig, LinkConfig, RampConfig, RobotConfig,
    TimingConfig, TofConfig, VoltageConfig,
};
use xbot_core::error::CoreError;
use xbot_core::tof::GateConfig;
use xbot_fw_codec::radio::ChannelMap;

include!(concat!(env!("OUT_DIR"), "/robot_config.rs"));

/// Assembles and validates the core configuration from generated constants.
pub fn robot_config() -> Result<RobotConfig, CoreError> {
    let config = RobotConfig {
        timing: TimingConfig {
            balance_period_ms: BALANCE_PERIOD_MS,
            imu_period_ms: IMU_PERIOD_MS,
            angle_period_ms: ANGLE_PERIOD_MS,
            command_timeout_ms: COMMAND_TIMEOUT_MS,
            mission_authority_window_ms: MISSION_AUTHORITY_WINDOW_MS,
            radio_reassert_ms: RADIO_REASSERT_MS,
            console_telemetry_period_ms: CONSOLE_TELEMETRY_PERIOD_MS,
            console_arm_timeout_ms: CONSOLE_ARM_TIMEOUT_MS,
        },
        voltage: VoltageConfig {
            warn_v: VOLTAGE_WARN_V,
            derate_v: VOLTAGE_DERATE_V,
            stop_v: VOLTAGE_STOP_V,
            full_v: VOLTAGE_FULL_V,
        },
        limits: LimitConfig {
            tilt_limit_deg: TILT_LIMIT_DEG,
            tilt_cutoff_min_deg: TILT_CUTOFF_MIN_DEG,
            tilt_cutoff_max_deg: TILT_CUTOFF_MAX_DEG,
            wheel_speed_limit_rpm: WHEEL_SPEED_LIMIT_RPM,
            motor_current_limit_a: MOTOR_CURRENT_LIMIT_A,
            radio_deadband_fraction: RADIO_DEADBAND_FRACTION,
            regen_soc_limit_percent: REGEN_SOC_LIMIT_PERCENT,
        },
        control: ControlConfig {
            speed_limit: BALANCE_SPEED_LIMIT,
            arm_settle_ms: BALANCE_SETTLE_MS,
            pitch_trim_deg: PITCH_TRIM_DEG,
            arm_still_rate_deg_s: ARM_STILL_RATE_DEG_S,
            arm_tilt_limit_deg: ARM_TILT_LIMIT_DEG,
            hold: HoldConfig {
                command_deadband: HOLD_COMMAND_DEADBAND,
                settle_ms: HOLD_SETTLE_MS,
                window_ms: HOLD_WINDOW_MS,
                min_samples: HOLD_MIN_SAMPLES,
                speed_deadband_rpm: HOLD_SPEED_DEADBAND_RPM,
                gain_deg_per_rpm_s: HOLD_GAIN_DEG_PER_RPM_S,
                max_step_deg: HOLD_MAX_STEP_DEG,
                limit_deg: HOLD_LIMIT_DEG,
            },
            ramp: RampConfig {
                throttle_per_s: SETPOINT_RAMP_THROTTLE_PER_S,
                steer_per_s: SETPOINT_RAMP_STEER_PER_S,
            },
        },
        links: LinkConfig {
            radio_baud: RADIO_BAUD,
            mission_baud: MISSION_BAUD,
            imu_i2c_hz: IMU_I2C_HZ,
            tof_i2c_hz: TOF_I2C_HZ,
        },
        tof: TofConfig {
            enabled: TOF_ENABLED,
            range_hz: TOF_RANGE_HZ,
            flip_180: TOF_FLIP_180,
            gate: GateConfig {
                stop_mm: TOF_STOP_MM,
                clear_mm: TOF_CLEAR_MM,
                min_valid_mm: TOF_MIN_VALID_MM,
                max_valid_mm: TOF_MAX_VALID_MM,
                release_hold_ms: TOF_RELEASE_HOLD_MS,
                stale_ms: TOF_STALE_MS,
                zone_mask: TOF_ZONE_MASK,
            },
        },
        indicator: IndicatorConfig {
            enabled: INDICATOR_ENABLED,
            motion_rpm: INDICATOR_MOTION_RPM,
            blink_period_ms: INDICATOR_BLINK_PERIOD_MS,
            brightness: INDICATOR_BRIGHTNESS,
        },
        wheel_radius_m: WHEEL_RADIUS_M,
    };
    config.validate()?;
    // A duplicated, out-of-range or unreachable channel map is a configuration
    // defect: refuse to boot instead of running with a radio path that can
    // never decode an intent.
    channel_map().validate()?;
    Ok(config)
}

/// Gains are absent in `robot.toml` until measured on the bench; the firmware
/// must then refuse arming instead of inventing a controller.
pub fn gains_present() -> bool {
    BALANCE_CONFIG.is_some()
}

/// True when `robot.toml` records a home pitch. A runtime capture can make
/// arming possible even when this is false; the value is only the boot default.
pub fn home_trim_configured() -> bool {
    PITCH_TRIM_DEG.is_some()
}

/// CRSF telemetry period back to the transmitter, from `robot.toml`.
pub const fn radio_telemetry_period_ms() -> u32 {
    RADIO_TELEMETRY_PERIOD_MS
}

/// Radio endpoints and channel indices come only from `robot.toml` and the
/// validated codec.
pub fn channel_map() -> ChannelMap {
    ChannelMap {
        steer_channel: RADIO_STEER_CHANNEL,
        throttle_channel: RADIO_THROTTLE_CHANNEL,
        arm_channel: RADIO_ARM_CHANNEL,
        center: RADIO_CENTER,
        half_span: RADIO_HALF_SPAN,
        arm_threshold: RADIO_ARM_THRESHOLD,
        arm_stick_window: RADIO_ARM_STICK_WINDOW,
        deadband: RADIO_DEADBAND_FRACTION,
    }
}
