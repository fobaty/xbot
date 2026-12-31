//! Typed schema for `robot.toml`. Parsing lives in the host tools; the core
//! only validates already-decoded values.

use crate::error::CoreError;
use crate::tof::GateConfig;

fn positive(value: f32) -> Result<(), CoreError> {
    if value.is_finite() && value > 0.0 {
        Ok(())
    } else {
        Err(CoreError::InvalidConfiguration)
    }
}

fn nonnegative(value: f32) -> Result<(), CoreError> {
    if value.is_finite() && value >= 0.0 {
        Ok(())
    } else {
        Err(CoreError::InvalidConfiguration)
    }
}

/// Timing values from `robot.toml`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TimingConfig {
    pub balance_period_ms: f32,
    pub imu_period_ms: f32,
    /// Period of the angle-loop update, in milliseconds.
    ///
    /// The reference differentiates a 10 Hz fused angle. This firmware decimates
    /// its faster IMU to the same period before each balance update; running the
    /// angle loop at the IMU rate excited the 4-8 Hz chassis mode.
    pub angle_period_ms: f32,
    pub command_timeout_ms: f32,
    pub mission_authority_window_ms: f32,
    pub radio_reassert_ms: f32,
    pub console_telemetry_period_ms: f32,
    /// How long a console heartbeat keeps an armed session alive.
    pub console_arm_timeout_ms: f32,
}

/// Voltage thresholds from `robot.toml`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VoltageConfig {
    pub warn_v: f32,
    pub derate_v: f32,
    pub stop_v: f32,
    /// Pack voltage at full charge. Only the transmitter gauge uses it; the
    /// safety thresholds above stay independent.
    pub full_v: f32,
}

/// Safety and motion limits from `robot.toml`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LimitConfig {
    pub tilt_limit_deg: f32,
    pub tilt_cutoff_min_deg: f32,
    pub tilt_cutoff_max_deg: f32,
    pub wheel_speed_limit_rpm: f32,
    pub motor_current_limit_a: f32,
    pub radio_deadband_fraction: f32,
    pub regen_soc_limit_percent: f32,
}

/// Explicit zero-command HOLD thresholds from `robot.toml`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HoldConfig {
    /// Normalised throttle/steer magnitude that counts as a centred command.
    pub command_deadband: f32,
    /// Continuous centred time before the HOLD condition is entered, in ms.
    pub settle_ms: u32,
    /// Averaging window for measured wheel speed, in ms.
    pub window_ms: u32,
    /// Fresh wheel-speed samples needed to close a window.
    pub min_samples: u32,
    /// Mean wheel speed magnitude treated as quiet, in rpm.
    pub speed_deadband_rpm: f32,
    /// Gain from mean wheel speed to offset, degrees per rpm-second.
    pub gain_deg_per_rpm_s: f32,
    /// Maximum offset change from one hold window, in degrees.
    pub max_step_deg: f32,
    /// Bound on the ephemeral hold offset, in degrees.
    pub limit_deg: f32,
}

/// Post-arbitration setpoint slew limits from `robot.toml`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RampConfig {
    pub throttle_per_s: f32,
    pub steer_per_s: f32,
}

/// Balance authority and drive mapping from `robot.toml`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ControlConfig {
    /// Hard cap on the normalised wheel-speed command, so a bench run starts
    /// well below full authority.
    pub speed_limit: f32,
    /// Zero-command hold at the start of a balance session, in milliseconds.
    ///
    /// The mainboard enables its bridges only while both commanded speeds are
    /// below 50 units, so a session must begin with the wheels held at zero.
    pub arm_settle_ms: u32,
    /// Measured pitch at mechanical equilibrium, degrees.
    ///
    /// Subtracted from every IMU pitch so "home" reads zero. Absent means the
    /// equilibrium was never recorded, and arming stays refused.
    pub pitch_trim_deg: Option<f32>,
    /// Pitch rate above which arming is refused because the chassis is moving,
    /// in degrees per second.
    pub arm_still_rate_deg_s: f32,
    /// Home-relative pitch above which arming is refused, in degrees.
    pub arm_tilt_limit_deg: f32,
    /// Explicit zero-command HOLD thresholds.
    pub hold: HoldConfig,
    /// Post-arbitration setpoint ramp limits.
    pub ramp: RampConfig,
}

/// Link rates from `robot.toml`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LinkConfig {
    pub radio_baud: u32,
    pub mission_baud: u32,
    pub imu_i2c_hz: u32,
    /// Dedicated I2C0 bus for the forward ToF.
    pub tof_i2c_hz: u32,
}

/// Motion LED indication from `robot.toml`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IndicatorConfig {
    /// When false the strip is held dark but the task keeps running.
    pub enabled: bool,
    /// Measured forward wheel speed that counts as moving, in rpm.
    pub motion_rpm: f32,
    /// Full blink cycle, in milliseconds.
    pub blink_period_ms: u32,
    /// Colour scale applied to the selected colour, 0..=255.
    pub brightness: u8,
}

impl IndicatorConfig {
    /// Rejects values the indicator task cannot apply.
    pub fn validate(&self) -> Result<(), CoreError> {
        positive(self.motion_rpm)?;
        if self.blink_period_ms < 100 {
            return Err(CoreError::InvalidConfiguration);
        }
        if self.brightness == 0 {
            return Err(CoreError::InvalidConfiguration);
        }
        Ok(())
    }
}

/// Forward obstacle assist from `robot.toml`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TofConfig {
    /// When false the gate is still evaluated for telemetry but never clamps.
    pub enabled: bool,
    /// Frame rate in the 8×8 grid, 1..=15 Hz.
    pub range_hz: u8,
    /// Rotate raw 8×8 indices 180° into the canonical robot frame.
    pub flip_180: bool,
    pub gate: GateConfig,
}

impl TofConfig {
    /// Rejects a configuration the gate cannot enforce consistently.
    pub fn validate(&self) -> Result<Self, CoreError> {
        if !(1..=15).contains(&self.range_hz) {
            return Err(CoreError::InvalidConfiguration);
        }
        self.gate.validate()?;
        Ok(*self)
    }
}

/// Complete validated configuration schema.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RobotConfig {
    pub timing: TimingConfig,
    pub voltage: VoltageConfig,
    pub limits: LimitConfig,
    pub control: ControlConfig,
    pub links: LinkConfig,
    pub tof: TofConfig,
    pub indicator: IndicatorConfig,
    pub wheel_radius_m: f32,
}

impl RobotConfig {
    /// Rejects inconsistent or non-finite configuration before it is applied.
    pub fn validate(&self) -> Result<(), CoreError> {
        let timing = &self.timing;
        positive(timing.balance_period_ms)?;
        positive(timing.imu_period_ms)?;
        positive(timing.angle_period_ms)?;
        positive(timing.command_timeout_ms)?;
        positive(timing.mission_authority_window_ms)?;
        positive(timing.radio_reassert_ms)?;
        positive(timing.console_telemetry_period_ms)?;
        positive(timing.console_arm_timeout_ms)?;
        if timing.balance_period_ms >= timing.imu_period_ms {
            return Err(CoreError::InvalidConfiguration);
        }
        if timing.angle_period_ms < timing.imu_period_ms {
            return Err(CoreError::InvalidConfiguration);
        }
        if timing.command_timeout_ms <= timing.imu_period_ms
            || timing.mission_authority_window_ms <= timing.command_timeout_ms
            || timing.radio_reassert_ms <= timing.command_timeout_ms
            || timing.console_arm_timeout_ms < timing.command_timeout_ms
        {
            return Err(CoreError::InvalidConfiguration);
        }

        let voltage = &self.voltage;
        positive(voltage.warn_v)?;
        positive(voltage.derate_v)?;
        positive(voltage.stop_v)?;
        positive(voltage.full_v)?;
        if !(voltage.stop_v < voltage.derate_v && voltage.derate_v < voltage.warn_v)
            || voltage.warn_v >= voltage.full_v
        {
            return Err(CoreError::InvalidConfiguration);
        }

        let limits = &self.limits;
        positive(limits.tilt_limit_deg)?;
        positive(limits.tilt_cutoff_min_deg)?;
        positive(limits.tilt_cutoff_max_deg)?;
        positive(limits.wheel_speed_limit_rpm)?;
        positive(limits.motor_current_limit_a)?;
        nonnegative(limits.radio_deadband_fraction)?;
        nonnegative(limits.regen_soc_limit_percent)?;
        if limits.radio_deadband_fraction > 1.0 || limits.regen_soc_limit_percent > 100.0 {
            return Err(CoreError::InvalidConfiguration);
        }
        if limits.tilt_cutoff_min_deg > limits.tilt_limit_deg
            || limits.tilt_limit_deg > limits.tilt_cutoff_max_deg
        {
            return Err(CoreError::InvalidConfiguration);
        }
        positive(self.wheel_radius_m)?;

        positive(self.control.speed_limit)?;
        if self.control.speed_limit > 1.0 {
            return Err(CoreError::InvalidConfiguration);
        }
        if self.control.arm_settle_ms == 0 {
            return Err(CoreError::InvalidConfiguration);
        }
        positive(self.control.arm_still_rate_deg_s)?;
        positive(self.control.arm_tilt_limit_deg)?;
        if self.control.arm_tilt_limit_deg >= limits.tilt_limit_deg {
            return Err(CoreError::InvalidConfiguration);
        }
        if let Some(trim) = self.control.pitch_trim_deg {
            // The trim is signed, so only finiteness is checked here.
            if !trim.is_finite() {
                return Err(CoreError::InvalidConfiguration);
            }
            // A trim wider than the tilt limit would mean the sensor is
            // mounted wrong, not that home is offset.
            if trim.abs() >= limits.tilt_limit_deg {
                return Err(CoreError::InvalidConfiguration);
            }
        }
        let hold = &self.control.hold;
        nonnegative(hold.command_deadband)?;
        if hold.command_deadband >= 1.0 || hold.settle_ms == 0 || hold.window_ms == 0 {
            return Err(CoreError::InvalidConfiguration);
        }
        if hold.min_samples == 0 {
            return Err(CoreError::InvalidConfiguration);
        }
        nonnegative(hold.speed_deadband_rpm)?;
        positive(hold.gain_deg_per_rpm_s)?;
        positive(hold.max_step_deg)?;
        positive(hold.limit_deg)?;
        if hold.limit_deg >= limits.tilt_limit_deg || hold.max_step_deg > hold.limit_deg {
            return Err(CoreError::InvalidConfiguration);
        }
        positive(self.control.ramp.throttle_per_s)?;
        positive(self.control.ramp.steer_per_s)?;

        if self.links.radio_baud == 0 || self.links.mission_baud == 0 || self.links.imu_i2c_hz == 0
        {
            return Err(CoreError::InvalidConfiguration);
        }
        if self.links.tof_i2c_hz == 0 {
            return Err(CoreError::InvalidConfiguration);
        }
        self.tof.validate()?;
        self.indicator.validate()?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn valid_config() -> RobotConfig {
        RobotConfig {
            timing: TimingConfig {
                balance_period_ms: 5.0,
                imu_period_ms: 10.0,
                angle_period_ms: 100.0,
                command_timeout_ms: 100.0,
                mission_authority_window_ms: 300.0,
                radio_reassert_ms: 2000.0,
                console_telemetry_period_ms: 100.0,
                console_arm_timeout_ms: 300.0,
            },
            voltage: VoltageConfig {
                warn_v: 36.0,
                derate_v: 33.0,
                stop_v: 30.0,
                full_v: 42.0,
            },
            limits: LimitConfig {
                tilt_limit_deg: 30.0,
                tilt_cutoff_min_deg: 25.0,
                tilt_cutoff_max_deg: 35.0,
                wheel_speed_limit_rpm: 400.0,
                motor_current_limit_a: 10.0,
                radio_deadband_fraction: 0.15,
                regen_soc_limit_percent: 90.0,
            },
            control: ControlConfig {
                speed_limit: 0.2,
                arm_settle_ms: 300,
                pitch_trim_deg: Some(0.0),
                arm_still_rate_deg_s: 15.0,
                arm_tilt_limit_deg: 3.0,
                hold: HoldConfig {
                    command_deadband: 0.05,
                    settle_ms: 500,
                    window_ms: 1500,
                    min_samples: 40,
                    speed_deadband_rpm: 0.5,
                    gain_deg_per_rpm_s: 0.02,
                    max_step_deg: 0.4,
                    limit_deg: 3.0,
                },
                ramp: RampConfig {
                    throttle_per_s: 2.4,
                    steer_per_s: 4.0,
                },
            },
            links: LinkConfig {
                radio_baud: 420_000,
                mission_baud: 460_800,
                imu_i2c_hz: 400_000,
                tof_i2c_hz: 400_000,
            },
            tof: TofConfig {
                enabled: true,
                range_hz: 15,
                flip_180: true,
                gate: GateConfig {
                    stop_mm: 400,
                    clear_mm: 600,
                    min_valid_mm: 50,
                    max_valid_mm: 4000,
                    release_hold_ms: 300,
                    stale_ms: 200,
                    zone_mask: 0x0FFF,
                },
            },
            indicator: IndicatorConfig {
                enabled: true,
                motion_rpm: 4.0,
                blink_period_ms: 500,
                brightness: 48,
            },
            wheel_radius_m: 0.0825,
        }
    }

    #[test]
    fn valid_config_passes() {
        assert_eq!(valid_config().validate(), Ok(()));
    }

    #[test]
    fn non_finite_values_are_rejected() {
        let mut config = valid_config();
        config.wheel_radius_m = f32::NAN;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
    }

    #[test]
    fn bad_ordering_is_rejected() {
        let mut config = valid_config();
        config.voltage.warn_v = 30.0;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
        let mut config = valid_config();
        config.voltage.full_v = 35.0;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
        let mut config = valid_config();
        config.limits.tilt_limit_deg = 40.0;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
    }

    #[test]
    fn console_heartbeat_must_outlive_a_command_frame() {
        let mut config = valid_config();
        config.timing.console_arm_timeout_ms = 50.0;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
    }

    #[test]
    fn balance_speed_limit_is_bounded() {
        let mut config = valid_config();
        config.control.speed_limit = 0.0;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
        let mut config = valid_config();
        config.control.speed_limit = 1.5;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
    }

    #[test]
    fn arm_settle_must_be_nonzero() {
        let mut config = valid_config();
        config.control.arm_settle_ms = 0;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
    }

    #[test]
    fn arm_still_rate_must_be_positive() {
        let mut config = valid_config();
        config.control.arm_still_rate_deg_s = 0.0;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
        config.control.arm_still_rate_deg_s = f32::NAN;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
    }

    #[test]
    fn arm_tilt_limit_must_be_positive_and_below_the_tilt_guard() {
        let mut config = valid_config();
        config.control.arm_tilt_limit_deg = 0.0;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
        config.control.arm_tilt_limit_deg = f32::NAN;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
        config.control.arm_tilt_limit_deg = config.limits.tilt_limit_deg;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
    }

    #[test]
    fn pitch_trim_is_optional_but_bounded() {
        let mut config = valid_config();
        config.control.pitch_trim_deg = None;
        assert_eq!(config.validate(), Ok(()));
        config.control.pitch_trim_deg = Some(-3.5);
        assert_eq!(config.validate(), Ok(()));
        config.control.pitch_trim_deg = Some(f32::NAN);
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
        // A trim at or past the tilt limit is a mounting fault, not an offset.
        config.control.pitch_trim_deg = Some(30.0);
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
    }

    #[test]
    fn hold_thresholds_are_bounded() {
        let mut config = valid_config();
        config.control.hold.command_deadband = 1.0;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
        let mut config = valid_config();
        config.control.hold.settle_ms = 0;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
        let mut config = valid_config();
        config.control.hold.window_ms = 0;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
        let mut config = valid_config();
        config.control.hold.min_samples = 0;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
        let mut config = valid_config();
        config.control.hold.speed_deadband_rpm = -0.1;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
        let mut config = valid_config();
        config.control.hold.gain_deg_per_rpm_s = f32::NAN;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
        let mut config = valid_config();
        config.control.hold.max_step_deg = 4.0;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
        let mut config = valid_config();
        config.control.hold.limit_deg = config.limits.tilt_limit_deg;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
    }

    #[test]
    fn ramp_rates_must_be_positive() {
        let mut config = valid_config();
        config.control.ramp.throttle_per_s = 0.0;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
        let mut config = valid_config();
        config.control.ramp.steer_per_s = f32::INFINITY;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
    }

    #[test]
    fn tof_gate_configuration_is_validated() {
        assert_eq!(valid_config().validate(), Ok(()));
        let mut config = valid_config();
        config.tof.range_hz = 0;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
        let mut config = valid_config();
        config.tof.range_hz = 16;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
        let mut config = valid_config();
        config.tof.gate.zone_mask = 0;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
        let mut config = valid_config();
        config.tof.gate.stop_mm = 600;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
        let mut config = valid_config();
        config.links.tof_i2c_hz = 0;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
    }

    #[test]
    fn indicator_configuration_is_validated() {
        let mut config = valid_config();
        config.indicator.motion_rpm = 0.0;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
        let mut config = valid_config();
        config.indicator.blink_period_ms = 0;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
        let mut config = valid_config();
        config.indicator.brightness = 0;
        assert_eq!(config.validate(), Err(CoreError::InvalidConfiguration));
    }
}
