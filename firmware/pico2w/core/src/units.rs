//! Unit conversions and validation, with no I/O.

use crate::error::CoreError;

/// Rejects NaN and infinity before a value reaches control logic.
pub fn checked(value: f32) -> Result<f32, CoreError> {
    if value.is_finite() {
        Ok(value)
    } else {
        Err(CoreError::NonFiniteValue)
    }
}

/// Clamps a finite value into an inclusive interval.
pub fn clamp(value: f32, minimum: f32, maximum: f32) -> Result<f32, CoreError> {
    let value = checked(value)?;
    let minimum = checked(minimum)?;
    let maximum = checked(maximum)?;
    if minimum > maximum {
        return Err(CoreError::InvalidConfiguration);
    }
    Ok(value.clamp(minimum, maximum))
}

/// Inclusive range every setpoint axis is expressed in.
pub const SETPOINT_LIMIT: f32 = 1.0;

/// Rejects a setpoint axis outside `±SETPOINT_LIMIT`.
///
/// Out-of-range values are refused rather than clamped so the source of the
/// request learns that its intent was not honoured.
pub fn setpoint_axis(value: f32) -> Result<f32, CoreError> {
    let value = checked(value)?;
    if value.abs() > SETPOINT_LIMIT {
        return Err(CoreError::OutOfRange);
    }
    Ok(value)
}

/// Converts degrees to radians.
pub fn degrees_to_radians(degrees: f32) -> Result<f32, CoreError> {
    checked(degrees).map(|value| value * core::f32::consts::PI / 180.0)
}

/// Converts radians to degrees.
pub fn radians_to_degrees(radians: f32) -> Result<f32, CoreError> {
    checked(radians).map(|value| value * 180.0 / core::f32::consts::PI)
}

/// Moves a measured pitch into the balance frame by removing the recorded
/// equilibrium angle, so a level chassis reads zero.
pub fn home_relative_pitch(pitch_rad: f32, trim_deg: f32) -> Result<f32, CoreError> {
    let pitch = checked(pitch_rad)?;
    let trim = degrees_to_radians(trim_deg)?;
    checked(pitch - trim)
}

/// Converts revolutions per minute to radians per second.
pub fn rpm_to_radians_per_second(rpm: f32) -> Result<f32, CoreError> {
    checked(rpm).map(|value| value * 2.0 * core::f32::consts::PI / 60.0)
}

/// Converts radians per minute to revolutions per minute.
pub fn radians_per_second_to_rpm(radians_per_second: f32) -> Result<f32, CoreError> {
    checked(radians_per_second).map(|value| value * 60.0 / (2.0 * core::f32::consts::PI))
}

/// Linear speed at the wheel contact patch.
pub fn wheel_speed_mps(rpm: f32, radius_m: f32) -> Result<f32, CoreError> {
    let angular = rpm_to_radians_per_second(rpm)?;
    let radius = checked(radius_m)?;
    if radius <= 0.0 {
        return Err(CoreError::InvalidConfiguration);
    }
    checked(angular * radius)
}

/// Battery voltage state relative to the three configured thresholds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VoltageState {
    /// Above the warning threshold.
    Ok,
    /// Between the warning and derate thresholds.
    Warn,
    /// Between the derate and stop thresholds.
    Derate,
    /// At or below the stop threshold.
    Stop,
}

/// Classifies a voltage reading. Thresholds are passed in from `robot.toml`.
pub fn classify_voltage(
    voltage_v: f32,
    warn_v: f32,
    derate_v: f32,
    stop_v: f32,
) -> Result<VoltageState, CoreError> {
    let voltage = checked(voltage_v)?;
    let warn = checked(warn_v)?;
    let derate = checked(derate_v)?;
    let stop = checked(stop_v)?;
    if !(stop < derate && derate < warn) {
        return Err(CoreError::InvalidConfiguration);
    }
    if voltage <= stop {
        Ok(VoltageState::Stop)
    } else if voltage < derate {
        Ok(VoltageState::Derate)
    } else if voltage < warn {
        Ok(VoltageState::Warn)
    } else {
        Ok(VoltageState::Ok)
    }
}

/// Linear state-of-charge estimate between the configured full and stop
/// voltages, rounded to whole percent.
///
/// The pack has no coulomb counter, so this is a voltage estimate and moves
/// with load sag; it exists to give the transmitter a coarse gauge, not to
/// decide a cutoff. Cutoffs stay with `classify_voltage` and the balance task.
pub fn battery_percent(voltage_v: f32, full_v: f32, stop_v: f32) -> Result<u8, CoreError> {
    let voltage = checked(voltage_v)?;
    let full = checked(full_v)?;
    let stop = checked(stop_v)?;
    if stop < 0.0 || full <= stop {
        return Err(CoreError::InvalidConfiguration);
    }
    let fraction = ((voltage - stop) / (full - stop)).clamp(0.0, 1.0);
    // `f32::round` needs libm, which the core crate does not pull in.
    Ok((fraction * 100.0 + 0.5) as u8)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn checked_rejects_non_finite() {
        assert!(checked(f32::NAN).is_err());
        assert!(checked(f32::INFINITY).is_err());
        assert!(checked(f32::NEG_INFINITY).is_err());
        assert_eq!(checked(1.5), Ok(1.5));
    }

    #[test]
    fn clamp_validates_bounds() {
        assert_eq!(clamp(5.0, 0.0, 10.0), Ok(5.0));
        assert_eq!(clamp(-5.0, 0.0, 10.0), Ok(0.0));
        assert_eq!(clamp(15.0, 0.0, 10.0), Ok(10.0));
        assert_eq!(clamp(1.0, 10.0, 0.0), Err(CoreError::InvalidConfiguration));
        assert_eq!(clamp(f32::NAN, 0.0, 1.0), Err(CoreError::NonFiniteValue));
    }

    #[test]
    fn setpoint_axis_enforces_the_normalised_range() {
        assert_eq!(setpoint_axis(0.0), Ok(0.0));
        assert_eq!(setpoint_axis(1.0), Ok(1.0));
        assert_eq!(setpoint_axis(-1.0), Ok(-1.0));
        assert_eq!(setpoint_axis(1.01), Err(CoreError::OutOfRange));
        assert_eq!(setpoint_axis(-100.0), Err(CoreError::OutOfRange));
        assert_eq!(setpoint_axis(f32::NAN), Err(CoreError::NonFiniteValue));
    }

    #[test]
    fn angle_conversions_round_trip() {
        let radians = degrees_to_radians(180.0).unwrap();
        assert!((radians - core::f32::consts::PI).abs() < 1e-6);
        let degrees = radians_to_degrees(radians).unwrap();
        assert!((degrees - 180.0).abs() < 1e-4);
    }

    #[test]
    fn home_relative_pitch_removes_the_recorded_equilibrium() {
        let home = degrees_to_radians(3.0).unwrap();
        assert_eq!(home_relative_pitch(home, 3.0).unwrap(), 0.0);
        let below = degrees_to_radians(1.0).unwrap();
        let relative = home_relative_pitch(below, 3.0).unwrap();
        assert!((radians_to_degrees(relative).unwrap() + 2.0).abs() < 1e-4);
        assert_eq!(
            home_relative_pitch(f32::NAN, 0.0),
            Err(CoreError::NonFiniteValue)
        );
        assert_eq!(
            home_relative_pitch(0.0, f32::NAN),
            Err(CoreError::NonFiniteValue)
        );
    }

    #[test]
    fn speed_conversions_round_trip() {
        let radians = rpm_to_radians_per_second(400.0).unwrap();
        let rpm = radians_per_second_to_rpm(radians).unwrap();
        assert!((rpm - 400.0).abs() < 1e-3);
        let speed = wheel_speed_mps(400.0, 0.0825).unwrap();
        assert!((speed - radians * 0.0825).abs() < 1e-6);
        assert_eq!(
            wheel_speed_mps(1.0, 0.0),
            Err(CoreError::InvalidConfiguration)
        );
    }

    #[test]
    fn voltage_thresholds_are_ordered() {
        assert_eq!(
            classify_voltage(42.0, 36.0, 33.0, 30.0),
            Ok(VoltageState::Ok)
        );
        assert_eq!(
            classify_voltage(35.0, 36.0, 33.0, 30.0),
            Ok(VoltageState::Warn)
        );
        assert_eq!(
            classify_voltage(32.0, 36.0, 33.0, 30.0),
            Ok(VoltageState::Derate)
        );
        assert_eq!(
            classify_voltage(29.0, 36.0, 33.0, 30.0),
            Ok(VoltageState::Stop)
        );
        assert_eq!(
            classify_voltage(35.0, 30.0, 33.0, 36.0),
            Err(CoreError::InvalidConfiguration)
        );
    }

    #[test]
    fn battery_percent_is_linear_and_clamped() {
        assert_eq!(battery_percent(42.0, 42.0, 30.0), Ok(100));
        assert_eq!(battery_percent(30.0, 42.0, 30.0), Ok(0));
        assert_eq!(battery_percent(36.0, 42.0, 30.0), Ok(50));
        assert_eq!(battery_percent(43.5, 42.0, 30.0), Ok(100));
        assert_eq!(battery_percent(27.0, 42.0, 30.0), Ok(0));
    }

    #[test]
    fn battery_percent_rejects_impossible_thresholds() {
        assert_eq!(
            battery_percent(36.0, 30.0, 42.0),
            Err(CoreError::InvalidConfiguration)
        );
        assert_eq!(
            battery_percent(36.0, 42.0, -1.0),
            Err(CoreError::InvalidConfiguration)
        );
        assert_eq!(
            battery_percent(f32::NAN, 42.0, 30.0),
            Err(CoreError::NonFiniteValue)
        );
    }
}
