//! Pure control-state helpers. The mission service never arms the robot by
//! itself: it requests an arm heartbeat and the Pico decides.

/// Applies the configured symmetric deadband without a step at zero.
pub fn apply_deadband(value: f32, deadband: f32) -> f32 {
    if value.abs() <= deadband {
        0.0
    } else if value > 0.0 {
        value - deadband
    } else {
        value + deadband
    }
}

/// Validates and clamps one normalised axis.
pub fn clamp_axis(value: f32) -> Result<f32, &'static str> {
    if !value.is_finite() {
        return Err("setpoint must be finite");
    }
    if !(-1.0..=1.0).contains(&value) {
        return Err("setpoint must be within -1..=1");
    }
    Ok(value)
}

/// Forward speed implied by the two wheel speeds. The mainboard reports whole
/// rpm, so the result is an estimate, not a measurement.
pub fn forward_speed_mps(speed_r_rpm: i16, speed_l_rpm: i16, wheel_radius_m: f32) -> f32 {
    // The mainboard reports mirrored wheel speeds; the firmware's
    // `forward_speed_rpm` uses (left - right) / 2.
    let forward_rpm = (f32::from(speed_l_rpm) - f32::from(speed_r_rpm)) / 2.0;
    forward_rpm / 60.0 * core::f32::consts::TAU * wheel_radius_m
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn deadband_suppresses_small_values_without_a_step() {
        assert_eq!(apply_deadband(0.04, 0.05), 0.0);
        assert_eq!(apply_deadband(-0.05, 0.05), 0.0);
        assert!((apply_deadband(0.5, 0.05) - 0.45).abs() < 1e-6);
        assert!((apply_deadband(-0.5, 0.05) + 0.45).abs() < 1e-6);
    }

    #[test]
    fn axes_are_bounded_and_reject_non_finite_values() {
        assert_eq!(clamp_axis(0.0), Ok(0.0));
        assert!(clamp_axis(1.01).is_err());
        assert!(clamp_axis(f32::INFINITY).is_err());
    }

    #[test]
    fn forward_speed_uses_the_mirrored_wheel_difference() {
        let radius = 0.0825;
        let forward = forward_speed_mps(-40, 40, radius);
        let backward = forward_speed_mps(40, -40, radius);
        assert!((forward - 0.3456).abs() < 0.001);
        assert!((backward + 0.3456).abs() < 0.001);
    }
}
