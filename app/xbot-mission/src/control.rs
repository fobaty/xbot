//! Pure control-state helpers. The mission service never arms the robot by
//! itself: it requests an arm heartbeat and the Pico decides.

use crate::state::{
    DRIVE_SPEED_LIMIT_RPM, MAINBOARD_RPM_PER_COMMAND, STEERING_GAIN, WHEEL_RADIUS_M,
};

/// How a wheel speed in metres per second becomes the firmware's two axes.
///
/// Throttle is a fraction of the speed loop's reference, so it scales with
/// `drive_speed_limit_rpm`. Steering is a differential command scaled by
/// `steering_gain`, so it scales with the mainboard's command-to-speed
/// relation instead. Using one scale for both would make every in-place turn
/// saturate.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelScale {
    /// Wheel speed at full throttle, metres per second.
    pub max_forward_mps: f64,
    /// Wheel speed at full wheel command, metres per second.
    pub wheel_mps_per_command: f64,
    /// Differential command per unit of steer, from `[control] steering_gain`.
    pub steering_gain: f64,
}

impl WheelScale {
    /// The scale implied by `robot.toml`, for the live service.
    pub fn from_robot() -> Self {
        let radius = f64::from(WHEEL_RADIUS_M);
        Self {
            max_forward_mps: wheel_mps(f64::from(DRIVE_SPEED_LIMIT_RPM), radius),
            wheel_mps_per_command: wheel_mps(MAINBOARD_RPM_PER_COMMAND, radius),
            steering_gain: STEERING_GAIN,
        }
    }

    fn valid(&self) -> bool {
        self.max_forward_mps.is_finite()
            && self.max_forward_mps > 0.0
            && self.wheel_mps_per_command.is_finite()
            && self.wheel_mps_per_command > 0.0
            && self.steering_gain.is_finite()
            && self.steering_gain > 0.0
    }
}

/// Metres per second at the wheel for a wheel speed in rpm.
pub fn wheel_mps(rpm: f64, radius_m: f64) -> f64 {
    rpm / 60.0 * core::f64::consts::TAU * radius_m
}

/// Normalised `(throttle, steer)` for a pair of wheel speeds.
///
/// Positive wheel speeds drive forward, matching the odometry model. The
/// firmware adds `steer * steering_gain` to the left wheel and subtracts it
/// from the right, so a counter-clockwise turn (right wheel faster) is a
/// negative steer. An unusable scale or a non-finite speed yields zeros: a
/// conversion that cannot be trusted must not move the robot.
pub fn setpoint_from_wheels(left_mps: f64, right_mps: f64, scale: &WheelScale) -> (f32, f32) {
    if !scale.valid() || !left_mps.is_finite() || !right_mps.is_finite() {
        return (0.0, 0.0);
    }
    let forward = (left_mps + right_mps) / 2.0;
    let differential = (left_mps - right_mps) / 2.0;
    let throttle = (forward / scale.max_forward_mps).clamp(-1.0, 1.0) as f32;
    let steer = (differential / (scale.wheel_mps_per_command * scale.steering_gain))
        .clamp(-1.0, 1.0) as f32;
    (throttle, steer)
}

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

    fn scale() -> WheelScale {
        WheelScale {
            max_forward_mps: 0.345,
            wheel_mps_per_command: 3.28,
            steering_gain: 0.30,
        }
    }

    #[test]
    fn equal_wheels_give_throttle_without_steer() {
        let (throttle, steer) = setpoint_from_wheels(0.1725, 0.1725, &scale());
        assert!((throttle - 0.5).abs() < 1e-6);
        assert_eq!(steer, 0.0);
    }

    #[test]
    fn an_in_place_turn_keeps_the_throttle_at_zero() {
        // Right wheel faster is a counter-clockwise turn, so steer is negative.
        let (throttle, steer) = setpoint_from_wheels(-0.12, 0.12, &scale());
        assert_eq!(throttle, 0.0);
        assert!(steer < 0.0);
        let expected = (0.12 / (3.28 * 0.30)) as f32;
        assert!((steer + expected).abs() < 1e-6);
    }

    #[test]
    fn both_axes_are_clamped_and_unusable_inputs_are_zero() {
        let (throttle, steer) = setpoint_from_wheels(10.0, 0.0, &scale());
        assert_eq!(throttle, 1.0);
        assert_eq!(steer, 1.0);

        assert_eq!(setpoint_from_wheels(f64::NAN, 0.0, &scale()), (0.0, 0.0));
        let broken = WheelScale {
            steering_gain: 0.0,
            ..scale()
        };
        assert_eq!(setpoint_from_wheels(0.1, 0.1, &broken), (0.0, 0.0));
    }

    #[test]
    fn the_robot_scale_is_usable() {
        let scale = WheelScale::from_robot();
        assert!(scale.valid());
        // 60 rpm at a 82.5 mm wheel is about 0.52 m/s.
        assert!((scale.max_forward_mps - 0.5184).abs() < 0.001);
    }
}
