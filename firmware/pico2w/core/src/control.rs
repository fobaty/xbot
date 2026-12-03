//! Pure PID and balance controllers. No I/O and no hardware constants.

use crate::error::CoreError;
use crate::units::{checked, clamp, degrees_to_radians, setpoint_axis};

/// Proportional-integral-derivative controller with bounded integral action.
#[derive(Clone, Copy, Debug)]
pub struct Pid {
    kp: f32,
    ki: f32,
    kd: f32,
    output_min: f32,
    output_max: f32,
    integral_limit: f32,
    integral: f32,
    previous_error: f32,
    has_previous: bool,
}

impl Pid {
    /// Creates a controller from gains and limits supplied by `robot.toml`.
    pub fn new(
        kp: f32,
        ki: f32,
        kd: f32,
        output_min: f32,
        output_max: f32,
        integral_limit: f32,
    ) -> Result<Self, CoreError> {
        let kp = checked(kp)?;
        let ki = checked(ki)?;
        let kd = checked(kd)?;
        let output_min = checked(output_min)?;
        let output_max = checked(output_max)?;
        let integral_limit = checked(integral_limit)?;
        if output_min > output_max || integral_limit < 0.0 {
            return Err(CoreError::InvalidConfiguration);
        }
        Ok(Self {
            kp,
            ki,
            kd,
            output_min,
            output_max,
            integral_limit,
            integral: 0.0,
            previous_error: 0.0,
            has_previous: false,
        })
    }

    /// Advances the controller by one period and returns a clamped output.
    pub fn update(&mut self, error: f32, dt_s: f32) -> Result<f32, CoreError> {
        let error = checked(error)?;
        let dt = checked(dt_s)?;
        if dt <= 0.0 {
            return Err(CoreError::OutOfRange);
        }
        self.integral = clamp(
            self.integral + error * dt,
            -self.integral_limit,
            self.integral_limit,
        )?;
        let derivative = if self.has_previous {
            (error - self.previous_error) / dt
        } else {
            0.0
        };
        self.previous_error = error;
        self.has_previous = true;
        let raw = self.kp * error + self.ki * self.integral + self.kd * derivative;
        clamp(raw, self.output_min, self.output_max)
    }

    /// Clears accumulated state.
    pub fn reset(&mut self) {
        self.integral = 0.0;
        self.previous_error = 0.0;
        self.has_previous = false;
    }

    /// Returns the current integral term for diagnostics.
    pub const fn integral(&self) -> f32 {
        self.integral
    }
}

/// Gains for the tilt-to-torque cascade.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BalanceConfig {
    pub tilt_kp: f32,
    pub tilt_ki: f32,
    pub tilt_kd: f32,
    pub tilt_rate_gain: f32,
    pub steering_gain: f32,
    pub integral_limit: f32,
    /// Signed reference lean at full forward throttle, in degrees.
    ///
    /// Positive means the measured pitch grows when the chassis leans toward
    /// the forward wheel direction. Flip the sign if the bench push test shows
    /// the opposite, rather than editing the firmware.
    pub drive_tilt_limit_deg: f32,
}

/// Differential wheel torque commands, normalised to `[-1, 1]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BalanceOutput {
    pub left: f32,
    pub right: f32,
}

/// Balance controller: tilt error to common torque, steering to differential.
#[derive(Clone, Copy, Debug)]
pub struct BalanceController {
    tilt_pid: Pid,
    tilt_rate_gain: f32,
    steering_gain: f32,
    drive_tilt_limit_deg: f32,
}

impl BalanceController {
    /// Creates a controller from a validated configuration.
    pub fn new(config: BalanceConfig) -> Result<Self, CoreError> {
        let tilt_rate_gain = checked(config.tilt_rate_gain)?;
        let steering_gain = checked(config.steering_gain)?;
        let drive_tilt_limit_deg = checked(config.drive_tilt_limit_deg)?;
        Ok(Self {
            tilt_pid: Pid::new(
                config.tilt_kp,
                config.tilt_ki,
                config.tilt_kd,
                -1.0,
                1.0,
                config.integral_limit,
            )?,
            tilt_rate_gain,
            steering_gain,
            drive_tilt_limit_deg,
        })
    }

    /// Produces left and right torque commands for one balance step.
    ///
    /// `throttle` shifts the pitch reference so the chassis leans into the
    /// requested direction; `steering` is the differential request. Both are
    /// already normalised to `-1..=1` by the caller.
    pub fn update(
        &mut self,
        tilt_rad: f32,
        tilt_rate_rad_s: f32,
        throttle: f32,
        steering: f32,
        dt_s: f32,
        torque_limit: f32,
    ) -> Result<BalanceOutput, CoreError> {
        let tilt_rate = checked(tilt_rate_rad_s)?;
        let throttle = setpoint_axis(throttle)?;
        let steering = setpoint_axis(steering)?;
        let limit = checked(torque_limit)?;
        if limit < 0.0 {
            return Err(CoreError::OutOfRange);
        }
        let reference = degrees_to_radians(self.drive_tilt_limit_deg * throttle)?;
        let common = self.tilt_pid.update(tilt_rad - reference, dt_s)?;
        let damped = clamp(common + self.tilt_rate_gain * tilt_rate, -1.0, 1.0)?;
        let differential = clamp(steering * self.steering_gain, -1.0, 1.0)?;
        Ok(BalanceOutput {
            left: clamp(damped - differential, -limit, limit)?,
            right: clamp(damped + differential, -limit, limit)?,
        })
    }

    /// Clears controller state, for example on a transition to `IDLE`.
    pub fn reset(&mut self) {
        self.tilt_pid.reset();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn controller() -> BalanceController {
        BalanceController::new(BalanceConfig {
            tilt_kp: 2.0,
            tilt_ki: 0.0,
            tilt_kd: 0.0,
            tilt_rate_gain: 0.5,
            steering_gain: 0.5,
            integral_limit: 1.0,
            drive_tilt_limit_deg: 6.0,
        })
        .unwrap()
    }

    #[test]
    fn forward_tilt_drives_both_wheels() {
        let output = controller().update(0.1, 0.0, 0.0, 0.0, 0.005, 1.0).unwrap();
        assert!(output.left > 0.0);
        assert!(output.right > 0.0);
        assert_eq!(output.left, output.right);
    }

    #[test]
    fn throttle_shifts_the_pitch_reference() {
        // Leaning forward while asking for reverse should brake: the measured
        // pitch is above the reference, so the common torque is positive.
        let output = controller()
            .update(0.2, 0.0, -1.0, 0.0, 0.005, 1.0)
            .unwrap();
        assert!(output.left > 0.0);
        assert!(output.right > 0.0);
    }

    #[test]
    fn steering_produces_a_differential() {
        let output = controller().update(0.0, 0.0, 0.0, 1.0, 0.005, 1.0).unwrap();
        assert!(output.right > 0.0);
        assert!(output.left < 0.0);
    }

    #[test]
    fn torque_limit_is_respected() {
        let output = controller()
            .update(1.0, 1.0, 1.0, 1.0, 0.005, 0.25)
            .unwrap();
        assert!(output.left >= -0.25 && output.left <= 0.25);
        assert!(output.right >= -0.25 && output.right <= 0.25);
    }

    #[test]
    fn non_finite_inputs_are_rejected() {
        assert_eq!(
            controller().update(f32::NAN, 0.0, 0.0, 0.0, 0.005, 1.0),
            Err(CoreError::NonFiniteValue)
        );
        assert_eq!(
            controller().update(0.0, f32::INFINITY, 0.0, 0.0, 0.005, 1.0),
            Err(CoreError::NonFiniteValue)
        );
        assert_eq!(
            controller().update(0.0, 0.0, f32::NAN, 0.0, 0.005, 1.0),
            Err(CoreError::NonFiniteValue)
        );
    }

    #[test]
    fn integral_is_bounded_and_resettable() {
        let mut pid = Pid::new(0.0, 1.0, 0.0, -1.0, 1.0, 0.5).unwrap();
        for _ in 0..1000 {
            let _ = pid.update(1.0, 0.01);
        }
        assert_eq!(pid.integral(), 0.5);
        pid.reset();
        assert_eq!(pid.integral(), 0.0);
    }
}
