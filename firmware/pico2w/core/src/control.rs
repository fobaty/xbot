//! Pure PID and balance controllers. No I/O and no hardware constants.

use crate::error::CoreError;
use crate::units::{checked, clamp, degrees_to_radians, setpoint_axis};

/// Proportional-integral-derivative controller with bounded integral action.
///
/// `integral_limit` bounds the integral *term* (`ki` times the accumulated
/// error), not the raw accumulator, so the limit means the same thing whatever
/// `ki` is. This matches the reference cascade this firmware ported.
#[derive(Clone, Copy, Debug)]
pub struct Pid {
    kp: f32,
    ki: f32,
    kd: f32,
    output_min: f32,
    output_max: f32,
    integral_limit: f32,
    integral_term: f32,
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
            integral_term: 0.0,
            previous_error: 0.0,
            has_previous: false,
        })
    }

    /// Advances the controller by one period and returns a clamped output.
    ///
    /// The derivative is taken from the change in error. Use
    /// [`Pid::update_with_rate`] when a measured rate is available.
    pub fn update(&mut self, error: f32, dt_s: f32) -> Result<f32, CoreError> {
        self.update_gated(error, dt_s, true)
    }

    /// Runs the same step as [`Pid::update`], optionally freezing the
    /// integral term.
    ///
    /// The speed loop holds its integral while the operator drives and only
    /// lets it trim near standstill, so a tether or a held stick cannot wind
    /// it up into a stored lean.
    pub fn update_gated(
        &mut self,
        error: f32,
        dt_s: f32,
        integrate: bool,
    ) -> Result<f32, CoreError> {
        let error = checked(error)?;
        let dt = checked(dt_s)?;
        if dt <= 0.0 {
            return Err(CoreError::OutOfRange);
        }
        let derivative = if self.has_previous {
            (error - self.previous_error) / dt
        } else {
            0.0
        };
        self.previous_error = error;
        self.has_previous = true;
        self.advance(error, derivative, dt, integrate)
    }

    /// Advances the controller using an externally measured rate.
    ///
    /// The gyro is a cleaner derivative source than differencing a quantised
    /// Euler angle, so the tilt loop feeds `pitch_rate_rad_s` here.
    pub fn update_with_rate(&mut self, error: f32, rate: f32, dt_s: f32) -> Result<f32, CoreError> {
        let error = checked(error)?;
        let rate = checked(rate)?;
        let dt = checked(dt_s)?;
        if dt <= 0.0 {
            return Err(CoreError::OutOfRange);
        }
        self.advance(error, rate, dt, true)
    }

    fn advance(
        &mut self,
        error: f32,
        derivative: f32,
        dt: f32,
        integrate: bool,
    ) -> Result<f32, CoreError> {
        if integrate {
            self.integral_term = clamp(
                self.integral_term + self.ki * error * dt,
                -self.integral_limit,
                self.integral_limit,
            )?;
        }
        let raw = self.kp * error + self.integral_term + self.kd * derivative;
        clamp(raw, self.output_min, self.output_max)
    }

    /// Clears accumulated state.
    pub fn reset(&mut self) {
        self.integral_term = 0.0;
        self.previous_error = 0.0;
        self.has_previous = false;
    }

    /// Returns the current integral term for diagnostics.
    pub const fn integral(&self) -> f32 {
        self.integral_term
    }
}

/// Differential wheel commands, normalised to `[-1, 1]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelOutput {
    pub left: f32,
    pub right: f32,
}

/// Gains for the torque-mode tilt-to-torque cascade.
///
/// Kept for `TRQ_MODE` and for `xbot-sim`; the current mainboard build runs
/// `SPD_MODE` and uses [`SpeedBalanceConfig`] instead.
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
    ) -> Result<WheelOutput, CoreError> {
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
        Ok(WheelOutput {
            left: clamp(damped + differential, -limit, limit)?,
            right: clamp(damped - differential, -limit, limit)?,
        })
    }

    /// Clears controller state, for example on a transition to `IDLE`.
    pub fn reset(&mut self) {
        self.tilt_pid.reset();
    }
}

/// Gains for the `SPD_MODE` angle-to-wheel-speed cascade.
///
/// The mainboard closes its own wheel-speed loop, so the Pico must command a
/// speed, not a torque. That makes the plant a velocity source: the wheel
/// acceleration the body feels is the derivative of the command, so the angle
/// integral is the stiffness and a pitch-rate term reduces it. The structure
/// mirrors the reference cascade (`patoGarces/HoverRobot-ESP32`, `SPD_MODE`
/// gains): angle loop -> common wheel speed, speed loop -> tilt reference.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpeedBalanceConfig {
    /// Common wheel command per degree of tilt error, command units per degree.
    pub tilt_kp: f32,
    /// Integral term limit per degree-second, command units per degree-second.
    ///
    /// Must exceed `g / V` (about 0.05 per degree for this chassis) or the
    /// velocity-source pendulum has no stiffness and falls.
    pub tilt_ki: f32,
    /// Command per degree per second of pitch rate.
    ///
    /// Normally zero: on a velocity-source plant the rate term divides the
    /// effective stiffness and damping by `1 + V*kd/h`, so it destabilises.
    /// Kept configurable only for a deliberate bench sweep.
    pub tilt_kd: f32,
    /// Tilt-reference fraction per rpm of speed error.
    pub speed_kp: f32,
    /// Tilt-reference integral per rpm-second.
    ///
    /// Only advances with the throttle centred and the measured speed inside
    /// the standstill trimming band, so it cancels a residual pitch-zero bias
    /// instead of winding up against a tether or a held stick.
    pub speed_ki: f32,
    /// Tilt-reference fraction per rpm-second while the throttle is off-centre.
    ///
    /// The proportional speed loop has a fixed full-stick lean authority, so a
    /// high-drag surface such as soft carpet can leave the chassis below the
    /// lean needed to break away. This term builds that lean against a
    /// sustained speed error without raising the small-signal proportional gain
    /// that made the outer loop hunt at cruise speed. It is cleared whenever
    /// the stick centres or reverses, so a tether cannot store a lean.
    pub drive_ki: f32,
    /// Tilt-reference fraction per rpm per second of speed change.
    pub speed_kd: f32,
    /// Differential command per unit of steering stick.
    pub steering_gain: f32,
    /// Bound on each PID integral term, in command units.
    pub integral_limit: f32,
    /// Bound on the speed loop's drive-load integral, as a lean fraction.
    pub drive_integral_limit: f32,
    /// Maximum tilt reference at full speed error, in degrees.
    pub drive_tilt_limit_deg: f32,
    /// Wheel speed requested at full throttle, in rpm.
    pub drive_speed_limit_rpm: f32,
}

/// One tilt measurement: the fused angle and the rate that pairs with it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TiltSample {
    /// Fused pitch, in radians.
    pub angle_rad: f32,
    /// Pitch rate, in radians per second. The gyro is the preferred source.
    pub rate_rad_s: f32,
}

/// Cascade controller for the mainboard's speed mode.
#[derive(Clone, Copy, Debug)]
pub struct SpeedBalanceController {
    angle_pid: Pid,
    speed_pid: Pid,
    /// Previous pitch, for the finite-difference rate. `None` until the first
    /// update, so the derivative starts at zero instead of a step.
    previous_tilt_rad: Option<f32>,
    steering_gain: f32,
    drive_tilt_limit_deg: f32,
    drive_speed_limit_rpm: f32,
    drive_ki: f32,
    drive_integral_limit: f32,
    drive_trim: f32,
    previous_throttle: f32,
}

impl SpeedBalanceController {
    /// Creates a controller from a validated configuration.
    pub fn new(config: SpeedBalanceConfig) -> Result<Self, CoreError> {
        let drive_speed_limit_rpm = checked(config.drive_speed_limit_rpm)?;
        if drive_speed_limit_rpm <= 0.0 {
            return Err(CoreError::InvalidConfiguration);
        }
        let drive_ki = checked(config.drive_ki)?;
        let drive_integral_limit = checked(config.drive_integral_limit)?;
        if drive_ki < 0.0 || drive_integral_limit < 0.0 {
            return Err(CoreError::InvalidConfiguration);
        }
        Ok(Self {
            angle_pid: Pid::new(
                config.tilt_kp,
                config.tilt_ki,
                config.tilt_kd,
                -1.0,
                1.0,
                config.integral_limit,
            )?,
            speed_pid: Pid::new(
                config.speed_kp,
                config.speed_ki,
                config.speed_kd,
                -1.0,
                1.0,
                config.integral_limit,
            )?,
            previous_tilt_rad: None,
            steering_gain: checked(config.steering_gain)?,
            drive_tilt_limit_deg: checked(config.drive_tilt_limit_deg)?,
            drive_speed_limit_rpm,
            drive_ki,
            drive_integral_limit,
            drive_trim: 0.0,
            previous_throttle: 0.0,
        })
    }

    /// Replaces the loop gains and clears the controller state.
    ///
    /// The console `TUNE` command uses this to sweep gains without a reflash;
    /// the next armed session picks the new set up from a clean state.
    pub fn set_gains(&mut self, config: SpeedBalanceConfig) -> Result<(), CoreError> {
        *self = Self::new(config)?;
        Ok(())
    }

    /// Produces left and right wheel-speed commands for one balance step.
    ///
    /// `measured_speed_rpm` is the mean forward wheel speed from the mainboard
    /// feedback. Both loops always run: the inner angle loop holds the lean,
    /// the outer speed loop turns speed error into that lean reference. There
    /// is no useful "inner loop only" configuration in speed mode — a speed
    /// command proportional to tilt has no stiffness, so the robot would drift.
    ///
    /// The pitch rate is the finite difference of `tilt_rad` across `dt_s`.
    /// Prefer [`SpeedBalanceController::update_with_rate`] when the IMU exposes
    /// the gyro: differencing a quantised Euler angle is far noisier.
    pub fn update(
        &mut self,
        tilt_rad: f32,
        measured_speed_rpm: f32,
        throttle: f32,
        steering: f32,
        dt_s: f32,
        command_limit: f32,
    ) -> Result<WheelOutput, CoreError> {
        let tilt = checked(tilt_rad)?;
        let dt = checked(dt_s)?;
        if dt <= 0.0 {
            return Err(CoreError::OutOfRange);
        }
        let tilt_rate_rad_s = match self.previous_tilt_rad {
            Some(previous) => (tilt - previous) / dt,
            None => 0.0,
        };
        self.update_with_rate(
            TiltSample {
                angle_rad: tilt,
                rate_rad_s: tilt_rate_rad_s,
            },
            measured_speed_rpm,
            throttle,
            steering,
            dt,
            command_limit,
        )
    }

    /// Produces the wheel commands using an externally measured pitch rate.
    ///
    /// The balance task feeds the gyro here, so a future nonzero `tilt_kd`
    /// cannot amplify the quantisation noise of the fused angle.
    pub fn update_with_rate(
        &mut self,
        tilt: TiltSample,
        measured_speed_rpm: f32,
        throttle: f32,
        steering: f32,
        dt_s: f32,
        command_limit: f32,
    ) -> Result<WheelOutput, CoreError> {
        let tilt_angle = checked(tilt.angle_rad)?;
        let tilt_rate = checked(tilt.rate_rad_s)?;
        let measured_speed = checked(measured_speed_rpm)?;
        let throttle = setpoint_axis(throttle)?;
        let steering = setpoint_axis(steering)?;
        let limit = checked(command_limit)?;
        let dt = checked(dt_s)?;
        if limit < 0.0 || dt <= 0.0 {
            return Err(CoreError::OutOfRange);
        }
        self.previous_tilt_rad = Some(tilt_angle);

        let target_speed = throttle * self.drive_speed_limit_rpm;
        let speed_error = target_speed - measured_speed;
        // Trim only at standstill. While the operator drives, or the chassis is
        // still decelerating from a cruise, the integral stays frozen so a
        // tether or a held stick cannot store a lean. The band is a quarter of
        // the drive cap, wide enough to include the creep a residual pitch bias
        // produces at full speed_kp authority.
        let trim_now = throttle == 0.0 && measured_speed.abs() <= self.drive_speed_limit_rpm * 0.25;
        let lean_fraction = self.speed_pid.update_gated(speed_error, dt, trim_now)?;
        // Build drive lean against a sustained speed error, but drop it as soon
        // as the stick centres or reverses: a held tether must never leave a
        // stored lean for the release.
        if throttle == 0.0 || throttle * self.previous_throttle < 0.0 {
            self.drive_trim = 0.0;
        } else {
            self.drive_trim = clamp(
                self.drive_trim + self.drive_ki * speed_error * dt,
                -self.drive_integral_limit,
                self.drive_integral_limit,
            )?;
        }
        self.previous_throttle = throttle;
        let total_lean = clamp(lean_fraction + self.drive_trim, -1.0, 1.0)?;
        let reference_deg = self.drive_tilt_limit_deg * total_lean;
        let tilt_deg = tilt_angle.to_degrees();
        let rate_deg_s = tilt_rate.to_degrees();
        let error_deg = tilt_deg - reference_deg;
        let common = self.angle_pid.update_with_rate(error_deg, rate_deg_s, dt)?;
        let differential = clamp(steering * self.steering_gain, -1.0, 1.0)?;

        Ok(WheelOutput {
            left: clamp(common + differential, -limit, limit)?,
            right: clamp(common - differential, -limit, limit)?,
        })
    }

    /// Clears controller state, for example on a transition to `IDLE`.
    pub fn reset(&mut self) {
        self.angle_pid.reset();
        self.speed_pid.reset();
        self.previous_tilt_rad = None;
        self.drive_trim = 0.0;
        self.previous_throttle = 0.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn torque_controller() -> BalanceController {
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

    fn speed_config() -> SpeedBalanceConfig {
        SpeedBalanceConfig {
            tilt_kp: 0.01,
            tilt_ki: 0.0014,
            tilt_kd: 0.014,
            speed_kp: 0.00586,
            speed_ki: 0.00128,
            drive_ki: 0.0,
            speed_kd: 0.00007,
            steering_gain: 0.3,
            integral_limit: 0.5,
            drive_integral_limit: 0.5,
            drive_tilt_limit_deg: 6.0,
            drive_speed_limit_rpm: 60.0,
        }
    }

    fn speed_controller() -> SpeedBalanceController {
        SpeedBalanceController::new(speed_config()).unwrap()
    }

    #[test]
    fn forward_tilt_drives_both_wheels() {
        let output = torque_controller()
            .update(0.1, 0.0, 0.0, 0.0, 0.005, 1.0)
            .unwrap();
        assert!(output.left > 0.0);
        assert!(output.right > 0.0);
        assert_eq!(output.left, output.right);
    }

    #[test]
    fn throttle_shifts_the_pitch_reference() {
        // Leaning forward while asking for reverse should brake: the measured
        // pitch is above the reference, so the common torque is positive.
        let output = torque_controller()
            .update(0.2, 0.0, -1.0, 0.0, 0.005, 1.0)
            .unwrap();
        assert!(output.left > 0.0);
        assert!(output.right > 0.0);
    }

    #[test]
    fn steering_produces_a_differential() {
        // Positive steer is right: the left wheel speeds up, the right slows.
        let output = torque_controller()
            .update(0.0, 0.0, 0.0, 1.0, 0.005, 1.0)
            .unwrap();
        assert!(output.left > 0.0);
        assert!(output.right < 0.0);
    }

    #[test]
    fn torque_limit_is_respected() {
        let output = torque_controller()
            .update(1.0, 1.0, 1.0, 1.0, 0.005, 0.25)
            .unwrap();
        assert!(output.left >= -0.25 && output.left <= 0.25);
        assert!(output.right >= -0.25 && output.right <= 0.25);
    }

    #[test]
    fn non_finite_inputs_are_rejected() {
        assert_eq!(
            torque_controller().update(f32::NAN, 0.0, 0.0, 0.0, 0.005, 1.0),
            Err(CoreError::NonFiniteValue)
        );
        assert_eq!(
            torque_controller().update(0.0, f32::INFINITY, 0.0, 0.0, 0.005, 1.0),
            Err(CoreError::NonFiniteValue)
        );
        assert_eq!(
            torque_controller().update(0.0, 0.0, f32::NAN, 0.0, 0.005, 1.0),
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

    #[test]
    fn integral_limit_bounds_the_term_not_the_accumulator() {
        // ki = 0.5, so the raw accumulator reaches 1.0 when the term is 0.5.
        let mut pid = Pid::new(0.0, 0.5, 0.0, -1.0, 1.0, 0.5).unwrap();
        for _ in 0..1000 {
            let _ = pid.update(1.0, 0.01);
        }
        assert!((pid.integral() - 0.5).abs() < 1e-6);
    }

    #[test]
    fn speed_mode_level_robot_and_no_throttle_stay_idle() {
        let output = speed_controller()
            .update(0.0, 0.0, 0.0, 0.0, 0.005, 1.0)
            .unwrap();
        assert_eq!(output.left, 0.0);
        assert_eq!(output.right, 0.0);
    }

    #[test]
    fn speed_mode_forward_tilt_drives_both_wheels_forward() {
        let output = speed_controller()
            .update(0.1, 0.0, 0.0, 0.0, 0.005, 1.0)
            .unwrap();
        assert!(output.left > 0.0);
        assert!(output.right > 0.0);
        assert_eq!(output.left, output.right);
    }

    #[test]
    fn speed_mode_throttle_commands_a_forward_lean() {
        // Throttle sets a target speed; with the wheels still the speed error
        // asks for a forward lean. A level chassis then gets a negative common
        // command: the wheels move back, the chassis tips forward, and the
        // angle loop catches it.
        let output = speed_controller()
            .update(0.0, 0.0, 1.0, 0.0, 0.005, 1.0)
            .unwrap();
        assert!(output.left < 0.0);
        assert!(output.right < 0.0);
        assert_eq!(output.left, output.right);
    }

    #[test]
    fn speed_mode_steering_produces_a_differential() {
        // Positive steer is right: the left wheel speeds up, the right slows.
        let output = speed_controller()
            .update(0.0, 0.0, 0.0, 1.0, 0.005, 1.0)
            .unwrap();
        assert!(output.left > 0.0);
        assert!(output.right < 0.0);
    }

    #[test]
    fn speed_mode_command_limit_is_respected() {
        let output = speed_controller()
            .update(1.0, 0.0, 1.0, 1.0, 0.005, 0.25)
            .unwrap();
        assert!(output.left >= -0.25 && output.left <= 0.25);
        assert!(output.right >= -0.25 && output.right <= 0.25);
    }

    #[test]
    fn pitch_rate_is_the_finite_difference_of_tilt() {
        // Only the rate gain is active, so the command is `kd * rate`. The
        // first update seeds the difference with a zero rate; a step of 0.1 rad
        // over 0.1 s is 1 rad/s; a held pitch is a zero rate again.
        let mut config = speed_config();
        config.tilt_kp = 0.0;
        config.tilt_ki = 0.0;
        config.tilt_kd = 0.001;
        config.speed_kp = 0.0;
        config.speed_ki = 0.0;
        config.speed_kd = 0.0;
        let mut controller = SpeedBalanceController::new(config).unwrap();

        let seed = controller.update(0.0, 0.0, 0.0, 0.0, 0.1, 1.0).unwrap();
        assert_eq!(seed.left, 0.0);

        let step = controller.update(0.1, 0.0, 0.0, 0.0, 0.1, 1.0).unwrap();
        let expected = 0.001 * 1.0_f32.to_degrees();
        assert!((step.left - expected).abs() < 1e-5, "{}", step.left);

        let held = controller.update(0.1, 0.0, 0.0, 0.0, 0.1, 1.0).unwrap();
        assert_eq!(held.left, 0.0);
    }

    #[test]
    fn update_with_rate_uses_the_supplied_gyro_rate() {
        // The balance task feeds the gyro, so a steady pitch with a nonzero
        // measured rate must still drive the derivative term. The
        // finite-difference path would read zero here.
        let mut config = speed_config();
        config.tilt_kp = 0.0;
        config.tilt_ki = 0.0;
        config.tilt_kd = 0.001;
        config.speed_kp = 0.0;
        config.speed_ki = 0.0;
        config.speed_kd = 0.0;
        let mut controller = SpeedBalanceController::new(config).unwrap();

        let output = controller
            .update_with_rate(
                TiltSample {
                    angle_rad: 0.0,
                    rate_rad_s: 1.0,
                },
                0.0,
                0.0,
                0.0,
                0.1,
                1.0,
            )
            .unwrap();
        let expected = 0.001 * 1.0_f32.to_degrees();
        assert!((output.left - expected).abs() < 1e-5, "{}", output.left);
        assert_eq!(
            controller.update_with_rate(
                TiltSample {
                    angle_rad: 0.0,
                    rate_rad_s: f32::NAN,
                },
                0.0,
                0.0,
                0.0,
                0.1,
                1.0,
            ),
            Err(CoreError::NonFiniteValue)
        );
    }

    #[test]
    fn set_gains_rebuilds_the_controller_from_a_clean_state() {
        // Run the default controller first so it accumulates integral and rate
        // state; the new gains must not inherit either.
        let mut controller = speed_controller();
        let _ = controller.update(0.2, 0.0, 0.0, 0.0, 0.1, 1.0).unwrap();
        let _ = controller.update(0.3, 0.0, 0.0, 0.0, 0.1, 1.0).unwrap();

        let mut config = speed_config();
        config.tilt_kp = 0.0;
        config.tilt_ki = 1.0;
        config.tilt_kd = 0.0;
        config.speed_kp = 0.0;
        config.speed_ki = 0.0;
        config.speed_kd = 0.0;
        controller.set_gains(config).unwrap();

        let output = controller.update(0.01, 0.0, 0.0, 0.0, 0.1, 1.0).unwrap();
        let expected = 1.0 * 0.01_f32.to_degrees() * 0.1;
        assert!((output.left - expected).abs() < 1e-5, "{}", output.left);
    }

    #[test]
    fn speed_loop_full_stick_lean_stays_bounded_without_windup() {
        // A sustained full-stick error must not wind the standstill trim
        // integral up and store a lean: with the stick off-centre the trim
        // stays frozen, and this configuration disables the drive integral.
        let mut config = speed_config();
        config.tilt_kp = 0.1;
        config.tilt_ki = 0.0;
        config.tilt_kd = 0.0;
        config.speed_kp = 0.008;
        config.speed_ki = 0.001;
        config.speed_kd = 0.0;
        config.drive_tilt_limit_deg = 10.0;
        config.drive_speed_limit_rpm = 60.0;
        let mut controller = SpeedBalanceController::new(config).unwrap();
        let expected = -0.1 * (0.008 * 60.0 * 10.0);
        let first = controller.update(0.0, 0.0, 1.0, 0.0, 0.01, 1.0).unwrap();
        assert!((first.left - expected).abs() < 1e-4, "{}", first.left);
        for _ in 0..500 {
            let held = controller.update(0.0, 0.0, 1.0, 0.0, 0.01, 1.0).unwrap();
            assert!((held.left - expected).abs() < 1e-4, "{}", held.left);
        }
    }

    #[test]
    fn speed_loop_drive_integral_builds_bounded_lean_against_drag() {
        // A sustained full-stick speed error must add lean beyond the P-only
        // reference, reach the drive integral limit, and never exceed the full
        // drive tilt reference.
        let mut config = speed_config();
        config.tilt_kp = 0.1;
        config.tilt_ki = 0.0;
        config.tilt_kd = 0.0;
        config.speed_kp = 0.008;
        config.speed_ki = 0.001;
        config.drive_ki = 0.01;
        config.speed_kd = 0.0;
        config.drive_tilt_limit_deg = 10.0;
        config.drive_integral_limit = 0.6;
        config.drive_speed_limit_rpm = 60.0;
        let mut controller = SpeedBalanceController::new(config).unwrap();

        let first = controller.update(0.0, 0.0, 1.0, 0.0, 0.1, 1.0).unwrap();
        let mut last = first;
        for _ in 0..200 {
            last = controller.update(0.0, 0.0, 1.0, 0.0, 0.1, 1.0).unwrap();
        }
        assert!(
            last.left < first.left - 0.4,
            "first {} last {}",
            first.left,
            last.left
        );
        assert!(last.left >= -1.0, "{}", last.left);
        let held = controller.update(0.0, 0.0, 1.0, 0.0, 0.1, 1.0).unwrap();
        assert!(
            (held.left - last.left).abs() < 1e-5,
            "{} {}",
            held.left,
            last.left
        );
    }

    #[test]
    fn drive_integral_clears_when_the_stick_centres_or_reverses() {
        let mut config = speed_config();
        config.tilt_kp = 0.1;
        config.tilt_ki = 0.0;
        config.tilt_kd = 0.0;
        config.speed_kp = 0.008;
        config.speed_ki = 0.001;
        config.drive_ki = 0.01;
        config.speed_kd = 0.0;
        config.drive_tilt_limit_deg = 10.0;
        config.drive_integral_limit = 0.6;
        config.drive_speed_limit_rpm = 60.0;
        let mut controller = SpeedBalanceController::new(config).unwrap();
        for _ in 0..200 {
            let _ = controller.update(0.0, 0.0, 1.0, 0.0, 0.1, 1.0).unwrap();
        }
        let released = controller.update(0.0, 0.0, 0.0, 0.0, 0.1, 1.0).unwrap();
        assert!(released.left.abs() < 1e-5, "{}", released.left);

        for _ in 0..200 {
            let _ = controller.update(0.0, 0.0, 1.0, 0.0, 0.1, 1.0).unwrap();
        }
        let reversed = controller.update(0.0, 0.0, -1.0, 0.0, 0.1, 1.0).unwrap();
        let expected = 0.1 * (0.008 * 60.0 * 10.0);
        assert!(
            (reversed.left - expected).abs() < 1e-4,
            "expected {} got {}",
            expected,
            reversed.left
        );
    }

    #[test]
    fn speed_loop_trims_a_residual_pitch_bias_at_standstill() {
        // With the stick centred, a slow forward drift is the equilibrium of
        // the P-only loop against a pitch-zero bias. The bounded speed
        // integral must build a correcting lean reference that removes it.
        let mut config = speed_config();
        config.tilt_kp = 1.0;
        config.tilt_ki = 0.0;
        config.tilt_kd = 0.0;
        config.speed_kp = 0.008;
        config.speed_ki = 0.002;
        config.speed_kd = 0.0;
        config.drive_tilt_limit_deg = 10.0;
        config.drive_speed_limit_rpm = 60.0;
        let mut controller = SpeedBalanceController::new(config).unwrap();

        let first = controller.update(0.0, 5.0, 0.0, 0.0, 0.1, 1.0).unwrap();
        let mut last = first;
        for _ in 0..100 {
            last = controller.update(0.0, 5.0, 0.0, 0.0, 0.1, 1.0).unwrap();
        }
        // Drift forward (error -5 rpm) accumulates a positive lean reference,
        // so the tilt loop is asked to lean forward and speed the wheels up.
        assert!(
            last.left > first.left + 0.05,
            "first {} last {}",
            first.left,
            last.left
        );
    }

    #[test]
    fn speed_loop_trim_integral_freezes_above_the_standstill_band() {
        // Decelerating from a cruise must not bank a lean: above a quarter of
        // the drive cap the integral does not advance even at zero throttle.
        let mut config = speed_config();
        config.tilt_kp = 1.0;
        config.tilt_ki = 0.0;
        config.tilt_kd = 0.0;
        config.speed_kp = 0.008;
        config.speed_ki = 0.002;
        config.speed_kd = 0.0;
        config.drive_tilt_limit_deg = 10.0;
        config.drive_speed_limit_rpm = 60.0;
        let mut controller = SpeedBalanceController::new(config).unwrap();

        let first = controller.update(0.0, 30.0, 0.0, 0.0, 0.1, 1.0).unwrap();
        let mut last = first;
        for _ in 0..100 {
            last = controller.update(0.0, 30.0, 0.0, 0.0, 0.1, 1.0).unwrap();
        }
        assert!(
            (last.left - first.left).abs() < 1e-4,
            "{} {}",
            first.left,
            last.left
        );
    }

    #[test]
    fn speed_loop_leans_when_wheels_are_slow() {
        let output = speed_controller()
            .update(0.0, 0.0, 1.0, 0.0, 0.005, 1.0)
            .unwrap();
        assert!(output.left < 0.0 && output.right < 0.0);
    }

    #[test]
    fn speed_loop_brakes_when_wheels_are_fast() {
        let output = speed_controller()
            .update(0.0, 200.0, 0.0, 0.0, 0.005, 1.0)
            .unwrap();
        assert!(output.left > 0.0 && output.right > 0.0);
    }

    #[test]
    fn zero_drive_speed_limit_is_rejected() {
        assert!(matches!(
            SpeedBalanceController::new(SpeedBalanceConfig {
                drive_speed_limit_rpm: 0.0,
                ..speed_config()
            }),
            Err(CoreError::InvalidConfiguration)
        ));
    }

    #[test]
    fn negative_drive_integral_configuration_is_rejected() {
        for config in [
            SpeedBalanceConfig {
                drive_ki: -0.001,
                ..speed_config()
            },
            SpeedBalanceConfig {
                drive_integral_limit: -0.1,
                ..speed_config()
            },
        ] {
            assert!(matches!(
                SpeedBalanceController::new(config),
                Err(CoreError::InvalidConfiguration)
            ));
        }
    }

    #[test]
    fn speed_mode_non_finite_inputs_are_rejected() {
        for result in [
            speed_controller().update(f32::NAN, 0.0, 0.0, 0.0, 0.005, 1.0),
            speed_controller().update(0.0, f32::NAN, 0.0, 0.0, 0.005, 1.0),
            speed_controller().update(0.0, 0.0, f32::NAN, 0.0, 0.005, 1.0),
        ] {
            assert_eq!(result, Err(CoreError::NonFiniteValue));
        }
    }
}
