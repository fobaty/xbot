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
        self.advance(error, derivative, dt)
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
        self.advance(error, rate, dt)
    }

    fn advance(&mut self, error: f32, derivative: f32, dt: f32) -> Result<f32, CoreError> {
        self.integral_term = clamp(
            self.integral_term + self.ki * error * dt,
            -self.integral_limit,
            self.integral_limit,
        )?;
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
    /// Tilt-reference integral term per rpm-second.
    pub speed_ki: f32,
    /// Tilt-reference fraction per rpm per second of speed change.
    pub speed_kd: f32,
    /// Differential command per unit of steering stick.
    pub steering_gain: f32,
    /// Bound on each PID integral term, in command units.
    pub integral_limit: f32,
    /// Maximum tilt reference at full speed error, in degrees.
    pub drive_tilt_limit_deg: f32,
    /// Wheel speed requested at full throttle, in rpm.
    pub drive_speed_limit_rpm: f32,
    /// Fraction of the outer speed loop gain kept at zero throttle.
    ///
    /// The speed-to-lean feedback path is positive feedback through the angle
    /// loop. Its gain is set for drive authority and leaves little phase margin
    /// around 1 Hz when the wheels are stationary on the floor; scaling the loop
    /// down with centred sticks damps that standstill sway without changing the
    /// validated drive response.
    pub standstill_speed_scale: f32,
    /// Throttle magnitude at which the full outer speed loop gain returns.
    pub standstill_speed_blend_throttle: f32,
}

/// Post-arbitration linear setpoint rate limiter.
///
/// The Pico applies this after command arbitration to every source so normal
/// starts, stops, reversals and profile switches never step the controller
/// input. Safety stops bypass it by resetting or snapping the affected axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SetpointRamp {
    throttle: f32,
    steer: f32,
    throttle_per_s: f32,
    steer_per_s: f32,
}

impl SetpointRamp {
    pub fn new(throttle_per_s: f32, steer_per_s: f32) -> Result<Self, CoreError> {
        let throttle_per_s = checked(throttle_per_s)?;
        let steer_per_s = checked(steer_per_s)?;
        if throttle_per_s <= 0.0 || steer_per_s <= 0.0 {
            return Err(CoreError::OutOfRange);
        }
        Ok(Self {
            throttle: 0.0,
            steer: 0.0,
            throttle_per_s,
            steer_per_s,
        })
    }

    /// Zero-rate ramp used only as a fail-safe when configuration validation
    /// failed elsewhere; it holds both axes at zero instead of moving.
    pub const fn stopped() -> Self {
        Self {
            throttle: 0.0,
            steer: 0.0,
            throttle_per_s: 0.0,
            steer_per_s: 0.0,
        }
    }

    pub const fn throttle(&self) -> f32 {
        self.throttle
    }

    pub const fn steer(&self) -> f32 {
        self.steer
    }

    pub fn reset(&mut self) {
        self.throttle = 0.0;
        self.steer = 0.0;
    }

    /// Bypasses the throttle ramp for a protective stop on that axis while
    /// leaving the steering rate limit intact.
    pub fn snap_throttle(&mut self, throttle: f32) -> Result<(), CoreError> {
        self.throttle = setpoint_axis(throttle)?;
        Ok(())
    }

    /// Advances both axes toward validated targets and returns the applied
    /// pair. `step_s` is the controller update interval in seconds.
    pub fn update(
        &mut self,
        target_throttle: f32,
        target_steer: f32,
        step_s: f32,
    ) -> Result<(f32, f32), CoreError> {
        let target_throttle = setpoint_axis(target_throttle)?;
        let target_steer = setpoint_axis(target_steer)?;
        let step_s = checked(step_s)?;
        if step_s <= 0.0 {
            return Err(CoreError::OutOfRange);
        }
        let throttle_delta = checked(self.throttle_per_s * step_s)?;
        let steer_delta = checked(self.steer_per_s * step_s)?;
        self.throttle = slew_axis(self.throttle, target_throttle, throttle_delta)?;
        self.steer = slew_axis(self.steer, target_steer, steer_delta)?;
        Ok((self.throttle, self.steer))
    }
}

fn slew_axis(current: f32, target: f32, max_delta: f32) -> Result<f32, CoreError> {
    let difference = checked(target - current)?;
    let next = if difference > max_delta {
        checked(current + max_delta)?
    } else if difference < -max_delta {
        checked(current - max_delta)?
    } else {
        target
    };
    clamp(next, -1.0, 1.0)
}

/// Controller profile identifiers carried in `MOTION`.
pub const PROFILE_INACTIVE: u8 = 0;
/// Compiled speed PID cascade from `robot.toml` / bench `TUNE`.
pub const PROFILE_SPEED_CASCADE: u8 = 1;
/// Highest profile identifier this firmware accepts on the wire.
pub const PROFILE_MAX: u8 = PROFILE_SPEED_CASCADE;

/// Behavior-neutral controller diagnostics exposed in `MOTION`.
///
/// Values are cleared on reset and refreshed only after a successful
/// `update_with_rate`; reading them never changes control behavior.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpeedBalanceDiagnostics {
    pub target_speed_rpm: f32,
    pub lean_fraction: f32,
    pub reference_tilt_deg: f32,
    pub tilt_error_deg: f32,
    pub angle_integral: f32,
    pub common: f32,
    pub differential: f32,
    pub left: f32,
    pub right: f32,
}

impl SpeedBalanceDiagnostics {
    /// Zeroed diagnostics usable in `const` runtime initialization.
    pub const ZERO: Self = Self {
        target_speed_rpm: 0.0,
        lean_fraction: 0.0,
        reference_tilt_deg: 0.0,
        tilt_error_deg: 0.0,
        angle_integral: 0.0,
        common: 0.0,
        differential: 0.0,
        left: 0.0,
        right: 0.0,
    };
}

impl Default for SpeedBalanceDiagnostics {
    fn default() -> Self {
        Self::ZERO
    }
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
    standstill_speed_scale: f32,
    standstill_speed_blend_throttle: f32,
    diagnostics: SpeedBalanceDiagnostics,
}

impl SpeedBalanceController {
    /// Creates a controller from a validated configuration.
    pub fn new(config: SpeedBalanceConfig) -> Result<Self, CoreError> {
        let drive_speed_limit_rpm = checked(config.drive_speed_limit_rpm)?;
        let standstill_speed_scale = checked(config.standstill_speed_scale)?;
        let standstill_speed_blend_throttle = checked(config.standstill_speed_blend_throttle)?;
        if drive_speed_limit_rpm <= 0.0
            || !(0.0..=1.0).contains(&standstill_speed_scale)
            || standstill_speed_blend_throttle <= 0.0
            || standstill_speed_blend_throttle > 1.0
        {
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
            standstill_speed_scale,
            standstill_speed_blend_throttle,
            diagnostics: SpeedBalanceDiagnostics::default(),
        })
    }

    /// Smoothly restores the full outer-loop gain as throttle leaves centre.
    ///
    /// Scheduling on the commanded throttle, never on measured speed, keeps
    /// the standstill gain change out of the feedback path itself.
    fn speed_gain_scale(&self, throttle: f32) -> f32 {
        let blend = (throttle.abs() / self.standstill_speed_blend_throttle).clamp(0.0, 1.0);
        let smooth = blend * blend * (3.0 - 2.0 * blend);
        self.standstill_speed_scale + (1.0 - self.standstill_speed_scale) * smooth
    }

    /// Latest successful-update diagnostics. Pure observation: reading this
    /// never mutates controller or timing state.
    pub const fn diagnostics(&self) -> SpeedBalanceDiagnostics {
        self.diagnostics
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
        let gain_scale = self.speed_gain_scale(throttle);
        let lean_fraction = clamp(
            self.speed_pid.update(target_speed - measured_speed, dt)? * gain_scale,
            -1.0,
            1.0,
        )?;
        let reference_deg = self.drive_tilt_limit_deg * lean_fraction;
        let tilt_deg = tilt_angle.to_degrees();
        let rate_deg_s = tilt_rate.to_degrees();
        let error_deg = tilt_deg - reference_deg;
        let common = self.angle_pid.update_with_rate(error_deg, rate_deg_s, dt)?;
        let differential = clamp(steering * self.steering_gain, -1.0, 1.0)?;
        let left = clamp(common + differential, -limit, limit)?;
        let right = clamp(common - differential, -limit, limit)?;
        self.diagnostics = SpeedBalanceDiagnostics {
            target_speed_rpm: target_speed,
            lean_fraction,
            reference_tilt_deg: reference_deg,
            tilt_error_deg: error_deg,
            angle_integral: self.angle_pid.integral(),
            common,
            differential,
            left,
            right,
        };
        Ok(WheelOutput { left, right })
    }

    /// Clears controller state, for example on a transition to `IDLE`.
    pub fn reset(&mut self) {
        self.angle_pid.reset();
        self.speed_pid.reset();
        self.previous_tilt_rad = None;
        self.diagnostics = SpeedBalanceDiagnostics::default();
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
            speed_kd: 0.00007,
            steering_gain: 0.3,
            integral_limit: 0.5,
            drive_tilt_limit_deg: 6.0,
            drive_speed_limit_rpm: 60.0,
            standstill_speed_scale: 0.4,
            standstill_speed_blend_throttle: 0.6,
        }
    }

    fn speed_controller() -> SpeedBalanceController {
        SpeedBalanceController::new(speed_config()).unwrap()
    }

    #[test]
    fn setpoint_ramp_limits_normal_transitions_and_reversals() {
        let mut ramp = SetpointRamp::new(2.0, 4.0).unwrap();
        // A 10 ms step can move throttle by 0.02 and steer by 0.04 at most.
        assert_eq!(ramp.update(1.0, 1.0, 0.01).unwrap(), (0.02, 0.04));
        assert_eq!(ramp.update(1.0, 1.0, 0.01).unwrap(), (0.04, 0.08));

        // Reversal slews through zero instead of jumping sign.
        let mut ramp = SetpointRamp::new(2.0, 4.0).unwrap();
        for _ in 0..60 {
            ramp.update(1.0, 0.0, 0.01).unwrap();
        }
        assert_eq!(ramp.throttle(), 1.0);
        assert!((ramp.update(-1.0, 0.0, 0.01).unwrap().0 - 0.98).abs() < 1e-5);

        // Reset drops both axes to zero immediately for safety stops.
        ramp.reset();
        assert_eq!((ramp.throttle(), ramp.steer()), (0.0, 0.0));
    }

    #[test]
    fn setpoint_ramp_snap_axis_and_validation() {
        let mut ramp = SetpointRamp::new(2.0, 4.0).unwrap();
        ramp.update(0.5, 0.5, 0.2).unwrap();
        ramp.snap_throttle(0.0).unwrap();
        assert_eq!(ramp.throttle(), 0.0);
        assert_eq!(ramp.steer(), 0.5);
        assert_eq!(
            ramp.update(f32::NAN, 0.0, 0.01),
            Err(CoreError::NonFiniteValue)
        );
        assert_eq!(ramp.update(0.0, 0.0, 0.0), Err(CoreError::OutOfRange));
        assert_eq!(SetpointRamp::new(0.0, 1.0), Err(CoreError::OutOfRange));
        assert_eq!(
            SetpointRamp::new(1.0, f32::INFINITY),
            Err(CoreError::NonFiniteValue)
        );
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
    fn speed_loop_leans_when_wheels_are_slow() {
        let output = speed_controller()
            .update(0.0, 0.0, 1.0, 0.0, 0.005, 1.0)
            .unwrap();
        assert!(output.left < 0.0 && output.right < 0.0);
    }

    #[test]
    fn standstill_scales_the_outer_speed_loop_down_smoothly() {
        let mut config = speed_config();
        config.speed_ki = 0.0;
        config.speed_kd = 0.0;
        let expected = |throttle: f32, measured: f32, scale: f32| {
            let error = throttle * config.drive_speed_limit_rpm - measured;
            config.speed_kp * error * scale
        };
        let controller = || SpeedBalanceController::new(config).unwrap();

        let mut at_rest = controller();
        at_rest.update(0.0, 20.0, 0.0, 0.0, 0.01, 1.0).unwrap();
        let lean = at_rest.diagnostics().lean_fraction;
        assert!((lean - expected(0.0, 20.0, 0.4)).abs() < 1e-6, "{lean}");

        let mut half_blend = controller();
        half_blend.update(0.0, 20.0, 0.3, 0.0, 0.01, 1.0).unwrap();
        let lean = half_blend.diagnostics().lean_fraction;
        assert!((lean - expected(0.3, 20.0, 0.7)).abs() < 1e-6, "{lean}");

        let mut driving = controller();
        driving.update(0.0, 20.0, 0.6, 0.0, 0.01, 1.0).unwrap();
        let lean = driving.diagnostics().lean_fraction;
        assert!((lean - expected(0.6, 20.0, 1.0)).abs() < 1e-6, "{lean}");

        let mut reverse = controller();
        reverse.update(0.0, 20.0, -0.6, 0.0, 0.01, 1.0).unwrap();
        let lean = reverse.diagnostics().lean_fraction;
        assert!((lean - expected(-0.6, 20.0, 1.0)).abs() < 1e-6, "{lean}");
    }

    #[test]
    fn drive_gain_is_unchanged_above_the_blend_threshold() {
        let mut fixed = speed_config();
        fixed.standstill_speed_scale = 1.0;
        let mut scheduled_controller = SpeedBalanceController::new(speed_config()).unwrap();
        let mut fixed_controller = SpeedBalanceController::new(fixed).unwrap();
        for throttle in [0.6, 0.75, -0.6, 1.0] {
            let a = scheduled_controller
                .update(0.03, 12.0, throttle, 0.0, 0.01, 1.0)
                .unwrap();
            let b = fixed_controller
                .update(0.03, 12.0, throttle, 0.0, 0.01, 1.0)
                .unwrap();
            assert_eq!(a, b);
            assert_eq!(
                scheduled_controller.diagnostics().lean_fraction,
                fixed_controller.diagnostics().lean_fraction
            );
        }
    }

    #[test]
    fn invalid_standstill_gain_schedule_is_rejected() {
        for config in [
            SpeedBalanceConfig {
                standstill_speed_scale: -0.1,
                ..speed_config()
            },
            SpeedBalanceConfig {
                standstill_speed_scale: 1.1,
                ..speed_config()
            },
            SpeedBalanceConfig {
                standstill_speed_blend_throttle: 0.0,
                ..speed_config()
            },
            SpeedBalanceConfig {
                standstill_speed_blend_throttle: 1.1,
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
    fn diagnostics_track_successful_updates_without_changing_control() {
        let mut controller = speed_controller();
        assert_eq!(controller.diagnostics(), SpeedBalanceDiagnostics::default());
        let output = controller
            .update_with_rate(
                TiltSample {
                    angle_rad: 0.05,
                    rate_rad_s: -0.2,
                },
                20.0,
                0.5,
                -0.25,
                0.01,
                0.75,
            )
            .unwrap();
        let diagnostics = controller.diagnostics();
        assert_eq!(diagnostics.left, output.left);
        assert_eq!(diagnostics.right, output.right);
        assert_eq!(
            diagnostics.target_speed_rpm,
            0.5 * speed_config().drive_speed_limit_rpm
        );
        assert_eq!(
            diagnostics.reference_tilt_deg,
            speed_config().drive_tilt_limit_deg * diagnostics.lean_fraction
        );
        assert_eq!(
            diagnostics.tilt_error_deg,
            0.05_f32.to_degrees() - diagnostics.reference_tilt_deg
        );
        assert_eq!(
            diagnostics.differential,
            -0.25 * speed_config().steering_gain
        );
        // Reading diagnostics repeatedly is pure observation.
        assert_eq!(controller.diagnostics(), diagnostics);

        let failed = controller.update_with_rate(
            TiltSample {
                angle_rad: 0.1,
                rate_rad_s: f32::NAN,
            },
            0.0,
            0.0,
            0.0,
            0.01,
            1.0,
        );
        assert!(failed.is_err());
        assert_eq!(controller.diagnostics(), diagnostics);

        controller.reset();
        assert_eq!(controller.diagnostics(), SpeedBalanceDiagnostics::default());

        controller.set_gains(speed_config()).unwrap();
        assert_eq!(controller.diagnostics(), SpeedBalanceDiagnostics::default());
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
