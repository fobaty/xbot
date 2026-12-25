//! Pure control-state helpers. The mission service never arms the robot by
//! itself: it requests an arm heartbeat and the Pico decides.

use std::time::Instant;

use crate::state::{
    DRIVE_SPEED_LIMIT_RPM, MAINBOARD_RPM_PER_COMMAND, MAPPING_DRIVE_MAX_ACCEL_PER_S2,
    MAPPING_DRIVE_MAX_JERK_PER_S3, MAPPING_DRIVE_MAX_RATE_PER_S, MAPPING_DRIVE_MAX_STEER,
    MAPPING_DRIVE_MAX_THROTTLE, STEERING_GAIN, WHEEL_RADIUS_M,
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

/// Longest interval credited to one smoother step. A stalled tick loop must
/// not turn into a jump because no command arrived for a second.
const SMOOTH_MAX_STEP_SECS: f32 = 0.2;

/// Normalized-command approach gains for the mapping ramp. They shape the
/// third-order filter toward its capped target; the physical caps stay in
/// `robot.toml [mapping]`. The damping is chosen so the discrete ramp neither
/// overshoots a capped target nor needs a final jump to it.
const SMOOTH_POSITION_GAIN: f32 = 12.0;
const SMOOTH_VELOCITY_GAIN: f32 = 7.0;

/// Caps for the live mapping drive profile. Every value is a normalized
/// mission-axis unit (or that unit per second^2/^3).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MappingDriveLimits {
    pub max_throttle: f32,
    pub max_steer: f32,
    pub max_rate: f32,
    pub max_accel: f32,
    pub max_jerk: f32,
}

impl MappingDriveLimits {
    pub const fn from_robot() -> Self {
        Self {
            max_throttle: MAPPING_DRIVE_MAX_THROTTLE,
            max_steer: MAPPING_DRIVE_MAX_STEER,
            max_rate: MAPPING_DRIVE_MAX_RATE_PER_S,
            max_accel: MAPPING_DRIVE_MAX_ACCEL_PER_S2,
            max_jerk: MAPPING_DRIVE_MAX_JERK_PER_S3,
        }
    }

    fn usable(&self) -> bool {
        [
            self.max_throttle,
            self.max_steer,
            self.max_rate,
            self.max_accel,
            self.max_jerk,
        ]
        .iter()
        .all(|value| value.is_finite() && *value > 0.0)
            && self.max_throttle <= 1.0
            && self.max_steer <= 1.0
    }
}

#[derive(Clone, Debug, Default)]
struct AxisRamp {
    value: f32,
    rate: f32,
    accel: f32,
}

impl AxisRamp {
    fn reset(&mut self) {
        self.value = 0.0;
        self.rate = 0.0;
        self.accel = 0.0;
    }

    /// Follows `target` without ever exceeding it: zero, reversals and any
    /// reduction are written on the same tick, while an increase is a
    /// jerk-limited ramp capped by the profile. The safety direction is
    /// therefore immediate; only the approach to a larger command is shaped.
    fn step(&mut self, target: f32, dt: f32, max_value: f32, limits: &MappingDriveLimits) -> f32 {
        let target = if target.is_finite() {
            target.clamp(-max_value, max_value)
        } else {
            0.0
        };
        if !self.value.is_finite() || !self.rate.is_finite() || !self.accel.is_finite() {
            self.reset();
        }
        if target == 0.0 {
            self.reset();
            return 0.0;
        }
        if self.value != 0.0 && target.signum() != self.value.signum() {
            // Reversals pass through zero first instead of jumping across it.
            self.reset();
        } else if target.abs() <= self.value.abs() {
            self.value = target;
            self.rate = 0.0;
            self.accel = 0.0;
            return target;
        }
        if !dt.is_finite() || dt <= 0.0 {
            return self.value;
        }
        let sign = target.signum();
        let goal = target.abs();
        let mut position = (self.value * sign).max(0.0);
        let rate = (self.rate * sign).max(0.0);
        let accel = self.accel * sign;

        let error = goal - position;
        let desired_accel = (SMOOTH_POSITION_GAIN * error - SMOOTH_VELOCITY_GAIN * rate)
            .clamp(-limits.max_accel, limits.max_accel);
        let jerk_step = limits.max_jerk * dt;
        let next_accel = if accel < desired_accel {
            (accel + jerk_step).min(desired_accel)
        } else {
            (accel - jerk_step).max(desired_accel)
        };
        let next_rate = (rate + next_accel * dt).clamp(0.0, limits.max_rate);
        position = (position + next_rate * dt).min(goal);
        if position <= 0.0 {
            self.reset();
            return 0.0;
        }
        self.value = sign * position;
        self.rate = sign * next_rate;
        self.accel = sign * next_accel;
        self.value
    }
}

/// Smooths manual throttle and steer while a live mapping session is active.
///
/// The smoother is a mission-service layer only: it shapes the operator's
/// request before it enters the ordinary setpoint state, so the Pico's
/// balance loop, authority timeout and zero-command path stay unchanged.
#[derive(Clone, Debug, Default)]
pub struct MappingDriveSmoother {
    throttle: AxisRamp,
    steer: AxisRamp,
    last: Option<Instant>,
}

impl MappingDriveSmoother {
    pub fn reset(&mut self) {
        self.throttle.reset();
        self.steer.reset();
        self.last = None;
    }

    /// Returns the smoothed pair. Any zero, reversal or reduction is passed
    /// through on the same call.
    pub fn step(&mut self, now: Instant, throttle: f32, steer: f32) -> (f32, f32) {
        self.step_with(now, throttle, steer, &MappingDriveLimits::from_robot())
    }

    fn step_with(
        &mut self,
        now: Instant,
        throttle: f32,
        steer: f32,
        limits: &MappingDriveLimits,
    ) -> (f32, f32) {
        if !limits.usable() {
            self.reset();
            return (0.0, 0.0);
        }
        let dt = match self.last {
            Some(previous) => now
                .saturating_duration_since(previous)
                .as_secs_f32()
                .min(SMOOTH_MAX_STEP_SECS),
            None => 0.0,
        };
        self.last = Some(now);
        (
            self.throttle
                .step(throttle, dt, limits.max_throttle, limits),
            self.steer.step(steer, dt, limits.max_steer, limits),
        )
    }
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

    fn smooth_limits() -> MappingDriveLimits {
        MappingDriveLimits {
            max_throttle: 0.35,
            max_steer: 0.30,
            max_rate: 0.6,
            max_accel: 1.2,
            max_jerk: 6.0,
        }
    }

    #[test]
    fn mapping_ramp_starts_smoothly_and_respects_its_caps() {
        let start = Instant::now();
        let mut smoother = MappingDriveSmoother::default();
        let limits = smooth_limits();
        let dt = 0.05_f64;
        let mut previous = 0.0_f32;
        let mut rate = 0.0_f32;
        let mut accel = 0.0_f32;
        let mut values = Vec::new();
        for index in 0..80 {
            let now = start + std::time::Duration::from_secs_f64(index as f64 * dt);
            let (throttle, steer) = smoother.step_with(now, 1.0, -1.0, &limits);
            values.push(throttle);
            assert!(throttle <= limits.max_throttle + 1e-6, "{throttle}");
            assert!(throttle >= previous - 1e-7, "{throttle} after {previous}");
            let next_rate = (throttle - previous) / dt as f32;
            assert!(next_rate >= -1e-4, "{next_rate}");
            assert!(next_rate <= limits.max_rate + 1e-3, "{next_rate}");
            if index > 0 {
                let next_accel = (next_rate - rate) / dt as f32;
                assert!(next_accel.abs() <= limits.max_accel + 2e-3, "{next_accel}");
                if index > 1 {
                    let jerk = (next_accel - accel) / dt as f32;
                    assert!(jerk.abs() <= limits.max_jerk + 0.05, "{jerk}");
                }
                accel = next_accel;
            }
            rate = next_rate;
            previous = throttle;
            assert!(steer >= -limits.max_steer - 1e-6, "{steer}");
            assert!(steer <= 1e-7, "{steer}");
        }
        assert!((previous - limits.max_throttle).abs() < 1e-4, "{previous}");
    }

    #[test]
    fn mapping_ramp_release_and_reversal_are_immediate() {
        let start = Instant::now();
        let mut smoother = MappingDriveSmoother::default();
        let limits = smooth_limits();
        let dt = std::time::Duration::from_millis(50);
        let mut now = start;
        for _ in 0..80 {
            now += dt;
            smoother.step_with(now, 1.0, 1.0, &limits);
        }
        now += dt;
        let (held, steer) = smoother.step_with(now, 1.0, 1.0, &limits);
        assert!((held - limits.max_throttle).abs() < 1e-4);
        assert!((steer - limits.max_steer).abs() < 1e-4);

        // Releasing the stick is not ramped down: the operator's zero is
        // written on the same tick.
        now += dt;
        assert_eq!(smoother.step_with(now, 0.0, 0.0, &limits), (0.0, 0.0));
        // A reversal starts again from zero rather than crossing in one jump.
        now += dt;
        let (reverse, steer) = smoother.step_with(now, -1.0, -1.0, &limits);
        assert!(reverse > -limits.max_throttle && reverse < 0.0, "{reverse}");
        assert!(steer > -limits.max_steer && steer < 0.0, "{steer}");
        for _ in 0..80 {
            now += dt;
            smoother.step_with(now, -1.0, -1.0, &limits);
        }
        // A smaller command is obeyed immediately, cap included.
        now += dt;
        let (small, steer) = smoother.step_with(now, -0.1, -0.05, &limits);
        assert_eq!(small, -0.1);
        assert_eq!(steer, -0.05);
    }

    #[test]
    fn mapping_ramp_ignores_non_finite_and_stalled_intervals() {
        let start = Instant::now();
        let mut smoother = MappingDriveSmoother::default();
        let limits = smooth_limits();
        assert_eq!(
            smoother.step_with(start, f32::NAN, f32::INFINITY, &limits),
            (0.0, 0.0)
        );
        let mut now = start;
        for _ in 0..10 {
            now += std::time::Duration::from_millis(50);
            smoother.step_with(now, 1.0, 0.0, &limits);
        }
        let before = smoother.step_with(now, 1.0, 0.0, &limits).0;
        // A long wall-clock gap is credited at most the capped interval, so a
        // stalled tick loop never turns into a step jump.
        let late = now + std::time::Duration::from_secs(5);
        let after = smoother.step_with(late, 1.0, 0.0, &limits).0;
        let capped_step = limits.max_rate * SMOOTH_MAX_STEP_SECS + 1e-3;
        assert!(after - before <= capped_step, "{before} -> {after}");
        // Broken compiled limits fail safe to zero.
        let broken = MappingDriveLimits {
            max_accel: 0.0,
            ..smooth_limits()
        };
        assert_eq!(smoother.step_with(late, 1.0, 1.0, &broken), (0.0, 0.0));
    }

    #[test]
    fn the_robot_mapping_profile_is_usable() {
        assert!(MappingDriveLimits::from_robot().usable());
    }

    #[test]
    fn the_robot_scale_is_usable() {
        let scale = WheelScale::from_robot();
        assert!(scale.valid());
        // 60 rpm at a 82.5 mm wheel is about 0.52 m/s.
        assert!((scale.max_forward_mps - 0.5184).abs() < 0.001);
    }
}
