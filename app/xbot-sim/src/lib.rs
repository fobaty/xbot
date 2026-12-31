//! Balance-gain design from a measured plant, plus a closed-loop sanity check.
//!
//! One number the firmware cannot know is how much angular acceleration a unit
//! of normalised torque produces (`K`). The bench measures it once with the
//! open-loop `MOTOR` test. With `K` and the centre-of-mass height `h` the
//! inverted-pendulum model is fully determined:
//!
//! ```text
//! tilt'' = (g / h) * tilt - K * torque
//! ```
//!
//! so a requested closed-loop shape converts directly to `[control]` gains:
//!
//! ```text
//! tilt_kp        = (omega_n^2 + g / h) / K
//! tilt_rate_gain = 2 * zeta * omega_n / K
//! tilt_ki = 0, tilt_kd = 0
//! ```
//!
//! This crate owns no robot numbers: every value is passed in, and the printed
//! block is meant to be pasted into `robot.toml`. The balance simulation uses
//! the ideal plant above, so it shows stability, settling and saturation only;
//! it does not model friction, actuator delay or wheel slip. The separate
//! [`replay`] module adds an offline longitudinal speed model with explicit
//! friction, slope, pitch, delay, traction and quantization parameters for
//! checking a recorded trace.

use std::fmt;

use xbot_core::control::{BalanceConfig, BalanceController};
use xbot_core::units::{checked, degrees_to_radians, radians_to_degrees};
use xbot_core::CoreError;

pub mod calibrate;
pub mod cli;
pub mod filter;
pub mod replay;
pub mod residual;
pub mod simplex;

pub use calibrate::{
    calibrate_file, calibrate_run, read_bounds, read_model, CalibrationBounds, CalibrationError,
    CalibrationReport, ParameterRange, CALIBRATION_SCHEMA_VERSION,
};
pub use filter::{
    filter_file, read_limits, CandidateMetrics, FilterError, FilterLimits, FilterReport,
    FilteredCandidate, FILTER_SCHEMA_VERSION,
};
pub use replay::{
    replay_file, replay_motion_run, LongitudinalModel, ReplayError, ReplayReport, ReplayResult,
    ReplaySample, REPLAY_SCHEMA_VERSION,
};

/// Standard gravity, m/s². A physical constant, not a tunable robot number.
pub const GRAVITY_MPS2: f32 = 9.81;

/// Tilt beyond which the ideal simulator declares the loop diverged, degrees.
pub const DIVERGENCE_LIMIT_DEG: f32 = 45.0;

/// What the bench measured and what the operator wants from the loop.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tuning {
    /// Angular acceleration per unit of normalised torque, 1/s².
    pub accel_per_torque: f32,
    /// Centre of mass above the axle, metres.
    pub com_height_m: f32,
    /// Requested closed-loop natural frequency, rad/s.
    pub omega_n: f32,
    /// Requested closed-loop damping ratio, dimensionless.
    pub zeta: f32,
    /// `[control] torque_limit`, the authority cap used in the simulation.
    pub torque_limit: f32,
    /// `[control] drive_tilt_limit_deg`, the pitch reference at full throttle.
    pub drive_tilt_limit_deg: f32,
    /// `[control] steering_gain`; independent of the pitch loop.
    pub steering_gain: f32,
    /// `[control] integral_limit`; the integrator starts at zero and stays off.
    pub integral_limit: f32,
}

/// Rejected tuning inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DesignError {
    /// A gain input was zero, negative or not finite.
    Invalid(&'static str),
    /// Torque and pitch rate share a sign, so no gain set can stabilise it.
    InvertedSign,
    /// The core rejected the derived configuration.
    Core(CoreError),
}

impl fmt::Display for DesignError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Invalid(name) => write!(formatter, "{name} must be finite and positive"),
            Self::InvertedSign => formatter.write_str(
                "torque and pitch rate share a sign; fix the pitch/gyro or drive direction \
                 before tuning gains",
            ),
            Self::Core(error) => write!(formatter, "invalid configuration: {error}"),
        }
    }
}

impl std::error::Error for DesignError {}

impl From<CoreError> for DesignError {
    fn from(error: CoreError) -> Self {
        Self::Core(error)
    }
}

/// One simulated balance step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    pub time_s: f32,
    pub tilt_deg: f32,
    pub torque: f32,
}

/// Closed-loop result for one scenario.
#[derive(Clone, Debug, PartialEq)]
pub struct Simulation {
    pub samples: Vec<Sample>,
    /// Steps where the controller asked for more than the cap allowed.
    pub saturated_steps: usize,
    /// The loop left the linear region instead of settling.
    pub diverged: bool,
    /// Final peak tilt is inside the settling band.
    pub settled: bool,
    /// Largest |tilt| over the last fifth of the run, degrees.
    pub late_peak_deg: f32,
    /// Largest |tilt| anywhere in the run, degrees.
    pub peak_deg: f32,
    /// Largest |torque| requested, before the cap.
    pub peak_torque: f32,
}

/// Starting conditions for the simulation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Scenario {
    pub initial_tilt_deg: f32,
    pub dt_s: f32,
    pub duration_s: f32,
    pub throttle: f32,
    pub steering: f32,
}

impl Tuning {
    /// Derives the six `[control]` gains for the requested closed-loop shape.
    pub fn gains(&self) -> Result<BalanceConfig, DesignError> {
        let measured = checked(self.accel_per_torque).map_err(|_| DesignError::Invalid("K"))?;
        let height = checked(self.com_height_m).map_err(|_| DesignError::Invalid("h"))?;
        let omega = checked(self.omega_n).map_err(|_| DesignError::Invalid("omega_n"))?;
        let zeta = checked(self.zeta).map_err(|_| DesignError::Invalid("zeta"))?;
        if measured <= 0.0 {
            return Err(DesignError::InvertedSign);
        }
        if height <= 0.0 {
            return Err(DesignError::Invalid("h"));
        }
        if omega <= 0.0 {
            return Err(DesignError::Invalid("omega_n"));
        }
        if zeta <= 0.0 {
            return Err(DesignError::Invalid("zeta"));
        }
        let unstable_pole = GRAVITY_MPS2 / height;
        let config = BalanceConfig {
            tilt_kp: (omega * omega + unstable_pole) / measured,
            tilt_ki: 0.0,
            tilt_kd: 0.0,
            tilt_rate_gain: 2.0 * zeta * omega / measured,
            steering_gain: self.steering_gain,
            integral_limit: self.integral_limit,
            drive_tilt_limit_deg: self.drive_tilt_limit_deg,
        };
        BalanceController::new(config)?;
        Ok(config)
    }

    /// Unstable pole of the plant, 1/s². Reported so the margin is visible.
    pub fn unstable_pole(&self) -> f32 {
        GRAVITY_MPS2 / self.com_height_m
    }
}

/// Runs the ideal plant with the real balance controller.
pub fn simulate(
    tuning: &Tuning,
    config: BalanceConfig,
    scenario: &Scenario,
) -> Result<Simulation, CoreError> {
    let unstable_pole = checked(tuning.unstable_pole())?;
    let accel_per_torque = checked(tuning.accel_per_torque)?;
    let dt = checked(scenario.dt_s)?;
    if dt <= 0.0 {
        return Err(CoreError::OutOfRange);
    }
    let steps = (scenario.duration_s / dt).round() as usize;
    if steps == 0 {
        return Err(CoreError::OutOfRange);
    }
    let mut controller = BalanceController::new(config)?;
    let mut tilt = degrees_to_radians(scenario.initial_tilt_deg)?;
    let mut tilt_rate = 0.0_f32;
    let mut samples = Vec::with_capacity(steps + 1);
    let mut saturated_steps = 0;
    let mut peak_torque = 0.0_f32;
    let mut late_peak_deg = 0.0_f32;
    let mut peak_deg = 0.0_f32;
    let mut diverged = false;

    for step in 0..=steps {
        let time_s = step as f32 * dt;
        let output = controller.update(
            tilt,
            tilt_rate,
            scenario.throttle,
            scenario.steering,
            dt,
            tuning.torque_limit,
        )?;
        let torque = (output.left + output.right) / 2.0;
        peak_torque = peak_torque.max(torque.abs());
        if torque.abs() >= tuning.torque_limit {
            saturated_steps += 1;
        }
        let tilt_deg = radians_to_degrees(tilt)?;
        peak_deg = peak_deg.max(tilt_deg.abs());
        samples.push(Sample {
            time_s,
            tilt_deg,
            torque,
        });
        if tilt_deg.abs() > DIVERGENCE_LIMIT_DEG {
            diverged = true;
            break;
        }
        if time_s >= scenario.duration_s * 0.8 {
            late_peak_deg = late_peak_deg.max(tilt_deg.abs());
        }
        // Ideal inverted pendulum, semi-implicit Euler.
        let acceleration = unstable_pole * tilt - accel_per_torque * torque;
        tilt_rate += acceleration * dt;
        tilt += tilt_rate * dt;
    }

    Ok(Simulation {
        samples,
        saturated_steps,
        diverged,
        settled: !diverged && late_peak_deg <= SETTLE_BAND_DEG,
        late_peak_deg,
        peak_deg,
        peak_torque,
    })
}

/// A loop counts as settled when the last fifth stays inside this band.
pub const SETTLE_BAND_DEG: f32 = 0.5;

/// Renders a complete, paste-ready `[control]` table.
pub fn render_control_block(config: &BalanceConfig, torque_limit: f32) -> String {
    let mut text = String::from(
        "# TORQUE MODE ONLY: the current mainboard build is SPD_MODE.\n\
         # Do not paste this block while CTRL_MOD_REQ = SPD_MODE.\n\
         [control]\n",
    );
    text.push_str(&format!("torque_limit = {torque_limit:.2}\n"));
    text.push_str(&format!(
        "drive_tilt_limit_deg = {:.1}\n",
        config.drive_tilt_limit_deg
    ));
    text.push_str(&format!("tilt_kp = {:.4}\n", config.tilt_kp));
    text.push_str(&format!("tilt_ki = {:.4}\n", config.tilt_ki));
    text.push_str(&format!("tilt_kd = {:.4}\n", config.tilt_kd));
    text.push_str(&format!("tilt_rate_gain = {:.4}\n", config.tilt_rate_gain));
    text.push_str(&format!("steering_gain = {:.4}\n", config.steering_gain));
    text.push_str(&format!("integral_limit = {:.4}\n", config.integral_limit));
    text
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tuning() -> Tuning {
        Tuning {
            accel_per_torque: 40.0,
            com_height_m: 0.20,
            omega_n: 7.0,
            zeta: 0.7,
            torque_limit: 0.20,
            drive_tilt_limit_deg: 6.0,
            steering_gain: 0.3,
            integral_limit: 0.1,
        }
    }

    fn scenario() -> Scenario {
        Scenario {
            initial_tilt_deg: 3.0,
            dt_s: 0.005,
            duration_s: 5.0,
            throttle: 0.0,
            steering: 0.0,
        }
    }

    #[test]
    fn gains_reproduce_the_requested_poles() {
        let tuning = tuning();
        let config = tuning.gains().unwrap();
        let a = tuning.unstable_pole();
        let omega_squared = tuning.accel_per_torque * config.tilt_kp - a;
        assert!((omega_squared.sqrt() - tuning.omega_n).abs() < 1e-3);
        let damping = tuning.accel_per_torque * config.tilt_rate_gain / (2.0 * tuning.omega_n);
        assert!((damping - tuning.zeta).abs() < 1e-3);
    }

    #[test]
    fn designed_loop_settles_from_a_small_tilt() {
        let tuning = tuning();
        let config = tuning.gains().unwrap();
        let run = simulate(&tuning, config, &scenario()).unwrap();
        assert!(!run.diverged);
        assert!(run.settled, "late peak {} deg", run.late_peak_deg);
        assert!(run.samples.last().unwrap().tilt_deg.abs() < 0.5);
    }

    #[test]
    fn too_little_torque_never_settles() {
        let mut tuning = tuning();
        tuning.torque_limit = 0.01;
        let config = tuning.gains().unwrap();
        let run = simulate(&tuning, config, &scenario()).unwrap();
        assert!(run.saturated_steps > 0);
        assert!(!run.settled);
    }

    #[test]
    fn inverted_plant_is_refused() {
        let mut tuning = tuning();
        tuning.accel_per_torque = -40.0;
        assert_eq!(tuning.gains(), Err(DesignError::InvertedSign));
    }

    #[test]
    fn inputs_must_be_positive() {
        for broken in [
            Tuning {
                com_height_m: 0.0,
                ..tuning()
            },
            Tuning {
                omega_n: 0.0,
                ..tuning()
            },
            Tuning {
                zeta: -0.5,
                ..tuning()
            },
        ] {
            assert!(matches!(broken.gains(), Err(DesignError::Invalid(_))));
        }
    }

    #[test]
    fn printed_block_has_every_required_key() {
        let tuning = tuning();
        let block = render_control_block(&tuning.gains().unwrap(), tuning.torque_limit);
        for key in [
            "torque_limit",
            "drive_tilt_limit_deg",
            "tilt_kp",
            "tilt_ki",
            "tilt_kd",
            "tilt_rate_gain",
            "steering_gain",
            "integral_limit",
        ] {
            assert!(block.contains(key), "missing {key}");
        }
    }
}
