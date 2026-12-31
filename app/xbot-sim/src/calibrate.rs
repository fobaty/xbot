//! Deterministic bounded calibration of the longitudinal replay model.
//!
//! The caller supplies the initial model and an explicit min/max range for
//! every parameter; this module owns no robot numbers. Coordinate pattern
//! search minimizes the replay RMS speed error over the recording. The output
//! is an offline report only and never edits a recording, robot.toml, firmware
//! or a control path.

use std::fmt;
use std::fs::{self, File};
use std::io::BufReader;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};
use xbot_metrics::{read_recording, MotionRun};

use crate::replay::{replay_motion_run, replay_rms_error, LongitudinalModel, ReplayError};

/// Schema version of a calibration report.
pub const CALIBRATION_SCHEMA_VERSION: u32 = 1;

/// Inclusive search range for one model parameter.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct ParameterRange {
    pub min: f32,
    pub max: f32,
}

impl ParameterRange {
    fn validate(
        self,
        name: &'static str,
        positive: bool,
        non_negative: bool,
    ) -> Result<(), CalibrationError> {
        if !self.min.is_finite() || !self.max.is_finite() || self.min > self.max {
            return Err(CalibrationError::Invalid(name));
        }
        if positive && self.min <= 0.0 {
            return Err(CalibrationError::Invalid(name));
        }
        if non_negative && self.min < 0.0 {
            return Err(CalibrationError::Invalid(name));
        }
        Ok(())
    }

    fn contains(self, value: f32) -> bool {
        value >= self.min && value <= self.max
    }

    fn span(self) -> f32 {
        self.max - self.min
    }
}

/// Explicit search bounds for every longitudinal model parameter.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct CalibrationBounds {
    pub motor_tau_s: ParameterRange,
    pub actuator_delay_ms: ParameterRange,
    pub friction_accel_rpm_s2: ParameterRange,
    pub drag_per_s: ParameterRange,
    pub slope_accel_rpm_s2: ParameterRange,
    pub pitch_accel_per_deg_rpm_s2: ParameterRange,
    pub traction_accel_rpm_s2: ParameterRange,
    pub speed_quantization_rpm: ParameterRange,
}

impl CalibrationBounds {
    /// Validates ranges and requires the initial model inside every range.
    pub fn validate(&self, initial: &LongitudinalModel) -> Result<(), CalibrationError> {
        self.motor_tau_s.validate("motor_tau_s", true, false)?;
        self.actuator_delay_ms
            .validate("actuator_delay_ms", false, true)?;
        self.friction_accel_rpm_s2
            .validate("friction_accel_rpm_s2", false, true)?;
        self.drag_per_s.validate("drag_per_s", false, true)?;
        self.slope_accel_rpm_s2
            .validate("slope_accel_rpm_s2", false, false)?;
        self.pitch_accel_per_deg_rpm_s2
            .validate("pitch_accel_per_deg_rpm_s2", false, false)?;
        self.traction_accel_rpm_s2
            .validate("traction_accel_rpm_s2", true, false)?;
        self.speed_quantization_rpm
            .validate("speed_quantization_rpm", true, false)?;
        let pairs = [
            (self.motor_tau_s, initial.motor_tau_s, "motor_tau_s"),
            (
                self.actuator_delay_ms,
                initial.actuator_delay_ms,
                "actuator_delay_ms",
            ),
            (
                self.friction_accel_rpm_s2,
                initial.friction_accel_rpm_s2,
                "friction_accel_rpm_s2",
            ),
            (self.drag_per_s, initial.drag_per_s, "drag_per_s"),
            (
                self.slope_accel_rpm_s2,
                initial.slope_accel_rpm_s2,
                "slope_accel_rpm_s2",
            ),
            (
                self.pitch_accel_per_deg_rpm_s2,
                initial.pitch_accel_per_deg_rpm_s2,
                "pitch_accel_per_deg_rpm_s2",
            ),
            (
                self.traction_accel_rpm_s2,
                initial.traction_accel_rpm_s2,
                "traction_accel_rpm_s2",
            ),
            (
                self.speed_quantization_rpm,
                initial.speed_quantization_rpm,
                "speed_quantization_rpm",
            ),
        ];
        for (range, value, name) in pairs {
            if !range.contains(value) {
                return Err(CalibrationError::InitialOutOfBounds(name));
            }
        }
        Ok(())
    }

    fn ranges(&self) -> [ParameterRange; PARAMETER_COUNT] {
        [
            self.motor_tau_s,
            self.actuator_delay_ms,
            self.friction_accel_rpm_s2,
            self.drag_per_s,
            self.slope_accel_rpm_s2,
            self.pitch_accel_per_deg_rpm_s2,
            self.traction_accel_rpm_s2,
            self.speed_quantization_rpm,
        ]
    }
}

/// Calibration failures.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CalibrationError {
    /// Model or tolerance validation failed while replaying.
    Replay(ReplayError),
    /// A search bound is malformed or violates the model domain.
    Invalid(&'static str),
    /// The initial model lies outside its declared search range.
    InitialOutOfBounds(&'static str),
    /// A model, bounds or recording file could not be read.
    Io { path: PathBuf, message: String },
    /// A model or bounds JSON document is invalid.
    Json { path: PathBuf, message: String },
    /// The requested number of search rounds is zero.
    ZeroRounds,
}

impl fmt::Display for CalibrationError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Replay(error) => write!(formatter, "{error}"),
            Self::Invalid(name) => write!(formatter, "invalid calibration bound '{name}'"),
            Self::InitialOutOfBounds(name) => {
                write!(
                    formatter,
                    "initial model '{name}' is outside its search bounds"
                )
            }
            Self::Io { path, message } => {
                write!(formatter, "cannot read {}: {message}", path.display())
            }
            Self::Json { path, message } => {
                write!(formatter, "invalid JSON in {}: {message}", path.display())
            }
            Self::ZeroRounds => formatter.write_str("calibration rounds must be at least 1"),
        }
    }
}

impl std::error::Error for CalibrationError {}

impl From<ReplayError> for CalibrationError {
    fn from(error: ReplayError) -> Self {
        Self::Replay(error)
    }
}

/// Summary of one deterministic calibration run.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct CalibrationReport {
    pub schema_version: u32,
    pub tool: String,
    pub run: String,
    pub frames_total: usize,
    pub frames_used: usize,
    pub duration_s: f32,
    pub tolerance_rpm: f32,
    pub trusted: bool,
    pub initial_model: LongitudinalModel,
    pub initial_rms_error_rpm: f32,
    pub calibrated_model: LongitudinalModel,
    pub calibrated_rms_error_rpm: f32,
    pub calibrated_max_abs_error_rpm: f32,
    pub evaluations: u64,
    pub rounds: u32,
    pub bounds: CalibrationBounds,
    pub note: String,
}

/// Loads a recording, initial model and bounds, then runs bounded calibration.
pub fn calibrate_file(
    path: &Path,
    initial: &LongitudinalModel,
    bounds: &CalibrationBounds,
    tolerance_rpm: f32,
    rounds: u32,
) -> Result<CalibrationReport, CalibrationError> {
    let file = File::open(path).map_err(|error| CalibrationError::Io {
        path: path.to_owned(),
        message: error.to_string(),
    })?;
    let run = read_recording(BufReader::new(file)).map_err(|error| CalibrationError::Io {
        path: path.to_owned(),
        message: error.to_string(),
    })?;
    let name = path
        .file_name()
        .and_then(|name| name.to_str())
        .unwrap_or("recording")
        .to_owned();
    calibrate_run(&run, &name, initial, bounds, tolerance_rpm, rounds)
}

/// Calibrates the longitudinal model against a parsed motion run.
pub fn calibrate_run(
    run: &MotionRun,
    run_name: &str,
    initial: &LongitudinalModel,
    bounds: &CalibrationBounds,
    tolerance_rpm: f32,
    rounds: u32,
) -> Result<CalibrationReport, CalibrationError> {
    if rounds == 0 {
        return Err(CalibrationError::ZeroRounds);
    }
    if !tolerance_rpm.is_finite() || tolerance_rpm <= 0.0 {
        return Err(CalibrationError::Invalid("tolerance_rpm"));
    }
    initial.validate()?;
    bounds.validate(initial)?;
    let initial_rms_error_rpm = replay_rms_error(run, initial)?;
    let ranges = bounds.ranges();
    let mut best = *initial;
    let mut best_rms = initial_rms_error_rpm;
    let mut evaluations = 1_u64;
    let mut step_fraction = 0.25_f32;
    let mut completed_rounds = 0_u32;

    for round in 0..rounds {
        let mut improved = false;
        for (index, range) in ranges.iter().copied().enumerate() {
            let span = range.span();
            if span <= 0.0 {
                continue;
            }
            for direction in [-1.0_f32, 1.0_f32] {
                let current = parameter(&best, index);
                let delta = direction * span * step_fraction;
                let value = (current + delta).clamp(range.min, range.max);
                if value == current {
                    continue;
                }
                let mut candidate = best;
                set_parameter(&mut candidate, index, value);
                let rms = replay_rms_error(run, &candidate)?;
                evaluations += 1;
                if rms < best_rms {
                    best = candidate;
                    best_rms = rms;
                    improved = true;
                }
            }
        }
        completed_rounds = round + 1;
        if !improved {
            step_fraction *= 0.5;
            if step_fraction < 1e-4 {
                break;
            }
        }
    }

    let final_replay = replay_motion_run(run, run_name, &best, tolerance_rpm)?;
    let trusted = final_replay.report.trusted;
    Ok(CalibrationReport {
        schema_version: CALIBRATION_SCHEMA_VERSION,
        tool: format!("xbot-sim {}", env!("CARGO_PKG_VERSION")),
        run: run_name.to_owned(),
        frames_total: final_replay.report.frames_total,
        frames_used: final_replay.report.frames_used,
        duration_s: final_replay.report.duration_s,
        tolerance_rpm,
        trusted,
        initial_model: *initial,
        initial_rms_error_rpm,
        calibrated_model: best,
        calibrated_rms_error_rpm: final_replay.report.rms_error_rpm,
        calibrated_max_abs_error_rpm: final_replay.report.max_abs_error_rpm,
        evaluations,
        rounds: completed_rounds,
        bounds: *bounds,
        note: "offline calibration only: the reported bounds and model are evidence for review, not robot numbers; no recording, robot.toml, firmware or control path is edited".to_owned(),
    })
}

/// Reads a longitudinal model JSON document.
pub fn read_model(path: &Path) -> Result<LongitudinalModel, CalibrationError> {
    let text = fs::read_to_string(path).map_err(|error| CalibrationError::Io {
        path: path.to_owned(),
        message: error.to_string(),
    })?;
    serde_json::from_str(&text).map_err(|error| CalibrationError::Json {
        path: path.to_owned(),
        message: error.to_string(),
    })
}

/// Reads a calibration bounds JSON document.
pub fn read_bounds(path: &Path) -> Result<CalibrationBounds, CalibrationError> {
    let text = fs::read_to_string(path).map_err(|error| CalibrationError::Io {
        path: path.to_owned(),
        message: error.to_string(),
    })?;
    serde_json::from_str(&text).map_err(|error| CalibrationError::Json {
        path: path.to_owned(),
        message: error.to_string(),
    })
}

const PARAMETER_COUNT: usize = 8;

fn parameter(model: &LongitudinalModel, index: usize) -> f32 {
    match index {
        0 => model.motor_tau_s,
        1 => model.actuator_delay_ms,
        2 => model.friction_accel_rpm_s2,
        3 => model.drag_per_s,
        4 => model.slope_accel_rpm_s2,
        5 => model.pitch_accel_per_deg_rpm_s2,
        6 => model.traction_accel_rpm_s2,
        7 => model.speed_quantization_rpm,
        _ => unreachable!("parameter index is bounded by PARAMETER_COUNT"),
    }
}

fn set_parameter(model: &mut LongitudinalModel, index: usize, value: f32) {
    match index {
        0 => model.motor_tau_s = value,
        1 => model.actuator_delay_ms = value,
        2 => model.friction_accel_rpm_s2 = value,
        3 => model.drag_per_s = value,
        4 => model.slope_accel_rpm_s2 = value,
        5 => model.pitch_accel_per_deg_rpm_s2 = value,
        6 => model.traction_accel_rpm_s2 = value,
        7 => model.speed_quantization_rpm = value,
        _ => unreachable!("parameter index is bounded by PARAMETER_COUNT"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn model() -> LongitudinalModel {
        LongitudinalModel {
            motor_tau_s: 0.2,
            actuator_delay_ms: 0.0,
            friction_accel_rpm_s2: 0.0,
            drag_per_s: 0.0,
            slope_accel_rpm_s2: 0.0,
            pitch_accel_per_deg_rpm_s2: 0.0,
            traction_accel_rpm_s2: 1000.0,
            speed_quantization_rpm: 0.01,
        }
    }

    fn bounds() -> CalibrationBounds {
        let range = ParameterRange { min: 0.0, max: 0.0 };
        CalibrationBounds {
            motor_tau_s: ParameterRange {
                min: 0.05,
                max: 1.0,
            },
            actuator_delay_ms: range,
            friction_accel_rpm_s2: range,
            drag_per_s: range,
            slope_accel_rpm_s2: range,
            pitch_accel_per_deg_rpm_s2: range,
            traction_accel_rpm_s2: ParameterRange {
                min: 1000.0,
                max: 1000.0,
            },
            speed_quantization_rpm: ParameterRange {
                min: 0.01,
                max: 0.01,
            },
        }
    }

    #[test]
    fn bounds_require_the_initial_model_inside_every_range() {
        let mut initial = model();
        let bounds = bounds();
        assert!(bounds.validate(&initial).is_ok());
        initial.motor_tau_s = 2.0;
        assert_eq!(
            bounds.validate(&initial),
            Err(CalibrationError::InitialOutOfBounds("motor_tau_s"))
        );
    }

    #[test]
    fn bounds_reject_inverted_and_domain_invalid_ranges() {
        let initial = model();
        let mut bad = bounds();
        bad.motor_tau_s = ParameterRange { min: 0.5, max: 0.1 };
        assert_eq!(
            bad.validate(&initial),
            Err(CalibrationError::Invalid("motor_tau_s"))
        );
        let mut bad = bounds();
        bad.motor_tau_s.min = 0.0;
        assert_eq!(
            bad.validate(&initial),
            Err(CalibrationError::Invalid("motor_tau_s"))
        );
        let mut bad = bounds();
        bad.drag_per_s.min = -1.0;
        assert_eq!(
            bad.validate(&initial),
            Err(CalibrationError::Invalid("drag_per_s"))
        );
    }
}
