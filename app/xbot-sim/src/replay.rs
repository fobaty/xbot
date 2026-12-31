//! Offline longitudinal replay model and recording check.
//!
//! The model predicts forward wheel speed from a recorded throttle command and
//! pitch trace. It adds rolling friction, linear drag, a signed slope
//! disturbance, pitch coupling, actuator transport delay, bounded traction
//! acceleration and speed-sensor quantization. Every parameter is explicit;
//! this module owns no robot numbers and never edits a recording, robot.toml,
//! firmware or a control path.

use std::collections::VecDeque;
use std::fmt;
use std::fs::File;
use std::io::BufReader;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};
use xbot_metrics::{read_recording, MotionRun};

/// Schema version of a replay report.
pub const REPLAY_SCHEMA_VERSION: u32 = 1;

/// Longitudinal plant parameters, all supplied by the caller.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct LongitudinalModel {
    /// First-order motor/speed-loop time constant, seconds.
    pub motor_tau_s: f32,
    /// Transport delay applied to the throttle command, milliseconds.
    pub actuator_delay_ms: f32,
    /// Constant rolling deceleration opposing motion, rpm/s².
    pub friction_accel_rpm_s2: f32,
    /// Linear drag coefficient, 1/s.
    pub drag_per_s: f32,
    /// Signed slope acceleration disturbance, rpm/s².
    pub slope_accel_rpm_s2: f32,
    /// Acceleration contribution per degree of measured pitch, rpm/s²/deg.
    pub pitch_accel_per_deg_rpm_s2: f32,
    /// Magnitude cap on longitudinal acceleration (bounded traction), rpm/s².
    pub traction_accel_rpm_s2: f32,
    /// Speed measurement quantization step, rpm.
    pub speed_quantization_rpm: f32,
}

/// Errors from replay validation or recording parsing.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ReplayError {
    /// A model or tolerance parameter is invalid.
    Invalid(&'static str),
    /// The recording could not be opened or read.
    Io { path: PathBuf, message: String },
    /// The recording failed JSONL validation.
    Recording { path: PathBuf, message: String },
    /// The recording has fewer than two usable frames.
    TooShort,
    /// Frame uptime timestamps are not strictly increasing.
    NonMonotonic(u64),
    /// A recorded numeric field needed for replay is not finite.
    NonFinite(&'static str),
}

impl fmt::Display for ReplayError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Invalid(name) => write!(formatter, "{name} must be finite and in range"),
            Self::Io { path, message } => {
                write!(formatter, "cannot read {}: {message}", path.display())
            }
            Self::Recording { path, message } => {
                write!(formatter, "invalid recording {}: {message}", path.display())
            }
            Self::TooShort => formatter
                .write_str("replay needs at least two frames with IMU and feedback present"),
            Self::NonMonotonic(ms) => {
                write!(
                    formatter,
                    "frame uptime {ms} ms is not after the previous frame"
                )
            }
            Self::NonFinite(field) => write!(formatter, "recorded field '{field}' is not finite"),
        }
    }
}

impl std::error::Error for ReplayError {}

impl LongitudinalModel {
    /// Validates the model parameters.
    pub fn validate(&self) -> Result<(), ReplayError> {
        if !self.motor_tau_s.is_finite() || self.motor_tau_s <= 0.0 {
            return Err(ReplayError::Invalid("motor_tau_s"));
        }
        if !self.actuator_delay_ms.is_finite() || self.actuator_delay_ms < 0.0 {
            return Err(ReplayError::Invalid("actuator_delay_ms"));
        }
        if !self.friction_accel_rpm_s2.is_finite() || self.friction_accel_rpm_s2 < 0.0 {
            return Err(ReplayError::Invalid("friction_accel_rpm_s2"));
        }
        if !self.drag_per_s.is_finite() || self.drag_per_s < 0.0 {
            return Err(ReplayError::Invalid("drag_per_s"));
        }
        if !self.slope_accel_rpm_s2.is_finite() {
            return Err(ReplayError::Invalid("slope_accel_rpm_s2"));
        }
        if !self.pitch_accel_per_deg_rpm_s2.is_finite() {
            return Err(ReplayError::Invalid("pitch_accel_per_deg_rpm_s2"));
        }
        if !self.traction_accel_rpm_s2.is_finite() || self.traction_accel_rpm_s2 <= 0.0 {
            return Err(ReplayError::Invalid("traction_accel_rpm_s2"));
        }
        if !self.speed_quantization_rpm.is_finite() || self.speed_quantization_rpm <= 0.0 {
            return Err(ReplayError::Invalid("speed_quantization_rpm"));
        }
        Ok(())
    }
}

/// One replayed frame at the recording rate.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ReplaySample {
    pub time_s: f32,
    pub command_rpm: f32,
    pub pitch_deg: f32,
    pub measured_rpm: f32,
    pub predicted_rpm: f32,
    pub error_rpm: f32,
}

/// Summary of a replay check, suitable for JSON output.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ReplayReport {
    pub schema_version: u32,
    pub tool: String,
    pub run: String,
    pub frames_total: usize,
    pub frames_used: usize,
    pub skipped_frames: usize,
    pub duration_s: f32,
    pub rms_error_rpm: f32,
    pub max_abs_error_rpm: f32,
    pub tolerance_rpm: f32,
    pub trusted: bool,
    pub model: LongitudinalModel,
    pub note: String,
}

/// Replay report plus the replayed samples.
#[derive(Clone, Debug, PartialEq)]
pub struct ReplayResult {
    pub report: ReplayReport,
    pub samples: Vec<ReplaySample>,
}

/// Replays one parsed motion run against the longitudinal model.
pub fn replay_motion_run(
    run: &MotionRun,
    run_name: &str,
    model: &LongitudinalModel,
    tolerance_rpm: f32,
) -> Result<ReplayResult, ReplayError> {
    if !tolerance_rpm.is_finite() || tolerance_rpm <= 0.0 {
        return Err(ReplayError::Invalid("speed_tolerance_rpm"));
    }
    let evaluation = evaluate_motion_run(run, model, true)?;
    let trusted = evaluation.rms_error_rpm.is_finite() && evaluation.rms_error_rpm <= tolerance_rpm;
    let report = ReplayReport {
        schema_version: REPLAY_SCHEMA_VERSION,
        tool: format!("xbot-sim {}", env!("CARGO_PKG_VERSION")),
        run: run_name.to_owned(),
        frames_total: evaluation.frames_total,
        frames_used: evaluation.frames_used,
        skipped_frames: evaluation.skipped_frames,
        duration_s: evaluation.duration_s,
        rms_error_rpm: evaluation.rms_error_rpm,
        max_abs_error_rpm: evaluation.max_abs_error_rpm,
        tolerance_rpm,
        trusted,
        model: *model,
        note: "offline replay check only: RMS speed error at or below tolerance is necessary but not sufficient for robot trust; calibration and candidate filtering remain separate and no robot.toml, firmware or recording is edited".to_owned(),
    };
    Ok(ReplayResult {
        report,
        samples: evaluation.samples,
    })
}

/// Computes only the replay RMS error for calibration searches.
pub(crate) fn replay_rms_error(
    run: &MotionRun,
    model: &LongitudinalModel,
) -> Result<f32, ReplayError> {
    Ok(evaluate_motion_run(run, model, false)?.rms_error_rpm)
}

struct ReplayEvaluation {
    frames_total: usize,
    frames_used: usize,
    skipped_frames: usize,
    duration_s: f32,
    rms_error_rpm: f32,
    max_abs_error_rpm: f32,
    samples: Vec<ReplaySample>,
}

fn evaluate_motion_run(
    run: &MotionRun,
    model: &LongitudinalModel,
    collect_samples: bool,
) -> Result<ReplayEvaluation, ReplayError> {
    model.validate()?;
    let drive_limit = run.meta.drive_speed_limit_rpm;
    if !drive_limit.is_finite() || drive_limit < 0.0 {
        return Err(ReplayError::NonFinite("driveSpeedLimitRpm"));
    }
    let delay_s = f64::from(model.actuator_delay_ms) / 1000.0;
    let mut history = CommandHistory::default();
    let mut speed: Option<f32> = None;
    let mut previous_time_s = 0.0_f64;
    let mut first_time_s = 0.0_f64;
    let mut previous_pitch_deg = 0.0_f32;
    let mut samples = Vec::new();
    let mut skipped_frames = 0usize;
    let mut frames_total = 0usize;
    let mut frames_used = 0usize;
    let mut error_square_sum = 0.0_f64;
    let mut max_abs_error_rpm = 0.0_f32;

    for frame in &run.frames {
        frames_total += 1;
        let motion = &frame.motion;
        if !motion.imu_present || !motion.feedback_present {
            skipped_frames += 1;
            continue;
        }
        if !motion.throttle.is_finite() {
            return Err(ReplayError::NonFinite("throttle"));
        }
        if !motion.pitch_deg.is_finite() {
            return Err(ReplayError::NonFinite("pitchDeg"));
        }
        if !motion.speed_l_rpm.is_finite() || !motion.speed_r_rpm.is_finite() {
            return Err(ReplayError::NonFinite("wheelSpeed"));
        }
        let command_rpm = finite_f32(motion.throttle * drive_limit, "forwardCommandRpm")?;
        let measured_rpm = finite_f32(
            0.5 * (motion.speed_l_rpm - motion.speed_r_rpm),
            "forwardSpeedRpm",
        )?;
        let pitch_deg = finite_f32(motion.pitch_deg, "pitchDeg")?;
        let time_s = frame.uptime_ms as f64 / 1000.0;
        match speed {
            None => {
                speed = Some(measured_rpm);
                history.push(time_s - delay_s, command_rpm);
                history.push(time_s, command_rpm);
                frames_used += 1;
                if collect_samples {
                    samples.push(ReplaySample {
                        time_s: time_s as f32,
                        command_rpm,
                        pitch_deg,
                        measured_rpm,
                        predicted_rpm: measured_rpm,
                        error_rpm: 0.0,
                    });
                }
                first_time_s = time_s;
                previous_time_s = time_s;
                previous_pitch_deg = pitch_deg;
            }
            Some(current) => {
                if time_s <= previous_time_s {
                    return Err(ReplayError::NonMonotonic(frame.uptime_ms));
                }
                let dt_s = (time_s - previous_time_s) as f32;
                let demand = history.at(previous_time_s - delay_s);
                let next_speed = step_speed(current, demand, previous_pitch_deg, dt_s, model);
                let predicted_rpm = quantize(next_speed, model.speed_quantization_rpm);
                if !predicted_rpm.is_finite() {
                    return Err(ReplayError::NonFinite("predictedSpeedRpm"));
                }
                let error_rpm = predicted_rpm - measured_rpm;
                let error = f64::from(error_rpm);
                error_square_sum += error * error;
                max_abs_error_rpm = max_abs_error_rpm.max(error_rpm.abs());
                frames_used += 1;
                if collect_samples {
                    samples.push(ReplaySample {
                        time_s: time_s as f32,
                        command_rpm,
                        pitch_deg,
                        measured_rpm,
                        predicted_rpm,
                        error_rpm,
                    });
                }
                speed = Some(next_speed);
                previous_time_s = time_s;
                previous_pitch_deg = pitch_deg;
                history.push(time_s, command_rpm);
            }
        }
    }

    if frames_used < 2 {
        return Err(ReplayError::TooShort);
    }
    let rms_error_rpm = (error_square_sum / frames_used as f64).sqrt() as f32;
    let duration_s = (previous_time_s - first_time_s) as f32;
    Ok(ReplayEvaluation {
        frames_total,
        frames_used,
        skipped_frames,
        duration_s,
        rms_error_rpm,
        max_abs_error_rpm,
        samples,
    })
}

/// Loads a motion recording and replays it against the longitudinal model.
pub fn replay_file(
    path: &Path,
    model: &LongitudinalModel,
    tolerance_rpm: f32,
) -> Result<ReplayResult, ReplayError> {
    let file = File::open(path).map_err(|error| ReplayError::Io {
        path: path.to_owned(),
        message: error.to_string(),
    })?;
    let run = read_recording(BufReader::new(file)).map_err(|error| ReplayError::Recording {
        path: path.to_owned(),
        message: error.to_string(),
    })?;
    let name = path
        .file_name()
        .and_then(|name| name.to_str())
        .unwrap_or("recording")
        .to_owned();
    replay_motion_run(&run, &name, model, tolerance_rpm)
}

fn finite_f32(value: f64, field: &'static str) -> Result<f32, ReplayError> {
    let converted = value as f32;
    if converted.is_finite() {
        Ok(converted)
    } else {
        Err(ReplayError::NonFinite(field))
    }
}

fn quantize(value: f32, step: f32) -> f32 {
    (value / step).round() * step
}

fn step_speed(
    speed_rpm: f32,
    demand_rpm: f32,
    pitch_deg: f32,
    dt_s: f32,
    model: &LongitudinalModel,
) -> f32 {
    let motor_accel = (demand_rpm - speed_rpm) / model.motor_tau_s;
    let drag_accel = -model.drag_per_s * speed_rpm;
    let pitch_accel = model.pitch_accel_per_deg_rpm_s2 * pitch_deg;
    let external_accel = motor_accel + drag_accel + model.slope_accel_rpm_s2 + pitch_accel;
    let friction = model.friction_accel_rpm_s2;
    let (raw_accel, hold_zero) = if speed_rpm == 0.0 {
        if external_accel.abs() <= friction {
            (0.0, true)
        } else {
            (external_accel - friction.copysign(external_accel), false)
        }
    } else {
        (external_accel - friction.copysign(speed_rpm), false)
    };
    if hold_zero {
        return 0.0;
    }
    let accel = raw_accel.clamp(-model.traction_accel_rpm_s2, model.traction_accel_rpm_s2);
    let mut next = speed_rpm + accel * dt_s;
    // Coulomb friction may stop motion but must not reverse it.
    let crossed_zero_without_drive = (speed_rpm > 0.0 && next < 0.0 && external_accel > -friction)
        || (speed_rpm < 0.0 && next > 0.0 && external_accel < friction);
    if crossed_zero_without_drive {
        next = 0.0;
    }
    if next.abs() < f32::EPSILON {
        0.0
    } else {
        next
    }
}

#[derive(Default)]
struct CommandHistory {
    entries: VecDeque<(f64, f32)>,
}

impl CommandHistory {
    fn push(&mut self, time_s: f64, command_rpm: f32) {
        self.entries.push_back((time_s, command_rpm));
    }

    fn at(&mut self, time_s: f64) -> f32 {
        while self.entries.len() >= 2 && self.entries[1].0 <= time_s {
            self.entries.pop_front();
        }
        self.entries.front().map(|entry| entry.1).unwrap_or(0.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn base_model() -> LongitudinalModel {
        LongitudinalModel {
            motor_tau_s: 0.2,
            actuator_delay_ms: 0.0,
            friction_accel_rpm_s2: 0.0,
            drag_per_s: 0.0,
            slope_accel_rpm_s2: 0.0,
            pitch_accel_per_deg_rpm_s2: 0.0,
            traction_accel_rpm_s2: 1000.0,
            speed_quantization_rpm: 0.1,
        }
    }

    #[test]
    fn validation_rejects_bad_parameters_and_tolerance() {
        assert!(base_model().validate().is_ok());
        let mut broken = base_model();
        broken.motor_tau_s = 0.0;
        assert_eq!(broken.validate(), Err(ReplayError::Invalid("motor_tau_s")));
        let mut broken = base_model();
        broken.actuator_delay_ms = -1.0;
        assert_eq!(
            broken.validate(),
            Err(ReplayError::Invalid("actuator_delay_ms"))
        );
        let mut broken = base_model();
        broken.friction_accel_rpm_s2 = -1.0;
        assert_eq!(
            broken.validate(),
            Err(ReplayError::Invalid("friction_accel_rpm_s2"))
        );
        let mut broken = base_model();
        broken.traction_accel_rpm_s2 = 0.0;
        assert_eq!(
            broken.validate(),
            Err(ReplayError::Invalid("traction_accel_rpm_s2"))
        );
        let mut broken = base_model();
        broken.speed_quantization_rpm = 0.0;
        assert_eq!(
            broken.validate(),
            Err(ReplayError::Invalid("speed_quantization_rpm"))
        );
    }

    #[test]
    fn motor_step_approaches_the_command_with_the_configured_time_constant() {
        let model = base_model();
        let mut speed = 0.0_f32;
        let dt = 0.02_f32;
        for _ in 0..100 {
            speed = step_speed(speed, 30.0, 0.0, dt, &model);
        }
        assert!((speed - 30.0 * (1.0 - (-10.0_f32 / 0.2).exp())).abs() < 0.5);
    }

    #[test]
    fn friction_holds_zero_and_stops_without_reversing() {
        let mut model = base_model();
        model.friction_accel_rpm_s2 = 2.0;
        let speed = step_speed(0.0, 0.0, 0.0, 0.02, &model);
        assert_eq!(speed, 0.0);
        let speed = step_speed(0.001, 0.0, 0.0, 0.02, &model);
        assert_eq!(speed, 0.0);
        let slope_model = LongitudinalModel {
            friction_accel_rpm_s2: 2.0,
            slope_accel_rpm_s2: 5.0,
            ..base_model()
        };
        let moving = step_speed(0.0, 0.0, 0.0, 0.02, &slope_model);
        assert!(moving > 0.0);
    }

    #[test]
    fn traction_caps_acceleration_and_slope_moves_zero_speed() {
        let mut model = base_model();
        model.traction_accel_rpm_s2 = 10.0;
        let speed = step_speed(0.0, 30.0, 0.0, 0.02, &model);
        assert!((speed - 0.2).abs() < 1e-6);
        let mut slope = model;
        slope.slope_accel_rpm_s2 = -5.0;
        slope.friction_accel_rpm_s2 = 0.0;
        let speed = step_speed(0.0, 0.0, 0.0, 0.02, &slope);
        assert!((speed + 0.1).abs() < 1e-6);
    }

    #[test]
    fn pitch_trace_contributes_acceleration() {
        let mut model = base_model();
        model.pitch_accel_per_deg_rpm_s2 = 4.0;
        model.traction_accel_rpm_s2 = 100.0;
        let speed = step_speed(0.0, 0.0, 0.5, 0.02, &model);
        assert!((speed - 0.04).abs() < 1e-6);
    }

    #[test]
    fn delay_history_holds_the_previous_command_until_its_time() {
        let mut history = CommandHistory::default();
        history.push(0.0, 0.0);
        history.push(0.5, 10.0);
        history.push(1.0, 20.0);
        assert_eq!(history.at(0.5), 10.0);
        assert_eq!(history.at(0.75), 10.0);
        assert_eq!(history.at(1.0), 20.0);
        assert_eq!(history.at(2.0), 20.0);
    }

    fn frame(
        uptime_ms: u64,
        pitch_deg: f64,
        throttle: f64,
        forward_rpm: f64,
        present: bool,
    ) -> xbot_metrics::Frame {
        xbot_metrics::Frame {
            uptime_ms,
            unix_ms: 1_700_000_000_000 + uptime_ms,
            motion: xbot_metrics::MotionFrame {
                imu_present: present,
                imu_fresh: present,
                feedback_present: present,
                feedback_fresh: present,
                tof_fresh: false,
                tof_blocked: false,
                hold_active: false,
                state: 3,
                authority: 4,
                profile: 1,
                pitch_deg,
                roll_deg: 0.0,
                pitch_rate_mrad_s: 0.0,
                roll_rate_mrad_s: 0.0,
                yaw_rate_mrad_s: 0.0,
                speed_r_rpm: -forward_rpm,
                speed_l_rpm: forward_rpm,
                current_r_a: 0.0,
                current_l_a: 0.0,
                battery_v: 39.0,
                tof_distance_mm: None,
                throttle,
                steer: 0.0,
                reference_tilt_deg: 0.0,
                angle_integral: 0,
                common: 0,
                differential: 0,
                wheel_left: 0,
                wheel_right: 0,
                hold_offset_deg: 0.0,
                pos_r: 0,
                pos_l: 0,
                status_code: 0,
                hold_status: None,
            },
            lidar: None,
        }
    }

    fn run_with(frames: Vec<xbot_metrics::Frame>) -> MotionRun {
        MotionRun {
            meta: xbot_metrics::Meta {
                v: 1,
                created_ms: 1_700_000_000_000,
                source: "xbot-sim test".to_owned(),
                robot_toml_hash: "0123456789abcdef".to_owned(),
                gains: xbot_metrics::Gains {
                    tilt_kp: 0.012,
                    tilt_ki: 0.07,
                    tilt_kd: 0.0006,
                    speed_kp: 0.01,
                    speed_ki: 0.0,
                    speed_kd: 0.0,
                },
                geometry: xbot_metrics::Geometry {
                    wheel_radius_m: 0.0825,
                    wheelbase_m: None,
                    ticks_per_rev: None,
                },
                imu_mount: "test".to_owned(),
                profile: 1,
                profile_name: "speed_cascade".to_owned(),
                drive_speed_limit_rpm: 100.0,
                wheel_speed_limit_rpm: 400.0,
                tof_enabled: false,
                tof_zone_mask: 0,
                tof_stop_mm: 250,
                tof_clear_mm: 400,
                lidar_bins: 720,
                lidar_min_range_mm: 50,
                lidar_max_range_mm: 8000,
            },
            frames,
            events: Vec::new(),
        }
    }

    #[test]
    fn replay_reproduces_a_first_order_speed_trace_and_flags_tolerance() {
        let model = LongitudinalModel {
            motor_tau_s: 0.2,
            speed_quantization_rpm: 0.01,
            ..base_model()
        };
        let mut frames = Vec::new();
        for seq in 0..40u64 {
            let t = seq as f64 * 0.02;
            let speed = 50.0 * (1.0 - (-t / 0.2).exp());
            frames.push(frame(seq * 20, 0.0, 0.5, speed, true));
        }
        let run = run_with(frames);
        let result = replay_motion_run(&run, "step.jsonl", &model, 1.5).expect("replay");
        assert_eq!(result.report.frames_total, 40);
        assert_eq!(result.report.frames_used, 40);
        assert_eq!(result.report.skipped_frames, 0);
        assert!((result.report.duration_s - 0.78).abs() < 1e-4);
        assert!(result.report.trusted);
        assert!(result.report.rms_error_rpm > 0.0);
        assert!(result.report.rms_error_rpm < 1.5);
        assert_eq!(result.samples[0].error_rpm, 0.0);
        assert!(result
            .report
            .note
            .contains("not sufficient for robot trust"));

        let strict = replay_motion_run(&run, "step.jsonl", &model, 0.01).expect("strict replay");
        assert!(!strict.report.trusted);
    }

    #[test]
    fn replay_skips_unusable_frames_and_rejects_bad_order_or_short_runs() {
        let model = base_model();
        let frames = vec![
            frame(0, 0.0, 0.0, 0.0, true),
            frame(20, 0.0, 0.0, 0.0, false),
            frame(40, 0.0, 0.0, 0.0, true),
        ];
        let result =
            replay_motion_run(&run_with(frames), "gaps.jsonl", &model, 1.0).expect("replay");
        assert_eq!(result.report.frames_total, 3);
        assert_eq!(result.report.frames_used, 2);
        assert_eq!(result.report.skipped_frames, 1);

        let short = vec![frame(0, 0.0, 0.0, 0.0, true)];
        assert_eq!(
            replay_motion_run(&run_with(short), "short.jsonl", &model, 1.0).unwrap_err(),
            ReplayError::TooShort
        );

        let ordered = vec![
            frame(40, 0.0, 0.0, 0.0, true),
            frame(40, 0.0, 0.0, 0.0, true),
        ];
        assert_eq!(
            replay_motion_run(&run_with(ordered), "order.jsonl", &model, 1.0).unwrap_err(),
            ReplayError::NonMonotonic(40)
        );
    }

    #[test]
    fn replay_rejects_non_finite_recorded_fields_and_invalid_tolerance() {
        let model = base_model();
        let mut broken = frame(0, 0.0, 0.0, 0.0, true);
        broken.motion.pitch_deg = f64::NAN;
        assert_eq!(
            replay_motion_run(
                &run_with(vec![broken, frame(20, 0.0, 0.0, 0.0, true)]),
                "nan.jsonl",
                &model,
                1.0
            )
            .unwrap_err(),
            ReplayError::NonFinite("pitchDeg")
        );
        let valid = run_with(vec![
            frame(0, 0.0, 0.0, 0.0, true),
            frame(20, 0.0, 0.0, 0.0, true),
        ]);
        assert_eq!(
            replay_motion_run(&valid, "valid.jsonl", &model, 0.0).unwrap_err(),
            ReplayError::Invalid("speed_tolerance_rpm")
        );
    }
}
