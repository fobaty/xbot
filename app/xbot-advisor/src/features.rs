//! Fixed feature vector extracted from an `xbot-metrics` run summary.
//!
//! Only recorded motion fields are used. Every feature must be available and
//! finite; a stationary or malformed run is refused rather than imputed. The
//! feature set is versioned through the model's `featureNames` field.

use std::fs::File;
use std::io::BufReader;
use std::path::Path;

use xbot_metrics::{analyze, read_recording, RunFeatures};

use crate::{path_label, AdvisorError};

/// Number of features in the classifier vector.
pub const FEATURE_COUNT: usize = 10;

/// Stable feature names shared by models and training examples.
pub const FEATURE_NAMES: [&str; FEATURE_COUNT] = [
    "pitch_mean_deg",
    "pitch_std_deg",
    "pitch_rate_rms_mrad_s",
    "speed_tracking_error_rms_rpm",
    "slip_estimate_mean",
    "abs_forward_mean_rpm",
    "wheel_imbalance_mean_rpm",
    "throttle_mean",
    "current_mean_a",
    "hold_active_fraction",
];

/// Extracts the fixed feature vector from one analyzed run.
pub fn feature_vector(
    run: &str,
    features: &RunFeatures,
) -> Result<[f64; FEATURE_COUNT], AdvisorError> {
    let pitch = required(
        run,
        "pitch_mean_deg",
        features.pitch.pitch_deg.as_ref().map(|stats| stats.mean),
    )?;
    let pitch_std = required(
        run,
        "pitch_std_deg",
        features.pitch.pitch_deg.as_ref().map(|stats| stats.std),
    )?;
    let pitch_rate = required(
        run,
        "pitch_rate_rms_mrad_s",
        features
            .pitch
            .pitch_rate_mrad_s
            .as_ref()
            .map(|stats| stats.rms),
    )?;
    let tracking_error = required(
        run,
        "speed_tracking_error_rms_rpm",
        features
            .speed
            .tracking_error_rpm
            .as_ref()
            .map(|stats| stats.rms),
    )?;
    let slip = required(
        run,
        "slip_estimate_mean",
        features.slip.fraction.as_ref().map(|stats| stats.mean),
    )?;
    let abs_forward = required(
        run,
        "abs_forward_mean_rpm",
        features
            .speed
            .abs_forward_rpm
            .as_ref()
            .map(|stats| stats.mean),
    )?;
    let wheel_imbalance = required(
        run,
        "wheel_imbalance_mean_rpm",
        features
            .speed
            .wheel_imbalance_rpm
            .as_ref()
            .map(|stats| stats.mean),
    )?;
    let throttle = required(
        run,
        "throttle_mean",
        features.speed.throttle.as_ref().map(|stats| stats.mean),
    )?;
    let current = match (
        features
            .power
            .current_right_a
            .as_ref()
            .map(|stats| stats.mean),
        features
            .power
            .current_left_a
            .as_ref()
            .map(|stats| stats.mean),
    ) {
        (Some(right), Some(left)) => Some((right + left) / 2.0),
        _ => None,
    };
    let current = required(run, "current_mean_a", current)?;
    let hold = required(run, "hold_active_fraction", features.hold.active_fraction)?;
    let vector = [
        finite("pitch_mean_deg", pitch)?,
        finite("pitch_std_deg", pitch_std)?,
        finite("pitch_rate_rms_mrad_s", pitch_rate)?,
        finite("speed_tracking_error_rms_rpm", tracking_error)?,
        finite("slip_estimate_mean", slip)?,
        finite("abs_forward_mean_rpm", abs_forward)?,
        finite("wheel_imbalance_mean_rpm", wheel_imbalance)?,
        finite("throttle_mean", throttle)?,
        finite("current_mean_a", current)?,
        finite("hold_active_fraction", hold)?,
    ];
    Ok(vector)
}

/// Reads a motion recording and returns its feature vector.
pub fn extract_run_features(path: &Path) -> Result<[f64; FEATURE_COUNT], AdvisorError> {
    let file = File::open(path).map_err(|error| crate::io_error(path, &error))?;
    let run = read_recording(BufReader::new(file)).map_err(|error| AdvisorError::Recording {
        path: path.to_owned(),
        message: error.to_string(),
    })?;
    let features = analyze(&run);
    feature_vector(&path_label(path), &features)
}

fn required(run: &str, feature: &'static str, value: Option<f64>) -> Result<f64, AdvisorError> {
    value.ok_or_else(|| AdvisorError::MissingFeature {
        run: run.to_owned(),
        feature,
    })
}

fn finite(feature: &'static str, value: f64) -> Result<f64, AdvisorError> {
    if value.is_finite() {
        Ok(value)
    } else {
        Err(AdvisorError::InvalidFeatures(feature))
    }
}
