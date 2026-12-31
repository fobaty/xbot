//! Offline candidate-profile filtering against explicit envelopes.
//!
//! The input is the candidate set emitted by `xbot-metrics` plus a limits
//! document supplied by the caller. Every continuous metric is multiplied by
//! `1 + model_error_margin_fraction` before comparison, so the verdict shows
//! sensitivity to modelling or measurement error. The result is an offline
//! candidate report only; it never edits robot.toml, firmware or a recording.

use std::fmt;
use std::fs;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

/// Schema version of a filter report.
pub const FILTER_SCHEMA_VERSION: u32 = 1;

/// Explicit acceptance envelopes for candidate profiles.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct FilterLimits {
    pub max_pitch_std_deg: f64,
    pub max_pitch_rate_rms_mrad_s: f64,
    pub max_abs_pitch_deg: f64,
    pub max_abs_forward_speed_rpm: f64,
    pub max_wheel_imbalance_rpm: f64,
    pub max_tracking_error_rms_rpm: f64,
    pub max_abs_slip_mean: f64,
    pub max_abs_current_a: f64,
    pub max_fallback_transitions: u64,
    pub model_error_margin_fraction: f64,
}

impl FilterLimits {
    /// Validates that every envelope is finite and non-negative.
    pub fn validate(&self) -> Result<(), FilterError> {
        let pairs = [
            ("max_pitch_std_deg", self.max_pitch_std_deg),
            ("max_pitch_rate_rms_mrad_s", self.max_pitch_rate_rms_mrad_s),
            ("max_abs_pitch_deg", self.max_abs_pitch_deg),
            ("max_abs_forward_speed_rpm", self.max_abs_forward_speed_rpm),
            ("max_wheel_imbalance_rpm", self.max_wheel_imbalance_rpm),
            (
                "max_tracking_error_rms_rpm",
                self.max_tracking_error_rms_rpm,
            ),
            ("max_abs_slip_mean", self.max_abs_slip_mean),
            ("max_abs_current_a", self.max_abs_current_a),
            (
                "model_error_margin_fraction",
                self.model_error_margin_fraction,
            ),
        ];
        for (name, value) in pairs {
            if !value.is_finite() || value < 0.0 {
                return Err(FilterError::Invalid(name));
            }
        }
        Ok(())
    }
}

/// Filter failures.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum FilterError {
    /// A limit is negative or not finite.
    Invalid(&'static str),
    /// An input file could not be read.
    Io { path: PathBuf, message: String },
    /// An input JSON document is invalid.
    Json { path: PathBuf, message: String },
}

impl fmt::Display for FilterError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Invalid(name) => write!(formatter, "invalid filter limit '{name}'"),
            Self::Io { path, message } => {
                write!(formatter, "cannot read {}: {message}", path.display())
            }
            Self::Json { path, message } => {
                write!(formatter, "invalid JSON in {}: {message}", path.display())
            }
        }
    }
}

impl std::error::Error for FilterError {}

/// Continuous evidence extracted for one candidate.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct CandidateMetrics {
    pub pitch_std_deg: Option<f64>,
    pub pitch_rate_rms_mrad_s: Option<f64>,
    pub abs_pitch_deg: Option<f64>,
    pub abs_forward_speed_rpm: Option<f64>,
    pub wheel_imbalance_rpm: Option<f64>,
    pub tracking_error_rms_rpm: Option<f64>,
    pub abs_slip_mean: Option<f64>,
    pub abs_current_a: Option<f64>,
    pub fallback_transitions: Option<u64>,
}

/// Verdict for one candidate profile.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct FilteredCandidate {
    pub profile: String,
    pub profile_id: u8,
    pub role: String,
    pub samples: u64,
    pub accepted: bool,
    pub reasons: Vec<String>,
    pub metrics: CandidateMetrics,
}

/// Complete filter report, suitable for JSON output.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct FilterReport {
    pub schema_version: u32,
    pub tool: String,
    pub candidate_set: String,
    pub limits: FilterLimits,
    pub candidates: Vec<FilteredCandidate>,
    pub accepted_count: usize,
    pub rejected_count: usize,
    pub note: String,
}

/// Loads a candidate-set document and filters every candidate against limits.
pub fn filter_file(path: &Path, limits: &FilterLimits) -> Result<FilterReport, FilterError> {
    limits.validate()?;
    let text = fs::read_to_string(path).map_err(|error| FilterError::Io {
        path: path.to_owned(),
        message: error.to_string(),
    })?;
    let input: CandidateSetInput =
        serde_json::from_str(&text).map_err(|error| FilterError::Json {
            path: path.to_owned(),
            message: error.to_string(),
        })?;
    let name = path
        .file_name()
        .and_then(|name| name.to_str())
        .unwrap_or("candidate-set")
        .to_owned();
    Ok(filter_candidate_set(name, &input, limits))
}

/// Reads a filter limits JSON document.
pub fn read_limits(path: &Path) -> Result<FilterLimits, FilterError> {
    let text = fs::read_to_string(path).map_err(|error| FilterError::Io {
        path: path.to_owned(),
        message: error.to_string(),
    })?;
    serde_json::from_str(&text).map_err(|error| FilterError::Json {
        path: path.to_owned(),
        message: error.to_string(),
    })
}

fn filter_candidate_set(
    name: String,
    input: &CandidateSetInput,
    limits: &FilterLimits,
) -> FilterReport {
    let metrics = CandidateMetrics {
        pitch_std_deg: input
            .features
            .pitch
            .pitch_deg
            .as_ref()
            .and_then(|stats| stats.std)
            .map(f64::abs),
        pitch_rate_rms_mrad_s: input
            .features
            .pitch
            .pitch_rate_mrad_s
            .as_ref()
            .and_then(|stats| stats.rms)
            .map(f64::abs),
        abs_pitch_deg: input
            .features
            .pitch
            .pitch_deg
            .as_ref()
            .and_then(|stats| stats.max_abs)
            .map(f64::abs),
        abs_forward_speed_rpm: input
            .features
            .speed
            .forward_mean_rpm
            .as_ref()
            .and_then(|stats| stats.max_abs)
            .map(f64::abs),
        wheel_imbalance_rpm: input
            .features
            .speed
            .wheel_imbalance_rpm
            .as_ref()
            .and_then(|stats| stats.max_abs)
            .map(f64::abs),
        tracking_error_rms_rpm: input
            .features
            .speed
            .tracking_error_rpm
            .as_ref()
            .and_then(|stats| stats.rms)
            .map(f64::abs),
        abs_slip_mean: input
            .features
            .slip
            .fraction
            .as_ref()
            .and_then(|stats| stats.mean)
            .map(f64::abs),
        abs_current_a: max_pair(
            input
                .features
                .power
                .current_right_a
                .as_ref()
                .and_then(|stats| stats.max_abs)
                .map(f64::abs),
            input
                .features
                .power
                .current_left_a
                .as_ref()
                .and_then(|stats| stats.max_abs)
                .map(f64::abs),
        ),
        fallback_transitions: input.features.profiles.fallback_transitions,
    };
    let margin = limits.model_error_margin_fraction;
    let continuous = [
        (
            "pitch_std_deg",
            metrics.pitch_std_deg,
            limits.max_pitch_std_deg,
        ),
        (
            "pitch_rate_rms_mrad_s",
            metrics.pitch_rate_rms_mrad_s,
            limits.max_pitch_rate_rms_mrad_s,
        ),
        (
            "abs_pitch_deg",
            metrics.abs_pitch_deg,
            limits.max_abs_pitch_deg,
        ),
        (
            "abs_forward_speed_rpm",
            metrics.abs_forward_speed_rpm,
            limits.max_abs_forward_speed_rpm,
        ),
        (
            "wheel_imbalance_rpm",
            metrics.wheel_imbalance_rpm,
            limits.max_wheel_imbalance_rpm,
        ),
        (
            "tracking_error_rms_rpm",
            metrics.tracking_error_rms_rpm,
            limits.max_tracking_error_rms_rpm,
        ),
        (
            "abs_slip_mean",
            metrics.abs_slip_mean,
            limits.max_abs_slip_mean,
        ),
        (
            "abs_current_a",
            metrics.abs_current_a,
            limits.max_abs_current_a,
        ),
    ];

    let candidates = input
        .candidates
        .iter()
        .map(|candidate| {
            let mut reasons = Vec::new();
            if candidate.samples == 0 {
                reasons.push("candidate has no samples".to_owned());
            }
            for (name, value, limit) in continuous {
                match value {
                    None => reasons.push(format!("missing metric {name}")),
                    Some(value) => {
                        let evaluated = value * (1.0 + margin);
                        if evaluated > limit {
                            reasons.push(format!(
                                "{name} {:.3} exceeds limit {:.3} after {:.1}% model-error margin (evaluated {:.3})",
                                value,
                                limit,
                                margin * 100.0,
                                evaluated
                            ));
                        }
                    }
                }
            }
            match metrics.fallback_transitions {
                None => reasons.push("missing metric fallback_transitions".to_owned()),
                Some(value) if value > limits.max_fallback_transitions => reasons.push(format!(
                    "fallback_transitions {value} exceeds limit {}",
                    limits.max_fallback_transitions
                )),
                Some(_) => {}
            }
            let accepted = reasons.is_empty();
            FilteredCandidate {
                profile: candidate.profile.clone(),
                profile_id: candidate.profile_id,
                role: candidate.role.clone(),
                samples: candidate.samples,
                accepted,
                reasons,
                metrics: metrics.clone(),
            }
        })
        .collect::<Vec<_>>();
    let accepted_count = candidates
        .iter()
        .filter(|candidate| candidate.accepted)
        .count();
    let rejected_count = candidates.len() - accepted_count;
    FilterReport {
        schema_version: FILTER_SCHEMA_VERSION,
        tool: format!("xbot-sim {}", env!("CARGO_PKG_VERSION")),
        candidate_set: name,
        limits: limits.clone(),
        candidates,
        accepted_count,
        rejected_count,
        note: "offline envelope filter only: accepted candidates are evidence for review, never a firmware or robot.toml edit; continuous metrics are scaled by the model-error margin before comparison".to_owned(),
    }
}

fn max_pair(left: Option<f64>, right: Option<f64>) -> Option<f64> {
    match (left, right) {
        (Some(left), Some(right)) => Some(left.max(right)),
        (Some(value), None) | (None, Some(value)) => Some(value),
        (None, None) => None,
    }
}

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct CandidateSetInput {
    candidates: Vec<CandidateInput>,
    features: FeaturesInput,
}

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct CandidateInput {
    profile: String,
    profile_id: u8,
    role: String,
    samples: u64,
}

#[derive(Deserialize, Default)]
#[serde(rename_all = "camelCase", default)]
struct FeaturesInput {
    pitch: PitchInput,
    speed: SpeedInput,
    slip: SlipInput,
    power: PowerInput,
    profiles: ProfilesInput,
}

#[derive(Deserialize, Default)]
#[serde(rename_all = "camelCase", default)]
struct PitchInput {
    pitch_deg: Option<StatInput>,
    pitch_rate_mrad_s: Option<StatInput>,
}

#[derive(Deserialize, Default)]
#[serde(rename_all = "camelCase", default)]
struct SpeedInput {
    forward_mean_rpm: Option<StatInput>,
    wheel_imbalance_rpm: Option<StatInput>,
    tracking_error_rpm: Option<StatInput>,
}

#[derive(Deserialize, Default)]
#[serde(rename_all = "camelCase", default)]
struct SlipInput {
    fraction: Option<StatInput>,
}

#[derive(Deserialize, Default)]
#[serde(rename_all = "camelCase", default)]
struct PowerInput {
    current_right_a: Option<StatInput>,
    current_left_a: Option<StatInput>,
}

#[derive(Deserialize, Default)]
#[serde(rename_all = "camelCase", default)]
struct ProfilesInput {
    fallback_transitions: Option<u64>,
}

#[derive(Deserialize, Default)]
#[serde(rename_all = "camelCase", default)]
struct StatInput {
    mean: Option<f64>,
    std: Option<f64>,
    rms: Option<f64>,
    max_abs: Option<f64>,
}

#[cfg(test)]
mod tests {
    use super::*;

    fn limits() -> FilterLimits {
        FilterLimits {
            max_pitch_std_deg: 2.0,
            max_pitch_rate_rms_mrad_s: 100.0,
            max_abs_pitch_deg: 10.0,
            max_abs_forward_speed_rpm: 60.0,
            max_wheel_imbalance_rpm: 20.0,
            max_tracking_error_rms_rpm: 30.0,
            max_abs_slip_mean: 1.0,
            max_abs_current_a: 5.0,
            max_fallback_transitions: 0,
            model_error_margin_fraction: 0.1,
        }
    }

    fn candidate_set() -> CandidateSetInput {
        CandidateSetInput {
            candidates: vec![CandidateInput {
                profile: "speed_cascade".to_owned(),
                profile_id: 1,
                role: "compiled_baseline".to_owned(),
                samples: 100,
            }],
            features: FeaturesInput {
                pitch: PitchInput {
                    pitch_deg: Some(StatInput {
                        std: Some(0.5),
                        max_abs: Some(3.0),
                        ..StatInput::default()
                    }),
                    pitch_rate_mrad_s: Some(StatInput {
                        rms: Some(50.0),
                        ..StatInput::default()
                    }),
                },
                speed: SpeedInput {
                    forward_mean_rpm: Some(StatInput {
                        max_abs: Some(30.0),
                        ..StatInput::default()
                    }),
                    wheel_imbalance_rpm: Some(StatInput {
                        max_abs: Some(5.0),
                        ..StatInput::default()
                    }),
                    tracking_error_rpm: Some(StatInput {
                        rms: Some(10.0),
                        ..StatInput::default()
                    }),
                },
                slip: SlipInput {
                    fraction: Some(StatInput {
                        mean: Some(0.2),
                        ..StatInput::default()
                    }),
                },
                power: PowerInput {
                    current_right_a: Some(StatInput {
                        max_abs: Some(2.0),
                        ..StatInput::default()
                    }),
                    current_left_a: Some(StatInput {
                        max_abs: Some(2.5),
                        ..StatInput::default()
                    }),
                },
                profiles: ProfilesInput {
                    fallback_transitions: Some(0),
                },
            },
        }
    }

    #[test]
    fn limits_must_be_finite_and_non_negative() {
        assert!(limits().validate().is_ok());
        let mut bad = limits();
        bad.max_pitch_std_deg = -1.0;
        assert_eq!(
            bad.validate(),
            Err(FilterError::Invalid("max_pitch_std_deg"))
        );
        let mut bad = limits();
        bad.model_error_margin_fraction = f64::NAN;
        assert_eq!(
            bad.validate(),
            Err(FilterError::Invalid("model_error_margin_fraction"))
        );
    }

    #[test]
    fn margin_can_reject_a_candidate_inside_the_raw_limit() {
        let mut limits = limits();
        let report = filter_candidate_set("run".to_owned(), &candidate_set(), &limits);
        assert_eq!(report.accepted_count, 1);
        assert_eq!(report.rejected_count, 0);
        assert!(report.candidates[0].accepted);

        limits.max_pitch_std_deg = 0.54;
        let report = filter_candidate_set("run".to_owned(), &candidate_set(), &limits);
        assert_eq!(report.accepted_count, 0);
        let candidate = &report.candidates[0];
        assert!(!candidate.accepted);
        assert!(candidate
            .reasons
            .iter()
            .any(|reason| reason.contains("pitch_std_deg")));
    }

    #[test]
    fn fallbacks_and_missing_metrics_reject() {
        let limits = FilterLimits {
            max_fallback_transitions: 0,
            ..limits()
        };
        let mut input = candidate_set();
        input.features.profiles.fallback_transitions = Some(1);
        let report = filter_candidate_set("run".to_owned(), &input, &limits);
        assert!(!report.candidates[0].accepted);
        assert!(report.candidates[0]
            .reasons
            .iter()
            .any(|reason| reason.contains("fallback_transitions")));

        let mut input = candidate_set();
        input.features.speed.tracking_error_rpm = None;
        let report = filter_candidate_set("run".to_owned(), &input, &limits);
        assert!(!report.candidates[0].accepted);
        assert!(report.candidates[0]
            .reasons
            .iter()
            .any(|reason| reason.contains("missing metric tracking_error_rms_rpm")));
    }
}
