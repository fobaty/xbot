//! Offline condition classifier and profile advisor for labeled motion runs.
//!
//! This crate consumes the 50 Hz motion recordings parsed by `xbot-metrics`
//! together with explicit per-run condition labels. It trains a deterministic
//! softmax classifier and proposes only profiles that already exist in the
//! compiled profile set. It never talks to the robot, arms anything, edits
//! `robot.toml`, firmware or a recording, and has no control-path handle.

#![forbid(unsafe_code)]

use std::fmt;
use std::path::{Path, PathBuf};

pub mod dataset;
pub mod evaluate;
pub mod features;
pub mod labels;
pub mod model;

pub use dataset::{
    load_dataset, predict_run, propose_profile, LabeledRun, Prediction, ProposedProfile,
    PREDICTION_SCHEMA_VERSION,
};
pub use evaluate::{
    evaluate_dataset, evaluate_directory, ConfusionCell, Evaluation, EvaluationRun,
    EVALUATION_SCHEMA_VERSION,
};
pub use features::{extract_run_features, feature_vector, FEATURE_COUNT, FEATURE_NAMES};
pub use labels::{
    label_path_for, read_label, write_label, Condition, RunLabel, LABEL_SCHEMA_VERSION,
};
pub use model::{
    load_model, save_model, ClassPrediction, Model, ModelNormalization, TrainingMetadata,
    MODEL_SCHEMA_VERSION,
};

/// Offline advisor failures with the path and context that caused them.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum AdvisorError {
    /// Filesystem access failed.
    Io { path: PathBuf, message: String },
    /// A label sidecar was missing, orphaned or invalid.
    Label { path: PathBuf, message: String },
    /// The label sidecar for a run was not found.
    MissingLabel(PathBuf),
    /// A label sidecar had no matching run.
    OrphanLabel(PathBuf),
    /// Writing a label would overwrite an existing sidecar.
    LabelExists(PathBuf),
    /// No `*.jsonl` runs were found in the dataset directory.
    NoRuns(PathBuf),
    /// A motion recording could not be parsed.
    Recording { path: PathBuf, message: String },
    /// A feature required by the model was unavailable in the run.
    MissingFeature { run: String, feature: &'static str },
    /// A feature value was not finite.
    InvalidFeatures(&'static str),
    /// A model file could not be read or parsed.
    Model { path: PathBuf, message: String },
    /// A model document failed schema or shape validation.
    InvalidModel(&'static str),
    /// The training set could not produce a usable model.
    Training(&'static str),
    /// The evaluation input could not produce a classification report.
    Evaluation(&'static str),
}

impl fmt::Display for AdvisorError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io { path, message } => {
                write!(formatter, "cannot access {}: {message}", path.display())
            }
            Self::Label { path, message } => {
                write!(formatter, "invalid label {}: {message}", path.display())
            }
            Self::MissingLabel(path) => {
                write!(formatter, "missing label sidecar {}", path.display())
            }
            Self::OrphanLabel(path) => {
                write!(
                    formatter,
                    "label sidecar {} has no matching .jsonl run",
                    path.display()
                )
            }
            Self::LabelExists(path) => write!(
                formatter,
                "label sidecar {} already exists; pass --force to overwrite",
                path.display()
            ),
            Self::NoRuns(path) => {
                write!(
                    formatter,
                    "no .jsonl motion runs found in {}",
                    path.display()
                )
            }
            Self::Recording { path, message } => {
                write!(formatter, "cannot read {}: {message}", path.display())
            }
            Self::MissingFeature { run, feature } => {
                write!(formatter, "{run}: feature '{feature}' is unavailable")
            }
            Self::InvalidFeatures(feature) => {
                write!(formatter, "feature '{feature}' is not finite")
            }
            Self::Model { path, message } => {
                write!(formatter, "invalid model {}: {message}", path.display())
            }
            Self::InvalidModel(field) => {
                write!(formatter, "invalid model field '{field}'")
            }
            Self::Training(message) => write!(formatter, "cannot train model: {message}"),
            Self::Evaluation(message) => write!(formatter, "cannot evaluate: {message}"),
        }
    }
}

impl std::error::Error for AdvisorError {}

pub(crate) fn path_label(path: &Path) -> String {
    path.file_name()
        .and_then(|name| name.to_str())
        .map(str::to_owned)
        .unwrap_or_else(|| path.display().to_string())
}

pub(crate) fn io_error(path: &Path, error: &std::io::Error) -> AdvisorError {
    AdvisorError::Io {
        path: path.to_owned(),
        message: error.to_string(),
    }
}
