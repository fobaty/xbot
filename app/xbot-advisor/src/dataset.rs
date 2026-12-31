//! Labeled dataset loading and bounded profile proposals.

use std::collections::BTreeSet;
use std::fs;
use std::path::Path;

use serde::Serialize;
use xbot_core::control::PROFILE_SPEED_CASCADE;

use crate::features::{extract_run_features, FEATURE_COUNT};
use crate::labels::{label_path_for, read_label, Condition, RunLabel};
use crate::model::Model;
use crate::{io_error, path_label, AdvisorError};

/// Schema version of a prediction document.
pub const PREDICTION_SCHEMA_VERSION: u32 = 1;

/// One extracted training example tied to its source run and label.
#[derive(Clone, Debug, PartialEq)]
pub struct LabeledRun {
    pub run_file: String,
    pub condition: Condition,
    pub features: [f64; FEATURE_COUNT],
}

/// A profile proposal that is actually present in the compiled profile set.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ProposedProfile {
    pub id: u8,
    pub name: String,
}

/// Advisory output for one unlabeled motion run.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Prediction {
    pub schema_version: u32,
    pub tool: String,
    pub run: String,
    pub condition: Condition,
    pub confidence: f64,
    pub probabilities: std::collections::BTreeMap<String, f64>,
    pub proposed_profile: Option<ProposedProfile>,
    pub note: String,
}

/// Loads every `*.jsonl` run in a flat directory with its label sidecar.
pub fn load_dataset(directory: &Path) -> Result<Vec<LabeledRun>, AdvisorError> {
    let entries = fs::read_dir(directory).map_err(|error| io_error(directory, &error))?;
    let mut run_paths = Vec::new();
    let mut label_paths = Vec::new();
    for entry in entries {
        let entry = entry.map_err(|error| io_error(directory, &error))?;
        let path = entry.path();
        if !path.is_file() {
            continue;
        }
        let Some(name) = path.file_name().and_then(|name| name.to_str()) else {
            continue;
        };
        if name.ends_with(".jsonl") {
            run_paths.push(path);
        } else if name.ends_with(".label.json") {
            label_paths.push(path);
        }
    }
    if run_paths.is_empty() {
        return Err(AdvisorError::NoRuns(directory.to_owned()));
    }
    run_paths.sort_by(|left, right| left.file_name().cmp(&right.file_name()));
    label_paths.sort_by(|left, right| left.file_name().cmp(&right.file_name()));

    let run_names: BTreeSet<String> = run_paths.iter().map(|path| path_label(path)).collect();
    for label_path in &label_paths {
        let name = path_label(label_path);
        let stem = name
            .strip_suffix(".label.json")
            .ok_or_else(|| AdvisorError::Label {
                path: label_path.clone(),
                message: "sidecar name must end in .label.json".to_owned(),
            })?;
        if !run_names.contains(&format!("{stem}.jsonl")) {
            return Err(AdvisorError::OrphanLabel(label_path.clone()));
        }
    }

    let mut dataset = Vec::with_capacity(run_paths.len());
    for run_path in run_paths {
        let run_name = path_label(&run_path);
        let label_path = label_path_for(&run_path)?;
        if !label_path.is_file() {
            return Err(AdvisorError::MissingLabel(label_path));
        }
        let label: RunLabel = read_label(&label_path)?;
        if label.run != run_name {
            return Err(AdvisorError::Label {
                path: label_path,
                message: format!("label names run '{}', expected '{run_name}'", label.run),
            });
        }
        let features = extract_run_features(&run_path)?;
        dataset.push(LabeledRun {
            run_file: run_name,
            condition: label.condition,
            features,
        });
    }
    Ok(dataset)
}

/// Returns the only profile proposal allowed for a condition.
///
/// The current compiled set contains only the speed-cascade baseline. Other
/// conditions stay labeled but propose no profile until a validated compiled
/// profile exists for them.
pub fn propose_profile(condition: Condition) -> Option<ProposedProfile> {
    match condition {
        Condition::SmoothFloor => Some(ProposedProfile {
            id: PROFILE_SPEED_CASCADE,
            name: "speed_cascade".to_owned(),
        }),
        Condition::Carpet
        | Condition::Uphill
        | Condition::Downhill
        | Condition::Step
        | Condition::Sand
        | Condition::Grass => None,
    }
}

/// Classifies one run and maps the label onto the compiled profile set.
pub fn predict_run(run_path: &Path, model: &Model) -> Result<Prediction, AdvisorError> {
    let features = extract_run_features(run_path)?;
    let result = model.predict(&features)?;
    let proposed_profile = propose_profile(result.condition);
    let note = if proposed_profile.is_some() {
        "advisory only: proposed compiled profile; the Pico keeps balance, arming and limits, and the operator must confirm before any change"
    } else {
        "advisory only: no validated compiled profile exists for this condition; the baseline profile stays in force"
    };
    Ok(Prediction {
        schema_version: PREDICTION_SCHEMA_VERSION,
        tool: format!("xbot-advisor {}", env!("CARGO_PKG_VERSION")),
        run: path_label(run_path),
        condition: result.condition,
        confidence: result.confidence,
        probabilities: result.probabilities,
        proposed_profile,
        note: note.to_owned(),
    })
}
