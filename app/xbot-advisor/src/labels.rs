//! Condition label vocabulary and per-run label sidecar schema.
//!
//! One sidecar `<stem>.label.json` sits next to `<stem>.jsonl`. It records the
//! operator's condition label for that whole run; it never edits the run and is
//! only consumed by the offline advisor.

use std::fs;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

use crate::features::extract_run_features;
use crate::{io_error, path_label, AdvisorError};

/// Schema version of a run label sidecar.
pub const LABEL_SCHEMA_VERSION: u32 = 1;

/// Conditions an operator can label on a recorded run.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Condition {
    SmoothFloor,
    Carpet,
    Uphill,
    Downhill,
    Step,
    Sand,
    Grass,
}

impl Condition {
    /// Stable order used to order classes and resolve probability ties.
    pub const ALL: [Self; 7] = [
        Self::SmoothFloor,
        Self::Carpet,
        Self::Uphill,
        Self::Downhill,
        Self::Step,
        Self::Sand,
        Self::Grass,
    ];

    /// Stable snake_case name used in labels, models and reports.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::SmoothFloor => "smooth_floor",
            Self::Carpet => "carpet",
            Self::Uphill => "uphill",
            Self::Downhill => "downhill",
            Self::Step => "step",
            Self::Sand => "sand",
            Self::Grass => "grass",
        }
    }

    /// Parses a snake_case condition name.
    pub fn parse(name: &str) -> Option<Self> {
        Self::ALL
            .into_iter()
            .find(|condition| condition.as_str() == name)
    }
}

/// Sidecar document attached to one recorded run.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct RunLabel {
    pub schema_version: u32,
    pub run: String,
    pub condition: Condition,
    #[serde(default)]
    pub notes: String,
}

/// Returns the sidecar path for a run: `<stem>.label.json`.
pub fn label_path_for(run: &Path) -> Result<PathBuf, AdvisorError> {
    let name = run
        .file_name()
        .and_then(|name| name.to_str())
        .ok_or_else(|| AdvisorError::Label {
            path: run.to_owned(),
            message: "run path has no UTF-8 file name".to_owned(),
        })?;
    let stem = name
        .strip_suffix(".jsonl")
        .ok_or_else(|| AdvisorError::Label {
            path: run.to_owned(),
            message: "run path must end in .jsonl".to_owned(),
        })?;
    if stem.is_empty() {
        return Err(AdvisorError::Label {
            path: run.to_owned(),
            message: "run file name has an empty stem".to_owned(),
        });
    }
    Ok(run.with_file_name(format!("{stem}.label.json")))
}

/// Reads and validates the schema version of one label sidecar.
pub fn read_label(path: &Path) -> Result<RunLabel, AdvisorError> {
    let text = fs::read_to_string(path).map_err(|error| {
        if error.kind() == std::io::ErrorKind::NotFound {
            AdvisorError::MissingLabel(path.to_owned())
        } else {
            io_error(path, &error)
        }
    })?;
    let label: RunLabel = serde_json::from_str(&text).map_err(|error| AdvisorError::Label {
        path: path.to_owned(),
        message: error.to_string(),
    })?;
    if label.schema_version != LABEL_SCHEMA_VERSION {
        return Err(AdvisorError::Label {
            path: path.to_owned(),
            message: format!(
                "unsupported label schema version {} (expected {LABEL_SCHEMA_VERSION})",
                label.schema_version
            ),
        });
    }
    if label.run.is_empty() {
        return Err(AdvisorError::Label {
            path: path.to_owned(),
            message: "label field 'run' is empty".to_owned(),
        });
    }
    Ok(label)
}

/// Writes the sidecar for a run after proving the run produces model features.
///
/// The recording itself is only read. An existing sidecar is preserved unless
/// `force` is set.
pub fn write_label(
    run_path: &Path,
    condition: Condition,
    notes: &str,
    force: bool,
) -> Result<PathBuf, AdvisorError> {
    let label_path = label_path_for(run_path)?;
    if label_path.exists() && !force {
        return Err(AdvisorError::LabelExists(label_path));
    }
    // Refuse to label a run the advisor could not use as an example.
    let _ = extract_run_features(run_path)?;
    let label = RunLabel {
        schema_version: LABEL_SCHEMA_VERSION,
        run: path_label(run_path),
        condition,
        notes: notes.to_owned(),
    };
    let mut text = serde_json::to_string_pretty(&label).map_err(|error| AdvisorError::Label {
        path: label_path.clone(),
        message: format!("cannot encode label: {error}"),
    })?;
    text.push('\n');
    fs::write(&label_path, text).map_err(|error| io_error(&label_path, &error))?;
    Ok(label_path)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn condition_names_round_trip_and_unknown_names_fail() {
        for condition in Condition::ALL {
            assert_eq!(Condition::parse(condition.as_str()), Some(condition));
        }
        assert_eq!(Condition::parse("carpet "), None);
        assert_eq!(Condition::parse("level_floor"), None);
    }

    #[test]
    fn sidecar_path_keeps_multi_dot_stems_and_rejects_other_suffixes() {
        let path = label_path_for(Path::new("/runs/motion-1.jsonl")).unwrap();
        assert_eq!(path, PathBuf::from("/runs/motion-1.label.json"));
        let path = label_path_for(Path::new("/runs/a.b.jsonl")).unwrap();
        assert_eq!(path, PathBuf::from("/runs/a.b.label.json"));
        assert!(matches!(
            label_path_for(Path::new("/runs/motion-1.txt")),
            Err(AdvisorError::Label { .. })
        ));
    }
}
