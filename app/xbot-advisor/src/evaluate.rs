//! Held-out evaluation of a saved classifier over labeled motion runs.
//!
//! Evaluation reports counts and per-class confusion without applying a
//! pass/fail threshold. It never edits a recording, label sidecar, model or
//! `robot.toml` and has no control path.

use std::collections::BTreeMap;
use std::path::Path;

use serde::Serialize;

use crate::dataset::{load_dataset, propose_profile, LabeledRun, ProposedProfile};
use crate::labels::Condition;
use crate::model::Model;
use crate::AdvisorError;

/// Schema version of an evaluation document.
pub const EVALUATION_SCHEMA_VERSION: u32 = 1;

/// One confusion-matrix cell keyed by expected and predicted condition.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct ConfusionCell {
    pub expected: String,
    pub predicted: String,
    pub count: usize,
}

/// One evaluated run with its expected and predicted condition.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct EvaluationRun {
    pub run: String,
    pub expected: Condition,
    pub predicted: Condition,
    pub confidence: f64,
    pub correct: bool,
    pub probabilities: BTreeMap<String, f64>,
    pub proposed_profile: Option<ProposedProfile>,
}

/// Classification report for a labeled run directory.
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct Evaluation {
    pub schema_version: u32,
    pub tool: String,
    pub model_conditions: Vec<String>,
    pub examples: usize,
    pub correct: usize,
    pub accuracy: f64,
    pub classes: Vec<String>,
    pub confusion: Vec<ConfusionCell>,
    pub results: Vec<EvaluationRun>,
    pub note: String,
}

/// Evaluates a saved model on already loaded labeled examples.
pub fn evaluate_dataset(
    examples: &[LabeledRun],
    model: &Model,
) -> Result<Evaluation, AdvisorError> {
    if examples.is_empty() {
        return Err(AdvisorError::Evaluation("no labeled examples to evaluate"));
    }
    model.validate()?;

    let mut results = Vec::with_capacity(examples.len());
    let mut correct = 0usize;
    let mut confusion: BTreeMap<(Condition, Condition), usize> = BTreeMap::new();
    for example in examples {
        let prediction = model.predict(&example.features)?;
        let is_correct = prediction.condition == example.condition;
        if is_correct {
            correct += 1;
        }
        *confusion
            .entry((example.condition, prediction.condition))
            .or_insert(0) += 1;
        results.push(EvaluationRun {
            run: example.run_file.clone(),
            expected: example.condition,
            predicted: prediction.condition,
            confidence: prediction.confidence,
            correct: is_correct,
            probabilities: prediction.probabilities,
            proposed_profile: propose_profile(prediction.condition),
        });
    }

    // Include conditions present in the model or in the labeled hold-out so
    // that an unseen expected condition is visible as a confusion row.
    let classes: Vec<Condition> = Condition::ALL
        .into_iter()
        .filter(|condition| {
            model.conditions.contains(condition)
                || examples
                    .iter()
                    .any(|example| example.condition == *condition)
        })
        .collect();
    let mut cells = Vec::with_capacity(classes.len() * classes.len());
    for expected in &classes {
        for predicted in &classes {
            let count = confusion
                .get(&(*expected, *predicted))
                .copied()
                .unwrap_or(0);
            cells.push(ConfusionCell {
                expected: expected.as_str().to_owned(),
                predicted: predicted.as_str().to_owned(),
                count,
            });
        }
    }

    Ok(Evaluation {
        schema_version: EVALUATION_SCHEMA_VERSION,
        tool: format!("xbot-advisor {}", env!("CARGO_PKG_VERSION")),
        model_conditions: model
            .conditions
            .iter()
            .map(|condition| condition.as_str().to_owned())
            .collect(),
        examples: examples.len(),
        correct,
        accuracy: correct as f64 / examples.len() as f64,
        classes: classes
            .iter()
            .map(|condition| condition.as_str().to_owned())
            .collect(),
        confusion: cells,
        results,
        note: "classification report only: no pass/fail threshold, no profile switch and no robot or recording edit; evaluate on a separately labeled hold-out directory to check generalization".to_owned(),
    })
}

/// Loads a labeled directory and evaluates a saved model over every run.
pub fn evaluate_directory(directory: &Path, model: &Model) -> Result<Evaluation, AdvisorError> {
    let examples = load_dataset(directory)?;
    evaluate_dataset(&examples, model)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::features::FEATURE_COUNT;

    fn example(run: &str, condition: Condition, value: f64) -> LabeledRun {
        LabeledRun {
            run_file: run.to_owned(),
            condition,
            features: [value; FEATURE_COUNT],
        }
    }

    #[test]
    fn empty_evaluation_is_refused() {
        let examples = [
            example("a.jsonl", Condition::SmoothFloor, 0.0),
            example("b.jsonl", Condition::Carpet, 1.0),
        ];
        let model = Model::train(&examples).expect("train");
        assert!(matches!(
            evaluate_dataset(&[], &model),
            Err(AdvisorError::Evaluation(_))
        ));
    }
}
