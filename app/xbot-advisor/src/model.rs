//! Deterministic softmax condition classifier trained from labeled runs.

use std::collections::BTreeMap;
use std::fs;
use std::path::Path;

use serde::{Deserialize, Serialize};

use crate::dataset::LabeledRun;
use crate::features::{FEATURE_COUNT, FEATURE_NAMES};
use crate::labels::Condition;
use crate::{io_error, AdvisorError};

/// Schema version of a saved model document.
pub const MODEL_SCHEMA_VERSION: u32 = 1;
/// Full-batch gradient epochs used by [`Model::train`].
pub const TRAINING_EPOCHS: usize = 600;
/// Learning rate used by [`Model::train`].
pub const LEARNING_RATE: f64 = 0.2;
/// L2 weight penalty used by [`Model::train`].
pub const L2_REGULARIZATION: f64 = 1e-3;
const NORMALIZATION_EPSILON: f64 = 1e-9;

/// Feature mean and scale applied before the linear layer.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct ModelNormalization {
    pub mean: Vec<f64>,
    pub scale: Vec<f64>,
}

/// Evidence about the dataset that produced a model.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct TrainingMetadata {
    pub examples: usize,
    pub class_counts: BTreeMap<String, usize>,
    pub epochs: usize,
    pub learning_rate: f64,
    pub l2: f64,
    pub runs: Vec<String>,
}

/// Serialized classifier model.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", deny_unknown_fields)]
pub struct Model {
    pub schema_version: u32,
    pub tool: String,
    pub feature_names: Vec<String>,
    pub conditions: Vec<Condition>,
    pub normalization: ModelNormalization,
    pub weights: Vec<Vec<f64>>,
    pub biases: Vec<f64>,
    pub training: TrainingMetadata,
}

/// Softmax result for one feature vector.
#[derive(Clone, Debug, PartialEq)]
pub struct ClassPrediction {
    pub condition: Condition,
    pub confidence: f64,
    pub probabilities: BTreeMap<String, f64>,
}

impl Model {
    /// Trains a deterministic softmax classifier on labeled run features.
    pub fn train(examples: &[LabeledRun]) -> Result<Self, AdvisorError> {
        if examples.len() < 2 {
            return Err(AdvisorError::Training(
                "at least two labeled examples are required",
            ));
        }
        let conditions: Vec<Condition> = Condition::ALL
            .into_iter()
            .filter(|condition| {
                examples
                    .iter()
                    .any(|example| example.condition == *condition)
            })
            .collect();
        if conditions.len() < 2 {
            return Err(AdvisorError::Training(
                "at least two distinct condition labels are required",
            ));
        }
        for example in examples {
            for (index, value) in example.features.iter().enumerate() {
                if !value.is_finite() {
                    return Err(AdvisorError::InvalidFeatures(FEATURE_NAMES[index]));
                }
            }
        }

        let example_count = examples.len() as f64;
        let mut mean = vec![0.0_f64; FEATURE_COUNT];
        for example in examples {
            for (index, value) in example.features.iter().enumerate() {
                mean[index] += *value;
            }
        }
        for value in &mut mean {
            *value /= example_count;
        }
        let mut scale = vec![1.0_f64; FEATURE_COUNT];
        for index in 0..FEATURE_COUNT {
            let variance = examples
                .iter()
                .map(|example| {
                    let diff = example.features[index] - mean[index];
                    diff * diff
                })
                .sum::<f64>()
                / example_count;
            let std = variance.sqrt();
            scale[index] = if std > NORMALIZATION_EPSILON {
                std
            } else {
                1.0
            };
        }

        let standardized: Vec<[f64; FEATURE_COUNT]> = examples
            .iter()
            .map(|example| {
                let mut row = [0.0_f64; FEATURE_COUNT];
                for index in 0..FEATURE_COUNT {
                    row[index] = (example.features[index] - mean[index]) / scale[index];
                }
                row
            })
            .collect();
        let mut labels = Vec::with_capacity(examples.len());
        for example in examples {
            let index = conditions
                .iter()
                .position(|condition| *condition == example.condition)
                .ok_or(AdvisorError::Training("unknown training condition"))?;
            labels.push(index);
        }

        let class_count = conditions.len();
        let mut weights = vec![vec![0.0_f64; FEATURE_COUNT]; class_count];
        let mut biases = vec![0.0_f64; class_count];
        let mut weight_gradient = vec![vec![0.0_f64; FEATURE_COUNT]; class_count];
        let mut bias_gradient = vec![0.0_f64; class_count];

        for _ in 0..TRAINING_EPOCHS {
            for row in &mut weight_gradient {
                row.fill(0.0);
            }
            bias_gradient.fill(0.0);
            for (example_index, row) in standardized.iter().enumerate() {
                let logits: Vec<f64> = (0..class_count)
                    .map(|class| {
                        let mut value = biases[class];
                        for (feature, input) in row.iter().enumerate() {
                            value += weights[class][feature] * input;
                        }
                        value
                    })
                    .collect();
                let probabilities = softmax(&logits);
                let target = labels[example_index];
                for class in 0..class_count {
                    let difference = probabilities[class] - f64::from(class == target);
                    bias_gradient[class] += difference;
                    for feature in 0..FEATURE_COUNT {
                        weight_gradient[class][feature] += difference * row[feature];
                    }
                }
            }
            for class in 0..class_count {
                biases[class] -= LEARNING_RATE * bias_gradient[class] / example_count;
                for feature in 0..FEATURE_COUNT {
                    let gradient = weight_gradient[class][feature] / example_count
                        + L2_REGULARIZATION * weights[class][feature];
                    weights[class][feature] -= LEARNING_RATE * gradient;
                }
            }
        }

        for row in &weights {
            if row.iter().any(|value| !value.is_finite()) {
                return Err(AdvisorError::Training("training diverged"));
            }
        }
        if biases.iter().any(|value| !value.is_finite()) {
            return Err(AdvisorError::Training("training diverged"));
        }

        let mut class_counts = BTreeMap::new();
        for condition in &conditions {
            let count = examples
                .iter()
                .filter(|example| example.condition == *condition)
                .count();
            class_counts.insert(condition.as_str().to_owned(), count);
        }
        let mut runs: Vec<String> = examples
            .iter()
            .map(|example| example.run_file.clone())
            .collect();
        runs.sort();

        let model = Self {
            schema_version: MODEL_SCHEMA_VERSION,
            tool: format!("xbot-advisor {}", env!("CARGO_PKG_VERSION")),
            feature_names: FEATURE_NAMES
                .iter()
                .map(|name| (*name).to_owned())
                .collect(),
            conditions,
            normalization: ModelNormalization { mean, scale },
            weights,
            biases,
            training: TrainingMetadata {
                examples: examples.len(),
                class_counts,
                epochs: TRAINING_EPOCHS,
                learning_rate: LEARNING_RATE,
                l2: L2_REGULARIZATION,
                runs,
            },
        };
        if model.validate().is_err() {
            return Err(AdvisorError::Training("training produced an invalid model"));
        }
        Ok(model)
    }

    /// Validates schema, shape, uniqueness and finiteness of a model.
    pub fn validate(&self) -> Result<(), AdvisorError> {
        if self.schema_version != MODEL_SCHEMA_VERSION {
            return Err(AdvisorError::InvalidModel("schemaVersion"));
        }
        if self.feature_names.len() != FEATURE_COUNT
            || self
                .feature_names
                .iter()
                .zip(FEATURE_NAMES)
                .any(|(actual, expected)| actual != expected)
        {
            return Err(AdvisorError::InvalidModel("featureNames"));
        }
        if self.conditions.len() < 2 {
            return Err(AdvisorError::InvalidModel("conditions"));
        }
        for (index, condition) in self.conditions.iter().enumerate() {
            if self.conditions[..index].contains(condition) {
                return Err(AdvisorError::InvalidModel("conditions"));
            }
        }
        if self.normalization.mean.len() != FEATURE_COUNT
            || self.normalization.scale.len() != FEATURE_COUNT
            || self
                .normalization
                .mean
                .iter()
                .any(|value| !value.is_finite())
            || self
                .normalization
                .scale
                .iter()
                .any(|value| !value.is_finite() || *value <= 0.0)
        {
            return Err(AdvisorError::InvalidModel("normalization"));
        }
        if self.weights.len() != self.conditions.len()
            || self
                .weights
                .iter()
                .any(|row| row.len() != FEATURE_COUNT || row.iter().any(|v| !v.is_finite()))
        {
            return Err(AdvisorError::InvalidModel("weights"));
        }
        if self.biases.len() != self.conditions.len()
            || self.biases.iter().any(|value| !value.is_finite())
        {
            return Err(AdvisorError::InvalidModel("biases"));
        }
        self.validate_training()
    }

    fn validate_training(&self) -> Result<(), AdvisorError> {
        let training = &self.training;
        if training.examples == 0 || training.runs.len() != training.examples {
            return Err(AdvisorError::InvalidModel("training"));
        }
        if training.epochs == 0 {
            return Err(AdvisorError::InvalidModel("training"));
        }
        if !training.learning_rate.is_finite() || training.learning_rate <= 0.0 {
            return Err(AdvisorError::InvalidModel("training"));
        }
        if !training.l2.is_finite() || training.l2 < 0.0 {
            return Err(AdvisorError::InvalidModel("training"));
        }
        if training.class_counts.len() != self.conditions.len() {
            return Err(AdvisorError::InvalidModel("training"));
        }
        let mut total = 0usize;
        for condition in &self.conditions {
            let count = training
                .class_counts
                .get(condition.as_str())
                .copied()
                .ok_or(AdvisorError::InvalidModel("training"))?;
            if count == 0 {
                return Err(AdvisorError::InvalidModel("training"));
            }
            total = total
                .checked_add(count)
                .ok_or(AdvisorError::InvalidModel("training"))?;
        }
        if total != training.examples {
            return Err(AdvisorError::InvalidModel("training"));
        }
        if training.runs.iter().any(|run| run.is_empty()) {
            return Err(AdvisorError::InvalidModel("training"));
        }
        Ok(())
    }

    /// Classifies one fixed feature vector.
    pub fn predict(
        &self,
        features: &[f64; FEATURE_COUNT],
    ) -> Result<ClassPrediction, AdvisorError> {
        self.validate()?;
        for (index, value) in features.iter().enumerate() {
            if !value.is_finite() {
                return Err(AdvisorError::InvalidFeatures(FEATURE_NAMES[index]));
            }
        }
        let normalized: [f64; FEATURE_COUNT] = std::array::from_fn(|index| {
            (features[index] - self.normalization.mean[index]) / self.normalization.scale[index]
        });
        let logits: Vec<f64> = self
            .conditions
            .iter()
            .enumerate()
            .map(|(class, _)| {
                let mut value = self.biases[class];
                for (feature, input) in normalized.iter().enumerate() {
                    value += self.weights[class][feature] * input;
                }
                value
            })
            .collect();
        let probabilities = softmax(&logits);
        let mut best_index = 0usize;
        let mut best_probability = probabilities[0];
        for (index, probability) in probabilities.iter().enumerate().skip(1) {
            if *probability > best_probability {
                best_index = index;
                best_probability = *probability;
            }
        }
        let mut by_name = BTreeMap::new();
        for (condition, probability) in self.conditions.iter().zip(&probabilities) {
            by_name.insert(condition.as_str().to_owned(), *probability);
        }
        Ok(ClassPrediction {
            condition: self.conditions[best_index],
            confidence: best_probability,
            probabilities: by_name,
        })
    }
}

fn softmax(logits: &[f64]) -> Vec<f64> {
    let maximum = logits.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let exponentials: Vec<f64> = logits.iter().map(|logit| (logit - maximum).exp()).collect();
    let sum: f64 = exponentials.iter().sum();
    exponentials.into_iter().map(|value| value / sum).collect()
}

/// Writes a validated model as pretty JSON with a trailing newline.
pub fn save_model(path: &Path, model: &Model) -> Result<(), AdvisorError> {
    model.validate()?;
    let mut text = serde_json::to_string_pretty(model).map_err(|error| AdvisorError::Model {
        path: path.to_owned(),
        message: format!("cannot encode model: {error}"),
    })?;
    text.push('\n');
    fs::write(path, text).map_err(|error| io_error(path, &error))
}

/// Reads, parses and validates a model document.
pub fn load_model(path: &Path) -> Result<Model, AdvisorError> {
    let text = fs::read_to_string(path).map_err(|error| AdvisorError::Model {
        path: path.to_owned(),
        message: error.to_string(),
    })?;
    let model: Model = serde_json::from_str(&text).map_err(|error| AdvisorError::Model {
        path: path.to_owned(),
        message: error.to_string(),
    })?;
    model.validate()?;
    Ok(model)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn softmax_is_normalized_and_stable() {
        let probabilities = softmax(&[1000.0, 1001.0, 999.0]);
        assert!((probabilities.iter().sum::<f64>() - 1.0).abs() < 1e-12);
        assert!(probabilities[1] > probabilities[0]);
        assert!(probabilities[0] > probabilities[2]);
        assert!(probabilities.iter().all(|value| value.is_finite()));
    }
}
