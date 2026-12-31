//! Simulator-only tiny-MLP residual policy and its offline trainer.
//!
//! This module is an end-to-end example for the Simplex harness: a small
//! deterministic network proposes a bounded residual torque around the
//! baseline controller. The embedded weights are produced by
//! [`train_residual`] from the ideal simulator plant; nothing here runs on the
//! robot or alters the real control path.

use std::fmt;

use xbot_core::control::{BalanceConfig, BalanceController};
use xbot_core::CoreError;

use crate::simplex::{
    simulate_simplex, Proposal, ProposalInput, Proposer, SimplexConfig, SimplexError,
};
use crate::{Scenario, Tuning, DIVERGENCE_LIMIT_DEG};

/// Input vector length of the tiny residual network.
pub const RESIDUAL_INPUTS: usize = 3;
/// Hidden tanh units in the single hidden layer.
pub const RESIDUAL_HIDDEN: usize = 16;
/// Tilt input normalization, degrees per unit.
pub const TILT_INPUT_SCALE_DEG: f32 = 10.0;
/// Tilt-rate input normalization, degrees per second per unit.
pub const TILT_RATE_INPUT_SCALE_DEG_S: f32 = 100.0;
/// Residual authority used to train the embedded demo weights, torque units.
pub const EMBEDDED_OUTPUT_SCALE: f32 = 0.02;

/// A single-hidden-layer tanh network with a scalar tanh output.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TinyMlp {
    input_weights: [[f32; RESIDUAL_INPUTS]; RESIDUAL_HIDDEN],
    hidden_bias: [f32; RESIDUAL_HIDDEN],
    output_weights: [f32; RESIDUAL_HIDDEN],
    output_bias: f32,
}

impl TinyMlp {
    /// Evaluates the network in `[-1, 1]`.
    pub fn forward(&self, input: &[f32; RESIDUAL_INPUTS]) -> f32 {
        let mut output = self.output_bias;
        for unit in 0..RESIDUAL_HIDDEN {
            let mut sum = self.hidden_bias[unit];
            for index in 0..RESIDUAL_INPUTS {
                sum += self.input_weights[unit][index] * input[index];
            }
            output += self.output_weights[unit] * sum.tanh();
        }
        output.tanh()
    }
}

/// Bounded residual policy implementing the supervisor's untrusted proposer.
#[derive(Clone, Debug, PartialEq)]
pub struct ResidualPolicy {
    mlp: TinyMlp,
    output_scale: f32,
}

impl ResidualPolicy {
    /// Returns the residual torque for the current observation.
    ///
    /// Non-finite observations propagate through the network so the supervisor
    /// rejects the proposal as `NonFinite` instead of silently clamping it.
    pub fn predict(
        &self,
        tilt_deg: f32,
        tilt_rate_deg_s: f32,
        baseline_torque: f32,
        torque_limit: f32,
    ) -> f32 {
        let limit = if torque_limit.is_finite() && torque_limit > 0.0 {
            torque_limit
        } else {
            1.0
        };
        let input = [
            tilt_deg / TILT_INPUT_SCALE_DEG,
            tilt_rate_deg_s / TILT_RATE_INPUT_SCALE_DEG_S,
            baseline_torque / limit,
        ];
        self.mlp.forward(&input) * self.output_scale
    }

    /// Residual for a supervisor step.
    pub fn residual_for(&self, input: &ProposalInput) -> f32 {
        self.predict(
            input.tilt_deg,
            input.tilt_rate_deg_s,
            input.baseline_torque,
            input.torque_limit,
        )
    }

    /// Output authority the network was trained around.
    pub const fn output_scale(&self) -> f32 {
        self.output_scale
    }
}

impl Proposer for ResidualPolicy {
    fn propose(&mut self, input: &ProposalInput) -> Option<Proposal> {
        Some(Proposal {
            residual_torque: self.residual_for(input),
            age_steps: 0,
        })
    }
}

/// Training knobs for offline residual learning.
///
/// All values are simulator parameters; the caller supplies the measured plant
/// and baseline gains separately.
#[derive(Clone, Debug, PartialEq)]
pub struct ResidualTrainingConfig {
    /// Residual authority and output scale in torque units.
    pub trust_region_torque: f32,
    /// Reference teacher gain, torque per radian of tilt.
    pub teacher_tilt_gain: f32,
    /// Reference teacher gain, torque per radian per second of tilt rate.
    pub teacher_rate_gain: f32,
    /// Initial tilts used to generate teacher trajectories.
    pub initial_tilts_deg: Vec<f32>,
    /// Simulation step, seconds.
    pub dt_s: f32,
    /// Trajectory length, seconds.
    pub duration_s: f32,
    /// Keep every Nth simulation sample as a training example.
    pub sample_stride: usize,
    /// Adam epochs.
    pub epochs: usize,
    /// Adam mini-batch size.
    pub batch_size: usize,
    /// Adam learning rate.
    pub learning_rate: f32,
    /// Deterministic initialization and shuffle seed.
    pub seed: u64,
}

impl ResidualTrainingConfig {
    fn validate(&self) -> Result<(), ResidualError> {
        if !self.trust_region_torque.is_finite() || self.trust_region_torque <= 0.0 {
            return Err(ResidualError::Invalid("trust_region_torque"));
        }
        for (value, name) in [
            (self.teacher_tilt_gain, "teacher_tilt_gain"),
            (self.teacher_rate_gain, "teacher_rate_gain"),
            (self.dt_s, "dt_s"),
            (self.duration_s, "duration_s"),
            (self.learning_rate, "learning_rate"),
        ] {
            if !value.is_finite() || value <= 0.0 {
                return Err(ResidualError::Invalid(name));
            }
        }
        if self.initial_tilts_deg.is_empty()
            || self.initial_tilts_deg.iter().any(|tilt| !tilt.is_finite())
        {
            return Err(ResidualError::Invalid("initial_tilts_deg"));
        }
        if self.sample_stride == 0 {
            return Err(ResidualError::Invalid("sample_stride"));
        }
        if self.epochs == 0 {
            return Err(ResidualError::Invalid("epochs"));
        }
        if self.batch_size == 0 {
            return Err(ResidualError::Invalid("batch_size"));
        }
        Ok(())
    }
}

/// Rejected residual-training inputs or an unstable teacher rollout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ResidualError {
    /// A training field was non-finite, non-positive or empty.
    Invalid(&'static str),
    /// The teacher rollout diverged and cannot provide training samples.
    TrainingDiverged,
    /// The supervisor or controller rejected a simulation input.
    Simplex(SimplexError),
}

impl fmt::Display for ResidualError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Invalid(name) => write!(formatter, "invalid residual training setting '{name}'"),
            Self::TrainingDiverged => formatter.write_str("teacher rollout diverged"),
            Self::Simplex(error) => write!(formatter, "{error}"),
        }
    }
}

impl std::error::Error for ResidualError {}

impl From<SimplexError> for ResidualError {
    fn from(error: SimplexError) -> Self {
        Self::Simplex(error)
    }
}

impl From<CoreError> for ResidualError {
    fn from(error: CoreError) -> Self {
        Self::Simplex(SimplexError::from(error))
    }
}

/// Result of one deterministic offline training run.
#[derive(Clone, Debug, PartialEq)]
pub struct TrainedResidual {
    pub policy: ResidualPolicy,
    pub samples: usize,
    pub initial_mse: f32,
    pub final_mse: f32,
}

fn teacher_residual(
    tilt_deg: f32,
    tilt_rate_deg_s: f32,
    tilt_gain: f32,
    rate_gain: f32,
    trust: f32,
) -> f32 {
    let tilt_rad = tilt_deg.to_radians();
    let rate_rad_s = tilt_rate_deg_s.to_radians();
    (tilt_gain * tilt_rad + rate_gain * rate_rad_s).clamp(-trust, trust)
}

struct TeacherProposer {
    tilt_gain: f32,
    rate_gain: f32,
    trust: f32,
}

impl Proposer for TeacherProposer {
    fn propose(&mut self, input: &ProposalInput) -> Option<Proposal> {
        Some(Proposal {
            residual_torque: teacher_residual(
                input.tilt_deg,
                input.tilt_rate_deg_s,
                self.tilt_gain,
                self.rate_gain,
                self.trust,
            ),
            age_steps: 0,
        })
    }
}

fn feature_vector(
    tilt_deg: f32,
    tilt_rate_deg_s: f32,
    baseline_torque: f32,
    torque_limit: f32,
) -> [f32; RESIDUAL_INPUTS] {
    let limit = if torque_limit.is_finite() && torque_limit > 0.0 {
        torque_limit
    } else {
        1.0
    };
    [
        tilt_deg / TILT_INPUT_SCALE_DEG,
        tilt_rate_deg_s / TILT_RATE_INPUT_SCALE_DEG_S,
        baseline_torque / limit,
    ]
}

fn collect_training_samples(
    tuning: &Tuning,
    config: BalanceConfig,
    training: &ResidualTrainingConfig,
) -> Result<Vec<([f32; RESIDUAL_INPUTS], f32)>, ResidualError> {
    let supervisor = SimplexConfig {
        trust_region_torque: training.trust_region_torque,
        // Teacher rollouts collect labels, so slew limiting is relaxed while
        // the trust-region clamp and finite checks still apply.
        max_residual_rate_per_s: training.trust_region_torque / training.dt_s * 4.0,
        recovery_tilt_deg: DIVERGENCE_LIMIT_DEG - 5.0,
        recovery_tilt_rate_deg_s: 1.0e6,
        release_tilt_deg: DIVERGENCE_LIMIT_DEG - 5.0,
        release_tilt_rate_deg_s: 1.0e6,
        max_proposal_age_steps: 0,
    };
    supervisor.validate()?;

    let mut samples = Vec::new();
    for &initial_tilt_deg in &training.initial_tilts_deg {
        let scenario = Scenario {
            initial_tilt_deg,
            dt_s: training.dt_s,
            duration_s: training.duration_s,
            throttle: 0.0,
            steering: 0.0,
        };
        let mut teacher = TeacherProposer {
            tilt_gain: training.teacher_tilt_gain,
            rate_gain: training.teacher_rate_gain,
            trust: training.trust_region_torque,
        };
        let run = simulate_simplex(tuning, config, &scenario, &supervisor, &mut teacher)?;
        if run.diverged {
            return Err(ResidualError::TrainingDiverged);
        }
        for sample in run.samples.iter().step_by(training.sample_stride) {
            let features = feature_vector(
                sample.tilt_deg,
                sample.tilt_rate_deg_s,
                sample.baseline_torque,
                tuning.torque_limit,
            );
            let target = teacher_residual(
                sample.tilt_deg,
                sample.tilt_rate_deg_s,
                training.teacher_tilt_gain,
                training.teacher_rate_gain,
                training.trust_region_torque,
            ) / training.trust_region_torque;
            samples.push((features, target.clamp(-1.0, 1.0)));
        }
    }
    Ok(samples)
}

struct SplitMix64 {
    state: u64,
}

impl SplitMix64 {
    fn new(seed: u64) -> Self {
        Self { state: seed }
    }

    fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut value = self.state;
        value = (value ^ (value >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        value = (value ^ (value >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        value ^ (value >> 31)
    }

    fn next_unit(&mut self) -> f32 {
        let bits = (self.next_u64() >> 40) as u32;
        bits as f32 / (1u32 << 24) as f32
    }

    fn signed(&mut self, limit: f32) -> f32 {
        (self.next_unit() * 2.0 - 1.0) * limit
    }
}

const W1: usize = RESIDUAL_HIDDEN * RESIDUAL_INPUTS;
const B1: usize = RESIDUAL_HIDDEN;
const W2: usize = RESIDUAL_HIDDEN;
const B2: usize = 1;
const PARAM_COUNT: usize = W1 + B1 + W2 + B2;

fn initial_parameters(seed: u64) -> Vec<f32> {
    let mut rng = SplitMix64::new(seed);
    let input_limit = (6.0 / (RESIDUAL_INPUTS + RESIDUAL_HIDDEN) as f32).sqrt();
    let output_limit = (6.0 / (RESIDUAL_HIDDEN + 1) as f32).sqrt();
    let mut params = vec![0.0; PARAM_COUNT];
    for value in params.iter_mut().take(W1) {
        *value = rng.signed(input_limit);
    }
    for value in params.iter_mut().skip(W1).take(W2) {
        *value = rng.signed(output_limit);
    }
    params
}

fn mlp_from_parameters(params: &[f32]) -> TinyMlp {
    let mut input_weights = [[0.0; RESIDUAL_INPUTS]; RESIDUAL_HIDDEN];
    for unit in 0..RESIDUAL_HIDDEN {
        for index in 0..RESIDUAL_INPUTS {
            input_weights[unit][index] = params[unit * RESIDUAL_INPUTS + index];
        }
    }
    let mut hidden_bias = [0.0; RESIDUAL_HIDDEN];
    let mut output_weights = [0.0; RESIDUAL_HIDDEN];
    for unit in 0..RESIDUAL_HIDDEN {
        hidden_bias[unit] = params[W1 + unit];
        output_weights[unit] = params[W1 + B1 + unit];
    }
    TinyMlp {
        input_weights,
        hidden_bias,
        output_weights,
        output_bias: params[W1 + B1 + W2],
    }
}

fn dataset_mse(policy: &ResidualPolicy, samples: &[([f32; RESIDUAL_INPUTS], f32)]) -> f32 {
    let mut sum = 0.0;
    for (features, target) in samples {
        let predicted = policy.mlp.forward(features);
        let error = predicted - target;
        sum += error * error;
    }
    sum / samples.len() as f32
}

/// Trains the deterministic tiny MLP offline in the ideal simulator.
pub fn train_residual(
    tuning: &Tuning,
    config: BalanceConfig,
    training: &ResidualTrainingConfig,
) -> Result<TrainedResidual, ResidualError> {
    training.validate()?;
    // Validate the controller and plant inputs before generating rollouts.
    let mut probe = BalanceController::new(config)?;
    let _ = probe.update(0.0, 0.0, 0.0, 0.0, training.dt_s, tuning.torque_limit)?;
    let samples = collect_training_samples(tuning, config, training)?;
    if samples.is_empty() {
        return Err(ResidualError::Invalid("initial_tilts_deg"));
    }

    let mut params = initial_parameters(training.seed);
    let initial_policy = ResidualPolicy {
        mlp: mlp_from_parameters(&params),
        output_scale: training.trust_region_torque,
    };
    let initial_mse = dataset_mse(&initial_policy, &samples);

    let mut rng = SplitMix64::new(training.seed ^ 0xD1B5_4A32_D192_ED03);
    let mut order: Vec<usize> = (0..samples.len()).collect();
    let mut gradient = vec![0.0_f32; PARAM_COUNT];
    let mut first_moment = vec![0.0_f32; PARAM_COUNT];
    let mut second_moment = vec![0.0_f32; PARAM_COUNT];
    let beta1 = 0.9_f32;
    let beta2 = 0.999_f32;
    let epsilon = 1e-8_f32;
    let mut beta1_power = 1.0_f32;
    let mut beta2_power = 1.0_f32;

    for _epoch in 0..training.epochs {
        for index in (1..order.len()).rev() {
            let swap = (rng.next_u64() as usize) % (index + 1);
            order.swap(index, swap);
        }
        for batch in order.chunks(training.batch_size) {
            gradient.fill(0.0);
            let scale = 1.0 / batch.len() as f32;
            for &sample_index in batch {
                let (features, target) = samples[sample_index];
                let mut hidden = [0.0_f32; RESIDUAL_HIDDEN];
                let mut output_sum = params[W1 + B1 + W2];
                for unit in 0..RESIDUAL_HIDDEN {
                    let mut sum = params[W1 + unit];
                    for index in 0..RESIDUAL_INPUTS {
                        sum += params[unit * RESIDUAL_INPUTS + index] * features[index];
                    }
                    hidden[unit] = sum.tanh();
                    output_sum += params[W1 + B1 + unit] * hidden[unit];
                }
                let output = output_sum.tanh();
                let d_output = 2.0 * (output - target) * (1.0 - output * output) * scale;
                gradient[W1 + B1 + W2] += d_output;
                for unit in 0..RESIDUAL_HIDDEN {
                    let output_weight = params[W1 + B1 + unit];
                    gradient[W1 + B1 + unit] += d_output * hidden[unit];
                    let d_hidden = d_output * output_weight * (1.0 - hidden[unit] * hidden[unit]);
                    gradient[W1 + unit] += d_hidden;
                    for index in 0..RESIDUAL_INPUTS {
                        gradient[unit * RESIDUAL_INPUTS + index] += d_hidden * features[index];
                    }
                }
            }
            beta1_power *= beta1;
            beta2_power *= beta2;
            let step = training.learning_rate / (1.0 - beta1_power);
            let denominator = 1.0 - beta2_power;
            for index in 0..PARAM_COUNT {
                let g = gradient[index];
                first_moment[index] = beta1 * first_moment[index] + (1.0 - beta1) * g;
                second_moment[index] = beta2 * second_moment[index] + (1.0 - beta2) * g * g;
                let corrected_first = first_moment[index] / (1.0 - beta1_power);
                let corrected_second = second_moment[index] / denominator;
                params[index] -= step * corrected_first / (corrected_second.sqrt() + epsilon);
            }
        }
    }

    let policy = ResidualPolicy {
        mlp: mlp_from_parameters(&params),
        output_scale: training.trust_region_torque,
    };
    let final_mse = dataset_mse(&policy, &samples);
    Ok(TrainedResidual {
        policy,
        samples: samples.len(),
        initial_mse,
        final_mse,
    })
}

/// Training setup used to produce the embedded simulator demo weights.
///
/// The gains and scenario values are simulator knobs tied to the nominal
/// example plant documented in `app/README.md`, not robot parameters.
pub fn embedded_training_config() -> ResidualTrainingConfig {
    ResidualTrainingConfig {
        trust_region_torque: EMBEDDED_OUTPUT_SCALE,
        teacher_tilt_gain: 1.4,
        teacher_rate_gain: 0.1,
        initial_tilts_deg: (-5..=5).map(|value| value as f32).collect(),
        dt_s: 0.005,
        duration_s: 2.0,
        sample_stride: 3,
        epochs: 400,
        batch_size: 32,
        learning_rate: 0.01,
        seed: 0x5842_4F54,
    }
}

// Embedded weights produced by `train_residual` with the nominal example plant.
const EMBEDDED_MLP: TinyMlp = TinyMlp {
    input_weights: [
        [-0.10394707, -0.10389419, 0.04859376],
        [-0.43623498, -0.46614674, 0.48244238],
        [0.4933067, -0.39185145, 1.243864],
        [0.7601305, 0.08674389, 0.9180658],
        [0.09254261, 0.037361056, 0.0005605542],
        [0.21439545, -0.18747321, 0.65484005],
        [-0.43249884, 0.473254, -0.99228686],
        [0.16051185, -0.4546948, 1.2838682],
        [0.15606351, 0.17462064, -0.060435407],
        [0.5938385, 0.02573925, 1.1533059],
        [-0.07276958, -0.07272092, 0.034020152],
        [0.77022034, 0.16697477, 0.9275368],
        [0.72971475, 0.08547006, 1.0361222],
        [0.70711523, 0.07381869, 0.7874622],
        [0.24630643, 0.24681543, -0.1146216],
        [-0.8054858, 0.74300504, -0.37892535],
    ],
    hidden_bias: [
        -2.2141597e-9,
        0.00076934975,
        -0.29230726,
        0.0042101434,
        -0.00041271938,
        0.00074554567,
        -0.012783182,
        0.006986471,
        0.00025768083,
        0.01148596,
        1.7418009e-7,
        0.0031380197,
        0.012672529,
        0.00094087713,
        8.525129e-6,
        -0.009178657,
    ],
    output_weights: [
        -2.5019148e-8,
        0.013881355,
        0.3199733,
        0.50699365,
        -0.00024181209,
        0.094637215,
        -0.8836706,
        0.6400673,
        0.0011936156,
        0.8361165,
        1.5728737e-6,
        0.4189306,
        0.8579071,
        0.26696798,
        -5.7591886e-5,
        -0.62637,
    ],
    output_bias: 0.04414952,
};

/// Returns the embedded policy trained for the nominal simulator example.
pub fn trained_residual_policy() -> ResidualPolicy {
    ResidualPolicy {
        mlp: EMBEDDED_MLP,
        output_scale: EMBEDDED_OUTPUT_SCALE,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::simulate;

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

    fn scenario(initial_tilt_deg: f32) -> Scenario {
        Scenario {
            initial_tilt_deg,
            dt_s: 0.005,
            duration_s: 5.0,
            throttle: 0.0,
            steering: 0.0,
        }
    }

    fn simplex_config() -> SimplexConfig {
        SimplexConfig {
            trust_region_torque: EMBEDDED_OUTPUT_SCALE,
            max_residual_rate_per_s: 4.0,
            recovery_tilt_deg: 8.0,
            recovery_tilt_rate_deg_s: 120.0,
            release_tilt_deg: 4.0,
            release_tilt_rate_deg_s: 60.0,
            max_proposal_age_steps: 0,
        }
    }

    #[test]
    fn embedded_training_reproduces_the_policy_and_reduces_loss() {
        let tuning = tuning();
        let config = tuning.gains().unwrap();
        let training = embedded_training_config();
        let trained = train_residual(&tuning, config, &training).unwrap();
        assert!(trained.samples > 1000);
        assert!(
            trained.final_mse < trained.initial_mse * 0.05,
            "initial {} final {}",
            trained.initial_mse,
            trained.final_mse
        );
        let embedded = trained_residual_policy();
        for tilt_deg in [-5.0, -2.5, 0.0, 1.0, 3.0, 5.0] {
            for rate_deg_s in [-50.0, 0.0, 25.0] {
                for torque in [-0.15, 0.0, 0.1] {
                    let a =
                        trained
                            .policy
                            .predict(tilt_deg, rate_deg_s, torque, tuning.torque_limit);
                    let b = embedded.predict(tilt_deg, rate_deg_s, torque, tuning.torque_limit);
                    assert!((a - b).abs() < 1e-5, "policy mismatch {} vs {}", a, b);
                }
            }
        }
    }

    #[test]
    fn generated_training_setup_outputs_finite_policy() {
        let tuning = tuning();
        let config = tuning.gains().unwrap();
        let training = embedded_training_config();
        let trained = train_residual(&tuning, config, &training).unwrap();
        for tilt_deg in [-5.0, -1.0, 0.0, 1.0, 5.0] {
            let value = trained
                .policy
                .predict(tilt_deg, 10.0, 0.05, tuning.torque_limit);
            assert!(value.is_finite());
            assert!(value.abs() <= training.trust_region_torque + 1e-6);
        }
        assert!(trained
            .policy
            .predict(f32::NAN, 0.0, 0.0, tuning.torque_limit)
            .is_nan());
    }

    fn integrated_tilt_squared(tuning: &Tuning, initial_tilt_deg: f32, learned: bool) -> f32 {
        let config = tuning.gains().unwrap();
        if learned {
            let mut proposer = trained_residual_policy();
            let run = simulate_simplex(
                tuning,
                config,
                &scenario(initial_tilt_deg),
                &simplex_config(),
                &mut proposer,
            )
            .unwrap();
            assert!(!run.diverged);
            assert!(run.settled, "late peak {} deg", run.late_peak_deg);
            assert_eq!(run.fallback_episodes, 0);
            assert!(run.max_residual_torque <= EMBEDDED_OUTPUT_SCALE + 1e-6);
            return run
                .samples
                .iter()
                .map(|sample| sample.tilt_deg * sample.tilt_deg)
                .sum::<f32>();
        }
        let run = simulate(tuning, config, &scenario(initial_tilt_deg)).unwrap();
        assert!(!run.diverged);
        assert!(run.settled);
        run.samples
            .iter()
            .map(|sample| sample.tilt_deg * sample.tilt_deg)
            .sum::<f32>()
    }

    #[test]
    fn learned_residual_improves_ideal_plant_cost_inside_trust_region() {
        let tuning = tuning();
        for initial_tilt_deg in [-5.0, -4.0, -3.0, -2.0, -1.0, 1.0, 2.0, 3.0, 4.0, 5.0] {
            let baseline = integrated_tilt_squared(&tuning, initial_tilt_deg, false);
            let learned = integrated_tilt_squared(&tuning, initial_tilt_deg, true);
            assert!(
                learned < baseline,
                "tilt {}: baseline {} learned {}",
                initial_tilt_deg,
                baseline,
                learned
            );
            if initial_tilt_deg.abs() <= 4.0 {
                assert!(
                    learned < baseline * 0.9,
                    "tilt {}: baseline {} learned {}",
                    initial_tilt_deg,
                    baseline,
                    learned
                );
            }
        }
    }

    #[test]
    fn training_config_validation_rejects_bad_values() {
        let mut bad = embedded_training_config();
        bad.sample_stride = 0;
        assert_eq!(bad.validate(), Err(ResidualError::Invalid("sample_stride")));
        let mut bad = embedded_training_config();
        bad.initial_tilts_deg.clear();
        assert_eq!(
            bad.validate(),
            Err(ResidualError::Invalid("initial_tilts_deg"))
        );
        let mut bad = embedded_training_config();
        bad.trust_region_torque = -0.1;
        assert_eq!(
            bad.validate(),
            Err(ResidualError::Invalid("trust_region_torque"))
        );
    }
}
