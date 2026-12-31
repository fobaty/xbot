//! Simulator-only runtime-assurance supervisor (Simplex) contract.
//!
//! The supervisor never replaces the baseline controller: the real
//! `BalanceController` runs every step in shadow, and an untrusted proposer may
//! only add a bounded residual torque. Missing, stale, non-finite or
//! out-of-envelope proposals fall back to the baseline, while a slew limiter
//! bounds residual changes so engagement and return stay bumpless.
//!
//! This module is a host-side test harness for the safety mechanism. It owns no
//! robot numbers and is not part of the firmware control path.

use std::fmt;

use xbot_core::control::{BalanceConfig, BalanceController};
use xbot_core::units::{checked, degrees_to_radians, radians_to_degrees};
use xbot_core::CoreError;

use crate::{Scenario, Tuning, DIVERGENCE_LIMIT_DEG, SETTLE_BAND_DEG};

/// Bounds and hysteresis for the Simplex supervisor.
///
/// Every value is supplied by the caller; the simulator owns no robot numbers.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SimplexConfig {
    /// Largest residual torque the proposer may add to the baseline command.
    pub trust_region_torque: f32,
    /// Largest change in applied residual per second, for bumpless transfer.
    pub max_residual_rate_per_s: f32,
    /// Tilt magnitude above which an assisted proposal is refused.
    pub recovery_tilt_deg: f32,
    /// Tilt-rate magnitude above which an assisted proposal is refused.
    pub recovery_tilt_rate_deg_s: f32,
    /// Inner tilt bound required before a refused proposal may re-engage.
    pub release_tilt_deg: f32,
    /// Inner tilt-rate bound required before a refused proposal may re-engage.
    pub release_tilt_rate_deg_s: f32,
    /// Oldest proposal age, in control steps, that the supervisor accepts.
    pub max_proposal_age_steps: u32,
}

impl SimplexConfig {
    /// Rejects non-finite, non-positive or inverted supervisor settings.
    pub fn validate(&self) -> Result<(), SimplexError> {
        let trust = checked(self.trust_region_torque)
            .map_err(|_| SimplexError::Invalid("trust_region_torque"))?;
        if trust <= 0.0 {
            return Err(SimplexError::Invalid("trust_region_torque"));
        }
        let residual_rate = checked(self.max_residual_rate_per_s)
            .map_err(|_| SimplexError::Invalid("max_residual_rate_per_s"))?;
        if residual_rate <= 0.0 {
            return Err(SimplexError::Invalid("max_residual_rate_per_s"));
        }
        let recovery_tilt = checked(self.recovery_tilt_deg)
            .map_err(|_| SimplexError::Invalid("recovery_tilt_deg"))?;
        if recovery_tilt <= 0.0 {
            return Err(SimplexError::Invalid("recovery_tilt_deg"));
        }
        let recovery_rate = checked(self.recovery_tilt_rate_deg_s)
            .map_err(|_| SimplexError::Invalid("recovery_tilt_rate_deg_s"))?;
        if recovery_rate <= 0.0 {
            return Err(SimplexError::Invalid("recovery_tilt_rate_deg_s"));
        }
        let release_tilt = checked(self.release_tilt_deg)
            .map_err(|_| SimplexError::Invalid("release_tilt_deg"))?;
        if release_tilt <= 0.0 || release_tilt > recovery_tilt {
            return Err(SimplexError::Invalid("release_tilt_deg"));
        }
        let release_rate = checked(self.release_tilt_rate_deg_s)
            .map_err(|_| SimplexError::Invalid("release_tilt_rate_deg_s"))?;
        if release_rate <= 0.0 || release_rate > recovery_rate {
            return Err(SimplexError::Invalid("release_tilt_rate_deg_s"));
        }
        Ok(())
    }
}

/// One failed or refused proposal check.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rejection {
    /// The proposer returned no value for this step.
    Missing,
    /// The proposal was older than the configured deadline.
    Stale,
    /// The proposed residual was NaN or infinite.
    NonFinite,
    /// Tilt left the recovery envelope.
    TiltEnvelope,
    /// Tilt rate left the recovery envelope.
    TiltRateEnvelope,
    /// The state has not yet entered the inner release envelope.
    ReleaseEnvelope,
}

impl Rejection {
    /// Short stable label for reports.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Missing => "missing",
            Self::Stale => "stale",
            Self::NonFinite => "non-finite",
            Self::TiltEnvelope => "tilt-envelope",
            Self::TiltRateEnvelope => "tilt-rate-envelope",
            Self::ReleaseEnvelope => "release-envelope",
        }
    }
}

/// Whether the applied command came from the baseline alone or used a proposal.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SupervisorMode {
    /// Baseline PID only; residual may still be ramping back to zero.
    Baseline,
    /// A proposal was accepted and clamped into the trust region.
    Assisted,
}

/// State and command values passed to the untrusted proposer.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ProposalInput {
    pub step: u32,
    pub time_s: f32,
    pub dt_s: f32,
    pub tilt_deg: f32,
    pub tilt_rate_deg_s: f32,
    pub baseline_torque: f32,
    pub torque_limit: f32,
}

/// Residual torque proposal plus its age in control steps.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Proposal {
    /// Torque added to the baseline command, in the same units as torque.
    pub residual_torque: f32,
    /// Proposal age in control steps; zero is a fresh sample.
    pub age_steps: u32,
}

/// Untrusted source of bounded residual corrections.
///
/// A production implementation would wrap a tiny neural network. In this
/// harness, fault injectors implement the same trait.
pub trait Proposer {
    /// Returns a fresh or stale proposal, or `None` for a missed deadline.
    fn propose(&mut self, input: &ProposalInput) -> Option<Proposal>;
}

/// Built-in fault pattern used to exercise the supervisor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FaultPattern {
    /// Constant residual offset within the trust region.
    Constant,
    /// Periodic residual spikes far outside the trust region.
    Spikes,
    /// Periodic NaN residual.
    NonFinite,
    /// Periodic missed proposal deadline.
    Missing,
    /// Periodic proposal older than any deadline.
    Stale,
    /// Residual opposing the baseline correcting torque.
    SignFlip,
}

impl FaultPattern {
    /// Parses the command-line fault pattern name.
    pub fn parse(name: &str) -> Option<Self> {
        match name {
            "constant" => Some(Self::Constant),
            "spikes" => Some(Self::Spikes),
            "nan" => Some(Self::NonFinite),
            "missing" => Some(Self::Missing),
            "stale" => Some(Self::Stale),
            "sign-flip" => Some(Self::SignFlip),
            _ => None,
        }
    }

    /// Stable name for reports and command-line help.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Constant => "constant",
            Self::Spikes => "spikes",
            Self::NonFinite => "nan",
            Self::Missing => "missing",
            Self::Stale => "stale",
            Self::SignFlip => "sign-flip",
        }
    }
}

/// Deterministic adversarial or benign proposer for simulator runs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaultProposer {
    pub pattern: FaultPattern,
    pub residual_torque: f32,
    pub period_steps: u32,
}

impl FaultProposer {
    /// Creates a fault proposer; a zero period behaves as one step.
    pub const fn new(pattern: FaultPattern, residual_torque: f32, period_steps: u32) -> Self {
        Self {
            pattern,
            residual_torque,
            period_steps,
        }
    }
}

impl Proposer for FaultProposer {
    fn propose(&mut self, input: &ProposalInput) -> Option<Proposal> {
        let period = self.period_steps.max(1);
        let triggering = input.step % period == period - 1;
        let amplitude = if self.residual_torque.is_finite() {
            self.residual_torque
        } else {
            0.0
        };
        let zero = Some(Proposal {
            residual_torque: 0.0,
            age_steps: 0,
        });
        match self.pattern {
            FaultPattern::Constant => Some(Proposal {
                residual_torque: amplitude,
                age_steps: 0,
            }),
            FaultPattern::Spikes => Some(Proposal {
                residual_torque: if triggering { amplitude * 64.0 } else { 0.0 },
                age_steps: 0,
            }),
            FaultPattern::NonFinite => Some(Proposal {
                residual_torque: if triggering { f32::NAN } else { 0.0 },
                age_steps: 0,
            }),
            FaultPattern::Missing => {
                if triggering {
                    None
                } else {
                    zero
                }
            }
            FaultPattern::Stale => Some(Proposal {
                residual_torque: if triggering { amplitude } else { 0.0 },
                age_steps: if triggering { u32::MAX } else { 0 },
            }),
            FaultPattern::SignFlip => {
                let residual = if input.baseline_torque > 0.0 {
                    -amplitude
                } else if input.baseline_torque < 0.0 {
                    amplitude
                } else {
                    0.0
                };
                Some(Proposal {
                    residual_torque: residual,
                    age_steps: 0,
                })
            }
        }
    }
}

/// One simulated supervised balance step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SimplexSample {
    pub time_s: f32,
    pub tilt_deg: f32,
    pub tilt_rate_deg_s: f32,
    /// Common torque requested by the baseline controller in shadow.
    pub baseline_torque: f32,
    /// Applied residual after trust-region clamp and slew limiting.
    pub residual_torque: f32,
    /// Common torque actually applied to the plant.
    pub applied_torque: f32,
    pub mode: SupervisorMode,
    /// Why the proposal was not accepted this step, if any.
    pub rejection: Option<Rejection>,
}

/// Closed-loop result for one supervised scenario.
#[derive(Clone, Debug, PartialEq)]
pub struct SimplexSimulation {
    pub samples: Vec<SimplexSample>,
    /// Steps where the proposal was accepted.
    pub assisted_steps: usize,
    /// Steps where a proposal was refused and the decision was baseline only.
    pub rejected_steps: usize,
    /// Transitions from assisted to baseline-only decisions.
    pub fallback_episodes: usize,
    /// Assisted steps whose proposal exceeded the trust region and was clamped.
    pub clamped_steps: usize,
    /// Largest applied residual magnitude.
    pub max_residual_torque: f32,
    /// Largest change in applied residual between consecutive steps.
    pub max_residual_step: f32,
    /// Largest number of steps after a fallback until the residual reached zero.
    pub max_fallback_return_steps: usize,
    /// Steps where the applied common torque reached the torque cap.
    pub saturated_steps: usize,
    /// The loop left the linear region instead of settling.
    pub diverged: bool,
    /// Final peak tilt is inside the settling band.
    pub settled: bool,
    /// Largest |tilt| over the last fifth of the run, degrees.
    pub late_peak_deg: f32,
    /// Largest |tilt| anywhere in the run, degrees.
    pub peak_deg: f32,
    /// Largest applied common torque magnitude.
    pub peak_torque: f32,
    /// Largest |tilt rate| anywhere in the run, degrees per second.
    pub peak_tilt_rate_deg_s: f32,
}

/// Rejected supervisor or simulation inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SimplexError {
    /// A supervisor field was non-finite, non-positive or inverted.
    Invalid(&'static str),
    /// The underlying controller or simulation rejected an input.
    Core(CoreError),
}

impl fmt::Display for SimplexError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Invalid(name) => write!(formatter, "invalid Simplex setting '{name}'"),
            Self::Core(error) => write!(formatter, "{error}"),
        }
    }
}

impl std::error::Error for SimplexError {}

impl From<CoreError> for SimplexError {
    fn from(error: CoreError) -> Self {
        Self::Core(error)
    }
}

/// Runs the ideal plant through the baseline-in-shadow Simplex supervisor.
pub fn simulate_simplex(
    tuning: &Tuning,
    config: BalanceConfig,
    scenario: &Scenario,
    supervisor: &SimplexConfig,
    proposer: &mut dyn Proposer,
) -> Result<SimplexSimulation, SimplexError> {
    supervisor.validate()?;
    let unstable_pole = checked(tuning.unstable_pole())?;
    let accel_per_torque = checked(tuning.accel_per_torque)?;
    let dt = checked(scenario.dt_s)?;
    if dt <= 0.0 {
        return Err(CoreError::OutOfRange.into());
    }
    let steps = (scenario.duration_s / dt).round() as usize;
    if steps == 0 {
        return Err(CoreError::OutOfRange.into());
    }
    let torque_limit = checked(tuning.torque_limit)?;
    if torque_limit < 0.0 {
        return Err(CoreError::OutOfRange.into());
    }

    let mut controller = BalanceController::new(config)?;
    let mut tilt = degrees_to_radians(scenario.initial_tilt_deg)?;
    let mut tilt_rate = 0.0_f32;
    let mut samples = Vec::with_capacity(steps + 1);
    let mut assisted = false;
    let mut residual_applied = 0.0_f32;
    let mut pending_return = false;
    let mut return_steps = 0_usize;

    let mut assisted_steps = 0;
    let mut rejected_steps = 0;
    let mut fallback_episodes = 0;
    let mut clamped_steps = 0;
    let mut max_residual_torque = 0.0_f32;
    let mut max_residual_step = 0.0_f32;
    let mut max_fallback_return_steps = 0_usize;
    let mut saturated_steps = 0;
    let mut peak_torque = 0.0_f32;
    let mut peak_tilt_rate_deg_s = 0.0_f32;
    let mut late_peak_deg = 0.0_f32;
    let mut peak_deg = 0.0_f32;
    let mut diverged = false;

    for step in 0..=steps {
        let time_s = step as f32 * dt;
        let output = controller.update(
            tilt,
            tilt_rate,
            scenario.throttle,
            scenario.steering,
            dt,
            tuning.torque_limit,
        )?;
        let baseline_torque = (output.left + output.right) / 2.0;
        let tilt_deg = radians_to_degrees(tilt)?;
        let tilt_rate_deg_s = radians_to_degrees(tilt_rate)?;

        let input = ProposalInput {
            step: step as u32,
            time_s,
            dt_s: dt,
            tilt_deg,
            tilt_rate_deg_s,
            baseline_torque,
            torque_limit: tuning.torque_limit,
        };
        let proposal = proposer.propose(&input);

        let inside_recovery = tilt_deg.abs() <= supervisor.recovery_tilt_deg
            && tilt_rate_deg_s.abs() <= supervisor.recovery_tilt_rate_deg_s;
        let inside_release = tilt_deg.abs() <= supervisor.release_tilt_deg
            && tilt_rate_deg_s.abs() <= supervisor.release_tilt_rate_deg_s;
        let was_assisted = assisted;
        let mut rejection = None;
        let mut next_assisted = false;
        let mut accepted_residual = 0.0_f32;
        let mut clamped_this_step = false;

        let envelope_rejection = if !inside_recovery {
            if tilt_deg.abs() > supervisor.recovery_tilt_deg {
                Some(Rejection::TiltEnvelope)
            } else {
                Some(Rejection::TiltRateEnvelope)
            }
        } else if !was_assisted && !inside_release {
            Some(Rejection::ReleaseEnvelope)
        } else {
            None
        };

        if let Some(reason) = envelope_rejection {
            rejection = Some(reason);
        } else {
            match proposal {
                None => rejection = Some(Rejection::Missing),
                Some(proposal) => {
                    if proposal.age_steps > supervisor.max_proposal_age_steps {
                        rejection = Some(Rejection::Stale);
                    } else if !proposal.residual_torque.is_finite() {
                        rejection = Some(Rejection::NonFinite);
                    } else {
                        next_assisted = true;
                        let trust = supervisor.trust_region_torque;
                        let raw = proposal.residual_torque;
                        if raw.abs() > trust {
                            clamped_this_step = true;
                        }
                        accepted_residual = raw.clamp(-trust, trust);
                    }
                }
            }
        }

        assisted = next_assisted;
        if assisted {
            pending_return = false;
        } else if was_assisted {
            pending_return = true;
            return_steps = 0;
        }
        if !assisted {
            accepted_residual = 0.0;
        }

        let target_residual = accepted_residual;
        let max_step = supervisor.max_residual_rate_per_s * dt;
        let next_residual = if target_residual > residual_applied {
            (residual_applied + max_step).min(target_residual)
        } else if target_residual < residual_applied {
            (residual_applied - max_step).max(target_residual)
        } else {
            residual_applied
        };
        let residual_step = (next_residual - residual_applied).abs();
        residual_applied = next_residual;

        if pending_return && !assisted {
            if residual_applied == 0.0 {
                max_fallback_return_steps = max_fallback_return_steps.max(return_steps);
                pending_return = false;
            } else {
                return_steps += 1;
            }
        }

        let applied_torque =
            (baseline_torque + residual_applied).clamp(-torque_limit, torque_limit);
        if applied_torque.abs() >= tuning.torque_limit {
            saturated_steps += 1;
        }
        if assisted {
            assisted_steps += 1;
        }
        if rejection.is_some() {
            rejected_steps += 1;
        }
        if was_assisted && !assisted {
            fallback_episodes += 1;
        }
        if clamped_this_step {
            clamped_steps += 1;
        }
        max_residual_torque = max_residual_torque.max(residual_applied.abs());
        max_residual_step = max_residual_step.max(residual_step);
        peak_torque = peak_torque.max(applied_torque.abs());
        peak_tilt_rate_deg_s = peak_tilt_rate_deg_s.max(tilt_rate_deg_s.abs());
        peak_deg = peak_deg.max(tilt_deg.abs());

        samples.push(SimplexSample {
            time_s,
            tilt_deg,
            tilt_rate_deg_s,
            baseline_torque,
            residual_torque: residual_applied,
            applied_torque,
            mode: if assisted {
                SupervisorMode::Assisted
            } else {
                SupervisorMode::Baseline
            },
            rejection,
        });

        if tilt_deg.abs() > DIVERGENCE_LIMIT_DEG {
            diverged = true;
            break;
        }
        if time_s >= scenario.duration_s * 0.8 {
            late_peak_deg = late_peak_deg.max(tilt_deg.abs());
        }

        // Ideal inverted pendulum, semi-implicit Euler.
        let acceleration = unstable_pole * tilt - accel_per_torque * applied_torque;
        tilt_rate += acceleration * dt;
        tilt += tilt_rate * dt;
    }

    Ok(SimplexSimulation {
        samples,
        assisted_steps,
        rejected_steps,
        fallback_episodes,
        clamped_steps,
        max_residual_torque,
        max_residual_step,
        max_fallback_return_steps,
        saturated_steps,
        diverged,
        settled: !diverged && late_peak_deg <= SETTLE_BAND_DEG,
        late_peak_deg,
        peak_deg,
        peak_torque,
        peak_tilt_rate_deg_s,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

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

    fn scenario() -> Scenario {
        Scenario {
            initial_tilt_deg: 3.0,
            dt_s: 0.005,
            duration_s: 5.0,
            throttle: 0.0,
            steering: 0.0,
        }
    }

    fn supervisor() -> SimplexConfig {
        SimplexConfig {
            trust_region_torque: 0.02,
            max_residual_rate_per_s: 4.0,
            recovery_tilt_deg: 8.0,
            recovery_tilt_rate_deg_s: 120.0,
            release_tilt_deg: 4.0,
            release_tilt_rate_deg_s: 60.0,
            max_proposal_age_steps: 0,
        }
    }

    fn config() -> BalanceConfig {
        tuning().gains().unwrap()
    }

    struct ConstantProposer {
        residual: f32,
    }

    impl Proposer for ConstantProposer {
        fn propose(&mut self, _input: &ProposalInput) -> Option<Proposal> {
            Some(Proposal {
                residual_torque: self.residual,
                age_steps: 0,
            })
        }
    }

    struct FaultAtStep {
        trigger_step: u32,
        fault: FaultAt,
    }

    enum FaultAt {
        Missing,
        NonFinite,
        Stale,
    }

    impl Proposer for FaultAtStep {
        fn propose(&mut self, input: &ProposalInput) -> Option<Proposal> {
            if input.step != self.trigger_step {
                return Some(Proposal {
                    residual_torque: 0.01,
                    age_steps: 0,
                });
            }
            match self.fault {
                FaultAt::Missing => None,
                FaultAt::NonFinite => Some(Proposal {
                    residual_torque: f32::NAN,
                    age_steps: 0,
                }),
                FaultAt::Stale => Some(Proposal {
                    residual_torque: 0.01,
                    age_steps: 1,
                }),
            }
        }
    }

    struct OpposingProposer {
        residual: f32,
    }

    impl Proposer for OpposingProposer {
        fn propose(&mut self, input: &ProposalInput) -> Option<Proposal> {
            let residual = if input.baseline_torque > 0.0 {
                -self.residual
            } else if input.baseline_torque < 0.0 {
                self.residual
            } else {
                0.0
            };
            Some(Proposal {
                residual_torque: residual,
                age_steps: 0,
            })
        }
    }

    #[test]
    fn zero_proposal_keeps_baseline_in_shadow_and_settles() {
        let tuning = tuning();
        let supervisor = supervisor();
        let mut proposer = ConstantProposer { residual: 0.0 };
        let run =
            simulate_simplex(&tuning, config(), &scenario(), &supervisor, &mut proposer).unwrap();
        assert!(!run.diverged);
        assert!(run.settled, "late peak {} deg", run.late_peak_deg);
        assert_eq!(run.fallback_episodes, 0);
        assert_eq!(run.rejected_steps, 0);
        assert_eq!(run.assisted_steps, run.samples.len());
        assert_eq!(run.max_residual_torque, 0.0);
        for sample in &run.samples {
            assert_eq!(sample.applied_torque, sample.baseline_torque);
        }
    }

    #[test]
    fn trust_region_clamps_a_wild_proposal() {
        let tuning = tuning();
        let supervisor = supervisor();
        let mut proposer = ConstantProposer { residual: 10.0 };
        let run =
            simulate_simplex(&tuning, config(), &scenario(), &supervisor, &mut proposer).unwrap();
        assert!(!run.diverged);
        assert!(run.peak_deg < 5.0, "peak {} deg", run.peak_deg);
        assert!(run.clamped_steps > 0);
        assert!(run.max_residual_torque <= supervisor.trust_region_torque + 1e-6);
        assert!(run.assisted_steps > 0);
    }

    #[test]
    fn residual_slew_limits_engagement_and_return() {
        let tuning = tuning();
        let mut supervisor = supervisor();
        supervisor.max_residual_rate_per_s = 0.2;
        let mut proposer = ConstantProposer { residual: 0.02 };
        let run =
            simulate_simplex(&tuning, config(), &scenario(), &supervisor, &mut proposer).unwrap();
        assert!(!run.diverged);
        let max_step = supervisor.max_residual_rate_per_s * scenario().dt_s;
        assert!(run.max_residual_step <= max_step + 1e-6);
        assert!(run.samples[0].residual_torque <= max_step + 1e-6);
        let mut previous = 0.0;
        for sample in &run.samples {
            assert!((sample.residual_torque - previous).abs() <= max_step + 1e-6);
            previous = sample.residual_torque;
        }
        assert!((run.max_residual_torque - 0.02).abs() < 1e-4);
    }

    #[test]
    fn missing_stale_and_non_finite_proposals_fall_back() {
        for (fault, expected) in [
            (FaultAt::Missing, Rejection::Missing),
            (FaultAt::Stale, Rejection::Stale),
            (FaultAt::NonFinite, Rejection::NonFinite),
        ] {
            let tuning = tuning();
            let supervisor = supervisor();
            let mut proposer = FaultAtStep {
                trigger_step: 100,
                fault,
            };
            let run = simulate_simplex(&tuning, config(), &scenario(), &supervisor, &mut proposer)
                .unwrap();
            assert!(!run.diverged);
            assert!(run.settled, "late peak {} deg", run.late_peak_deg);
            assert_eq!(run.fallback_episodes, 1);
            assert_eq!(run.rejected_steps, 1);
            let sample = &run.samples[100];
            assert_eq!(sample.rejection, Some(expected));
            assert_eq!(sample.mode, SupervisorMode::Baseline);
            assert_eq!(sample.applied_torque, sample.baseline_torque);
            assert_eq!(run.samples[101].mode, SupervisorMode::Assisted);
        }
    }

    #[test]
    fn fallback_return_is_slew_limited_and_reported() {
        struct MissingAfterStep(u32);

        impl Proposer for MissingAfterStep {
            fn propose(&mut self, input: &ProposalInput) -> Option<Proposal> {
                if input.step < self.0 {
                    Some(Proposal {
                        residual_torque: 0.01,
                        age_steps: 0,
                    })
                } else {
                    None
                }
            }
        }

        let tuning = tuning();
        let mut supervisor = supervisor();
        supervisor.max_residual_rate_per_s = 0.2;
        let mut proposer = MissingAfterStep(100);
        let run =
            simulate_simplex(&tuning, config(), &scenario(), &supervisor, &mut proposer).unwrap();
        let fallback = &run.samples[100];
        assert_eq!(fallback.mode, SupervisorMode::Baseline);
        assert!(fallback.residual_torque > 0.0);
        let zero_step = run
            .samples
            .iter()
            .skip(100)
            .find(|sample| sample.residual_torque == 0.0)
            .unwrap();
        let expected_step = 100 + run.max_fallback_return_steps;
        assert_eq!(zero_step.time_s, expected_step as f32 * scenario().dt_s);
        assert!(run.max_fallback_return_steps > 0);
        assert!(!run.diverged);
        assert!(run.settled, "late peak {} deg", run.late_peak_deg);
    }

    #[test]
    fn recovery_envelope_refuses_proposals_until_release() {
        let tuning = tuning();
        let mut supervisor = supervisor();
        supervisor.recovery_tilt_deg = 2.0;
        supervisor.release_tilt_deg = 1.0;
        let mut proposer = ConstantProposer { residual: 0.01 };
        let run =
            simulate_simplex(&tuning, config(), &scenario(), &supervisor, &mut proposer).unwrap();
        assert!(!run.diverged);
        assert!(run.settled, "late peak {} deg", run.late_peak_deg);
        let first = &run.samples[0];
        assert_eq!(first.rejection, Some(Rejection::TiltEnvelope));
        assert_eq!(first.mode, SupervisorMode::Baseline);
        assert!(run.assisted_steps > 0, "proposal never re-engaged");
        assert_eq!(run.fallback_episodes, 0);
    }

    #[test]
    fn opposing_proposer_trips_the_envelope_and_baseline_recovers() {
        let tuning = tuning();
        let mut supervisor = supervisor();
        supervisor.trust_region_torque = 0.12;
        supervisor.recovery_tilt_deg = 4.5;
        supervisor.release_tilt_deg = 2.0;
        supervisor.recovery_tilt_rate_deg_s = 90.0;
        supervisor.release_tilt_rate_deg_s = 45.0;
        let mut proposer = OpposingProposer { residual: 0.12 };
        let run =
            simulate_simplex(&tuning, config(), &scenario(), &supervisor, &mut proposer).unwrap();
        assert!(!run.diverged);
        assert!(run.fallback_episodes > 0, "envelope was never tripped");
        let first_trip = run
            .samples
            .iter()
            .position(|sample| sample.rejection == Some(Rejection::TiltEnvelope))
            .expect("tilt envelope never rejected");
        assert!(run.samples[first_trip + 1..]
            .iter()
            .any(|sample| sample.tilt_deg.abs() <= supervisor.release_tilt_deg));
    }

    #[test]
    fn invalid_supervisor_settings_are_rejected() {
        let templates = [
            (
                SimplexConfig {
                    trust_region_torque: 0.0,
                    ..supervisor()
                },
                "trust_region_torque",
            ),
            (
                SimplexConfig {
                    max_residual_rate_per_s: -1.0,
                    ..supervisor()
                },
                "max_residual_rate_per_s",
            ),
            (
                SimplexConfig {
                    release_tilt_deg: 9.0,
                    ..supervisor()
                },
                "release_tilt_deg",
            ),
            (
                SimplexConfig {
                    release_tilt_rate_deg_s: 121.0,
                    ..supervisor()
                },
                "release_tilt_rate_deg_s",
            ),
            (
                SimplexConfig {
                    recovery_tilt_deg: f32::NAN,
                    ..supervisor()
                },
                "recovery_tilt_deg",
            ),
        ];
        for (config, name) in templates {
            assert!(matches!(config.validate(), Err(SimplexError::Invalid(n)) if n == name));
        }
    }

    #[test]
    fn fault_pattern_proposer_exercises_each_supervisor_path() {
        let tuning = tuning();
        let supervisor = supervisor();
        let cases = [
            (FaultPattern::Constant, false, 0, 0),
            (FaultPattern::Spikes, true, 1, 0),
            (FaultPattern::NonFinite, true, 0, 1),
            (FaultPattern::Missing, true, 0, 1),
            (FaultPattern::Stale, true, 0, 1),
        ];
        for (pattern, expect_settled, expect_clamp, expect_fallback) in cases {
            let mut proposer = FaultProposer::new(pattern, 0.02, 20);
            let run = simulate_simplex(&tuning, config(), &scenario(), &supervisor, &mut proposer)
                .unwrap();
            assert!(!run.diverged, "{} diverged", pattern.as_str());
            if expect_settled {
                assert!(
                    run.settled,
                    "{} late peak {}",
                    pattern.as_str(),
                    run.late_peak_deg
                );
            } else {
                assert!(
                    run.peak_deg < 5.0,
                    "{} peak {}",
                    pattern.as_str(),
                    run.peak_deg
                );
            }
            assert_eq!(
                run.clamped_steps > 0,
                expect_clamp > 0,
                "{} clamp",
                pattern.as_str()
            );
            assert_eq!(
                run.fallback_episodes > 0,
                expect_fallback > 0,
                "{} fallback",
                pattern.as_str()
            );
        }
        let mut sign_flip = FaultProposer::new(FaultPattern::SignFlip, 0.02, 20);
        let run =
            simulate_simplex(&tuning, config(), &scenario(), &supervisor, &mut sign_flip).unwrap();
        assert!(!run.diverged);
        assert!(run.peak_deg < 5.0, "sign-flip peak {}", run.peak_deg);
    }
}
