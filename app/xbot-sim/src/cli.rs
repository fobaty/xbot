//! Command-line contract for `xbot-sim`.
//!
//! Every robot number is explicit on the command line; the only defaults are
//! simulation knobs (start tilt, step size, run length), documented in
//! `usage()`. Parsing is pure so the contract is host-tested.

use std::fmt;
use std::path::PathBuf;

use crate::replay::LongitudinalModel;
use crate::simplex::{FaultPattern, SimplexConfig};
use crate::Tuning;

/// Simulation knobs that have no effect on the printed `[control]` block.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ScenarioArgs {
    pub initial_tilt_deg: f32,
    pub dt_ms: f32,
    pub duration_s: f32,
}

impl Default for ScenarioArgs {
    fn default() -> Self {
        Self {
            initial_tilt_deg: 3.0,
            dt_ms: 5.0,
            duration_s: 5.0,
        }
    }
}

/// Which proposer drives a Simplex supervisor run.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SupervisorProposer {
    /// Built-in adversarial or benign fault pattern.
    Fault(FaultPattern),
    /// Embedded tiny-MLP residual policy trained in the ideal simulator.
    Residual,
}

impl SupervisorProposer {
    /// Stable name for reports and command-line help.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Fault(pattern) => pattern.as_str(),
            Self::Residual => "residual",
        }
    }
}

/// Simplex supervisor knobs and proposer for a simulator run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SupervisorArgs {
    pub proposer: SupervisorProposer,
    pub config: SimplexConfig,
}

fn default_simplex_config() -> SimplexConfig {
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

/// Output format for replay reports.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OutputFormat {
    Report,
    Json,
}

/// Parsed invocation.
#[derive(Clone, Debug, PartialEq)]
pub enum Command {
    Run {
        tuning: Tuning,
        scenario: ScenarioArgs,
        supervisor: Option<SupervisorArgs>,
    },
    Replay {
        path: PathBuf,
        model: LongitudinalModel,
        speed_tolerance_rpm: f32,
        format: OutputFormat,
        out: Option<PathBuf>,
    },
    Calibrate {
        path: PathBuf,
        model_path: PathBuf,
        bounds_path: PathBuf,
        speed_tolerance_rpm: f32,
        rounds: u32,
        format: OutputFormat,
        out: Option<PathBuf>,
        model_out: Option<PathBuf>,
    },
    Filter {
        candidate_set: PathBuf,
        limits_path: PathBuf,
        format: OutputFormat,
        out: Option<PathBuf>,
    },
    Help,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CliError {
    MissingValue(String),
    Missing(&'static str),
    UnknownFlag(String),
    InvalidValue(String),
}

impl fmt::Display for CliError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::MissingValue(flag) => write!(formatter, "{flag} requires a value"),
            Self::Missing(flag) => write!(formatter, "{flag} is required"),
            Self::UnknownFlag(flag) => write!(formatter, "unknown flag '{flag}'"),
            Self::InvalidValue(flag) => write!(formatter, "{flag} needs a finite number"),
        }
    }
}

impl std::error::Error for CliError {}

pub fn usage() -> &'static str {
    "\
Usage: xbot-sim --accel K --height H --omega W --zeta Z --torque-limit T \
--drive-tilt-deg D --steering-gain S --integral-limit I [SCENARIO]

Designs the six [control] gains for a measured plant and simulates the ideal
inverted pendulum with the real balance controller.

TORQUE MODE ONLY: the current mainboard build is SPD_MODE, which commands wheel
speed. Do not paste this tool's gains while SPD_MODE is selected.

Required, all from the bench or from robot.toml:
  --accel K             Angular acceleration per torque unit, 1/s² (MOTOR step)
  --height H            Centre of mass above the axle, metres
  --omega W             Requested closed-loop natural frequency, rad/s
  --zeta Z              Requested closed-loop damping ratio
  --torque-limit T      [control] torque_limit, caps authority
  --drive-tilt-deg D    [control] drive_tilt_limit_deg
  --steering-gain S     [control] steering_gain
  --integral-limit I    [control] integral_limit

Scenario (defaults shown):
  --tilt-deg 3.0        Initial tilt error
  --dt-ms 5.0           Simulation step
  --seconds 5.0         Run length

Simplex supervisor (optional, defaults shown):
  --simplex PROPOSER    constant, spikes, nan, missing, stale, sign-flip or
                        residual (embedded tiny-MLP demo trained in this sim)
  --trust-region 0.02   Maximum residual torque around the baseline
  --max-residual-rate 4.0
                        Maximum residual change per second
  --recovery-tilt-deg 8.0
                        Tilt envelope that refuses a proposal
  --recovery-rate-deg-s 120.0
                        Tilt-rate envelope that refuses a proposal
  --release-tilt-deg 4.0
                        Inner tilt bound required to re-engage
  --release-rate-deg-s 60.0
                        Inner tilt-rate bound required to re-engage
  --max-proposal-age-steps 0
                        Oldest accepted proposal age in control steps

Example:
  xbot-sim --accel 40 --height 0.20 --omega 7 --zeta 0.7 --torque-limit 0.20 \\
    --drive-tilt-deg 6 --steering-gain 0.3 --integral-limit 0.1

  xbot-sim --accel 40 --height 0.20 --omega 7 --zeta 0.7 --torque-limit 0.20 \\
    --drive-tilt-deg 6 --steering-gain 0.3 --integral-limit 0.1 \\
    --simplex sign-flip

Exit code is 0 only when the simulated loop settles inside the cap; in Simplex
mode it is 0 only when the loop does not diverge and the late tilt stays inside
the configured recovery envelope.

Offline longitudinal replay (all model and tolerance flags required):
  --replay RUN.jsonl            recorded motion JSONL from xbot-mission
  --motor-tau-s T               first-order speed response time constant, s
  --actuator-delay-ms D         throttle transport delay, ms
  --friction-rpm-s2 F           constant rolling deceleration, rpm/s²
  --drag-per-s B                linear drag coefficient, 1/s
  --slope-rpm-s2 A              signed slope acceleration bias, rpm/s²
  --pitch-gain RPM_S2_DEG P     acceleration per degree of pitch, rpm/s²/deg
  --traction-rpm-s2 M           magnitude cap on acceleration (bounded slip), rpm/s²
  --quantization-rpm Q          speed measurement quantization step, rpm
  --tolerance-rpm E             allowed RMS speed error, rpm
  --format report|json          human-readable report (default) or JSON summary
  --out PATH                    write output to PATH instead of stdout

Replay exit code is 0 only when the RMS speed error is within --tolerance-rpm.
The replay model is offline evidence only; it never edits robot.toml, firmware
or a recording.

Offline bounded longitudinal calibration (deterministic coordinate search):
  --calibrate RUN.jsonl         recorded motion JSONL from xbot-mission
  --model MODEL.json            initial LongitudinalModel JSON (camelCase fields)
  --bounds BOUNDS.json          per-parameter {min,max} search ranges (camelCase)
  --tolerance-rpm E             allowed RMS speed error for the calibrated model
  --rounds N                    maximum search rounds (default 12, deterministic)
  --format report|json          human-readable report (default) or JSON summary
  --out PATH                    write report to PATH instead of stdout
  --model-out PATH              write the calibrated model JSON to PATH

Calibration exit code is 0 only when the calibrated model stays within
--tolerance-rpm. The bounds are explicit inputs, not robot numbers; the output
never edits robot.toml, firmware, a recording or a control path.

Offline candidate-profile envelope filter:
  --filter CANDIDATE_SET.json     xbot-metrics candidate set JSON
  --limits LIMITS.json            explicit envelope limits and model-error margin
  --format report|json            human-readable report (default) or JSON summary
  --out PATH                      write report to PATH instead of stdout

Filter exit code is 0 only when at least one candidate exists and every
candidate is accepted. The report is offline evidence only and never edits
robot.toml, firmware or a recording.
"
}

pub fn parse(args: &[String]) -> Result<Command, CliError> {
    if args.iter().any(|arg| arg == "--help" || arg == "-h") {
        return Ok(Command::Help);
    }
    if args.iter().any(|arg| arg == "--calibrate") {
        return parse_calibrate(args);
    }
    if args.iter().any(|arg| arg == "--filter") {
        return parse_filter(args);
    }
    if args.iter().any(|arg| arg == "--replay") {
        return parse_replay(args);
    }
    let mut tuning = PartialTuning::default();
    let mut scenario = ScenarioArgs::default();
    let mut simplex_config = default_simplex_config();
    let mut simplex_proposer = None;
    let mut simplex_option_used = false;
    let mut index = 0;
    while index < args.len() {
        let flag = args[index].as_str();
        index += 1;
        if flag == "--help" || flag == "-h" {
            return Ok(Command::Help);
        }
        let value = args
            .get(index)
            .ok_or_else(|| CliError::MissingValue(flag.to_owned()))?;
        index += 1;
        if flag == "--simplex" {
            let proposer = if value == "residual" {
                SupervisorProposer::Residual
            } else {
                SupervisorProposer::Fault(
                    FaultPattern::parse(value)
                        .ok_or_else(|| CliError::InvalidValue(flag.to_owned()))?,
                )
            };
            simplex_proposer = Some(proposer);
            continue;
        }
        if flag == "--max-proposal-age-steps" {
            let steps = value
                .parse::<u32>()
                .map_err(|_| CliError::InvalidValue(flag.to_owned()))?;
            simplex_config.max_proposal_age_steps = steps;
            simplex_option_used = true;
            continue;
        }
        let number = value
            .parse::<f32>()
            .map_err(|_| CliError::InvalidValue(flag.to_owned()))?;
        if !number.is_finite() {
            return Err(CliError::InvalidValue(flag.to_owned()));
        }
        match flag {
            "--accel" => tuning.accel_per_torque = Some(number),
            "--height" => tuning.com_height_m = Some(number),
            "--omega" => tuning.omega_n = Some(number),
            "--zeta" => tuning.zeta = Some(number),
            "--torque-limit" => tuning.torque_limit = Some(number),
            "--drive-tilt-deg" => tuning.drive_tilt_limit_deg = Some(number),
            "--steering-gain" => tuning.steering_gain = Some(number),
            "--integral-limit" => tuning.integral_limit = Some(number),
            "--tilt-deg" => scenario.initial_tilt_deg = number,
            "--dt-ms" => scenario.dt_ms = number,
            "--seconds" => scenario.duration_s = number,
            "--trust-region" => {
                simplex_config.trust_region_torque = number;
                simplex_option_used = true;
            }
            "--max-residual-rate" => {
                simplex_config.max_residual_rate_per_s = number;
                simplex_option_used = true;
            }
            "--recovery-tilt-deg" => {
                simplex_config.recovery_tilt_deg = number;
                simplex_option_used = true;
            }
            "--recovery-rate-deg-s" => {
                simplex_config.recovery_tilt_rate_deg_s = number;
                simplex_option_used = true;
            }
            "--release-tilt-deg" => {
                simplex_config.release_tilt_deg = number;
                simplex_option_used = true;
            }
            "--release-rate-deg-s" => {
                simplex_config.release_tilt_rate_deg_s = number;
                simplex_option_used = true;
            }
            other => return Err(CliError::UnknownFlag(other.to_owned())),
        }
    }
    if simplex_option_used && simplex_proposer.is_none() {
        return Err(CliError::Missing("--simplex"));
    }
    let supervisor = simplex_proposer.map(|proposer| SupervisorArgs {
        proposer,
        config: simplex_config,
    });
    Ok(Command::Run {
        tuning: tuning.finish()?,
        scenario,
        supervisor,
    })
}

fn parse_replay(args: &[String]) -> Result<Command, CliError> {
    let mut path: Option<PathBuf> = None;
    let mut model = PartialLongitudinal::default();
    let mut tolerance: Option<f32> = None;
    let mut format = OutputFormat::Report;
    let mut out: Option<PathBuf> = None;
    let mut index = 0;
    while index < args.len() {
        let flag = args[index].as_str();
        index += 1;
        let value = args
            .get(index)
            .ok_or_else(|| CliError::MissingValue(flag.to_owned()))?;
        index += 1;
        match flag {
            "--replay" => path = Some(PathBuf::from(value)),
            "--format" => {
                format = match value.as_str() {
                    "report" => OutputFormat::Report,
                    "json" => OutputFormat::Json,
                    _ => return Err(CliError::InvalidValue(flag.to_owned())),
                }
            }
            "--out" => out = Some(PathBuf::from(value)),
            "--motor-tau-s" => model.motor_tau_s = Some(replay_number(flag, value)?),
            "--actuator-delay-ms" => {
                model.actuator_delay_ms = Some(replay_number(flag, value)?);
            }
            "--friction-rpm-s2" => {
                model.friction_accel_rpm_s2 = Some(replay_number(flag, value)?);
            }
            "--drag-per-s" => model.drag_per_s = Some(replay_number(flag, value)?),
            "--slope-rpm-s2" => {
                model.slope_accel_rpm_s2 = Some(replay_number(flag, value)?);
            }
            "--pitch-gain-rpm-s2-deg" => {
                model.pitch_accel_per_deg_rpm_s2 = Some(replay_number(flag, value)?);
            }
            "--traction-rpm-s2" => {
                model.traction_accel_rpm_s2 = Some(replay_number(flag, value)?);
            }
            "--quantization-rpm" => {
                model.speed_quantization_rpm = Some(replay_number(flag, value)?);
            }
            "--tolerance-rpm" => tolerance = Some(replay_number(flag, value)?),
            other => return Err(CliError::UnknownFlag(other.to_owned())),
        }
    }
    let path = path.ok_or(CliError::Missing("--replay"))?;
    let speed_tolerance_rpm = tolerance.ok_or(CliError::Missing("--tolerance-rpm"))?;
    Ok(Command::Replay {
        path,
        model: model.finish()?,
        speed_tolerance_rpm,
        format,
        out,
    })
}

fn parse_calibrate(args: &[String]) -> Result<Command, CliError> {
    let mut path: Option<PathBuf> = None;
    let mut model_path: Option<PathBuf> = None;
    let mut bounds_path: Option<PathBuf> = None;
    let mut tolerance: Option<f32> = None;
    let mut rounds = 12_u32;
    let mut format = OutputFormat::Report;
    let mut out: Option<PathBuf> = None;
    let mut model_out: Option<PathBuf> = None;
    let mut index = 0;
    while index < args.len() {
        let flag = args[index].as_str();
        index += 1;
        let value = args
            .get(index)
            .ok_or_else(|| CliError::MissingValue(flag.to_owned()))?;
        index += 1;
        match flag {
            "--calibrate" => path = Some(PathBuf::from(value)),
            "--model" => model_path = Some(PathBuf::from(value)),
            "--bounds" => bounds_path = Some(PathBuf::from(value)),
            "--tolerance-rpm" => tolerance = Some(replay_number(flag, value)?),
            "--rounds" => {
                let parsed = value
                    .parse::<u32>()
                    .map_err(|_| CliError::InvalidValue(flag.to_owned()))?;
                if parsed == 0 {
                    return Err(CliError::InvalidValue(flag.to_owned()));
                }
                rounds = parsed;
            }
            "--format" => {
                format = parse_format(value)?;
            }
            "--out" => out = Some(PathBuf::from(value)),
            "--model-out" => model_out = Some(PathBuf::from(value)),
            other => return Err(CliError::UnknownFlag(other.to_owned())),
        }
    }
    let path = path.ok_or(CliError::Missing("--calibrate"))?;
    let model_path = model_path.ok_or(CliError::Missing("--model"))?;
    let bounds_path = bounds_path.ok_or(CliError::Missing("--bounds"))?;
    let speed_tolerance_rpm = tolerance.ok_or(CliError::Missing("--tolerance-rpm"))?;
    Ok(Command::Calibrate {
        path,
        model_path,
        bounds_path,
        speed_tolerance_rpm,
        rounds,
        format,
        out,
        model_out,
    })
}

fn parse_filter(args: &[String]) -> Result<Command, CliError> {
    let mut candidate_set: Option<PathBuf> = None;
    let mut limits_path: Option<PathBuf> = None;
    let mut format = OutputFormat::Report;
    let mut out: Option<PathBuf> = None;
    let mut index = 0;
    while index < args.len() {
        let flag = args[index].as_str();
        index += 1;
        let value = args
            .get(index)
            .ok_or_else(|| CliError::MissingValue(flag.to_owned()))?;
        index += 1;
        match flag {
            "--filter" => candidate_set = Some(PathBuf::from(value)),
            "--limits" => limits_path = Some(PathBuf::from(value)),
            "--format" => {
                format = parse_format(value)?;
            }
            "--out" => out = Some(PathBuf::from(value)),
            other => return Err(CliError::UnknownFlag(other.to_owned())),
        }
    }
    let candidate_set = candidate_set.ok_or(CliError::Missing("--filter"))?;
    let limits_path = limits_path.ok_or(CliError::Missing("--limits"))?;
    Ok(Command::Filter {
        candidate_set,
        limits_path,
        format,
        out,
    })
}

fn parse_format(value: &str) -> Result<OutputFormat, CliError> {
    match value {
        "report" => Ok(OutputFormat::Report),
        "json" => Ok(OutputFormat::Json),
        _ => Err(CliError::InvalidValue("--format".to_owned())),
    }
}

fn replay_number(flag: &str, value: &str) -> Result<f32, CliError> {
    let number = value
        .parse::<f32>()
        .map_err(|_| CliError::InvalidValue(flag.to_owned()))?;
    if number.is_finite() {
        Ok(number)
    } else {
        Err(CliError::InvalidValue(flag.to_owned()))
    }
}

#[derive(Default)]
struct PartialLongitudinal {
    motor_tau_s: Option<f32>,
    actuator_delay_ms: Option<f32>,
    friction_accel_rpm_s2: Option<f32>,
    drag_per_s: Option<f32>,
    slope_accel_rpm_s2: Option<f32>,
    pitch_accel_per_deg_rpm_s2: Option<f32>,
    traction_accel_rpm_s2: Option<f32>,
    speed_quantization_rpm: Option<f32>,
}

impl PartialLongitudinal {
    fn finish(self) -> Result<LongitudinalModel, CliError> {
        Ok(LongitudinalModel {
            motor_tau_s: self.motor_tau_s.ok_or(CliError::Missing("--motor-tau-s"))?,
            actuator_delay_ms: self
                .actuator_delay_ms
                .ok_or(CliError::Missing("--actuator-delay-ms"))?,
            friction_accel_rpm_s2: self
                .friction_accel_rpm_s2
                .ok_or(CliError::Missing("--friction-rpm-s2"))?,
            drag_per_s: self.drag_per_s.ok_or(CliError::Missing("--drag-per-s"))?,
            slope_accel_rpm_s2: self
                .slope_accel_rpm_s2
                .ok_or(CliError::Missing("--slope-rpm-s2"))?,
            pitch_accel_per_deg_rpm_s2: self
                .pitch_accel_per_deg_rpm_s2
                .ok_or(CliError::Missing("--pitch-gain-rpm-s2-deg"))?,
            traction_accel_rpm_s2: self
                .traction_accel_rpm_s2
                .ok_or(CliError::Missing("--traction-rpm-s2"))?,
            speed_quantization_rpm: self
                .speed_quantization_rpm
                .ok_or(CliError::Missing("--quantization-rpm"))?,
        })
    }
}

#[derive(Default)]
struct PartialTuning {
    accel_per_torque: Option<f32>,
    com_height_m: Option<f32>,
    omega_n: Option<f32>,
    zeta: Option<f32>,
    torque_limit: Option<f32>,
    drive_tilt_limit_deg: Option<f32>,
    steering_gain: Option<f32>,
    integral_limit: Option<f32>,
}

impl PartialTuning {
    fn finish(self) -> Result<Tuning, CliError> {
        Ok(Tuning {
            accel_per_torque: self.accel_per_torque.ok_or(CliError::Missing("--accel"))?,
            com_height_m: self.com_height_m.ok_or(CliError::Missing("--height"))?,
            omega_n: self.omega_n.ok_or(CliError::Missing("--omega"))?,
            zeta: self.zeta.ok_or(CliError::Missing("--zeta"))?,
            torque_limit: self
                .torque_limit
                .ok_or(CliError::Missing("--torque-limit"))?,
            drive_tilt_limit_deg: self
                .drive_tilt_limit_deg
                .ok_or(CliError::Missing("--drive-tilt-deg"))?,
            steering_gain: self
                .steering_gain
                .ok_or(CliError::Missing("--steering-gain"))?,
            integral_limit: self
                .integral_limit
                .ok_or(CliError::Missing("--integral-limit"))?,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn argv(text: &str) -> Vec<String> {
        text.split_whitespace().map(str::to_owned).collect()
    }

    const FULL: &str = "--accel 40 --height 0.2 --omega 7 --zeta 0.7 \
--torque-limit 0.2 --drive-tilt-deg 6 --steering-gain 0.3 --integral-limit 0.1";

    #[test]
    fn full_invocation_parses() {
        let Command::Run {
            tuning,
            scenario,
            supervisor,
        } = parse(&argv(FULL)).unwrap()
        else {
            panic!("expected a run");
        };
        assert_eq!(tuning.accel_per_torque, 40.0);
        assert_eq!(tuning.com_height_m, 0.2);
        assert_eq!(scenario, ScenarioArgs::default());
        assert_eq!(supervisor, None);
    }

    #[test]
    fn scenario_knobs_override_defaults() {
        let text = format!("{FULL} --tilt-deg 1.5 --dt-ms 2 --seconds 8");
        let Command::Run { scenario, .. } = parse(&argv(&text)).unwrap() else {
            panic!("expected a run");
        };
        assert_eq!(scenario.initial_tilt_deg, 1.5);
        assert_eq!(scenario.dt_ms, 2.0);
        assert_eq!(scenario.duration_s, 8.0);
    }

    #[test]
    fn simplex_knobs_override_defaults() {
        let text = format!(
            "{FULL} --simplex sign-flip --trust-region 0.03 --max-residual-rate 2.5 \
             --recovery-tilt-deg 10 --recovery-rate-deg-s 150 --release-tilt-deg 5 \
             --release-rate-deg-s 70 --max-proposal-age-steps 2"
        );
        let Command::Run { supervisor, .. } = parse(&argv(&text)).unwrap() else {
            panic!("expected a run");
        };
        let supervisor = supervisor.unwrap();
        assert_eq!(
            supervisor.proposer,
            SupervisorProposer::Fault(FaultPattern::SignFlip)
        );
        assert_eq!(supervisor.config.trust_region_torque, 0.03);
        assert_eq!(supervisor.config.max_residual_rate_per_s, 2.5);
        assert_eq!(supervisor.config.recovery_tilt_deg, 10.0);
        assert_eq!(supervisor.config.recovery_tilt_rate_deg_s, 150.0);
        assert_eq!(supervisor.config.release_tilt_deg, 5.0);
        assert_eq!(supervisor.config.release_tilt_rate_deg_s, 70.0);
        assert_eq!(supervisor.config.max_proposal_age_steps, 2);
    }

    #[test]
    fn simplex_accepts_the_embedded_residual_proposer() {
        let text = format!("{FULL} --simplex residual");
        let Command::Run { supervisor, .. } = parse(&argv(&text)).unwrap() else {
            panic!("expected a run");
        };
        let supervisor = supervisor.unwrap();
        assert_eq!(supervisor.proposer, SupervisorProposer::Residual);
        assert_eq!(supervisor.proposer.as_str(), "residual");
        assert_eq!(supervisor.config, default_simplex_config());
    }

    #[test]
    fn simplex_knobs_require_a_pattern_and_valid_values() {
        let text = format!("{FULL} --trust-region 0.03");
        assert_eq!(parse(&argv(&text)), Err(CliError::Missing("--simplex")));
        let bad_pattern = format!("{FULL} --simplex bogus");
        assert_eq!(
            parse(&argv(&bad_pattern)),
            Err(CliError::InvalidValue("--simplex".to_owned()))
        );
        let bad_age = format!("{FULL} --simplex missing --max-proposal-age-steps -1");
        assert_eq!(
            parse(&argv(&bad_age)),
            Err(CliError::InvalidValue(
                "--max-proposal-age-steps".to_owned()
            ))
        );
    }

    #[test]
    fn replay_flags_parse_into_an_offline_model() {
        let text = "--replay runs/motion-1.jsonl --motor-tau-s 0.2 --actuator-delay-ms 20 \
            --friction-rpm-s2 1.5 --drag-per-s 0.05 --slope-rpm-s2 -2 \
            --pitch-gain-rpm-s2-deg 3 --traction-rpm-s2 40 --quantization-rpm 0.25 \
            --tolerance-rpm 2.0 --format json --out report.json";
        let Command::Replay {
            path,
            model,
            speed_tolerance_rpm,
            format,
            out,
        } = parse(&argv(text)).unwrap()
        else {
            panic!("expected a replay");
        };
        assert_eq!(path, PathBuf::from("runs/motion-1.jsonl"));
        assert_eq!(model.motor_tau_s, 0.2);
        assert_eq!(model.actuator_delay_ms, 20.0);
        assert_eq!(model.friction_accel_rpm_s2, 1.5);
        assert_eq!(model.drag_per_s, 0.05);
        assert_eq!(model.slope_accel_rpm_s2, -2.0);
        assert_eq!(model.pitch_accel_per_deg_rpm_s2, 3.0);
        assert_eq!(model.traction_accel_rpm_s2, 40.0);
        assert_eq!(model.speed_quantization_rpm, 0.25);
        assert_eq!(speed_tolerance_rpm, 2.0);
        assert_eq!(format, OutputFormat::Json);
        assert_eq!(out, Some(PathBuf::from("report.json")));
    }

    #[test]
    fn replay_requires_every_model_parameter_and_tolerance() {
        let base = "--replay run.jsonl --motor-tau-s 0.2 --actuator-delay-ms 0 \
            --friction-rpm-s2 0 --drag-per-s 0 --slope-rpm-s2 0 \
            --pitch-gain-rpm-s2-deg 0 --traction-rpm-s2 10 --quantization-rpm 0.1";
        assert_eq!(
            parse(&argv(base)),
            Err(CliError::Missing("--tolerance-rpm"))
        );
        assert_eq!(
            parse(&argv(&format!("{base} --tolerance-rpm 1 --format xml"))),
            Err(CliError::InvalidValue("--format".to_owned()))
        );
        let missing_tau = base.replace("--motor-tau-s 0.2 ", "");
        assert_eq!(
            parse(&argv(&format!("{missing_tau} --tolerance-rpm 1"))),
            Err(CliError::Missing("--motor-tau-s"))
        );
        assert_eq!(
            parse(&argv(&format!("{base} --tolerance-rpm nan"))),
            Err(CliError::InvalidValue("--tolerance-rpm".to_owned()))
        );
    }

    #[test]
    fn calibration_and_filter_flags_parse() {
        let text = "--calibrate runs/motion-1.jsonl --model initial.json \
            --bounds bounds.json --tolerance-rpm 2.0 --rounds 8 --format json \
            --out report.json --model-out calibrated.json";
        let Command::Calibrate {
            path,
            model_path,
            bounds_path,
            speed_tolerance_rpm,
            rounds,
            format,
            out,
            model_out,
        } = parse(&argv(text)).unwrap()
        else {
            panic!("expected calibration");
        };
        assert_eq!(path, PathBuf::from("runs/motion-1.jsonl"));
        assert_eq!(model_path, PathBuf::from("initial.json"));
        assert_eq!(bounds_path, PathBuf::from("bounds.json"));
        assert_eq!(speed_tolerance_rpm, 2.0);
        assert_eq!(rounds, 8);
        assert_eq!(format, OutputFormat::Json);
        assert_eq!(out, Some(PathBuf::from("report.json")));
        assert_eq!(model_out, Some(PathBuf::from("calibrated.json")));

        let text =
            "--filter candidates.json --limits limits.json --format json --out filtered.json";
        let Command::Filter {
            candidate_set,
            limits_path,
            format,
            out,
        } = parse(&argv(text)).unwrap()
        else {
            panic!("expected filter");
        };
        assert_eq!(candidate_set, PathBuf::from("candidates.json"));
        assert_eq!(limits_path, PathBuf::from("limits.json"));
        assert_eq!(format, OutputFormat::Json);
        assert_eq!(out, Some(PathBuf::from("filtered.json")));

        assert_eq!(
            parse(&argv(
                "--calibrate run.jsonl --bounds bounds.json --tolerance-rpm 1"
            )),
            Err(CliError::Missing("--model"))
        );
        assert_eq!(
            parse(&argv(
                "--calibrate run.jsonl --model m.json --bounds b.json --tolerance-rpm 1 --rounds 0"
            )),
            Err(CliError::InvalidValue("--rounds".to_owned()))
        );
        assert_eq!(
            parse(&argv("--filter candidates.json")),
            Err(CliError::Missing("--limits"))
        );
    }

    #[test]
    fn help_wins_over_missing_arguments() {
        assert_eq!(parse(&argv("--help")), Ok(Command::Help));
        assert_eq!(parse(&argv("--replay run.jsonl --help")), Ok(Command::Help));
    }

    #[test]
    fn missing_and_bad_values_are_named() {
        assert_eq!(
            parse(&argv("--accel 40")),
            Err(CliError::Missing("--height"))
        );
        assert_eq!(
            parse(&argv("--accel 40 --height")),
            Err(CliError::MissingValue("--height".to_owned()))
        );
        assert_eq!(
            parse(&argv("--accel four")),
            Err(CliError::InvalidValue("--accel".to_owned()))
        );
        assert_eq!(
            parse(&argv("--bogus 1")),
            Err(CliError::UnknownFlag("--bogus".to_owned()))
        );
    }
}
