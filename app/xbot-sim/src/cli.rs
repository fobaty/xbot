//! Command-line contract for `xbot-sim`.
//!
//! Every robot number is explicit on the command line; the only defaults are
//! simulation knobs (start tilt, step size, run length), documented in
//! `usage()`. Parsing is pure so the contract is host-tested.

use std::fmt;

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

/// Parsed invocation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Command {
    Run {
        tuning: Tuning,
        scenario: ScenarioArgs,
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

Example:
  xbot-sim --accel 40 --height 0.20 --omega 7 --zeta 0.7 --torque-limit 0.20 \\
    --drive-tilt-deg 6 --steering-gain 0.3 --integral-limit 0.1

Exit code is 0 only when the simulated loop settles inside the cap.
"
}

pub fn parse(args: &[String]) -> Result<Command, CliError> {
    let mut tuning = PartialTuning::default();
    let mut scenario = ScenarioArgs::default();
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
            other => return Err(CliError::UnknownFlag(other.to_owned())),
        }
    }
    Ok(Command::Run {
        tuning: tuning.finish()?,
        scenario,
    })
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
        let Command::Run { tuning, scenario } = parse(&argv(FULL)).unwrap() else {
            panic!("expected a run");
        };
        assert_eq!(tuning.accel_per_torque, 40.0);
        assert_eq!(tuning.com_height_m, 0.2);
        assert_eq!(scenario, ScenarioArgs::default());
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
    fn help_wins_over_missing_arguments() {
        assert_eq!(parse(&argv("--help")), Ok(Command::Help));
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
