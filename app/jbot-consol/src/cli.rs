//! Command-line configuration for the host debug console.
//!
//! Parsing is pure so the argument contract is host-tested without a port.

use std::fmt;
use std::path::PathBuf;

/// Default CDC-ACM line rate. USB CDC is rate-independent; the value is only
/// needed because the serial driver exposes a baud setting.
pub const DEFAULT_BAUD: u32 = 115_200;
pub const DEFAULT_TIMEOUT_MS: u64 = 100;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Serial,
    Stdin,
    List,
    Help,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Config {
    pub mode: Mode,
    pub port: Option<String>,
    pub baud: u32,
    pub timeout_ms: u64,
    /// Explicit operator consent for debug setpoints. Never implies arming.
    pub operator: bool,
    pub log: Option<PathBuf>,
    pub dump: Option<PathBuf>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CliError {
    MissingValue(&'static str),
    InvalidNumber { flag: &'static str, value: String },
    UnknownFlag(String),
    MissingPort,
    ConflictingModes,
}

impl fmt::Display for CliError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::MissingValue(flag) => write!(formatter, "{flag} requires a value"),
            Self::InvalidNumber { flag, value } => {
                write!(formatter, "{flag} expects a number, got '{value}'")
            }
            Self::UnknownFlag(flag) => write!(formatter, "unknown flag '{flag}'"),
            Self::MissingPort => formatter.write_str("--port is required in serial mode"),
            Self::ConflictingModes => {
                formatter.write_str("--stdin, --list and --help are mutually exclusive")
            }
        }
    }
}

impl std::error::Error for CliError {}

pub fn usage() -> &'static str {
    "\
Usage: jbot-consol [OPTIONS]

  --port <PATH>     Serial device to open (for example /dev/ttyACM0)
  --baud <N>        Line rate, default 115200
  --timeout <MS>    Read timeout, default 100
  --operator        Send OPERATOR ON; allows SET debug setpoints, never arming
  --log <PATH>      Write captured telemetry as CSV on exit
  --dump <PATH>     Write the full state snapshot as JSON on exit
  --stdin           Local parser-only mode, no hardware
  --list            List available serial ports
  -h, --help        Show this help

Interactive commands: PING, STATUS, TELEM ON|OFF|CORE|IMU|MB|ALL,
LOG ON|OFF|DUMP, OPERATOR ON|OFF, SET <t> <s>, SHOW, LOGS.
SHOW and LOGS are host-side views; ARM is never accepted."
}

/// Parses arguments after the program name.
pub fn parse_args<I, S>(args: I) -> Result<Config, CliError>
where
    I: IntoIterator<Item = S>,
    S: AsRef<str>,
{
    let args: Vec<String> = args
        .into_iter()
        .map(|argument| argument.as_ref().to_owned())
        .collect();
    let mut config = Config {
        mode: Mode::Serial,
        port: None,
        baud: DEFAULT_BAUD,
        timeout_ms: DEFAULT_TIMEOUT_MS,
        operator: false,
        log: None,
        dump: None,
    };
    let mut mode_flags = 0;
    let mut index = 0;

    while index < args.len() {
        let argument = args[index].as_str();
        match argument {
            "--help" | "-h" => {
                config.mode = Mode::Help;
                mode_flags += 1;
            }
            "--list" => {
                config.mode = Mode::List;
                mode_flags += 1;
            }
            "--stdin" => {
                config.mode = Mode::Stdin;
                mode_flags += 1;
            }
            "--port" => {
                config.port = Some(next_value(&args, &mut index, "--port")?.to_owned());
            }
            "--baud" => {
                let value = next_value(&args, &mut index, "--baud")?;
                config.baud = parse_number("--baud", value)?;
            }
            "--timeout" => {
                let value = next_value(&args, &mut index, "--timeout")?;
                config.timeout_ms = parse_number("--timeout", value)?;
            }
            "--log" => {
                config.log = Some(PathBuf::from(next_value(&args, &mut index, "--log")?));
            }
            "--dump" => {
                config.dump = Some(PathBuf::from(next_value(&args, &mut index, "--dump")?));
            }
            "--operator" => config.operator = true,
            other => return Err(CliError::UnknownFlag(other.to_owned())),
        }
        index += 1;
    }

    if mode_flags > 1 {
        return Err(CliError::ConflictingModes);
    }
    if config.mode == Mode::Help {
        return Ok(config);
    }
    if config.mode == Mode::Serial && config.port.is_none() {
        return Err(CliError::MissingPort);
    }
    Ok(config)
}

fn next_value<'a>(
    args: &'a [String],
    index: &mut usize,
    flag: &'static str,
) -> Result<&'a str, CliError> {
    *index += 1;
    match args.get(*index) {
        Some(value) if !value.starts_with("--") => Ok(value.as_str()),
        _ => Err(CliError::MissingValue(flag)),
    }
}

fn parse_number<T>(flag: &'static str, value: &str) -> Result<T, CliError>
where
    T: std::str::FromStr,
{
    value.parse::<T>().map_err(|_| CliError::InvalidNumber {
        flag,
        value: value.to_owned(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_to_serial_mode_with_a_port() {
        let config = parse_args(["--port", "/dev/ttyACM0"]).unwrap();
        assert_eq!(config.mode, Mode::Serial);
        assert_eq!(config.port.as_deref(), Some("/dev/ttyACM0"));
        assert_eq!(config.baud, DEFAULT_BAUD);
        assert_eq!(config.timeout_ms, DEFAULT_TIMEOUT_MS);
        assert!(!config.operator);
        assert_eq!(config.log, None);
        assert_eq!(config.dump, None);
    }

    #[test]
    fn parses_all_options() {
        let config = parse_args([
            "--port",
            "COM3",
            "--baud",
            "230400",
            "--timeout",
            "250",
            "--operator",
            "--log",
            "telem.csv",
            "--dump",
            "snapshot.json",
        ])
        .unwrap();
        assert_eq!(config.baud, 230_400);
        assert_eq!(config.timeout_ms, 250);
        assert!(config.operator);
        assert_eq!(config.log, Some(PathBuf::from("telem.csv")));
        assert_eq!(config.dump, Some(PathBuf::from("snapshot.json")));
    }

    #[test]
    fn mode_flags_do_not_need_a_port() {
        assert_eq!(parse_args(["--list"]).unwrap().mode, Mode::List);
        assert_eq!(parse_args(["--stdin"]).unwrap().mode, Mode::Stdin);
        assert_eq!(parse_args(["--help"]).unwrap().mode, Mode::Help);
        assert_eq!(parse_args(["-h"]).unwrap().mode, Mode::Help);
    }

    #[test]
    fn rejects_bad_arguments() {
        assert_eq!(
            parse_args(["--port"]),
            Err(CliError::MissingValue("--port"))
        );
        assert_eq!(
            parse_args(["--port", "tty", "--baud", "x"]),
            Err(CliError::InvalidNumber {
                flag: "--baud",
                value: "x".into()
            })
        );
        assert_eq!(
            parse_args(["--port", "tty", "--watch"]),
            Err(CliError::UnknownFlag("--watch".into()))
        );
        assert_eq!(parse_args([] as [&str; 0]), Err(CliError::MissingPort));
        assert_eq!(
            parse_args(["--stdin", "--list"]),
            Err(CliError::ConflictingModes)
        );
    }
}
