//! Command-line startup options for the bench console.
//!
//! Parsing is pure so the argument contract is host-tested without a window or
//! a port. The UI picks the first Pico-like port when none is supplied.

use std::fmt;

/// Default CDC-ACM line rate. USB CDC is rate-independent; the value is only
/// needed because the serial driver exposes a baud setting.
pub const DEFAULT_BAUD: u32 = 115_200;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Open a serial port (the first Pico-like one when `--port` is absent).
    Serial,
    /// Synthetic telemetry, no serial port.
    Demo,
    /// Print the detected serial ports and exit.
    List,
    /// Run the bench check over a serial port and print the verdict, no window.
    Check,
    /// Print usage and exit.
    Help,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Config {
    pub mode: Mode,
    pub port: Option<String>,
    /// Start with operator consent enabled; `SET` is still refused unless the
    /// firmware grants it.
    pub operator: bool,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CliError {
    MissingValue(&'static str),
    UnknownFlag(String),
    ConflictingModes,
}

impl fmt::Display for CliError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::MissingValue(flag) => write!(formatter, "{flag} requires a value"),
            Self::UnknownFlag(flag) => write!(formatter, "unknown flag '{flag}'"),
            Self::ConflictingModes => {
                formatter.write_str("--demo, --list, --check and --help are mutually exclusive")
            }
        }
    }
}

impl std::error::Error for CliError {}

pub fn usage() -> &'static str {
    "\
Usage: xbot-console [OPTIONS]

  --port <PATH>   Serial device to open (for example /dev/cu.usbmodem1101)
  --demo          Synthetic telemetry, no serial port
  --operator      Start with debug-setpoint consent; arming still needs ARM
  --list          List available serial ports and exit
  --check         Run the bench check headlessly and exit with 0 on a full pass
  -h, --help      Show this help

ARM is a heartbeat: it is accepted only with measured gains, consent and fresh
sensors, and the firmware disarms when the window stops repeating it. The RC
transmitter is an optional second authority. SET commands are stored only while
the firmware holds operator consent, and expire after the configured command
timeout."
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
        operator: false,
    };
    let mut mode_flags = 0;
    let mut demo = false;
    let mut list = false;
    let mut check = false;
    let mut help = false;
    let mut index = 0;

    while index < args.len() {
        let argument = args[index].as_str();
        match argument {
            "--help" | "-h" => {
                help = true;
                mode_flags += 1;
            }
            "--list" => {
                list = true;
                mode_flags += 1;
            }
            "--demo" => {
                demo = true;
                mode_flags += 1;
            }
            "--check" => {
                check = true;
                mode_flags += 1;
            }
            "--operator" => config.operator = true,
            "--port" => {
                config.port = Some(next_value(&args, &mut index, "--port")?.to_owned());
            }
            other => return Err(CliError::UnknownFlag(other.to_owned())),
        }
        index += 1;
    }

    if mode_flags > 1 {
        return Err(CliError::ConflictingModes);
    }
    config.mode = if help {
        Mode::Help
    } else if list {
        Mode::List
    } else if demo {
        Mode::Demo
    } else if check {
        Mode::Check
    } else {
        Mode::Serial
    };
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_to_serial_mode() {
        let config = parse_args([] as [&str; 0]).unwrap();
        assert_eq!(config.mode, Mode::Serial);
        assert_eq!(config.port, None);
        assert!(!config.operator);
    }

    #[test]
    fn parses_all_options() {
        let config = parse_args(["--port", "COM3", "--operator"]).unwrap();
        assert_eq!(config.mode, Mode::Serial);
        assert_eq!(config.port.as_deref(), Some("COM3"));
        assert!(config.operator);
    }

    #[test]
    fn mode_flags_select_a_mode() {
        assert_eq!(parse_args(["--demo"]).unwrap().mode, Mode::Demo);
        assert_eq!(parse_args(["--list"]).unwrap().mode, Mode::List);
        assert_eq!(parse_args(["--check"]).unwrap().mode, Mode::Check);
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
            parse_args(["--port", "tty", "--watch"]),
            Err(CliError::UnknownFlag("--watch".into()))
        );
        assert_eq!(
            parse_args(["--demo", "--list"]),
            Err(CliError::ConflictingModes)
        );
        assert_eq!(
            parse_args(["--check", "--demo"]),
            Err(CliError::ConflictingModes)
        );
    }
}
