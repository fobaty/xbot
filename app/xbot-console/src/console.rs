//! Host-side command parser for the USB console line protocol.
//!
//! This mirrors the firmware parser in `firmware/pico2w/fw/codec/src/console.rs`
//! so the UI rejects a malformed line before it reaches the link. It does not
//! grant authority: `ARM` is a probe that the firmware always refuses, and
//! `SET` is stored only while the firmware holds operator consent.

use core::fmt;

/// Telemetry mode selected with `TELEM`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TelemetryMode {
    /// Compact seven-field line.
    On,
    /// Structured sections: every enabled section, one per tick.
    All,
    /// Structured `CORE` section only.
    Core,
    /// Structured `IMU` section only.
    Imu,
    /// Structured `MB` section only.
    Mb,
    /// Disable telemetry.
    Off,
}

impl TelemetryMode {
    pub const fn wire(self) -> &'static str {
        match self {
            Self::On => "TELEM ON",
            Self::All => "TELEM ALL",
            Self::Core => "TELEM CORE",
            Self::Imu => "TELEM IMU",
            Self::Mb => "TELEM MB",
            Self::Off => "TELEM OFF",
        }
    }
}

/// Deferred log mode selected with `LOG`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LogMode {
    On,
    Off,
    Dump,
}

impl LogMode {
    pub const fn wire(self) -> &'static str {
        match self {
            Self::On => "LOG ON",
            Self::Off => "LOG OFF",
            Self::Dump => "LOG DUMP",
        }
    }
}

/// Commands accepted from the operator.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LineCommand {
    Ping,
    Status,
    Telemetry(TelemetryMode),
    Log(LogMode),
    /// Explicit debug-setpoint consent. Does not grant arming.
    Operator(bool),
    Set {
        throttle: f32,
        steer: f32,
    },
    /// Arm start or heartbeat; the firmware checks the safety evidence.
    Arm,
    /// Immediate console disarm.
    Disarm,
}

/// Largest accepted debug setpoint magnitude on either axis.
///
/// Setpoints are normalised like the radio and mission paths: `-1.0` is full
/// reverse/left and `1.0` is full forward/right.
pub const SETPOINT_LIMIT: f32 = 1.0;

impl LineCommand {
    /// Encodes the command exactly as it goes on the wire (without newline).
    pub fn wire(&self) -> String {
        match self {
            Self::Ping => "PING".to_owned(),
            Self::Status => "STATUS".to_owned(),
            Self::Telemetry(mode) => mode.wire().to_owned(),
            Self::Log(mode) => mode.wire().to_owned(),
            Self::Operator(true) => "OPERATOR ON".to_owned(),
            Self::Operator(false) => "OPERATOR OFF".to_owned(),
            Self::Set { throttle, steer } => format!("SET {throttle} {steer}"),
            Self::Arm => "ARM".to_owned(),
            Self::Disarm => "DISARM".to_owned(),
        }
    }
}

/// Reasons a line was rejected.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ParseError {
    /// The line contained no command.
    Empty,
    /// The command name is not in the protocol.
    UnknownCommand,
    /// Arguments were missing, malformed or extra.
    BadArguments,
    /// A numeric argument was NaN or infinite.
    NonFinite,
    /// A setpoint was outside `±SETPOINT_LIMIT`.
    OutOfRange,
}

impl fmt::Display for ParseError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        let text = match self {
            Self::Empty => "empty line",
            Self::UnknownCommand => "unknown command",
            Self::BadArguments => "bad arguments",
            Self::NonFinite => "non-finite argument",
            Self::OutOfRange => "setpoint outside -1..1",
        };
        formatter.write_str(text)
    }
}

impl std::error::Error for ParseError {}

/// Parses one newline-terminated command. Commands are case-insensitive.
pub fn parse_line(line: &str) -> Result<LineCommand, ParseError> {
    let trimmed = line.trim();
    let mut parts = trimmed.split_whitespace();
    let command = parts.next().ok_or(ParseError::Empty)?;

    if command.eq_ignore_ascii_case("PING") {
        return no_more(parts).map(|()| LineCommand::Ping);
    }
    if command.eq_ignore_ascii_case("STATUS") {
        return no_more(parts).map(|()| LineCommand::Status);
    }
    if command.eq_ignore_ascii_case("TELEM") {
        let argument = parts.next().ok_or(ParseError::BadArguments)?;
        let mode = if argument.eq_ignore_ascii_case("ON") {
            TelemetryMode::On
        } else if argument.eq_ignore_ascii_case("OFF") {
            TelemetryMode::Off
        } else if argument.eq_ignore_ascii_case("CORE") {
            TelemetryMode::Core
        } else if argument.eq_ignore_ascii_case("IMU") {
            TelemetryMode::Imu
        } else if argument.eq_ignore_ascii_case("MB") {
            TelemetryMode::Mb
        } else if argument.eq_ignore_ascii_case("ALL") {
            TelemetryMode::All
        } else {
            return Err(ParseError::BadArguments);
        };
        return no_more(parts).map(|()| LineCommand::Telemetry(mode));
    }
    if command.eq_ignore_ascii_case("LOG") {
        let argument = parts.next().ok_or(ParseError::BadArguments)?;
        let mode = if argument.eq_ignore_ascii_case("ON") {
            LogMode::On
        } else if argument.eq_ignore_ascii_case("OFF") {
            LogMode::Off
        } else if argument.eq_ignore_ascii_case("DUMP") {
            LogMode::Dump
        } else {
            return Err(ParseError::BadArguments);
        };
        return no_more(parts).map(|()| LineCommand::Log(mode));
    }
    if command.eq_ignore_ascii_case("OPERATOR") {
        let argument = parts.next().ok_or(ParseError::BadArguments)?;
        let enabled = if argument.eq_ignore_ascii_case("ON") {
            true
        } else if argument.eq_ignore_ascii_case("OFF") {
            false
        } else {
            return Err(ParseError::BadArguments);
        };
        return no_more(parts).map(|()| LineCommand::Operator(enabled));
    }
    if command.eq_ignore_ascii_case("SET") {
        let throttle_text = parts.next().ok_or(ParseError::BadArguments)?;
        let steer_text = parts.next().ok_or(ParseError::BadArguments)?;
        no_more(parts)?;
        let throttle = parse_setpoint(throttle_text)?;
        let steer = parse_setpoint(steer_text)?;
        return Ok(LineCommand::Set { throttle, steer });
    }
    if command.eq_ignore_ascii_case("ARM") {
        // Parsing is not permission: the firmware checks the safety evidence
        // and answers REJECTED with the missing precondition.
        return no_more(parts).map(|()| LineCommand::Arm);
    }
    if command.eq_ignore_ascii_case("DISARM") {
        return no_more(parts).map(|()| LineCommand::Disarm);
    }
    Err(ParseError::UnknownCommand)
}

fn no_more<'a>(mut parts: impl Iterator<Item = &'a str>) -> Result<(), ParseError> {
    if parts.next().is_some() {
        return Err(ParseError::BadArguments);
    }
    Ok(())
}

fn parse_setpoint(text: &str) -> Result<f32, ParseError> {
    let value = text.parse::<f32>().map_err(|_| ParseError::BadArguments)?;
    if !value.is_finite() {
        return Err(ParseError::NonFinite);
    }
    if value.abs() > SETPOINT_LIMIT {
        return Err(ParseError::OutOfRange);
    }
    Ok(value)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_known_commands_case_insensitively() {
        assert_eq!(parse_line("PING\n"), Ok(LineCommand::Ping));
        assert_eq!(parse_line("  status  "), Ok(LineCommand::Status));
        assert_eq!(
            parse_line("telem all"),
            Ok(LineCommand::Telemetry(TelemetryMode::All))
        );
        assert_eq!(
            parse_line("TELEM core"),
            Ok(LineCommand::Telemetry(TelemetryMode::Core))
        );
        assert_eq!(
            parse_line("TELEM OFF"),
            Ok(LineCommand::Telemetry(TelemetryMode::Off))
        );
        assert_eq!(parse_line("log dump"), Ok(LineCommand::Log(LogMode::Dump)));
        assert_eq!(parse_line("operator on"), Ok(LineCommand::Operator(true)));
        assert_eq!(
            parse_line("SET 0.25 -0.5"),
            Ok(LineCommand::Set {
                throttle: 0.25,
                steer: -0.5,
            })
        );
    }

    #[test]
    fn arm_and_disarm_round_trip() {
        assert_eq!(parse_line("ARM"), Ok(LineCommand::Arm));
        assert_eq!(parse_line("disarm"), Ok(LineCommand::Disarm));
        assert_eq!(LineCommand::Arm.wire(), "ARM");
        assert_eq!(LineCommand::Disarm.wire(), "DISARM");
        assert_eq!(parse_line("ARM now"), Err(ParseError::BadArguments));
    }

    #[test]
    fn malformed_lines_are_rejected() {
        assert_eq!(parse_line(""), Err(ParseError::Empty));
        assert_eq!(parse_line("BOGUS"), Err(ParseError::UnknownCommand));
        assert_eq!(parse_line("TELEM"), Err(ParseError::BadArguments));
        assert_eq!(parse_line("TELEM ON extra"), Err(ParseError::BadArguments));
        assert_eq!(parse_line("TELEM WATCHDOG"), Err(ParseError::BadArguments));
        assert_eq!(parse_line("LOG"), Err(ParseError::BadArguments));
        assert_eq!(parse_line("OPERATOR"), Err(ParseError::BadArguments));
        assert_eq!(parse_line("OPERATOR maybe"), Err(ParseError::BadArguments));
        assert_eq!(parse_line("SET 1"), Err(ParseError::BadArguments));
        assert_eq!(parse_line("SET 1 2 3"), Err(ParseError::BadArguments));
        assert_eq!(parse_line("SET x 1"), Err(ParseError::BadArguments));
        assert_eq!(parse_line("SET NaN 1"), Err(ParseError::NonFinite));
        assert_eq!(parse_line("SET 1 inf"), Err(ParseError::NonFinite));
        assert_eq!(parse_line("SET 1.5 0"), Err(ParseError::OutOfRange));
        assert_eq!(parse_line("SET -1.5 0"), Err(ParseError::OutOfRange));
    }

    #[test]
    fn wire_encoding_round_trips() {
        for line in [
            "PING",
            "STATUS",
            "TELEM ON",
            "TELEM ALL",
            "TELEM CORE",
            "TELEM IMU",
            "TELEM MB",
            "TELEM OFF",
            "LOG ON",
            "LOG OFF",
            "LOG DUMP",
            "OPERATOR ON",
            "OPERATOR OFF",
        ] {
            let command = parse_line(line).expect("known command");
            assert_eq!(command.wire(), line);
        }
        let set = parse_line("SET 0.25 -0.5").expect("set");
        assert_eq!(set.wire(), "SET 0.25 -0.5");
    }
}
