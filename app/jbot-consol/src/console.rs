//! Text line protocol parser for `jbot-consol`, mirrored from
//! `docs/protocol.md`.

use core::fmt;

/// Commands accepted from the operator terminal.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LineCommand {
    Ping,
    Status,
    Telemetry(bool),
    /// Explicit debug-setpoint consent. Does not grant arming.
    Operator(bool),
    Setpoints {
        throttle: f32,
        steer: f32,
    },
}

/// Reasons a line was rejected.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ParseError {
    /// The line contained no command.
    Empty,
    /// The command name is not in the protocol.
    UnknownCommand,
    /// Arming is forbidden over USB by design.
    ArmingForbidden,
    /// Arguments were missing, malformed or extra.
    BadArguments,
    /// A numeric argument was NaN or infinite.
    NonFinite,
}

impl fmt::Display for ParseError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        let text = match self {
            Self::Empty => "empty line",
            Self::UnknownCommand => "unknown command",
            Self::ArmingForbidden => "arming over USB is forbidden",
            Self::BadArguments => "bad arguments",
            Self::NonFinite => "non-finite argument",
        };
        formatter.write_str(text)
    }
}

impl std::error::Error for ParseError {}

/// Parses one newline-terminated command. Commands are case-insensitive.
pub fn parse_line(line: &str) -> Result<LineCommand, ParseError> {
    let trimmed = line.trim();
    let mut parts = trimmed.split_whitespace();
    let command = match parts.next() {
        Some(command) => command,
        None => return Err(ParseError::Empty),
    };
    if command.eq_ignore_ascii_case("ARM") {
        return Err(ParseError::ArmingForbidden);
    }
    if command.eq_ignore_ascii_case("PING") {
        return Ok(LineCommand::Ping);
    }
    if command.eq_ignore_ascii_case("STATUS") {
        return Ok(LineCommand::Status);
    }
    if command.eq_ignore_ascii_case("TELEM") {
        let argument = parts.next().ok_or(ParseError::BadArguments)?;
        if parts.next().is_some() {
            return Err(ParseError::BadArguments);
        }
        if argument.eq_ignore_ascii_case("ON") {
            return Ok(LineCommand::Telemetry(true));
        }
        if argument.eq_ignore_ascii_case("OFF") {
            return Ok(LineCommand::Telemetry(false));
        }
        return Err(ParseError::BadArguments);
    }
    if command.eq_ignore_ascii_case("OPERATOR") {
        let argument = parts.next().ok_or(ParseError::BadArguments)?;
        if parts.next().is_some() {
            return Err(ParseError::BadArguments);
        }
        if argument.eq_ignore_ascii_case("ON") {
            return Ok(LineCommand::Operator(true));
        }
        if argument.eq_ignore_ascii_case("OFF") {
            return Ok(LineCommand::Operator(false));
        }
        return Err(ParseError::BadArguments);
    }
    if command.eq_ignore_ascii_case("SET") {
        let throttle_text = parts.next().ok_or(ParseError::BadArguments)?;
        let steer_text = parts.next().ok_or(ParseError::BadArguments)?;
        if parts.next().is_some() {
            return Err(ParseError::BadArguments);
        }
        let throttle = throttle_text
            .parse::<f32>()
            .map_err(|_| ParseError::BadArguments)?;
        let steer = steer_text
            .parse::<f32>()
            .map_err(|_| ParseError::BadArguments)?;
        if !throttle.is_finite() || !steer.is_finite() {
            return Err(ParseError::NonFinite);
        }
        return Ok(LineCommand::Setpoints { throttle, steer });
    }
    Err(ParseError::UnknownCommand)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_known_commands_case_insensitively() {
        assert_eq!(parse_line("PING\n"), Ok(LineCommand::Ping));
        assert_eq!(parse_line("  status  "), Ok(LineCommand::Status));
        assert_eq!(parse_line("telem on"), Ok(LineCommand::Telemetry(true)));
        assert_eq!(parse_line("TELEM OFF"), Ok(LineCommand::Telemetry(false)));
        assert_eq!(parse_line("operator on"), Ok(LineCommand::Operator(true)));
        assert_eq!(parse_line("OPERATOR OFF"), Ok(LineCommand::Operator(false)));
        assert_eq!(
            parse_line("SET 0.25 -0.5"),
            Ok(LineCommand::Setpoints {
                throttle: 0.25,
                steer: -0.5,
            })
        );
    }

    #[test]
    fn arming_is_never_accepted() {
        assert_eq!(parse_line("ARM"), Err(ParseError::ArmingForbidden));
        assert_eq!(parse_line("arm now"), Err(ParseError::ArmingForbidden));
    }

    #[test]
    fn malformed_lines_are_rejected() {
        assert_eq!(parse_line(""), Err(ParseError::Empty));
        assert_eq!(parse_line("BOGUS"), Err(ParseError::UnknownCommand));
        assert_eq!(parse_line("TELEM"), Err(ParseError::BadArguments));
        assert_eq!(parse_line("TELEM ON extra"), Err(ParseError::BadArguments));
        assert_eq!(parse_line("OPERATOR"), Err(ParseError::BadArguments));
        assert_eq!(parse_line("OPERATOR maybe"), Err(ParseError::BadArguments));
        assert_eq!(parse_line("SET 1"), Err(ParseError::BadArguments));
        assert_eq!(parse_line("SET 1 2 3"), Err(ParseError::BadArguments));
        assert_eq!(parse_line("SET x 1"), Err(ParseError::BadArguments));
        assert_eq!(parse_line("SET NaN 1"), Err(ParseError::NonFinite));
        assert_eq!(parse_line("SET 1 inf"), Err(ParseError::NonFinite));
    }
}
