//! USB debug line protocol. Parsing is pure; the USB task owns the transport.
//!
//! Text commands are frozen in `docs/protocol.md`. `SET` is gated by the
//! console task on explicit operator consent; `ARM` is a heartbeat-gated
//! arm request that the task checks against the safety evidence.

use xbot_core::error::CoreError;
use xbot_core::units::checked;

/// Bit mask of structured telemetry sections emitted by the console.
pub const SECTION_CORE: u8 = 0b001;
pub const SECTION_IMU: u8 = 0b010;
pub const SECTION_MB: u8 = 0b100;
pub const SECTION_ALL: u8 = SECTION_CORE | SECTION_IMU | SECTION_MB;

/// Bench override of the indicator pixel, independent of measured motion.
///
/// Display only: it never touches the control path, and `LED AUTO` hands the
/// pixel back to the motion policy. The override lives in RAM, so a reboot
/// always returns to `AUTO`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LedOverride {
    Blue,
    Red,
    Dark,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ConsoleCommand {
    Ping,
    Status,
    Telemetry(bool),
    TelemetrySections(u8),
    LogStream(bool),
    LogDump,
    /// Last raw feedback block, for bench diagnosis of the incoming wire.
    Rxb,
    /// Explicit consent for debug setpoints; never grants arming.
    Operator(bool),
    Set {
        throttle: f32,
        steer: f32,
    },
    /// Arm start or heartbeat while the console holds authority.
    Arm,
    /// Immediate console disarm; the transmitter authority is untouched.
    Disarm,
    /// Clears a latched fault; refused when nothing is latched.
    Clear,
    /// Per-counter fault breakdown, for bench diagnosis.
    Faults,
    /// Latest raw CRSF channel values and the decoded arm gate.
    Radio,
    /// Latest CRSF link statistics sample, as reported by the receiver.
    RadioLink,
    /// Bench colour on the indicator pixel; `None` restores measured motion.
    Led(Option<LedOverride>),
    /// Open-loop bench demand in normalised units, scaled by the bench limit.
    Motor {
        throttle: f32,
        steer: f32,
    },
    /// Stops the bench motor test immediately.
    MotorOff,
    /// Replaces the balance-loop gains for the next arm; bench tuning only.
    Tune {
        tilt_kp: f32,
        tilt_ki: f32,
        tilt_kd: f32,
        speed_kp: f32,
        speed_ki: f32,
        speed_kd: f32,
    },
    /// Restores the gains compiled from `robot.toml`.
    TuneOff,
}

/// Parses one non-negative gain. Bench tuning keeps every gain in `[0, 1]`:
/// the reference set lives near 1e-2, and a negative gain would invert a loop.
fn gain(word: Option<&str>) -> Result<f32, CoreError> {
    let value = checked(
        word.ok_or(CoreError::InvalidLength)?
            .parse::<f32>()
            .map_err(|_| CoreError::OutOfRange)?,
    )?;
    if !(0.0..=1.0).contains(&value) {
        return Err(CoreError::OutOfRange);
    }
    Ok(value)
}

fn section_mask(name: &str) -> Option<u8> {
    if name.eq_ignore_ascii_case("CORE") {
        Some(SECTION_CORE)
    } else if name.eq_ignore_ascii_case("IMU") {
        Some(SECTION_IMU)
    } else if name.eq_ignore_ascii_case("MB") {
        Some(SECTION_MB)
    } else if name.eq_ignore_ascii_case("ALL") {
        Some(SECTION_ALL)
    } else {
        None
    }
}

/// Parses one newline-terminated command. Authorization stays in the console
/// task, which owns the operator consent state.
pub fn parse_console(line: &str) -> Result<ConsoleCommand, CoreError> {
    let mut words = line.split_whitespace();
    let verb = words.next().ok_or(CoreError::InvalidLength)?;

    if verb.eq_ignore_ascii_case("PING") {
        return words
            .next()
            .is_none()
            .then_some(ConsoleCommand::Ping)
            .ok_or(CoreError::FramingError);
    }
    if verb.eq_ignore_ascii_case("STATUS") {
        return words
            .next()
            .is_none()
            .then_some(ConsoleCommand::Status)
            .ok_or(CoreError::FramingError);
    }
    if verb.eq_ignore_ascii_case("TELEM") {
        let mode = words.next().ok_or(CoreError::InvalidLength)?;
        let command = if mode.eq_ignore_ascii_case("ON") {
            ConsoleCommand::Telemetry(true)
        } else if mode.eq_ignore_ascii_case("OFF") {
            ConsoleCommand::Telemetry(false)
        } else {
            ConsoleCommand::TelemetrySections(section_mask(mode).ok_or(CoreError::OutOfRange)?)
        };
        return words
            .next()
            .is_none()
            .then_some(command)
            .ok_or(CoreError::FramingError);
    }
    if verb.eq_ignore_ascii_case("LOG") {
        let mode = words.next().ok_or(CoreError::InvalidLength)?;
        let command = if mode.eq_ignore_ascii_case("ON") {
            ConsoleCommand::LogStream(true)
        } else if mode.eq_ignore_ascii_case("OFF") {
            ConsoleCommand::LogStream(false)
        } else if mode.eq_ignore_ascii_case("DUMP") {
            ConsoleCommand::LogDump
        } else {
            return Err(CoreError::OutOfRange);
        };
        return words
            .next()
            .is_none()
            .then_some(command)
            .ok_or(CoreError::FramingError);
    }
    if verb.eq_ignore_ascii_case("RXB") {
        return words
            .next()
            .is_none()
            .then_some(ConsoleCommand::Rxb)
            .ok_or(CoreError::FramingError);
    }
    if verb.eq_ignore_ascii_case("OPERATOR") {
        let mode = words.next().ok_or(CoreError::InvalidLength)?;
        let enabled = if mode.eq_ignore_ascii_case("ON") {
            true
        } else if mode.eq_ignore_ascii_case("OFF") {
            false
        } else {
            return Err(CoreError::OutOfRange);
        };
        return words
            .next()
            .is_none()
            .then_some(ConsoleCommand::Operator(enabled))
            .ok_or(CoreError::FramingError);
    }
    if verb.eq_ignore_ascii_case("ARM") {
        return words
            .next()
            .is_none()
            .then_some(ConsoleCommand::Arm)
            .ok_or(CoreError::FramingError);
    }
    if verb.eq_ignore_ascii_case("DISARM") {
        return words
            .next()
            .is_none()
            .then_some(ConsoleCommand::Disarm)
            .ok_or(CoreError::FramingError);
    }
    if verb.eq_ignore_ascii_case("CLEAR") {
        return words
            .next()
            .is_none()
            .then_some(ConsoleCommand::Clear)
            .ok_or(CoreError::FramingError);
    }
    if verb.eq_ignore_ascii_case("FAULTS") {
        return words
            .next()
            .is_none()
            .then_some(ConsoleCommand::Faults)
            .ok_or(CoreError::FramingError);
    }
    if verb.eq_ignore_ascii_case("RADIO") {
        return match words.next() {
            None => Ok(ConsoleCommand::Radio),
            Some(mode) if mode.eq_ignore_ascii_case("LINK") => words
                .next()
                .is_none()
                .then_some(ConsoleCommand::RadioLink)
                .ok_or(CoreError::FramingError),
            Some(_) => Err(CoreError::OutOfRange),
        };
    }
    if verb.eq_ignore_ascii_case("LED") {
        let mode = words.next().ok_or(CoreError::InvalidLength)?;
        let command = if mode.eq_ignore_ascii_case("BLUE") {
            ConsoleCommand::Led(Some(LedOverride::Blue))
        } else if mode.eq_ignore_ascii_case("RED") {
            ConsoleCommand::Led(Some(LedOverride::Red))
        } else if mode.eq_ignore_ascii_case("OFF") {
            ConsoleCommand::Led(Some(LedOverride::Dark))
        } else if mode.eq_ignore_ascii_case("AUTO") {
            ConsoleCommand::Led(None)
        } else {
            return Err(CoreError::OutOfRange);
        };
        return words
            .next()
            .is_none()
            .then_some(command)
            .ok_or(CoreError::FramingError);
    }
    if verb.eq_ignore_ascii_case("MOTOR") {
        let first = words.next().ok_or(CoreError::InvalidLength)?;
        if first.eq_ignore_ascii_case("OFF") {
            return words
                .next()
                .is_none()
                .then_some(ConsoleCommand::MotorOff)
                .ok_or(CoreError::FramingError);
        }
        let throttle = checked(first.parse::<f32>().map_err(|_| CoreError::OutOfRange)?)?;
        let steer = checked(
            words
                .next()
                .ok_or(CoreError::InvalidLength)?
                .parse::<f32>()
                .map_err(|_| CoreError::OutOfRange)?,
        )?;
        return words
            .next()
            .is_none()
            .then_some(ConsoleCommand::Motor { throttle, steer })
            .ok_or(CoreError::FramingError);
    }
    if verb.eq_ignore_ascii_case("SET") {
        let throttle = checked(
            words
                .next()
                .ok_or(CoreError::InvalidLength)?
                .parse::<f32>()
                .map_err(|_| CoreError::OutOfRange)?,
        )?;
        let steer = checked(
            words
                .next()
                .ok_or(CoreError::InvalidLength)?
                .parse::<f32>()
                .map_err(|_| CoreError::OutOfRange)?,
        )?;
        return words
            .next()
            .is_none()
            .then_some(ConsoleCommand::Set { throttle, steer })
            .ok_or(CoreError::FramingError);
    }
    if verb.eq_ignore_ascii_case("TUNE") {
        let first = words.next().ok_or(CoreError::InvalidLength)?;
        if first.eq_ignore_ascii_case("OFF") {
            return words
                .next()
                .is_none()
                .then_some(ConsoleCommand::TuneOff)
                .ok_or(CoreError::FramingError);
        }
        let tilt_kp = gain(Some(first))?;
        let tilt_ki = gain(words.next())?;
        let tilt_kd = gain(words.next())?;
        let speed_kp = gain(words.next())?;
        let speed_ki = gain(words.next())?;
        let speed_kd = gain(words.next())?;
        return words
            .next()
            .is_none()
            .then_some(ConsoleCommand::Tune {
                tilt_kp,
                tilt_ki,
                tilt_kd,
                speed_kp,
                speed_ki,
                speed_kd,
            })
            .ok_or(CoreError::FramingError);
    }
    Err(CoreError::FramingError)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn basic_commands_parse() {
        assert_eq!(parse_console("PING"), Ok(ConsoleCommand::Ping));
        assert_eq!(parse_console(" status \n"), Ok(ConsoleCommand::Status));
        assert_eq!(
            parse_console("TELEM ON"),
            Ok(ConsoleCommand::Telemetry(true))
        );
        assert_eq!(
            parse_console("TELEM OFF"),
            Ok(ConsoleCommand::Telemetry(false))
        );
    }

    #[test]
    fn telemetry_sections_and_log_commands_parse() {
        assert_eq!(
            parse_console("TELEM CORE"),
            Ok(ConsoleCommand::TelemetrySections(SECTION_CORE))
        );
        assert_eq!(
            parse_console("telem all"),
            Ok(ConsoleCommand::TelemetrySections(SECTION_ALL))
        );
        assert_eq!(parse_console("LOG ON"), Ok(ConsoleCommand::LogStream(true)));
        assert_eq!(parse_console("LOG DUMP"), Ok(ConsoleCommand::LogDump));
        assert!(parse_console("LOG MAYBE").is_err());
        assert!(parse_console("TELEM WATCHDOG").is_err());
        assert_eq!(parse_console("RXB"), Ok(ConsoleCommand::Rxb));
        assert!(parse_console("RXB now").is_err());
    }

    #[test]
    fn operator_consent_is_explicit() {
        assert_eq!(
            parse_console("OPERATOR ON"),
            Ok(ConsoleCommand::Operator(true))
        );
        assert_eq!(
            parse_console("operator off"),
            Ok(ConsoleCommand::Operator(false))
        );
        assert!(parse_console("OPERATOR").is_err());
        assert!(parse_console("OPERATOR maybe").is_err());
    }

    #[test]
    fn arming_and_disarming_parse() {
        assert_eq!(parse_console("ARM"), Ok(ConsoleCommand::Arm));
        assert_eq!(parse_console("disarm"), Ok(ConsoleCommand::Disarm));
        assert!(parse_console("ARM now").is_err());
        assert!(parse_console("DISARM now").is_err());
    }

    #[test]
    fn fault_commands_parse() {
        assert_eq!(parse_console("CLEAR"), Ok(ConsoleCommand::Clear));
        assert_eq!(parse_console("FAULTS"), Ok(ConsoleCommand::Faults));
        assert!(parse_console("CLEAR all").is_err());
        assert!(parse_console("FAULTS now").is_err());
    }

    #[test]
    fn radio_monitor_commands_parse() {
        assert_eq!(parse_console("RADIO"), Ok(ConsoleCommand::Radio));
        assert_eq!(parse_console("radio link"), Ok(ConsoleCommand::RadioLink));
        assert!(parse_console("RADIO LINK now").is_err());
        assert!(parse_console("RADIO CHANNELS").is_err());
    }

    #[test]
    fn led_override_commands_parse() {
        assert_eq!(
            parse_console("LED BLUE"),
            Ok(ConsoleCommand::Led(Some(LedOverride::Blue)))
        );
        assert_eq!(
            parse_console("led red"),
            Ok(ConsoleCommand::Led(Some(LedOverride::Red)))
        );
        assert_eq!(
            parse_console("LED OFF"),
            Ok(ConsoleCommand::Led(Some(LedOverride::Dark)))
        );
        assert_eq!(parse_console("LED AUTO"), Ok(ConsoleCommand::Led(None)));
        assert!(parse_console("LED").is_err());
        assert!(parse_console("LED GREEN").is_err());
        assert!(parse_console("LED BLUE extra").is_err());
    }

    #[test]
    fn setpoint_values_are_validated() {
        assert_eq!(
            parse_console("SET 0.1 -0.2"),
            Ok(ConsoleCommand::Set {
                throttle: 0.1,
                steer: -0.2
            })
        );
        assert!(parse_console("SET nan 0.0").is_err());
        assert!(parse_console("SET 0.1").is_err());
        assert!(parse_console("SET 0.1 0.2 extra").is_err());
    }

    #[test]
    fn motor_test_commands_parse() {
        assert_eq!(
            parse_console("MOTOR 0.5 -0.25"),
            Ok(ConsoleCommand::Motor {
                throttle: 0.5,
                steer: -0.25
            })
        );
        assert_eq!(parse_console("motor off"), Ok(ConsoleCommand::MotorOff));
        assert!(parse_console("MOTOR").is_err());
        assert!(parse_console("MOTOR 0.5").is_err());
        assert!(parse_console("MOTOR 0.5 0.2 extra").is_err());
        assert!(parse_console("MOTOR inf 0.0").is_err());
        assert!(parse_console("MOTOR OFF 0.0").is_err());
    }

    #[test]
    fn tune_commands_parse() {
        assert_eq!(
            parse_console("TUNE 0.010 0.0014 0.014 0.0586 0.0128 0.0007"),
            Ok(ConsoleCommand::Tune {
                tilt_kp: 0.010,
                tilt_ki: 0.0014,
                tilt_kd: 0.014,
                speed_kp: 0.0586,
                speed_ki: 0.0128,
                speed_kd: 0.0007,
            })
        );
        assert_eq!(parse_console("tune off"), Ok(ConsoleCommand::TuneOff));
        assert!(parse_console("TUNE").is_err());
        assert!(parse_console("TUNE 0.01 0.0014 0.014 0.0586 0.0128").is_err());
        assert!(parse_console("TUNE 0.01 0.0014 0.014 0.0586 0.0128 0.0007 x").is_err());
        assert!(parse_console("TUNE 1.5 0.0014 0.014 0.0586 0.0128 0.0007").is_err());
        assert!(parse_console("TUNE nan 0.0014 0.014 0.0586 0.0128 0.0007").is_err());
        assert!(parse_console("TUNE OFF 0.1").is_err());
    }

    #[test]
    fn malformed_lines_are_rejected() {
        assert!(parse_console("").is_err());
        assert!(parse_console("REBOOT").is_err());
        assert!(parse_console("TELEM MAYBE").is_err());
        assert!(parse_console("PING extra").is_err());
    }
}
