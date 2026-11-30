//! Pure framing and reply parsing for the USB debug line protocol.
//!
//! Transport lives in `main.rs`; everything here is host-tested without a port.

use crate::telemetry::TelemetrySample;

/// Console lines are bounded on both sides; see `docs/protocol.md`.
pub const MAX_LINE: usize = 128;

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum LineEvent {
    None,
    Line(String),
    Overflow,
}

/// Accumulates arbitrary byte chunks into newline-terminated lines.
#[derive(Debug, Default)]
pub struct LineBuffer {
    bytes: Vec<u8>,
}

impl LineBuffer {
    pub fn new() -> Self {
        Self {
            bytes: Vec::with_capacity(MAX_LINE),
        }
    }

    /// Feeds one byte. CR and LF both terminate a line; the pair is treated as
    /// a single terminator because the second byte sees an empty buffer.
    pub fn push(&mut self, byte: u8) -> LineEvent {
        if byte == b'\n' || byte == b'\r' {
            if self.bytes.is_empty() {
                return LineEvent::None;
            }
            let line = String::from_utf8_lossy(&self.bytes).into_owned();
            self.bytes.clear();
            return LineEvent::Line(line);
        }
        if self.bytes.len() == MAX_LINE {
            self.bytes.clear();
            return LineEvent::Overflow;
        }
        self.bytes.push(byte);
        LineEvent::None
    }
}

#[derive(Clone, Debug, PartialEq)]
pub enum Reply<'a> {
    Pong,
    Ok,
    Status(&'a str),
    Telemetry(TelemetrySample),
    Rejected(&'a str),
    Error(&'a str),
    Unknown(&'a str),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TelemetryParseError {
    WrongFieldCount,
    InvalidNumber(usize),
    NonFinite(usize),
}

impl std::fmt::Display for TelemetryParseError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::WrongFieldCount => formatter.write_str("telemetry line needs 7 fields"),
            Self::InvalidNumber(index) => write!(formatter, "field {index} is not a number"),
            Self::NonFinite(index) => write!(formatter, "field {index} is not finite"),
        }
    }
}

impl std::error::Error for TelemetryParseError {}

/// Parses a reply line from the firmware.
pub fn parse_reply(line: &str) -> Reply<'_> {
    let trimmed = line.trim();
    if trimmed == "PONG" {
        return Reply::Pong;
    }
    if trimmed == "OK" {
        return Reply::Ok;
    }
    if let Some(rest) = trimmed.strip_prefix("STATUS ") {
        return Reply::Status(rest);
    }
    if let Some(rest) = trimmed.strip_prefix("STATE ") {
        return Reply::Status(rest);
    }
    if let Some(rest) = trimmed.strip_prefix("TELEM ") {
        return match parse_telemetry_line(rest) {
            Ok(sample) => Reply::Telemetry(sample),
            Err(_) => Reply::Error(rest),
        };
    }
    if let Some(rest) = trimmed.strip_prefix("REJECTED") {
        return Reply::Rejected(rest.trim_start_matches([':', ' ']));
    }
    if let Some(rest) = trimmed.strip_prefix("ERR") {
        return Reply::Error(rest.trim_start_matches([':', ' ']));
    }
    Reply::Unknown(trimmed)
}

/// Parses `TELEM` payload fields in the order fixed in `docs/protocol.md`.
pub fn parse_telemetry_line(text: &str) -> Result<TelemetrySample, TelemetryParseError> {
    let fields: Vec<&str> = text.split_whitespace().collect();
    if fields.len() != 7 {
        return Err(TelemetryParseError::WrongFieldCount);
    }
    let mut numbers = [0.0f32; 7];
    for (index, field) in fields.iter().enumerate() {
        numbers[index] = field
            .parse::<f32>()
            .map_err(|_| TelemetryParseError::InvalidNumber(index))?;
        if !numbers[index].is_finite() {
            return Err(TelemetryParseError::NonFinite(index));
        }
    }
    Ok(TelemetrySample {
        timestamp_us: numbers[0] as u32,
        state_tag: numbers[1] as u8,
        roll_rad: numbers[2],
        pitch_rad: numbers[3],
        speed_rpm: numbers[4],
        voltage_v: numbers[5],
        fault_count: numbers[6] as u32,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lines_survive_chunk_boundaries() {
        let mut buffer = LineBuffer::new();
        assert_eq!(buffer.push(b'P'), LineEvent::None);
        assert_eq!(buffer.push(b'I'), LineEvent::None);
        assert_eq!(buffer.push(b'N'), LineEvent::None);
        assert_eq!(buffer.push(b'G'), LineEvent::None);
        assert_eq!(buffer.push(b'\r'), LineEvent::Line("PING".into()));
        assert_eq!(buffer.push(b'\n'), LineEvent::None);
    }

    #[test]
    fn overlong_lines_are_dropped_without_corrupting_the_next_one() {
        let mut buffer = LineBuffer::new();
        for _ in 0..MAX_LINE {
            assert_eq!(buffer.push(b'X'), LineEvent::None);
        }
        assert_eq!(buffer.push(b'Y'), LineEvent::Overflow);
        assert_eq!(buffer.push(b'\n'), LineEvent::None);
        assert_eq!(buffer.push(b'P'), LineEvent::None);
        assert_eq!(buffer.push(b'\n'), LineEvent::Line("P".into()));
    }

    #[test]
    fn classifies_firmware_replies() {
        assert_eq!(parse_reply("PONG\n"), Reply::Pong);
        assert_eq!(parse_reply("OK"), Reply::Ok);
        assert_eq!(
            parse_reply("STATE IDLE FAULTS 0"),
            Reply::Status("IDLE FAULTS 0")
        );
        assert_eq!(
            parse_reply("REJECTED: no operator flag"),
            Reply::Rejected("no operator flag")
        );
        assert_eq!(parse_reply("ERR bad"), Reply::Error("bad"));
        assert_eq!(parse_reply("garbage"), Reply::Unknown("garbage"));
    }

    #[test]
    fn parses_telemetry_line_into_a_sample() {
        let line = "TELEM 1234 3 0.1 -0.2 12.5 36.4 2";
        let sample = parse_telemetry_line(line.trim_start_matches("TELEM ")).unwrap();
        assert_eq!(sample.timestamp_us, 1234);
        assert_eq!(sample.state_tag, 3);
        assert_eq!(sample.roll_rad, 0.1);
        assert_eq!(sample.pitch_rad, -0.2);
        assert_eq!(sample.speed_rpm, 12.5);
        assert_eq!(sample.voltage_v, 36.4);
        assert_eq!(sample.fault_count, 2);
        assert!(matches!(parse_reply(line), Reply::Telemetry(_)));
    }

    #[test]
    fn rejects_malformed_telemetry() {
        assert_eq!(
            parse_telemetry_line("1 2 3"),
            Err(TelemetryParseError::WrongFieldCount)
        );
        assert!(matches!(
            parse_telemetry_line("1 2 3 4 5 x 7"),
            Err(TelemetryParseError::InvalidNumber(5))
        ));
        assert!(matches!(
            parse_telemetry_line("1 2 3 4 5 NaN 7"),
            Err(TelemetryParseError::NonFinite(5))
        ));
    }
}
