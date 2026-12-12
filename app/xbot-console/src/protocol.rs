//! Line protocol of the Pico 2 W USB console.
//!
//! Every wire byte is owned by `docs/protocol.md`. The firmware emits one ASCII
//! line per message:
//!
//! * `TELEM <7 fields>` compact telemetry
//! * `TELEM CORE|IMU|MB <fields>` structured telemetry sections
//! * `LOG <seq> <level> <message>` deferred log ring entry
//! * `PONG`, `OK`, `REJECTED[: reason]`, `ERR`
//! * `STATE <name> FAULTS <n> IMU_MS <n> LINK_MS <n> BRIDGE_BYTES <n>`
//!
//! Parsing is pure so the whole protocol is host-tested without a port. A
//! malformed value in a known field rejects that line instead of showing a
//! half-parsed state; unknown fields are ignored so newer firmware still works.

use crate::model::{
    parse_log_line, parse_section_line, CoreTelemetry, ImuTelemetry, LogEntry, MbTelemetry,
    SectionData,
};
use crate::telemetry::TelemetrySample;

/// Longest accepted line before the reader resynchronises. The firmware caps a
/// line at 128 characters; the host keeps a wider bound so a long log message
/// is still displayed.
pub const MAX_LINE: usize = 1024;

/// Result of feeding one byte into [`LineBuffer`].
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum LineEvent {
    /// The byte did not complete a line.
    None,
    /// A complete line, without the terminator.
    Line(String),
    /// The line exceeded [`MAX_LINE`] and was discarded.
    Overflow,
}

/// Accumulates arbitrary byte chunks into newline-terminated lines.
///
/// CR and LF both terminate a line; the second byte of a CRLF pair sees an
/// empty buffer and produces no event.
#[derive(Debug, Default)]
pub struct LineBuffer {
    bytes: Vec<u8>,
}

impl LineBuffer {
    pub fn new() -> Self {
        Self {
            bytes: Vec::with_capacity(128),
        }
    }

    /// Feeds one byte and reports whether it completed a line.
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

/// `STATUS` reply. Missing counters stay `None` so an older firmware still
/// parses; the current firmware always sends all of them.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Status {
    /// State name as sent by the firmware, for example `BALANCE`.
    pub state_name: String,
    /// Total recorded faults.
    pub faults: Option<u32>,
    /// Age of the last IMU sample, milliseconds.
    pub imu_age_ms: Option<u32>,
    /// Age of the last mainboard feedback frame, milliseconds.
    pub link_age_ms: Option<u32>,
    /// Reserved bridge-byte counter; the firmware always reports zero.
    pub bridge_bytes: Option<u32>,
}

/// A classified protocol line.
#[derive(Clone, Debug, PartialEq)]
pub enum Message {
    /// Compact `TELEM <7 fields>` sample.
    Compact(TelemetrySample),
    /// Structured `TELEM CORE` section.
    Core(CoreTelemetry),
    /// Structured `TELEM IMU` section.
    Imu(ImuTelemetry),
    /// Structured `TELEM MB` section.
    Mb(MbTelemetry),
    /// `STATE ...` reply to `STATUS`.
    Status(Status),
    /// Deferred firmware log entry.
    Log(LogEntry),
    /// Reply to `PING`.
    Pong,
    /// Accepted command.
    Ok(String),
    /// Refused command, including an `ARM` attempt.
    Rejected(String),
    /// Malformed command.
    Err(String),
    /// Firmware banner.
    Banner(String),
    /// Line that does not match the protocol.
    Garbage(String),
}

/// Classifies one complete line. Blank lines return `None`.
pub fn classify(line: &str) -> Option<Message> {
    let line = line.trim();
    if line.is_empty() {
        return None;
    }

    if let Some(rest) = line.strip_prefix("TELEM ") {
        if rest.starts_with("CORE ") || rest.starts_with("IMU ") || rest.starts_with("MB ") {
            return match parse_section_line(rest) {
                Ok(SectionData::Core(value)) => Some(Message::Core(value)),
                Ok(SectionData::Imu(value)) => Some(Message::Imu(value)),
                Ok(SectionData::Mb(value)) => Some(Message::Mb(value)),
                Err(_) => Some(Message::Garbage(line.to_owned())),
            };
        }
        return match parse_compact(rest) {
            Some(sample) => Some(Message::Compact(sample)),
            None => Some(Message::Garbage(line.to_owned())),
        };
    }

    if line.starts_with("STATE ") {
        return match parse_status(line) {
            Some(status) => Some(Message::Status(status)),
            None => Some(Message::Garbage(line.to_owned())),
        };
    }

    if line.starts_with("LOG ") {
        return match parse_log_line(line) {
            Ok(entry) => Some(Message::Log(entry)),
            Err(_) => Some(Message::Garbage(line.to_owned())),
        };
    }

    if line == "PONG" {
        return Some(Message::Pong);
    }
    if line == "OK" || line.starts_with("OK ") {
        return Some(Message::Ok(line.to_owned()));
    }
    if line == "REJECTED" || line.starts_with("REJECTED") {
        return Some(Message::Rejected(line.to_owned()));
    }
    if line == "ERR" || line.starts_with("ERR ") {
        return Some(Message::Err(line.to_owned()));
    }
    if line.starts_with("XBOT") {
        return Some(Message::Banner(line.to_owned()));
    }
    Some(Message::Garbage(line.to_owned()))
}

/// Parses the compact `TELEM` payload (seven positional fields).
///
/// The first field is the firmware millisecond timestamp, not a Unix time. All
/// values are validated; a non-finite number rejects the line.
pub fn parse_compact(text: &str) -> Option<TelemetrySample> {
    let fields: Vec<&str> = text.split_whitespace().collect();
    if fields.len() != 7 {
        return None;
    }
    let mut numbers = [0.0f32; 7];
    for (index, field) in fields.iter().enumerate() {
        let value = field.parse::<f32>().ok()?;
        if !value.is_finite() {
            return None;
        }
        numbers[index] = value;
    }
    Some(TelemetrySample {
        timestamp_us: numbers[0] as u32,
        state_tag: numbers[1] as u8,
        roll_rad: numbers[2],
        pitch_rad: numbers[3],
        speed_rpm: numbers[4],
        voltage_v: numbers[5],
        fault_count: numbers[6] as u32,
    })
}

/// Parses `STATE <name> FAULTS <n> IMU_MS <n> LINK_MS <n> BRIDGE_BYTES <n>`.
///
/// The state name is free-form ASCII; the counters are looked up by keyword so
/// their order is not part of the parser contract.
pub fn parse_status(line: &str) -> Option<Status> {
    let mut words = line.split_whitespace();
    if words.next() != Some("STATE") {
        return None;
    }
    let state_name = words.next()?.to_owned();
    let mut status = Status {
        state_name,
        ..Status::default()
    };
    while let Some(key) = words.next() {
        let value = words.next()?;
        match key {
            "FAULTS" => status.faults = Some(value.parse().ok()?),
            "IMU_MS" => status.imu_age_ms = Some(value.parse().ok()?),
            "LINK_MS" => status.link_age_ms = Some(value.parse().ok()?),
            "BRIDGE_BYTES" => status.bridge_bytes = Some(value.parse().ok()?),
            // Unknown keyword/value pairs are skipped without rejecting the
            // reply, so a newer firmware can extend the line.
            _ => {}
        }
    }
    // A reply with only a state name is still useful.
    Some(status)
}

/// Removes the optional `REJECTED:`/`ERR:` prefix from a reply body.
pub fn reply_detail(text: &str) -> &str {
    let rest = text
        .strip_prefix("REJECTED")
        .or_else(|| text.strip_prefix("ERR"))
        .unwrap_or(text);
    rest.trim_start_matches([':', ' '])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn line_buffer_handles_split_chunks_and_delimiters() {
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
    fn classifies_compact_telemetry() {
        let message = classify("TELEM 1234 3 0.1 -0.2 12.5 36.4 2").expect("line");
        let Message::Compact(sample) = message else {
            panic!("expected compact telemetry");
        };
        assert_eq!(sample.timestamp_us, 1234);
        assert_eq!(sample.state_tag, 3);
        assert_eq!(sample.voltage_v, 36.4);
        assert_eq!(sample.fault_count, 2);
    }

    #[test]
    fn classifies_every_structured_section() {
        let core = classify("TELEM CORE 3 2 12 5 7 1 1 1 0.25 -0.5 4").expect("line");
        assert!(matches!(core, Message::Core(_)));
        let imu = classify("TELEM IMU 0.1 -0.2 0.3 0.01 -0.02 0.03 31.5").expect("line");
        assert!(matches!(imu, Message::Imu(_)));
        let mb = classify("TELEM MB 10 -10 12 -12 100 -100 250 -250 36.4 30 0 1").expect("line");
        assert!(matches!(mb, Message::Mb(_)));
    }

    #[test]
    fn classifies_replies_and_logs() {
        assert_eq!(classify("PONG"), Some(Message::Pong));
        assert!(matches!(classify("OK"), Some(Message::Ok(_))));
        assert!(matches!(
            classify("REJECTED: operator consent required"),
            Some(Message::Rejected(_))
        ));
        assert!(matches!(classify("ERR"), Some(Message::Err(_))));
        assert!(matches!(
            classify("XBOT pico console ready"),
            Some(Message::Banner(_))
        ));
        let log = classify("LOG 7 I console connected").expect("line");
        assert!(matches!(log, Message::Log(_)));
    }

    #[test]
    fn parses_status_reply() {
        let message =
            classify("STATE BALANCE FAULTS 3 IMU_MS 12 LINK_MS 5 BRIDGE_BYTES 77").expect("line");
        let Message::Status(status) = message else {
            panic!("expected status");
        };
        assert_eq!(status.state_name, "BALANCE");
        assert_eq!(status.faults, Some(3));
        assert_eq!(status.imu_age_ms, Some(12));
        assert_eq!(status.link_age_ms, Some(5));
        assert_eq!(status.bridge_bytes, Some(77));
    }

    #[test]
    fn status_tolerates_unknown_counters_and_missing_ones() {
        let status = parse_status("STATE IDLE FAULTS 0 FUTURE 9").expect("status");
        assert_eq!(status.state_name, "IDLE");
        assert_eq!(status.faults, Some(0));
        assert_eq!(status.link_age_ms, None);
    }

    #[test]
    fn rejects_malformed_lines() {
        assert!(matches!(
            classify("TELEM CORE 1 2"),
            Some(Message::Garbage(_))
        ));
        assert!(matches!(classify("TELEM 1 2 3"), Some(Message::Garbage(_))));
        assert!(matches!(classify("STATE"), Some(Message::Garbage(_))));
        assert!(matches!(
            classify("not a protocol line"),
            Some(Message::Garbage(_))
        ));
        assert_eq!(classify("   "), None);
    }

    #[test]
    fn reply_detail_strips_the_prefix() {
        assert_eq!(
            reply_detail("REJECTED: operator consent required"),
            "operator consent required"
        );
        assert_eq!(reply_detail("ERR bad"), "bad");
    }
}
