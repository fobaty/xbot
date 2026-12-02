//! Typed view of every Pico-side value exposed by the debug console.
//!
//! Parsing and state updates are pure so the full inspection model is
//! host-tested without a port. Nothing here can command the robot.

use std::fmt::Write as _;
use std::io::{self, Write};

use crate::telemetry::TelemetrySample;

/// Maximum retained log lines. Older entries are dropped first.
pub const LOG_CAPACITY: usize = 512;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CoreTelemetry {
    pub state_tag: u8,
    pub fault_count: u32,
    pub imu_age_ms: u32,
    pub link_age_ms: u32,
    pub bridge_bytes: u32,
    pub arm_attempts: u32,
    pub operator: bool,
    pub has_setpoint: bool,
    pub throttle: f32,
    pub steer: f32,
    pub setpoint_age_ms: u32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ImuTelemetry {
    pub roll_rad: f32,
    pub pitch_rad: f32,
    pub heading_rad: f32,
    pub gyro_x_rad_s: f32,
    pub gyro_y_rad_s: f32,
    pub gyro_z_rad_s: f32,
    pub temp_c: f32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MbTelemetry {
    pub cmd1: i16,
    pub cmd2: i16,
    pub speed_r_rpm: i16,
    pub speed_l_rpm: i16,
    pub pos_r: i32,
    pub pos_l: i32,
    pub current_r_centi_a: i16,
    pub current_l_centi_a: i16,
    pub battery_v: f32,
    /// Board temperature in degrees Celsius. The wire carries tenths of a
    /// degree; conversion happens once, at ingestion.
    pub board_temp_c: f32,
    pub status_code: u8,
    pub charging: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TelemetrySection {
    Core,
    Imu,
    Mb,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SectionData {
    Core(CoreTelemetry),
    Imu(ImuTelemetry),
    Mb(MbTelemetry),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ModelError {
    NotASection,
    WrongFieldCount,
    InvalidNumber(usize),
    NonFinite(usize),
    InvalidFlag(usize),
}

impl TelemetrySection {
    /// Section name used on the wire, uppercase.
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Core => "CORE",
            Self::Imu => "IMU",
            Self::Mb => "MB",
        }
    }

    pub fn parse_name(name: &str) -> Option<Self> {
        if name.eq_ignore_ascii_case("CORE") {
            Some(Self::Core)
        } else if name.eq_ignore_ascii_case("IMU") {
            Some(Self::Imu)
        } else if name.eq_ignore_ascii_case("MB") {
            Some(Self::Mb)
        } else {
            None
        }
    }
}

fn fields(line: &str) -> Vec<&str> {
    line.split_whitespace().collect()
}

fn float_at(parts: &[&str], index: usize) -> Result<f32, ModelError> {
    let value = parts
        .get(index)
        .ok_or(ModelError::WrongFieldCount)?
        .parse::<f32>()
        .map_err(|_| ModelError::InvalidNumber(index))?;
    if !value.is_finite() {
        return Err(ModelError::NonFinite(index));
    }
    Ok(value)
}

fn uint_at<T>(parts: &[&str], index: usize) -> Result<T, ModelError>
where
    T: std::str::FromStr,
{
    parts
        .get(index)
        .ok_or(ModelError::WrongFieldCount)?
        .parse::<T>()
        .map_err(|_| ModelError::InvalidNumber(index))
}

fn flag_at(parts: &[&str], index: usize) -> Result<bool, ModelError> {
    match parts.get(index).copied() {
        Some("0") => Ok(false),
        Some("1") => Ok(true),
        _ => Err(ModelError::InvalidFlag(index)),
    }
}

/// Parses a `CORE|IMU|MB …` section body (the `TELEM ` prefix is removed by
/// the caller). The legacy seven-field line is deliberately not accepted here.
pub fn parse_section_line(line: &str) -> Result<SectionData, ModelError> {
    let parts = fields(line);
    let section = match parts.first().copied() {
        Some(name) => TelemetrySection::parse_name(name).ok_or(ModelError::NotASection)?,
        None => return Err(ModelError::NotASection),
    };
    let values = &parts[1..];
    match section {
        TelemetrySection::Core => {
            if values.len() != 11 {
                return Err(ModelError::WrongFieldCount);
            }
            Ok(SectionData::Core(CoreTelemetry {
                state_tag: uint_at(values, 0)?,
                fault_count: uint_at(values, 1)?,
                imu_age_ms: uint_at(values, 2)?,
                link_age_ms: uint_at(values, 3)?,
                bridge_bytes: uint_at(values, 4)?,
                arm_attempts: uint_at(values, 5)?,
                operator: flag_at(values, 6)?,
                has_setpoint: flag_at(values, 7)?,
                throttle: float_at(values, 8)?,
                steer: float_at(values, 9)?,
                setpoint_age_ms: uint_at(values, 10)?,
            }))
        }
        TelemetrySection::Imu => {
            if values.len() != 7 {
                return Err(ModelError::WrongFieldCount);
            }
            Ok(SectionData::Imu(ImuTelemetry {
                roll_rad: float_at(values, 0)?,
                pitch_rad: float_at(values, 1)?,
                heading_rad: float_at(values, 2)?,
                gyro_x_rad_s: float_at(values, 3)?,
                gyro_y_rad_s: float_at(values, 4)?,
                gyro_z_rad_s: float_at(values, 5)?,
                temp_c: float_at(values, 6)?,
            }))
        }
        TelemetrySection::Mb => {
            if values.len() != 12 {
                return Err(ModelError::WrongFieldCount);
            }
            Ok(SectionData::Mb(MbTelemetry {
                cmd1: uint_at(values, 0)?,
                cmd2: uint_at(values, 1)?,
                speed_r_rpm: uint_at(values, 2)?,
                speed_l_rpm: uint_at(values, 3)?,
                pos_r: uint_at(values, 4)?,
                pos_l: uint_at(values, 5)?,
                current_r_centi_a: uint_at(values, 6)?,
                current_l_centi_a: uint_at(values, 7)?,
                battery_v: float_at(values, 8)?,
                board_temp_c: f32::from(uint_at::<i16>(values, 9)?) / 10.0,
                status_code: uint_at(values, 10)?,
                charging: flag_at(values, 11)?,
            }))
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct LogEntry {
    pub seq: u32,
    pub level: char,
    pub message: String,
}

/// Parses `LOG <seq> <level> <message…>`. An empty message is allowed.
pub fn parse_log_line(line: &str) -> Result<LogEntry, ModelError> {
    let mut parts = line.splitn(4, ' ');
    let verb = parts.next().ok_or(ModelError::NotASection)?;
    if !verb.eq_ignore_ascii_case("LOG") {
        return Err(ModelError::NotASection);
    }
    let seq = parts
        .next()
        .ok_or(ModelError::WrongFieldCount)?
        .parse::<u32>()
        .map_err(|_| ModelError::InvalidNumber(0))?;
    let level = parts
        .next()
        .ok_or(ModelError::WrongFieldCount)?
        .chars()
        .next()
        .filter(|character| matches!(character, 'E' | 'W' | 'I' | 'D'))
        .ok_or(ModelError::InvalidFlag(1))?;
    Ok(LogEntry {
        seq,
        level,
        message: parts.next().unwrap_or_default().trim().to_owned(),
    })
}

/// Latest known value of every console-visible domain.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ConsoleState {
    pub core: Option<CoreTelemetry>,
    pub imu: Option<ImuTelemetry>,
    pub mb: Option<MbTelemetry>,
    pub legacy: Option<TelemetrySample>,
    logs: Vec<LogEntry>,
    last_log_seq: u32,
}

impl ConsoleState {
    pub fn new() -> Self {
        Self::default()
    }

    /// Stores the latest value of one structured section.
    pub fn apply_section(&mut self, data: SectionData) {
        match data {
            SectionData::Core(value) => self.core = Some(value),
            SectionData::Imu(value) => self.imu = Some(value),
            SectionData::Mb(value) => self.mb = Some(value),
        }
    }

    /// Stores the latest compact telemetry sample.
    pub fn apply_legacy(&mut self, sample: TelemetrySample) {
        self.legacy = Some(sample);
    }

    /// Keeps a firmware log entry, dropping replayed sequence numbers.
    pub fn push_log(&mut self, entry: LogEntry) {
        if entry.seq > self.last_log_seq {
            self.last_log_seq = entry.seq;
            if self.logs.len() == LOG_CAPACITY {
                self.logs.remove(0);
            }
            self.logs.push(entry);
        }
    }

    /// Returns true when the line was recognized and stored.
    pub fn apply_line(&mut self, line: &str) -> bool {
        let line = line.trim();
        let section = line.strip_prefix("TELEM ").unwrap_or(line);
        if let Ok(data) = parse_section_line(section) {
            self.apply_section(data);
            return true;
        }
        if let Some(payload) = line.strip_prefix("TELEM ") {
            if let Some(sample) = crate::protocol::parse_compact(payload) {
                self.apply_legacy(sample);
                return true;
            }
        }
        if let Ok(entry) = parse_log_line(line) {
            self.push_log(entry);
            return true;
        }
        false
    }

    pub fn logs(&self) -> &[LogEntry] {
        &self.logs
    }

    /// True when at least one telemetry domain has a value.
    pub fn has_telemetry(&self) -> bool {
        self.core.is_some() || self.imu.is_some() || self.mb.is_some() || self.legacy.is_some()
    }

    /// Human-readable snapshot of every populated domain.
    pub fn render_text(&self) -> String {
        let mut out = String::new();
        match &self.core {
            Some(core) => {
                let _ = writeln!(
                    out,
                    "CORE state={} faults={} imu_age_ms={} link_age_ms={} bridge_bytes={} arm_attempts={} operator={} setpoint={} throttle={:.3} steer={:.3} setpoint_age_ms={}",
                    core.state_tag,
                    core.fault_count,
                    core.imu_age_ms,
                    core.link_age_ms,
                    core.bridge_bytes,
                    core.arm_attempts,
                    core.operator as u8,
                    core.has_setpoint as u8,
                    core.throttle,
                    core.steer,
                    core.setpoint_age_ms,
                );
            }
            None => {
                let _ = writeln!(out, "CORE unavailable");
            }
        }
        match &self.imu {
            Some(imu) => {
                let _ = writeln!(
                    out,
                    "IMU roll={:.4} pitch={:.4} heading={:.4} gyro=({:.3},{:.3},{:.3}) temp={:.1}",
                    imu.roll_rad,
                    imu.pitch_rad,
                    imu.heading_rad,
                    imu.gyro_x_rad_s,
                    imu.gyro_y_rad_s,
                    imu.gyro_z_rad_s,
                    imu.temp_c,
                );
            }
            None => {
                let _ = writeln!(out, "IMU unavailable");
            }
        }
        match &self.mb {
            Some(mb) => {
                let _ = writeln!(
                    out,
                    "MB cmd=({},{}) rpm=({},{}) pos=({},{}) current=({},{}) batt={:.2}V temp={:.1}C status={} charging={}",
                    mb.cmd1,
                    mb.cmd2,
                    mb.speed_r_rpm,
                    mb.speed_l_rpm,
                    mb.pos_r,
                    mb.pos_l,
                    mb.current_r_centi_a,
                    mb.current_l_centi_a,
                    mb.battery_v,
                    mb.board_temp_c,
                    mb.status_code,
                    mb.charging as u8,
                );
            }
            None => {
                let _ = writeln!(out, "MB unavailable");
            }
        }
        let _ = writeln!(
            out,
            "LOG entries={} last_seq={}",
            self.logs.len(),
            self.last_log_seq
        );
        out
    }

    /// Machine-readable snapshot. No third-party dependency is needed.
    pub fn write_json<W: Write>(&self, mut writer: W) -> io::Result<()> {
        let mut out = String::new();
        let _ = writeln!(out, "{{");
        push_core_json(&mut out, self.core.as_ref());
        push_imu_json(&mut out, self.imu.as_ref());
        push_mb_json(&mut out, self.mb.as_ref());
        let _ = writeln!(out, "  \"logs\": [");
        for (index, entry) in self.logs.iter().enumerate() {
            let comma = if index + 1 == self.logs.len() {
                ""
            } else {
                ","
            };
            let _ = writeln!(
                out,
                "    {{\"seq\":{},\"level\":\"{}\",\"message\":\"{}\"}}{}",
                entry.seq,
                entry.level,
                escape_json(&entry.message),
                comma,
            );
        }
        let _ = writeln!(out, "  ]");
        let _ = writeln!(out, "}}");
        writer.write_all(out.as_bytes())
    }
}

fn push_core_json(out: &mut String, value: Option<&CoreTelemetry>) {
    match value {
        Some(core) => {
            let _ = writeln!(
                out,
                "  \"core\": {{\"state_tag\":{},\"fault_count\":{},\"imu_age_ms\":{},\"link_age_ms\":{},\"bridge_bytes\":{},\"arm_attempts\":{},\"operator\":{},\"has_setpoint\":{},\"throttle\":{},\"steer\":{},\"setpoint_age_ms\":{}}},",
                core.state_tag,
                core.fault_count,
                core.imu_age_ms,
                core.link_age_ms,
                core.bridge_bytes,
                core.arm_attempts,
                core.operator as u8,
                core.has_setpoint as u8,
                core.throttle,
                core.steer,
                core.setpoint_age_ms,
            );
        }
        None => {
            let _ = writeln!(out, "  \"core\": null,");
        }
    }
}

fn push_imu_json(out: &mut String, value: Option<&ImuTelemetry>) {
    match value {
        Some(imu) => {
            let _ = writeln!(
                out,
                "  \"imu\": {{\"roll_rad\":{},\"pitch_rad\":{},\"heading_rad\":{},\"gyro_x_rad_s\":{},\"gyro_y_rad_s\":{},\"gyro_z_rad_s\":{},\"temp_c\":{}}},",
                imu.roll_rad,
                imu.pitch_rad,
                imu.heading_rad,
                imu.gyro_x_rad_s,
                imu.gyro_y_rad_s,
                imu.gyro_z_rad_s,
                imu.temp_c,
            );
        }
        None => {
            let _ = writeln!(out, "  \"imu\": null,");
        }
    }
}

fn push_mb_json(out: &mut String, value: Option<&MbTelemetry>) {
    match value {
        Some(mb) => {
            let _ = writeln!(
                out,
                "  \"mb\": {{\"cmd1\":{},\"cmd2\":{},\"speed_r_rpm\":{},\"speed_l_rpm\":{},\"pos_r\":{},\"pos_l\":{},\"current_r_centi_a\":{},\"current_l_centi_a\":{},\"battery_v\":{},\"board_temp_c\":{},\"status_code\":{},\"charging\":{}}},",
                mb.cmd1,
                mb.cmd2,
                mb.speed_r_rpm,
                mb.speed_l_rpm,
                mb.pos_r,
                mb.pos_l,
                mb.current_r_centi_a,
                mb.current_l_centi_a,
                mb.battery_v,
                mb.board_temp_c,
                mb.status_code,
                mb.charging as u8,
            );
        }
        None => {
            let _ = writeln!(out, "  \"mb\": null,");
        }
    }
}

fn escape_json(text: &str) -> String {
    let mut escaped = String::with_capacity(text.len());
    for character in text.chars() {
        match character {
            '\\' => escaped.push_str("\\\\"),
            '"' => escaped.push_str("\\\""),
            '\n' => escaped.push_str("\\n"),
            '\r' => escaped.push_str("\\r"),
            other if other.is_control() => {
                let _ = write!(escaped, "\\u{:04x}", other as u32);
            }
            other => escaped.push(other),
        }
    }
    escaped
}

#[cfg(test)]
mod tests {
    use std::io::Cursor;

    use super::*;

    #[test]
    fn parses_core_section() {
        let data = parse_section_line("CORE 3 2 12 5 7 1 1 1 0.25 -0.5 4").unwrap();
        let SectionData::Core(core) = data else {
            panic!("expected CORE");
        };
        assert_eq!(core.state_tag, 3);
        assert_eq!(core.fault_count, 2);
        assert_eq!(core.imu_age_ms, 12);
        assert_eq!(core.bridge_bytes, 7);
        assert_eq!(core.arm_attempts, 1);
        assert!(core.operator);
        assert!(core.has_setpoint);
        assert_eq!(core.throttle, 0.25);
        assert_eq!(core.steer, -0.5);
        assert_eq!(core.setpoint_age_ms, 4);
    }

    #[test]
    fn parses_imu_and_mb_sections() {
        let SectionData::Imu(imu) =
            parse_section_line("IMU 0.1 -0.2 0.3 0.01 -0.02 0.03 31.5").unwrap()
        else {
            panic!("expected IMU");
        };
        assert_eq!(imu.roll_rad, 0.1);
        assert_eq!(imu.temp_c, 31.5);
        let SectionData::Mb(mb) =
            parse_section_line("MB 10 -10 12 -12 100 -100 250 -250 36.4 300 0 1").unwrap()
        else {
            panic!("expected MB");
        };
        assert_eq!(mb.pos_r, 100);
        assert_eq!(mb.current_l_centi_a, -250);
        assert_eq!(mb.battery_v, 36.4);
        assert_eq!(mb.board_temp_c, 30.0);
        assert!(mb.charging);
    }

    #[test]
    fn rejects_malformed_sections() {
        assert_eq!(
            parse_section_line("TELEM 1 2 3"),
            Err(ModelError::NotASection)
        );
        assert_eq!(
            parse_section_line("CORE 1 2"),
            Err(ModelError::WrongFieldCount)
        );
        assert!(matches!(
            parse_section_line("CORE 1 2 3 4 5 6 2 1 0 0 7"),
            Err(ModelError::InvalidFlag(6))
        ));
        assert!(matches!(
            parse_section_line("IMU NaN 0 0 0 0 0 0"),
            Err(ModelError::NonFinite(0))
        ));
    }

    #[test]
    fn parses_log_lines() {
        let entry = parse_log_line("LOG 7 I console connected").unwrap();
        assert_eq!(entry.seq, 7);
        assert_eq!(entry.level, 'I');
        assert_eq!(entry.message, "console connected");
        assert!(parse_log_line("LOG 8 X bad").is_err());
        assert!(parse_log_line("STATUS").is_err());
    }

    #[test]
    fn state_keeps_latest_sections_and_drops_replayed_logs() {
        let mut state = ConsoleState::new();
        assert!(state.apply_line("CORE 2 0 3 4 0 0 0 0 0 0 0"));
        assert!(state.apply_line("IMU 0.1 -0.2 0.3 0 0 0 30.0"));
        assert!(state.apply_line("LOG 1 I boot"));
        assert!(state.apply_line("LOG 2 W fusion not settled"));
        assert!(state.apply_line("LOG 2 W fusion not settled"));
        assert_eq!(state.logs().len(), 2);
        assert!(state.core.is_some());
        assert!(state.imu.is_some());
        assert!(state.mb.is_none());
        assert!(!state.apply_line("PONG"));
    }

    #[test]
    fn accepts_telemetry_prefixed_lines() {
        let mut state = ConsoleState::new();
        assert!(state.apply_line("TELEM CORE 2 0 3 4 0 0 0 0 0 0 0"));
        assert!(state.apply_line("TELEM IMU 0.1 -0.2 0.3 0 0 0 30.0"));
        assert!(state.apply_line("TELEM 1234 2 0.1 -0.2 12.5 36.4 0"));
        assert_eq!(state.core.map(|core| core.state_tag), Some(2));
        assert_eq!(state.imu.map(|imu| imu.temp_c), Some(30.0));
        assert_eq!(state.legacy.map(|sample| sample.timestamp_us), Some(1234));
        assert!(state.has_telemetry());
    }

    #[test]
    fn snapshot_renders_and_serializes() {
        let mut state = ConsoleState::new();
        state.apply_line("CORE 2 0 3 4 0 0 0 0 0 0 0");
        state.apply_line("LOG 1 E arm rejected \"bad\"");
        let text = state.render_text();
        assert!(text.contains("CORE state=2"));
        assert!(text.contains("IMU unavailable"));
        let mut output = Cursor::new(Vec::new());
        state.write_json(&mut output).unwrap();
        let json = String::from_utf8(output.into_inner()).unwrap();
        assert!(json.contains("\"state_tag\":2"));
        assert!(json.contains("arm rejected \\\"bad\\\""));
    }
}
