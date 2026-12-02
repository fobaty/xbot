//! Session recording for bench analysis.
//!
//! One recorder produces two CSV files with a shared millisecond clock:
//!
//! * `csv/xbot-telemetry-<unix>.csv` — one row per console update: state,
//!   counters, attitude, gyro, and the mainboard feedback frame.
//! * `csv/xbot-actions-<unix>.csv` — one row per operator-visible event: every
//!   command sent, every reply, connection events, and UI toggles.
//!
//! A continuously appended `logs/xbot-events.log` mirrors the in-window event
//! panel, so post-incident analysis does not depend on remembering to record.

use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::{Path, PathBuf};
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use crate::model::ConsoleState;

/// Repository-root directory for event logs.
///
/// The build-time manifest path keeps captures out of whichever directory the
/// operator started the console from.
pub fn logs_dir() -> PathBuf {
    bench_dir("logs")
}

/// Repository-root directory for telemetry and action CSVs.
pub fn csv_dir() -> PathBuf {
    bench_dir("csv")
}

fn bench_dir(name: &str) -> PathBuf {
    let root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(Path::parent)
        .expect("xbot-console lives two levels below the workspace root");
    let dir = root.join(name);
    if let Err(error) = std::fs::create_dir_all(&dir) {
        eprintln!("cannot create {}: {error}", dir.display());
    }
    dir
}

/// Header row for the telemetry file.
pub const TELEMETRY_HEADER: &str = "t_ms,state,faults,imu_age_ms,link_age_ms,bridge_bytes,arm_attempts,operator,has_setpoint,throttle,steer,setpoint_age_ms,roll_rad,pitch_rad,heading_rad,gyro_x_rad_s,gyro_y_rad_s,gyro_z_rad_s,temp_c,cmd1,cmd2,speed_r_rpm,speed_l_rpm,pos_r,pos_l,current_r_centi_a,current_l_centi_a,battery_v,board_temp_c,status_code,charging";
/// Header row for the actions file.
pub const ACTIONS_HEADER: &str = "t_ms,kind,detail";

/// Opens a new session in `dir` and returns the recorder.
pub fn start(dir: &Path) -> std::io::Result<SessionRecorder> {
    let secs = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|duration| duration.as_secs())
        .unwrap_or(0);
    let telemetry_path = dir.join(format!("xbot-telemetry-{secs}.csv"));
    let actions_path = dir.join(format!("xbot-actions-{secs}.csv"));

    let telemetry = BufWriter::new(File::create(&telemetry_path)?);
    let actions = BufWriter::new(File::create(&actions_path)?);

    let mut recorder = SessionRecorder {
        telemetry,
        actions,
        telemetry_path,
        actions_path,
        telemetry_rows: 0,
        action_rows: 0,
        started: Instant::now(),
    };
    recorder.write_action_raw(0, "session", "recording started");
    Ok(recorder)
}

/// One open recording session (telemetry + actions).
pub struct SessionRecorder {
    telemetry: BufWriter<File>,
    actions: BufWriter<File>,
    telemetry_path: PathBuf,
    actions_path: PathBuf,
    telemetry_rows: u64,
    action_rows: u64,
    started: Instant,
}

impl SessionRecorder {
    /// Path of the telemetry CSV.
    pub fn telemetry_path(&self) -> &Path {
        &self.telemetry_path
    }

    /// Path of the actions CSV.
    pub fn actions_path(&self) -> &Path {
        &self.actions_path
    }

    /// Telemetry rows written so far.
    pub fn telemetry_rows(&self) -> u64 {
        self.telemetry_rows
    }

    /// Action rows written so far.
    pub fn action_rows(&self) -> u64 {
        self.action_rows
    }

    fn elapsed_ms(&self) -> u64 {
        self.started.elapsed().as_millis() as u64
    }

    /// Appends one snapshot; flushes every 100 rows.
    pub fn record_state(&mut self, state: &ConsoleState) -> std::io::Result<()> {
        let t_ms = self.elapsed_ms();
        if self.telemetry_rows == 0 {
            writeln!(self.telemetry, "{TELEMETRY_HEADER}")?;
        }
        writeln!(self.telemetry, "{}", format_state_row(t_ms, state))?;
        self.telemetry_rows += 1;
        if self.telemetry_rows.is_multiple_of(100) {
            self.telemetry.flush()?;
        }
        Ok(())
    }

    /// Appends one action row: `kind` is `tx`, `rx`, `sys` or `ui`; `detail`
    /// is escaped for CSV.
    pub fn record_action(&mut self, kind: &str, detail: &str) {
        let t_ms = self.elapsed_ms();
        self.write_action_raw(t_ms, kind, detail);
    }

    fn write_action_raw(&mut self, t_ms: u64, kind: &str, detail: &str) {
        if self.action_rows == 0 {
            let _ = writeln!(self.actions, "{ACTIONS_HEADER}");
        }
        let _ = writeln!(self.actions, "{t_ms},{kind},{}", csv_escape(detail));
        self.action_rows += 1;
        if self.action_rows.is_multiple_of(100) {
            let _ = self.actions.flush();
        }
    }

    /// Flushes both files and appends the closing action row.
    pub fn flush(&mut self) {
        let _ = self.telemetry.flush();
        let _ = self.actions.flush();
        self.record_action("session", "recording stopped");
        let _ = self.actions.flush();
    }
}

/// A continuously appended, human-readable event log.
pub struct EventLog {
    writer: BufWriter<File>,
    path: PathBuf,
    disabled: bool,
}

impl EventLog {
    /// Opens (appends) `xbot-events.log` inside `dir`; writes a session banner.
    pub fn open(dir: &Path) -> std::io::Result<Self> {
        let path = dir.join("xbot-events.log");
        let mut file = std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(&path)?;
        let now = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|duration| duration.as_millis())
            .unwrap_or(0);
        writeln!(file, "--- session {now} ---")?;
        Ok(Self {
            writer: BufWriter::new(file),
            path,
            disabled: false,
        })
    }

    /// Absolute path of the log file.
    pub fn path(&self) -> &Path {
        &self.path
    }

    /// Appends one line. A write failure disables further writes but never
    /// propagates — the UI must not die because a log file broke.
    pub fn record(&mut self, tag: &str, text: &str) {
        if self.disabled {
            return;
        }
        let now = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|duration| duration.as_millis())
            .unwrap_or(0);
        let line = format_line(now, tag, text);
        if writeln!(self.writer, "{line}")
            .and_then(|()| self.writer.flush())
            .is_err()
        {
            self.disabled = true;
        }
    }
}

/// Formats one event-log line: `unix_ms TAG text`.
pub fn format_line(now_ms: u128, tag: &str, text: &str) -> String {
    format!("{now_ms} {tag} {text}")
}

/// Escapes one CSV cell: quotes when it contains a comma, a quote or a newline.
fn csv_escape(cell: &str) -> String {
    let needs_quotes = cell.contains([',', '"', '\n', '\r']);
    if !needs_quotes {
        return cell.to_owned();
    }
    let mut out = String::with_capacity(cell.len() + 2);
    out.push('"');
    for character in cell.chars() {
        if character == '"' {
            out.push('"');
        }
        out.push(character);
    }
    out.push('"');
    out
}

/// One telemetry CSV row (without the terminating newline).
///
/// Missing sections stay empty so an old log and a new firmware still parse
/// column by column.
pub fn format_state_row(t_ms: u64, state: &ConsoleState) -> String {
    let core = state.core;
    let imu = state.imu;
    let mb = state.mb;

    let core_text = |format: &dyn Fn(&crate::model::CoreTelemetry) -> String| {
        core.map_or_else(String::new, |value| format(&value))
    };
    let imu_text = |format: &dyn Fn(&crate::model::ImuTelemetry) -> String| {
        imu.map_or_else(String::new, |value| format(&value))
    };
    let mb_text = |format: &dyn Fn(&crate::model::MbTelemetry) -> String| {
        mb.map_or_else(String::new, |value| format(&value))
    };

    format!(
        "{t_ms},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}",
        core_text(&|value| value.state_tag.to_string()),
        core_text(&|value| value.fault_count.to_string()),
        core_text(&|value| value.imu_age_ms.to_string()),
        core_text(&|value| value.link_age_ms.to_string()),
        core_text(&|value| value.bridge_bytes.to_string()),
        core_text(&|value| value.arm_attempts.to_string()),
        core_text(&|value| u8::from(value.operator).to_string()),
        core_text(&|value| u8::from(value.has_setpoint).to_string()),
        core_text(&|value| format!("{:.3}", value.throttle)),
        core_text(&|value| format!("{:.3}", value.steer)),
        core_text(&|value| value.setpoint_age_ms.to_string()),
        imu_text(&|value| format!("{:.5}", value.roll_rad)),
        imu_text(&|value| format!("{:.5}", value.pitch_rad)),
        imu_text(&|value| format!("{:.5}", value.heading_rad)),
        imu_text(&|value| format!("{:.5}", value.gyro_x_rad_s)),
        imu_text(&|value| format!("{:.5}", value.gyro_y_rad_s)),
        imu_text(&|value| format!("{:.5}", value.gyro_z_rad_s)),
        imu_text(&|value| format!("{:.1}", value.temp_c)),
        mb_text(&|value| value.cmd1.to_string()),
        mb_text(&|value| value.cmd2.to_string()),
        mb_text(&|value| value.speed_r_rpm.to_string()),
        mb_text(&|value| value.speed_l_rpm.to_string()),
        mb_text(&|value| value.pos_r.to_string()),
        mb_text(&|value| value.pos_l.to_string()),
        mb_text(&|value| value.current_r_centi_a.to_string()),
        mb_text(&|value| value.current_l_centi_a.to_string()),
        mb_text(&|value| format!("{:.2}", value.battery_v)),
        mb_text(&|value| format!("{:.1}", value.board_temp_c)),
        mb_text(&|value| value.status_code.to_string()),
        mb_text(&|value| u8::from(value.charging).to_string()),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test_dir(name: &str) -> PathBuf {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../target/test-tmp")
            .join(format!("{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("test dir");
        dir
    }

    #[test]
    fn telemetry_header_has_as_many_columns_as_a_row() {
        let state = ConsoleState::new();
        let row = format_state_row(0, &state);
        assert_eq!(TELEMETRY_HEADER.split(',').count(), row.split(',').count());
    }

    #[test]
    fn row_contains_the_signal_values() {
        let mut state = ConsoleState::new();
        state.apply_line("CORE 3 2 12 5 7 1 1 1 0.25 -0.5 4");
        state.apply_line("IMU 0.1 -0.2 0.3 0.01 -0.02 0.03 31.5");
        state.apply_line("MB 10 -10 12 -12 100 -100 250 -250 36.4 300 0 1");
        let row = format_state_row(1234, &state);
        assert!(row.starts_with("1234,3,2,12,5,7,1,1,1,0.250,-0.500,4,"));
        assert!(row.contains(",36.40,30.0,0,1"));
        assert_eq!(TELEMETRY_HEADER.split(',').count(), row.split(',').count());
    }

    #[test]
    fn missing_sections_become_empty_cells() {
        let state = ConsoleState::new();
        let row = format_state_row(0, &state);
        assert_eq!(row, "0,,,,,,,,,,,,,,,,,,,,,,,,,,,,,,");
    }

    #[test]
    fn csv_escape_quotes_only_when_needed() {
        assert_eq!(csv_escape("plain"), "plain");
        assert_eq!(csv_escape("with,comma"), "\"with,comma\"");
        assert_eq!(csv_escape("with\"quote"), "\"with\"\"quote\"");
        assert_eq!(csv_escape("with\nnewline"), "\"with\nnewline\"");
    }

    #[test]
    fn actions_header_matches_row_shape() {
        assert_eq!(ACTIONS_HEADER.split(',').count(), 3);
    }

    #[test]
    fn event_log_line_is_machine_and_human_readable() {
        let line = format_line(1_750_000_000_000, "INFO", "SET 0 0");
        assert_eq!(line, "1750000000000 INFO SET 0 0");
    }

    #[test]
    fn event_log_appends_across_opens() {
        let dir = test_dir("eventlog");
        let path = dir.join("xbot-events.log");
        {
            let mut log = EventLog::open(&dir).expect("open");
            log.record("INFO", "first");
        }
        {
            let mut log = EventLog::open(&dir).expect("reopen");
            log.record("ERR ", "second");
        }
        let content = std::fs::read_to_string(&path).expect("read log");
        assert!(content.contains("first"));
        assert!(content.contains("second"));
        assert!(content.contains("--- session "));
        let _ = std::fs::remove_dir_all(&dir);
    }
}
