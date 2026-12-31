//! JSONL reader for the 50 Hz motion recording written by `xbot-mission`.
//!
//! One line is one record. The metadata line comes first and every line
//! carries its schema version. A complete malformed line is an error; a torn
//! final line is treated as the end of the file, matching `xbot-record`.

use std::fmt;
use std::io::BufRead;

use serde::{Deserialize, Serialize};

/// Schema version carried by every line of a motion recording.
pub const FORMAT_VERSION: u32 = 1;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Gains {
    pub tilt_kp: f64,
    pub tilt_ki: f64,
    pub tilt_kd: f64,
    pub speed_kp: f64,
    pub speed_ki: f64,
    pub speed_kd: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Geometry {
    pub wheel_radius_m: f64,
    pub wheelbase_m: Option<f64>,
    pub ticks_per_rev: Option<u32>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Meta {
    pub v: u32,
    pub created_ms: u64,
    pub source: String,
    pub robot_toml_hash: String,
    pub gains: Gains,
    pub geometry: Geometry,
    pub imu_mount: String,
    pub profile: u8,
    pub profile_name: String,
    pub drive_speed_limit_rpm: f64,
    pub wheel_speed_limit_rpm: f64,
    pub tof_enabled: bool,
    pub tof_zone_mask: u64,
    pub tof_stop_mm: u16,
    pub tof_clear_mm: u16,
    pub lidar_bins: usize,
    pub lidar_min_range_mm: u16,
    pub lidar_max_range_mm: u16,
}

#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct LidarRef {
    pub stamp_ms: u64,
    pub age_ms: u64,
    pub stale: bool,
    pub points: u32,
    pub coverage: f64,
    pub front_clearance_mm: Option<u16>,
}

/// Latest decoded P7 `HOLD_STATUS` snapshot paired with a motion frame.
/// `state` is the wire state tag; `ageMs` is the host age of that frame.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct HoldStatusRecord {
    pub age_ms: u64,
    pub stale: bool,
    pub active: bool,
    pub frozen: bool,
    pub at_bound: bool,
    pub state: u8,
    pub offset_deg: f64,
    pub limit_deg: f64,
    pub rollback_count: u32,
}

/// Decoded 50 Hz MOTION fields with the same names as the wire snapshot.
#[derive(Clone, Debug, PartialEq, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct MotionFrame {
    pub imu_present: bool,
    pub imu_fresh: bool,
    pub feedback_present: bool,
    pub feedback_fresh: bool,
    pub tof_fresh: bool,
    pub tof_blocked: bool,
    pub hold_active: bool,
    pub state: u8,
    pub authority: u8,
    pub profile: u8,
    pub pitch_deg: f64,
    pub roll_deg: f64,
    pub pitch_rate_mrad_s: f64,
    pub roll_rate_mrad_s: f64,
    pub yaw_rate_mrad_s: f64,
    pub speed_r_rpm: f64,
    pub speed_l_rpm: f64,
    pub current_r_a: f64,
    pub current_l_a: f64,
    pub battery_v: f64,
    #[serde(default)]
    pub tof_distance_mm: Option<u16>,
    pub throttle: f64,
    pub steer: f64,
    pub reference_tilt_deg: f64,
    pub angle_integral: i16,
    pub common: i16,
    pub differential: i16,
    pub wheel_left: i16,
    pub wheel_right: i16,
    pub hold_offset_deg: f64,
    pub pos_r: i32,
    pub pos_l: i32,
    pub status_code: u8,
    #[serde(default)]
    pub hold_status: Option<HoldStatusRecord>,
}

/// One recorded 50 Hz frame plus its wall-clock and LiDAR reference.
#[derive(Clone, Debug, PartialEq)]
pub struct Frame {
    pub uptime_ms: u64,
    pub unix_ms: u64,
    pub motion: MotionFrame,
    pub lidar: Option<LidarRef>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Event {
    pub uptime_ms: u64,
    pub unix_ms: u64,
    pub level: String,
    pub text: String,
}

/// A complete recording: metadata plus every motion frame and event line.
#[derive(Clone, Debug, PartialEq)]
pub struct MotionRun {
    pub meta: Meta,
    pub frames: Vec<Frame>,
    pub events: Vec<Event>,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RecordError {
    pub line: u64,
    pub message: String,
}

impl fmt::Display for RecordError {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(formatter, "line {}: {}", self.line, self.message)
    }
}

impl std::error::Error for RecordError {}

#[derive(Deserialize)]
#[serde(
    tag = "kind",
    rename_all = "snake_case",
    rename_all_fields = "camelCase"
)]
enum Line {
    Meta {
        v: u32,
        created_ms: u64,
        source: String,
        robot_toml_hash: String,
        gains: Gains,
        geometry: Geometry,
        imu_mount: String,
        profile: u8,
        profile_name: String,
        drive_speed_limit_rpm: f64,
        wheel_speed_limit_rpm: f64,
        tof_enabled: bool,
        tof_zone_mask: u64,
        tof_stop_mm: u16,
        tof_clear_mm: u16,
        lidar_bins: usize,
        lidar_min_range_mm: u16,
        lidar_max_range_mm: u16,
    },
    Motion {
        v: u32,
        uptime_ms: u64,
        unix_ms: u64,
        #[serde(flatten)]
        motion: MotionFrame,
        #[serde(default)]
        lidar: Option<LidarRef>,
    },
    Event {
        v: u32,
        uptime_ms: u64,
        unix_ms: u64,
        level: String,
        text: String,
    },
}

impl Line {
    fn version(&self) -> u32 {
        match self {
            Self::Meta { v, .. } | Self::Motion { v, .. } | Self::Event { v, .. } => *v,
        }
    }
}

/// Reads a motion run from JSONL.
///
/// Blank lines are ignored. The first record must be `meta` and only one meta
/// line is allowed. Unknown fields are accepted so a newer writer can add
/// metadata without breaking older readers; the schema version still gates
/// meaning changes.
pub fn read_recording<R: BufRead>(mut reader: R) -> Result<MotionRun, RecordError> {
    let mut meta: Option<Meta> = None;
    let mut frames = Vec::new();
    let mut events = Vec::new();
    let mut buffer = Vec::new();
    let mut line_number = 0u64;

    loop {
        buffer.clear();
        let read = reader
            .read_until(b'\n', &mut buffer)
            .map_err(|error| RecordError {
                line: line_number + 1,
                message: format!("read failed: {error}"),
            })?;
        if read == 0 {
            break;
        }
        line_number += 1;
        let terminated = buffer.last() == Some(&b'\n');
        if terminated {
            buffer.pop();
        }
        if buffer.last() == Some(&b'\r') {
            buffer.pop();
        }
        if buffer.is_empty() {
            if terminated {
                continue;
            }
            break;
        }
        let text = match std::str::from_utf8(&buffer) {
            Ok(text) => text,
            Err(_) => {
                if !terminated {
                    break;
                }
                return Err(error(line_number, "record is not UTF-8"));
            }
        };
        let line: Line = match serde_json::from_str(text) {
            Ok(line) => line,
            Err(parse) => {
                // A crash can leave a partial final line; only a complete
                // newline-terminated line is required to parse.
                if terminated {
                    return Err(error(line_number, format!("invalid record: {parse}")));
                }
                break;
            }
        };
        if line.version() != FORMAT_VERSION {
            return Err(error(
                line_number,
                format!(
                    "unsupported record version {} (expected {FORMAT_VERSION})",
                    line.version()
                ),
            ));
        }
        match line {
            Line::Meta {
                v,
                created_ms,
                source,
                robot_toml_hash,
                gains,
                geometry,
                imu_mount,
                profile,
                profile_name,
                drive_speed_limit_rpm,
                wheel_speed_limit_rpm,
                tof_enabled,
                tof_zone_mask,
                tof_stop_mm,
                tof_clear_mm,
                lidar_bins,
                lidar_min_range_mm,
                lidar_max_range_mm,
            } => {
                if meta.is_some() {
                    return Err(error(line_number, "duplicate meta line"));
                }
                let meta_value = Meta {
                    v,
                    created_ms,
                    source,
                    robot_toml_hash,
                    gains,
                    geometry,
                    imu_mount,
                    profile,
                    profile_name,
                    drive_speed_limit_rpm,
                    wheel_speed_limit_rpm,
                    tof_enabled,
                    tof_zone_mask,
                    tof_stop_mm,
                    tof_clear_mm,
                    lidar_bins,
                    lidar_min_range_mm,
                    lidar_max_range_mm,
                };
                validate_meta(&meta_value).map_err(|message| error(line_number, message))?;
                meta = Some(meta_value);
            }
            Line::Motion {
                uptime_ms,
                unix_ms,
                motion,
                lidar,
                ..
            } => {
                if meta.is_none() {
                    return Err(error(line_number, "motion frame before meta"));
                }
                validate_motion(&motion, lidar.as_ref())
                    .map_err(|message| error(line_number, message))?;
                frames.push(Frame {
                    uptime_ms,
                    unix_ms,
                    motion,
                    lidar,
                });
            }
            Line::Event {
                uptime_ms,
                unix_ms,
                level,
                text,
                ..
            } => {
                if meta.is_none() {
                    return Err(error(line_number, "event before meta"));
                }
                events.push(Event {
                    uptime_ms,
                    unix_ms,
                    level,
                    text,
                });
            }
        }
    }

    let meta = meta.ok_or_else(|| error(1, "recording has no meta line"))?;
    Ok(MotionRun {
        meta,
        frames,
        events,
    })
}

fn validate_meta(meta: &Meta) -> Result<(), String> {
    if meta.profile > 1 {
        return Err(format!("unknown meta profile id {}", meta.profile));
    }
    if !meta.drive_speed_limit_rpm.is_finite() || meta.drive_speed_limit_rpm < 0.0 {
        return Err("meta driveSpeedLimitRpm is invalid".to_owned());
    }
    if !meta.wheel_speed_limit_rpm.is_finite() || meta.wheel_speed_limit_rpm < 0.0 {
        return Err("meta wheelSpeedLimitRpm is invalid".to_owned());
    }
    if meta.lidar_bins == 0 {
        return Err("meta lidarBins must be positive".to_owned());
    }
    Ok(())
}

fn validate_motion(motion: &MotionFrame, lidar: Option<&LidarRef>) -> Result<(), String> {
    if motion.state > 7 {
        return Err(format!("unknown state {}", motion.state));
    }
    if motion.authority & !0x07 != 0 {
        return Err(format!("invalid authority bits 0x{:02x}", motion.authority));
    }
    if motion.profile > 1 {
        return Err(format!("unknown profile id {}", motion.profile));
    }
    if (motion.imu_fresh && !motion.imu_present)
        || (motion.feedback_fresh && !motion.feedback_present)
        || (motion.tof_blocked && !motion.tof_fresh)
    {
        return Err("contradictory sensor flags".to_owned());
    }
    if motion.hold_active && motion.state != 3 {
        return Err("hold active outside BALANCE".to_owned());
    }
    if !(-1.000_001..=1.000_001).contains(&motion.throttle)
        || !(-1.000_001..=1.000_001).contains(&motion.steer)
    {
        return Err("throttle or steer outside -1..=1".to_owned());
    }
    if !motion.imu_present
        && (motion.pitch_deg != 0.0
            || motion.roll_deg != 0.0
            || motion.pitch_rate_mrad_s != 0.0
            || motion.roll_rate_mrad_s != 0.0
            || motion.yaw_rate_mrad_s != 0.0)
    {
        return Err("non-zero IMU fields without imuPresent".to_owned());
    }
    if !motion.feedback_present
        && (motion.speed_r_rpm != 0.0
            || motion.speed_l_rpm != 0.0
            || motion.current_r_a != 0.0
            || motion.current_l_a != 0.0
            || motion.battery_v != 0.0
            || motion.pos_r != 0
            || motion.pos_l != 0
            || motion.status_code != 0)
    {
        return Err("non-zero feedback fields without feedbackPresent".to_owned());
    }
    if let Some(lidar) = lidar {
        if !lidar.coverage.is_finite() || !(0.0..=1.0).contains(&lidar.coverage) {
            return Err("LiDAR coverage outside 0..=1".to_owned());
        }
    }
    if let Some(hold) = &motion.hold_status {
        validate_hold_status(hold)?;
    }
    Ok(())
}

fn validate_hold_status(hold: &HoldStatusRecord) -> Result<(), String> {
    if hold.state > 7 {
        return Err(format!("unknown hold status state {}", hold.state));
    }
    if !hold.offset_deg.is_finite() || !hold.limit_deg.is_finite() {
        return Err("non-finite hold offset or limit".to_owned());
    }
    if hold.limit_deg <= 0.0 {
        return Err("hold limit must be positive".to_owned());
    }
    if hold.offset_deg.abs() > hold.limit_deg + 1e-4 {
        return Err("hold offset outside the configured limit".to_owned());
    }
    if hold.at_bound && !hold.frozen {
        return Err("hold at_bound requires frozen".to_owned());
    }
    if hold.active && hold.frozen && !hold.at_bound {
        return Err("active and frozen hold requires at_bound".to_owned());
    }
    if hold.state != 3 && (hold.active || hold.frozen || hold.at_bound || hold.offset_deg != 0.0) {
        return Err("hold status flags outside BALANCE".to_owned());
    }
    Ok(())
}

fn error(line: u64, message: impl Into<String>) -> RecordError {
    RecordError {
        line,
        message: message.into(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn meta_json() -> String {
        r#"{"kind":"meta","v":1,"createdMs":1700000000000,"source":"xbot-mission test","robotTomlHash":"0123456789abcdef","gains":{"tiltKp":0.012,"tiltKi":0.07,"tiltKd":0.0006,"speedKp":0.01,"speedKi":0.0,"speedKd":0.0},"geometry":{"wheelRadiusM":0.0825,"wheelbaseM":null,"ticksPerRev":null},"imuMount":"X rear, Y right, Z up","profile":1,"profileName":"speed_cascade","driveSpeedLimitRpm":60.0,"wheelSpeedLimitRpm":400.0,"tofEnabled":false,"tofZoneMask":0,"tofStopMm":250,"tofClearMm":400,"lidarBins":720,"lidarMinRangeMm":50,"lidarMaxRangeMm":8000}"#.to_owned()
    }

    fn motion_json() -> String {
        r#"{"kind":"motion","v":1,"uptimeMs":1000,"unixMs":1700000001000,"imuPresent":true,"imuFresh":true,"feedbackPresent":true,"feedbackFresh":true,"tofFresh":false,"tofBlocked":false,"holdActive":true,"state":3,"authority":4,"profile":1,"pitchDeg":1.25,"rollDeg":-0.5,"pitchRateMradS":120,"rollRateMradS":-34,"yawRateMradS":0,"speedRRpm":12,"speedLRpm":-7,"currentRA":-2.5,"currentLA":4.0,"batteryV":42.0,"tofDistanceMm":null,"throttle":1.0,"steer":-0.25,"referenceTiltDeg":2.5,"angleIntegral":125,"common":-250,"differential":100,"wheelLeft":-150,"wheelRight":-350,"holdOffsetDeg":-0.75,"posR":-123456,"posL":654321,"statusCode":3,"holdStatus":{"ageMs":12,"stale":false,"active":true,"frozen":true,"atBound":true,"state":3,"offsetDeg":-3.0,"limitDeg":3.0,"rollbackCount":2},"lidar":{"stampMs":42,"ageMs":5,"stale":false,"points":500,"coverage":0.75,"frontClearanceMm":1200}}"#.to_owned()
    }

    fn event_json() -> String {
        r#"{"kind":"event","v":1,"uptimeMs":900,"unixMs":1700000000900,"level":"info","text":"armed"}"#.to_owned()
    }

    #[test]
    fn reads_meta_motion_and_event_lines_in_order() {
        let text = format!("{}\n{}\n{}\n", meta_json(), event_json(), motion_json());
        let run = read_recording(text.as_bytes()).expect("valid run");
        assert_eq!(run.meta.robot_toml_hash, "0123456789abcdef");
        assert_eq!(run.meta.geometry.wheelbase_m, None);
        assert_eq!(run.frames.len(), 1);
        assert_eq!(run.events.len(), 1);
        let frame = &run.frames[0];
        assert_eq!(frame.uptime_ms, 1000);
        assert_eq!(frame.motion.pitch_deg, 1.25);
        assert_eq!(frame.motion.tof_distance_mm, None);
        assert_eq!(frame.motion.hold_offset_deg, -0.75);
        let hold = frame.motion.hold_status.as_ref().expect("P7 hold status");
        assert!(hold.active && hold.frozen && hold.at_bound);
        assert_eq!(hold.offset_deg, -3.0);
        assert_eq!(hold.limit_deg, 3.0);
        assert_eq!(hold.rollback_count, 2);
        assert_eq!(frame.lidar.as_ref().unwrap().front_clearance_mm, Some(1200));
        assert_eq!(run.events[0].text, "armed");
    }

    #[test]
    fn a_torn_last_line_is_ignored() {
        let text = format!(
            "{}\n{}\n{{\"kind\":\"motion\",\"v\":1,\"upt",
            meta_json(),
            event_json()
        );
        let run = read_recording(text.as_bytes()).expect("torn tail");
        assert_eq!(run.frames.len(), 0);
        assert_eq!(run.events.len(), 1);
    }

    #[test]
    fn a_malformed_complete_line_is_an_error() {
        let text = format!("{}\nnot json\n", meta_json());
        let error = read_recording(text.as_bytes()).expect_err("bad line");
        assert_eq!(error.line, 2);
        assert!(error.message.contains("invalid record"), "{error}");
    }

    #[test]
    fn a_run_without_meta_is_rejected() {
        let error = read_recording(event_json().as_bytes()).expect_err("no meta");
        assert_eq!(error.line, 1);
        assert!(error.message.contains("before meta"), "{error}");
    }

    #[test]
    fn a_duplicate_meta_line_is_rejected() {
        let text = format!("{}\n{}\n", meta_json(), meta_json());
        let error = read_recording(text.as_bytes()).expect_err("duplicate meta");
        assert_eq!(error.line, 2);
        assert!(error.message.contains("duplicate meta"), "{error}");
    }

    #[test]
    fn an_unknown_version_is_rejected() {
        let text = format!("{}\n", meta_json().replace("\"v\":1", "\"v\":2"));
        let error = read_recording(text.as_bytes()).expect_err("version");
        assert!(
            error.message.contains("unsupported record version 2"),
            "{error}"
        );
    }

    #[test]
    fn contradictory_sensor_flags_are_rejected() {
        let text = format!(
            "{}\n{}\n",
            meta_json(),
            motion_json().replace("\"imuPresent\":true", "\"imuPresent\":false")
        );
        let error = read_recording(text.as_bytes()).expect_err("flags");
        assert!(
            error.message.contains("contradictory") || error.message.contains("IMU"),
            "{error}"
        );
    }

    #[test]
    fn malformed_hold_status_is_rejected() {
        let cases = [
            (
                "\"frozen\":true,\"atBound\":true",
                "\"frozen\":false,\"atBound\":true",
            ),
            (
                "\"active\":true,\"frozen\":true",
                "\"active\":true,\"frozen\":false",
            ),
            ("\"limitDeg\":3.0", "\"limitDeg\":0.0"),
            ("\"offsetDeg\":-3.0", "\"offsetDeg\":-4.0"),
            (
                "\"atBound\":true,\"state\":3",
                "\"atBound\":true,\"state\":2",
            ),
        ];
        for (from, to) in cases {
            let motion = motion_json().replace(from, to);
            assert_ne!(motion, motion_json(), "case did not change: {from}");
            let text = format!("{}\n{}\n", meta_json(), motion);
            let error = read_recording(text.as_bytes()).expect_err(from);
            assert!(error.message.contains("hold"), "{error}");
        }
    }

    #[test]
    fn trailing_carriage_returns_and_blank_lines_are_accepted() {
        let text = format!("\n{}\r\n\r\n{}\r\n", meta_json(), motion_json());
        let run = read_recording(text.as_bytes()).expect("crlf run");
        assert_eq!(run.frames.len(), 1);
    }
}
