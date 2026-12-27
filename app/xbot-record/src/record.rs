//! Record shapes and their JSON encoding.
//!
//! One line carries one record. The `kind` tag makes a line readable on its own
//! and lets a reader skip a kind it does not understand without decoding the
//! body. `v` is repeated per line on purpose: a file truncated by a crash still
//! states its own version from the first surviving line.

use serde::{Deserialize, Serialize};

/// Version of the line schema. Bumped when an existing field changes meaning;
/// a reader refuses a version it does not know instead of guessing.
pub const FORMAT_VERSION: u32 = 1;

/// Scan configuration that produced the ranges in a run.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ScanInfo {
    pub bins: usize,
    pub min_range_mm: u16,
    pub max_range_mm: u16,
    pub mirror: bool,
    /// Sensor 0 degree mark from robot +x in degrees, CCW positive. Ranges are
    /// recorded after this rotation, so replay needs the value only as
    /// provenance; older runs without it are read as zero.
    #[serde(default)]
    pub mount_yaw_deg: f64,
    /// Scan plane height above the floor in metres. Recorded so tilted replay
    /// projects floor hits exactly like the live mapper; older runs lack the
    /// field and read as zero, which disables tilt compensation.
    #[serde(default)]
    pub mount_z_m: f64,
}

/// Chassis attitude captured with one revolution, in radians.
///
/// Signs follow the firmware chassis frame: `pitch_rad` is positive nose-down
/// and `roll_rad` is positive with the left side down (a lean to the right is
/// negative).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ScanAttitude {
    pub pitch_rad: f64,
    pub roll_rad: f64,
}

/// One BNO055 attitude sample on the revolution timeline.
///
/// `offset_ms` is relative to the scan stamp: negative before the stamped
/// revolution end, zero at the stamp. Replay holds each sample until the next
/// one, matching the live 50 Hz telemetry capture.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ScanAttitudeSample {
    pub offset_ms: i64,
    pub pitch_rad: f64,
    pub roll_rad: f64,
}

/// Calibration used for odometry. Fields are optional because a run recorded
/// before the bench measurements is still worth keeping; replay recomputes the
/// pose only when the geometry is complete.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct OdomInfo {
    pub wheel_radius_m: Option<f64>,
    pub wheelbase_m: Option<f64>,
    pub ticks_per_rev: Option<u32>,
}

/// One line of a recording.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Record {
    /// First line of a file: what produced it and how it was configured.
    Meta {
        v: u32,
        created_ms: u64,
        source: String,
        scan: ScanInfo,
        odom: OdomInfo,
    },
    /// One completed revolution.
    Scan {
        v: u32,
        stamp_ms: u64,
        lidar_ms: u16,
        frames: u32,
        points: u32,
        ranges_mm: Vec<u16>,
        intensities: Vec<u8>,
        /// Chassis pitch/roll averaged over the revolution. Older runs lack
        /// the field and replay without tilt compensation.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        attitude: Option<ScanAttitude>,
        /// Per-bin chassis attitude timeline for the revolution. Older runs
        /// and legacy scan lines lack the field; replay then falls back to
        /// the single averaged `attitude`.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        attitude_timeline: Vec<ScanAttitudeSample>,
    },
    /// One odometry sample, kept as raw inputs so replay runs the same model.
    Odom {
        v: u32,
        stamp_ms: u64,
        pos_l: i32,
        pos_r: i32,
        gyro_z_dps: f32,
    },
    /// Cumulative driver counters, sampled about once per second.
    Health {
        v: u32,
        stamp_ms: u64,
        crc_errors: u64,
        skipped: u64,
        implausible: u64,
        frames_per_second: u32,
        revolutions: u64,
        coverage: f32,
    },
    /// Operator-visible event: arming, a fault, a replug.
    Event {
        v: u32,
        stamp_ms: u64,
        message: String,
    },
}

impl Record {
    pub fn meta(created_ms: u64, source: String, scan: ScanInfo, odom: OdomInfo) -> Self {
        Record::Meta {
            v: FORMAT_VERSION,
            created_ms,
            source,
            scan,
            odom,
        }
    }

    pub fn scan(
        stamp_ms: u64,
        lidar_ms: u16,
        frames: u32,
        points: u32,
        ranges_mm: Vec<u16>,
        intensities: Vec<u8>,
    ) -> Self {
        Self::scan_with_attitude(
            stamp_ms,
            lidar_ms,
            frames,
            points,
            ranges_mm,
            intensities,
            None,
        )
    }

    pub fn scan_with_attitude(
        stamp_ms: u64,
        lidar_ms: u16,
        frames: u32,
        points: u32,
        ranges_mm: Vec<u16>,
        intensities: Vec<u8>,
        attitude: Option<ScanAttitude>,
    ) -> Self {
        Self::scan_with_attitude_timeline(
            stamp_ms,
            lidar_ms,
            frames,
            points,
            ranges_mm,
            intensities,
            attitude,
            Vec::new(),
        )
    }

    /// Completed revolution with both the revolution average and the per-bin
    /// attitude timeline used by per-bin tilt projection.
    #[allow(clippy::too_many_arguments)]
    pub fn scan_with_attitude_timeline(
        stamp_ms: u64,
        lidar_ms: u16,
        frames: u32,
        points: u32,
        ranges_mm: Vec<u16>,
        intensities: Vec<u8>,
        attitude: Option<ScanAttitude>,
        attitude_timeline: Vec<ScanAttitudeSample>,
    ) -> Self {
        Record::Scan {
            v: FORMAT_VERSION,
            stamp_ms,
            lidar_ms,
            frames,
            points,
            ranges_mm,
            intensities,
            attitude,
            attitude_timeline,
        }
    }

    pub fn odom(stamp_ms: u64, pos_l: i32, pos_r: i32, gyro_z_dps: f32) -> Self {
        Record::Odom {
            v: FORMAT_VERSION,
            stamp_ms,
            pos_l,
            pos_r,
            gyro_z_dps,
        }
    }

    pub fn health(
        stamp_ms: u64,
        crc_errors: u64,
        skipped: u64,
        implausible: u64,
        frames_per_second: u32,
        revolutions: u64,
        coverage: f32,
    ) -> Self {
        Record::Health {
            v: FORMAT_VERSION,
            stamp_ms,
            crc_errors,
            skipped,
            implausible,
            frames_per_second,
            revolutions,
            coverage,
        }
    }

    pub fn event(stamp_ms: u64, message: String) -> Self {
        Record::Event {
            v: FORMAT_VERSION,
            stamp_ms,
            message,
        }
    }

    pub fn version(&self) -> u32 {
        match self {
            Record::Meta { v, .. }
            | Record::Scan { v, .. }
            | Record::Odom { v, .. }
            | Record::Health { v, .. }
            | Record::Event { v, .. } => *v,
        }
    }

    /// Timestamp on the run clock, or the creation time for [`Record::Meta`].
    pub fn stamp_ms(&self) -> u64 {
        match self {
            Record::Meta { created_ms, .. } => *created_ms,
            Record::Scan { stamp_ms, .. }
            | Record::Odom { stamp_ms, .. }
            | Record::Health { stamp_ms, .. }
            | Record::Event { stamp_ms, .. } => *stamp_ms,
        }
    }

    /// Encodes one line without the trailing newline.
    ///
    /// Non-finite floats are refused here rather than written as `null`: a
    /// `null` in the file would only fail later, on the reader, far from the
    /// sample that caused it.
    pub fn to_line(&self) -> Result<String, RecordError> {
        self.check_values()?;
        serde_json::to_string(self).map_err(RecordError::Json)
    }

    /// Decodes one line and refuses a version this build does not know.
    pub fn from_line(line: &str) -> Result<Record, RecordError> {
        let record: Record = serde_json::from_str(line).map_err(RecordError::Json)?;
        if record.version() != FORMAT_VERSION {
            return Err(RecordError::Version(record.version()));
        }
        record.check_shape()?;
        record.check_values()?;
        Ok(record)
    }

    /// Rejects a line that is syntactically valid JSON but cannot be a record.
    fn check_shape(&self) -> Result<(), RecordError> {
        match self {
            Record::Meta { scan, .. } => {
                if scan.bins == 0 {
                    return Err(RecordError::Shape("meta scan bins is zero"));
                }
            }
            Record::Scan {
                ranges_mm,
                intensities,
                ..
            } => {
                if ranges_mm.is_empty() || ranges_mm.len() != intensities.len() {
                    return Err(RecordError::Shape(
                        "scan ranges and intensities disagree in length",
                    ));
                }
            }
            Record::Odom { .. } | Record::Health { .. } | Record::Event { .. } => {}
        }
        Ok(())
    }

    /// Rejects a sample that JSON cannot represent without losing it.
    fn check_values(&self) -> Result<(), RecordError> {
        match self {
            Record::Meta { scan, odom, .. } => {
                if !scan.mount_yaw_deg.is_finite() {
                    return Err(RecordError::NotFinite("mount_yaw_deg"));
                }
                if !scan.mount_z_m.is_finite() || scan.mount_z_m < 0.0 {
                    return Err(RecordError::NotFinite("mount_z_m"));
                }
                for (name, value) in [
                    ("wheel_radius_m", odom.wheel_radius_m),
                    ("wheelbase_m", odom.wheelbase_m),
                ] {
                    if let Some(value) = value {
                        if !value.is_finite() {
                            return Err(RecordError::NotFinite(name));
                        }
                    }
                }
            }
            Record::Scan {
                attitude,
                attitude_timeline,
                ..
            } => {
                if let Some(attitude) = attitude {
                    if !attitude.pitch_rad.is_finite() {
                        return Err(RecordError::NotFinite("pitch_rad"));
                    }
                    if !attitude.roll_rad.is_finite() {
                        return Err(RecordError::NotFinite("roll_rad"));
                    }
                }
                for sample in attitude_timeline {
                    if !sample.pitch_rad.is_finite() {
                        return Err(RecordError::NotFinite("pitch_rad"));
                    }
                    if !sample.roll_rad.is_finite() {
                        return Err(RecordError::NotFinite("roll_rad"));
                    }
                }
            }
            Record::Odom { gyro_z_dps, .. } => {
                if !gyro_z_dps.is_finite() {
                    return Err(RecordError::NotFinite("gyro_z_dps"));
                }
            }
            Record::Health { coverage, .. } => {
                if !coverage.is_finite() {
                    return Err(RecordError::NotFinite("coverage"));
                }
            }
            Record::Event { .. } => {}
        }
        Ok(())
    }
}

/// Why a line could not be read or written.
#[derive(Debug)]
pub enum RecordError {
    /// The line states a schema version this build cannot read.
    Version(u32),
    /// The line is not a valid record: bad JSON or impossible field values.
    Json(serde_json::Error),
    Shape(&'static str),
    /// A float sample is NaN or infinite and has no place in a recording.
    NotFinite(&'static str),
}

impl core::fmt::Display for RecordError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            RecordError::Version(found) => write!(
                formatter,
                "record version {found} cannot be read by format version {FORMAT_VERSION}"
            ),
            RecordError::Json(error) => write!(formatter, "record is not valid JSON: {error}"),
            RecordError::Shape(reason) => write!(formatter, "record is not usable: {reason}"),
            RecordError::NotFinite(field) => {
                write!(formatter, "record field {field} is not finite")
            }
        }
    }
}

impl std::error::Error for RecordError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            RecordError::Json(error) => Some(error),
            RecordError::Version(_) | RecordError::Shape(_) | RecordError::NotFinite(_) => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn scan_info() -> ScanInfo {
        ScanInfo {
            bins: 720,
            min_range_mm: 30,
            max_range_mm: 8000,
            mirror: true,
            mount_yaw_deg: 0.0,
            mount_z_m: 0.0,
        }
    }

    fn odom_info() -> OdomInfo {
        OdomInfo {
            wheel_radius_m: Some(0.0825),
            wheelbase_m: None,
            ticks_per_rev: None,
        }
    }

    #[test]
    fn every_kind_round_trips_through_a_line() {
        let records = [
            Record::meta(
                1,
                "xbot-mission 0.1.13".to_owned(),
                scan_info(),
                odom_info(),
            ),
            Record::scan(2, 7, 180, 2160, vec![0, 500, 8000], vec![0, 12, 255]),
            Record::scan_with_attitude(
                2,
                7,
                180,
                2160,
                vec![0, 500, 8000],
                vec![0, 12, 255],
                Some(ScanAttitude {
                    pitch_rad: 0.02,
                    roll_rad: -0.03,
                }),
            ),
            Record::scan_with_attitude_timeline(
                2,
                7,
                180,
                2160,
                vec![0, 500, 8000],
                vec![0, 12, 255],
                Some(ScanAttitude {
                    pitch_rad: 0.02,
                    roll_rad: -0.03,
                }),
                vec![
                    ScanAttitudeSample {
                        offset_ms: -100,
                        pitch_rad: 0.01,
                        roll_rad: -0.02,
                    },
                    ScanAttitudeSample {
                        offset_ms: 0,
                        pitch_rad: 0.02,
                        roll_rad: -0.03,
                    },
                ],
            ),
            Record::odom(3, -120, 340, 1.25),
            Record::health(4, 0, 3, 1, 1800, 42, 0.97),
            Record::event(5, "armed".to_owned()),
        ];
        for record in records {
            let line = record.to_line().expect("encode");
            assert!(!line.contains('\n'));
            assert_eq!(Record::from_line(&line).expect("decode"), record);
        }
    }

    #[test]
    fn a_line_names_its_kind_and_version() {
        let line = Record::odom(3, 1, 2, 0.5).to_line().expect("encode");
        assert!(line.contains("\"kind\":\"odom\""), "{line}");
        assert!(line.contains("\"v\":1"), "{line}");
    }

    #[test]
    fn a_future_version_is_refused() {
        let line = r#"{"kind":"odom","v":2,"stamp_ms":1,"pos_l":0,"pos_r":0,"gyro_z_dps":0.0}"#;
        match Record::from_line(line) {
            Err(RecordError::Version(2)) => {}
            other => panic!("expected a version error, got {other:?}"),
        }
    }

    #[test]
    fn a_mismatched_scan_is_refused() {
        let mut record = Record::scan(1, 0, 180, 2160, vec![1, 2, 3], vec![1, 2]);
        let line = record.to_line().expect("encode");
        assert!(matches!(
            Record::from_line(&line),
            Err(RecordError::Shape(_))
        ));

        record = Record::scan(1, 0, 180, 2160, Vec::new(), Vec::new());
        let line = record.to_line().expect("encode");
        assert!(matches!(
            Record::from_line(&line),
            Err(RecordError::Shape(_))
        ));
    }

    #[test]
    fn garbage_is_a_json_error() {
        assert!(matches!(
            Record::from_line("{\"kind\":\"scan\""),
            Err(RecordError::Json(_))
        ));
        assert!(matches!(
            Record::from_line("not json"),
            Err(RecordError::Json(_))
        ));
    }

    #[test]
    fn a_non_finite_sample_cannot_be_written() {
        let nan = Record::odom(1, 0, 0, f32::NAN);
        assert!(matches!(
            nan.to_line(),
            Err(RecordError::NotFinite("gyro_z_dps"))
        ));

        let infinite = Record::health(1, 0, 0, 0, 0, 0, f32::INFINITY);
        assert!(matches!(
            infinite.to_line(),
            Err(RecordError::NotFinite("coverage"))
        ));

        let tilted = Record::scan_with_attitude(
            1,
            0,
            1,
            1,
            vec![1000],
            vec![0],
            Some(ScanAttitude {
                pitch_rad: f64::NAN,
                roll_rad: 0.0,
            }),
        );
        assert!(matches!(
            tilted.to_line(),
            Err(RecordError::NotFinite("pitch_rad"))
        ));
        let bad_timeline = Record::scan_with_attitude_timeline(
            1,
            0,
            1,
            1,
            vec![1000],
            vec![0],
            None,
            vec![ScanAttitudeSample {
                offset_ms: -10,
                pitch_rad: 0.0,
                roll_rad: f64::INFINITY,
            }],
        );
        assert!(matches!(
            bad_timeline.to_line(),
            Err(RecordError::NotFinite("roll_rad"))
        ));
    }

    #[test]
    fn an_older_scan_line_without_attitude_keeps_the_old_behaviour() {
        let line = r#"{"kind":"scan","v":1,"stamp_ms":2,"lidar_ms":7,"frames":180,"points":2160,"ranges_mm":[0,500,8000],"intensities":[0,12,255]}"#;
        match Record::from_line(line).expect("decode") {
            Record::Scan {
                attitude,
                attitude_timeline,
                ..
            } => {
                assert_eq!(attitude, None);
                assert!(attitude_timeline.is_empty());
            }
            other => panic!("expected scan, got {other:?}"),
        }
        let line = r#"{"kind":"meta","v":1,"created_ms":1,"source":"old","scan":{"bins":720,"min_range_mm":30,"max_range_mm":8000,"mirror":true,"mount_yaw_deg":0.0},"odom":{"wheel_radius_m":null,"wheelbase_m":null,"ticks_per_rev":null}}"#;
        match Record::from_line(line).expect("decode") {
            Record::Meta { scan, .. } => assert_eq!(scan.mount_z_m, 0.0),
            other => panic!("expected meta, got {other:?}"),
        }
    }
}
