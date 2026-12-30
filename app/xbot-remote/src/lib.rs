//! Wire types shared by the robot mission service and a command post.
//!
//! The robot streams observations and accepts gated wheel-speed proposals over
//! the same authenticated HTTPS service the browser uses. These types are the
//! complete protocol: they carry raw scan and odometry inputs so mapping and
//! planning run on the command post, never on the robot's control path.

#![forbid(unsafe_code)]

use serde::{Deserialize, Serialize};
use xbot_record::{OdomInfo, Record, ScanAttitude, ScanAttitudeSample, ScanInfo, FORMAT_VERSION};

/// Protocol version carried on every feed response and request.
pub const PROTOCOL_VERSION: u32 = 1;

/// One observation snapshot returned by `GET /api/remote/observation`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct ObservationFeed {
    pub v: u32,
    /// Robot monotonic time when the response was built, milliseconds.
    pub now_ms: u64,
    /// Wall-clock-tagged odometry session identifier from the robot service.
    pub session: u64,
    pub calibrated: bool,
    pub meta: FeedMeta,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub scan: Option<FeedScan>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub odom: Vec<FeedOdom>,
}

/// Recording metadata the command post needs to interpret the feed.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct FeedMeta {
    pub source: String,
    pub scan: ScanInfo,
    pub odom: OdomInfo,
}

/// One completed LiDAR revolution.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct FeedScan {
    pub stamp_ms: u64,
    pub lidar_ms: u16,
    pub frames: u32,
    pub points: u32,
    pub ranges_mm: Vec<u16>,
    pub intensities: Vec<u8>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub attitude: Option<ScanAttitude>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub attitude_timeline: Vec<ScanAttitudeSample>,
}

/// One odometry sample with the pose the robot integrated for it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct FeedOdom {
    pub stamp_ms: u64,
    pub pos_l: i32,
    pub pos_r: i32,
    pub gyro_z_dps: f32,
    pub x_m: f64,
    pub y_m: f64,
    pub yaw_rad: f64,
}

/// A wheel-speed proposal from the command post, metres per second.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct SetpointRequest {
    pub left_mps: f64,
    pub right_mps: f64,
}

impl ObservationFeed {
    pub fn check_version(&self) -> Result<(), FeedError> {
        if self.v == PROTOCOL_VERSION {
            Ok(())
        } else {
            Err(FeedError::Version {
                found: self.v,
                expected: PROTOCOL_VERSION,
            })
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FeedError {
    Version { found: u32, expected: u32 },
}

impl core::fmt::Display for FeedError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Self::Version { found, expected } => write!(
                formatter,
                "observation feed version {found} is not supported (expected {expected})"
            ),
        }
    }
}

impl std::error::Error for FeedError {}

impl FeedScan {
    /// Converts the feed scan into the shared recording shape.
    pub fn to_record(&self) -> Record {
        Record::scan_with_attitude_timeline(
            self.stamp_ms,
            self.lidar_ms,
            self.frames,
            self.points,
            self.ranges_mm.clone(),
            self.intensities.clone(),
            self.attitude,
            self.attitude_timeline.clone(),
        )
    }

    pub fn from_record(record: &Record) -> Option<Self> {
        match record {
            Record::Scan {
                stamp_ms,
                lidar_ms,
                frames,
                points,
                ranges_mm,
                intensities,
                attitude,
                attitude_timeline,
                ..
            } => Some(Self {
                stamp_ms: *stamp_ms,
                lidar_ms: *lidar_ms,
                frames: *frames,
                points: *points,
                ranges_mm: ranges_mm.clone(),
                intensities: intensities.clone(),
                attitude: *attitude,
                attitude_timeline: attitude_timeline.clone(),
            }),
            _ => None,
        }
    }
}

impl FeedOdom {
    /// Converts the feed sample into the shared recording shape.
    pub fn to_record(&self) -> Record {
        Record::odom(self.stamp_ms, self.pos_l, self.pos_r, self.gyro_z_dps)
    }

    pub fn from_record(record: &Record) -> Option<Self> {
        match record {
            Record::Odom {
                stamp_ms,
                pos_l,
                pos_r,
                gyro_z_dps,
                ..
            } => Some(Self {
                stamp_ms: *stamp_ms,
                pos_l: *pos_l,
                pos_r: *pos_r,
                gyro_z_dps: *gyro_z_dps,
                // Pose is filled only from the live feed; records carry raw
                // wheel inputs so replay recomputes the pose.
                x_m: 0.0,
                y_m: 0.0,
                yaw_rad: 0.0,
            }),
            _ => None,
        }
    }
}

impl FeedMeta {
    pub fn to_meta_record(&self, created_ms: u64) -> Record {
        Record::meta(created_ms, self.source.clone(), self.scan, self.odom)
    }
}

pub fn meta_record_version() -> u32 {
    FORMAT_VERSION
}

#[cfg(test)]
mod tests {
    use super::*;

    fn feed() -> ObservationFeed {
        ObservationFeed {
            v: PROTOCOL_VERSION,
            now_ms: 1234,
            session: 99,
            calibrated: true,
            meta: FeedMeta {
                source: "test".to_owned(),
                scan: ScanInfo {
                    bins: 4,
                    min_range_mm: 30,
                    max_range_mm: 8000,
                    mirror: true,
                    mount_yaw_deg: -90.0,
                    mount_z_m: 0.375,
                },
                odom: OdomInfo {
                    wheel_radius_m: Some(0.0825),
                    wheelbase_m: Some(0.23),
                    ticks_per_rev: Some(90),
                },
            },
            scan: Some(FeedScan {
                stamp_ms: 1000,
                lidar_ms: 10,
                frames: 3,
                points: 2,
                ranges_mm: vec![1000, 0, 2000, 0],
                intensities: vec![1, 0, 2, 0],
                attitude: Some(ScanAttitude {
                    pitch_rad: 0.01,
                    roll_rad: -0.02,
                }),
                attitude_timeline: vec![ScanAttitudeSample {
                    offset_ms: -50,
                    pitch_rad: 0.01,
                    roll_rad: -0.02,
                }],
            }),
            odom: vec![FeedOdom {
                stamp_ms: 990,
                pos_l: 10,
                pos_r: 9,
                gyro_z_dps: 1.5,
                x_m: 0.1,
                y_m: -0.2,
                yaw_rad: 0.3,
            }],
        }
    }

    #[test]
    fn feed_round_trips_and_records_preserve_attitude() {
        let feed = feed();
        let text = serde_json::to_string(&feed).unwrap();
        let decoded: ObservationFeed = serde_json::from_str(&text).unwrap();
        assert_eq!(decoded, feed);
        assert_eq!(decoded.check_version(), Ok(()));

        let Record::Scan {
            attitude,
            attitude_timeline,
            ranges_mm,
            ..
        } = feed.scan.as_ref().unwrap().to_record()
        else {
            panic!("scan record");
        };
        assert_eq!(attitude.unwrap().pitch_rad, 0.01);
        assert_eq!(attitude_timeline.len(), 1);
        assert_eq!(ranges_mm, vec![1000, 0, 2000, 0]);

        let Record::Odom {
            pos_l,
            pos_r,
            gyro_z_dps,
            ..
        } = feed.odom[0].to_record()
        else {
            panic!("odom record");
        };
        assert_eq!((pos_l, pos_r, gyro_z_dps), (10, 9, 1.5));
    }

    #[test]
    fn unknown_versions_are_refused() {
        let mut feed = feed();
        feed.v = PROTOCOL_VERSION + 1;
        assert_eq!(
            feed.check_version(),
            Err(FeedError::Version {
                found: PROTOCOL_VERSION + 1,
                expected: PROTOCOL_VERSION,
            })
        );
    }

    #[test]
    fn setpoint_round_trips() {
        let request = SetpointRequest {
            left_mps: 0.25,
            right_mps: -0.25,
        };
        let text = serde_json::to_string(&request).unwrap();
        assert_eq!(text, r#"{"leftMps":0.25,"rightMps":-0.25}"#);
        let decoded: SetpointRequest = serde_json::from_str(&text).unwrap();
        assert_eq!(decoded, request);
    }
}
