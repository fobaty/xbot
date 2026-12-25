//! Revolution assembly: a stream of small frames becomes one polar scan.
//!
//! The sensor sends 12 points per frame and about 1800 frames per second. A
//! consumer that wants a map needs one fixed-size array per turn, so frames are
//! accumulated until the reported start angle wraps past 360 degrees.
//!
//! Two conventions are owned here:
//!
//! * The sensor reports angles clockwise from its 0 degree mark. Robotics
//!   software expects counter-clockwise angles in a right-handed robot frame,
//!   so the default configuration mirrors the angle (`360 - raw`) and then adds
//!   the configured mounting yaw. Without the mirror every map is reversed;
//!   without the mount yaw a sensor mounted sideways draws the room rotated.
//! * A bin keeps the *nearest* valid return, so a thin table leg in front of a
//!   wall is not overwritten by the wall.

use crate::frame::Frame;
use crate::POINTS_PER_FRAME;

/// Bin count for a 0.5-degree scan: 360 / 0.5.
pub const DEFAULT_BINS: usize = 720;

/// Closest range the STL-27L can report, in millimetres.
pub const MIN_RANGE_MM: u16 = 30;

/// Bins below this make a scan too coarse to matter for navigation.
const MIN_BINS: usize = 8;

/// One completed revolution.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Scan {
    /// Distance per bin in millimetres; zero means no return.
    ///
    /// Bin `i` is centred on `i * 360 / bins` degrees, counter-clockwise from
    /// robot forward; [`ScanBuilder`] applies the mirror and mount yaw before
    /// binning the return.
    pub ranges_mm: Vec<u16>,
    /// Intensity of the return kept in each bin.
    pub intensities: Vec<u8>,
    /// Host monotonic time when the revolution closed, in milliseconds.
    pub stamp_ms: u64,
    /// Sensor timestamp of the last frame, in milliseconds.
    pub lidar_timestamp_ms: u16,
    /// Frames that contributed to this revolution.
    pub frames: u32,
    /// Valid points offered by those frames (after range filtering).
    pub points: u32,
}

impl Scan {
    /// Number of angular bins.
    pub fn bins(&self) -> usize {
        self.ranges_mm.len()
    }

    /// Bins that hold a return.
    pub fn covered(&self) -> usize {
        self.ranges_mm.iter().filter(|&&range| range != 0).count()
    }

    /// Fraction of bins that hold a return, in `0.0..=1.0`.
    pub fn coverage(&self) -> f32 {
        if self.ranges_mm.is_empty() {
            return 0.0;
        }
        self.covered() as f32 / self.ranges_mm.len() as f32
    }

    /// Angle of the centre of `bin`, in degrees.
    pub fn bin_angle_deg(&self, bin: usize) -> f32 {
        bin as f32 * 360.0 / self.ranges_mm.len().max(1) as f32
    }
}

/// Generic sensor-frame default for the 0 degree mark relative to robot `+x`,
/// in degrees, counter-clockwise positive. The assembled robot's STL-27L arrow
/// points to the robot's right, so `robot.toml [lidar] mount_yaw_deg` sets
/// `-90.0` for the mission service.
pub const DEFAULT_MOUNT_YAW_DEG: f64 = 0.0;

/// Tuning for [`ScanBuilder`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ScanConfig {
    /// Angular bins per revolution.
    pub bins: usize,
    /// Returns closer than this are discarded as self-occlusion.
    pub min_range_mm: u16,
    /// Returns beyond this are discarded; glare from windows and the floor at a
    /// tilted scan plane are the usual culprits.
    pub max_range_mm: u16,
    /// Mirror the angle so bins grow counter-clockwise.
    pub mirror: bool,
    /// Rotation of the sensor's 0 degree mark from robot `+x`, in degrees,
    /// counter-clockwise positive. Applied after mirroring, so bin 0 is always
    /// robot forward.
    pub mount_yaw_deg: f64,
}

impl Default for ScanConfig {
    fn default() -> Self {
        Self {
            bins: DEFAULT_BINS,
            min_range_mm: MIN_RANGE_MM,
            max_range_mm: 8000,
            mirror: true,
            mount_yaw_deg: DEFAULT_MOUNT_YAW_DEG,
        }
    }
}

/// Why a [`ScanConfig`] was refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ScanConfigError {
    /// Fewer than [`MIN_BINS`] bins, or more than the angle unit can address.
    Bins,
    /// `min_range_mm` is not below `max_range_mm`.
    Range,
    /// `mount_yaw_deg` is not finite.
    MountYaw,
}

impl ScanConfig {
    /// Checks the configuration once, at construction.
    pub fn validate(&self) -> Result<(), ScanConfigError> {
        if !(MIN_BINS..=36_000).contains(&self.bins) {
            return Err(ScanConfigError::Bins);
        }
        if self.min_range_mm >= self.max_range_mm {
            return Err(ScanConfigError::Range);
        }
        if !self.mount_yaw_deg.is_finite() {
            return Err(ScanConfigError::MountYaw);
        }
        Ok(())
    }
}

/// Counters for the revolution builder.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ScanStats {
    /// Frames absorbed, including those in the revolution still open.
    pub frames: u64,
    /// Completed revolutions that produced a scan.
    pub revolutions: u64,
    /// Points stored in a bin.
    pub points: u64,
    /// Points skipped because the sensor reported no return.
    pub no_return: u64,
    /// Points skipped because they fell outside the configured range.
    pub range_rejected: u64,
}

/// Accumulates frames and yields one [`Scan`] per revolution.
#[derive(Clone, Debug)]
pub struct ScanBuilder {
    config: ScanConfig,
    ranges_mm: Vec<u16>,
    intensities: Vec<u8>,
    previous_start: Option<u16>,
    frames: u32,
    points: u32,
    lidar_timestamp_ms: u16,
    stats: ScanStats,
}

impl ScanBuilder {
    /// Creates a builder, rejecting an unusable configuration.
    pub fn new(config: ScanConfig) -> Result<Self, ScanConfigError> {
        config.validate()?;
        Ok(Self {
            config,
            ranges_mm: vec![0; config.bins],
            intensities: vec![0; config.bins],
            previous_start: None,
            frames: 0,
            points: 0,
            lidar_timestamp_ms: 0,
            stats: ScanStats::default(),
        })
    }

    /// Configuration in use.
    pub fn config(&self) -> ScanConfig {
        self.config
    }

    /// Drops the revolution in progress and keeps the cumulative counters. A
    /// reopened port leaves a gap in the arc; without this the first scan after
    /// the gap would merge points from before and after the replug.
    pub fn reset_revolution(&mut self) {
        self.reset();
        self.previous_start = None;
        self.lidar_timestamp_ms = 0;
    }

    /// Cumulative counters.
    pub fn stats(&self) -> ScanStats {
        self.stats
    }

    /// Feeds one frame. Returns the previous revolution when this frame crossed
    /// the zero angle, in which case the frame starts the next revolution.
    pub fn push(&mut self, frame: &Frame, now_ms: u64) -> Option<Scan> {
        self.stats.frames += 1;
        let start = raw_angle(frame.start_deg);

        if let Some(previous) = self.previous_start {
            // The wrap is the only large backward step. Forward motion and a
            // few degrees of jitter while reversing both stay below half a
            // turn, so they must not split a revolution.
            if previous > start && u32::from(previous - start) > 18_000 {
                let completed = self.take(now_ms);
                self.reset();
                self.absorb(frame, start);
                return completed;
            }
        }
        self.absorb(frame, start);
        None
    }

    fn absorb(&mut self, frame: &Frame, start: u16) {
        self.previous_start = Some(start);
        self.lidar_timestamp_ms = frame.timestamp_ms;
        self.frames += 1;

        for index in 0..POINTS_PER_FRAME {
            let point = frame.points[index];
            if point.distance_mm == 0 {
                self.stats.no_return += 1;
                continue;
            }
            if point.distance_mm < self.config.min_range_mm
                || point.distance_mm > self.config.max_range_mm
            {
                self.stats.range_rejected += 1;
                continue;
            }
            let bin = self.bin_for(frame.point_angle_deg(index));
            let current = self.ranges_mm[bin];
            if current == 0 || point.distance_mm < current {
                self.ranges_mm[bin] = point.distance_mm;
                self.intensities[bin] = point.intensity;
            }
            self.points += 1;
            self.stats.points += 1;
        }
    }

    fn bin_for(&self, angle_deg: f32) -> usize {
        let mirrored = if self.config.mirror {
            (360.0 - angle_deg).rem_euclid(360.0)
        } else {
            angle_deg.rem_euclid(360.0)
        };
        let angle = (f64::from(mirrored) + self.config.mount_yaw_deg).rem_euclid(360.0);
        let bin = (angle * self.config.bins as f64 / 360.0).round() as usize;
        bin % self.config.bins
    }

    fn take(&mut self, now_ms: u64) -> Option<Scan> {
        if self.frames == 0 || self.points == 0 {
            return None;
        }
        self.stats.revolutions += 1;
        Some(Scan {
            ranges_mm: self.ranges_mm.clone(),
            intensities: self.intensities.clone(),
            stamp_ms: now_ms,
            lidar_timestamp_ms: self.lidar_timestamp_ms,
            frames: self.frames,
            points: self.points,
        })
    }

    fn reset(&mut self) {
        self.ranges_mm.fill(0);
        self.intensities.fill(0);
        self.frames = 0;
        self.points = 0;
    }
}

/// Quantises a degree value to the frame's 0.01-degree unit, modulo one turn.
fn raw_angle(degrees: f32) -> u16 {
    ((degrees * 100.0).round() as u32 % 36_000) as u16
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::synthetic::{encode, revolution};

    fn builder() -> ScanBuilder {
        ScanBuilder::new(ScanConfig::default()).expect("default config")
    }

    #[test]
    fn emits_one_scan_per_revolution() {
        let mut builder = builder();
        let frames = revolution(|_, _| 2000);

        for (index, bytes) in frames.iter().enumerate() {
            let frame = crate::frame::decode(bytes).unwrap();
            assert!(builder.push(&frame, index as u64).is_none());
        }

        let wrap = crate::frame::decode(&encode(
            0.0,
            2.0,
            3600.0,
            0,
            &[2000; POINTS_PER_FRAME],
            &[0; POINTS_PER_FRAME],
        ))
        .unwrap();
        let scan = builder.push(&wrap, 1234).expect("scan at the wrap");

        assert_eq!(scan.bins(), DEFAULT_BINS);
        assert_eq!(scan.coverage(), 1.0);
        assert_eq!(scan.frames, 180);
        assert_eq!(scan.points, 180 * POINTS_PER_FRAME as u32);
        assert_eq!(scan.stamp_ms, 1234);
        assert_eq!(scan.lidar_timestamp_ms, 179);
        assert!(builder.push(&wrap, 1235).is_none());
        assert_eq!(builder.stats().revolutions, 1);
    }

    #[test]
    fn resetting_the_revolution_keeps_the_counters_and_drops_the_arc() {
        let mut builder = builder();
        let frames = revolution(|_, _| 2000);
        for (index, bytes) in frames.iter().take(90).enumerate() {
            builder.push(&crate::frame::decode(bytes).unwrap(), index as u64);
        }
        assert_eq!(builder.stats().frames, 90);

        builder.reset_revolution();
        assert_eq!(builder.stats().frames, 90);

        for (index, bytes) in frames.iter().enumerate() {
            assert!(builder
                .push(&crate::frame::decode(bytes).unwrap(), index as u64)
                .is_none());
        }
        let scan = builder
            .push(&crate::frame::decode(&frames[0]).unwrap(), 999)
            .expect("scan after the reset");
        assert_eq!(scan.frames, 180);
        assert_eq!(scan.points, 180 * POINTS_PER_FRAME as u32);
        assert_eq!(builder.stats().frames, 90 + 181);
        assert_eq!(builder.stats().revolutions, 1);
    }

    #[test]
    fn mirrors_the_clockwise_sensor_angle() {
        let mut builder = builder();
        let frames = revolution(
            |frame, point| {
                if frame == 45 && point == 0 {
                    1500
                } else {
                    0
                }
            },
        );

        for (index, bytes) in frames.iter().enumerate() {
            builder.push(&crate::frame::decode(bytes).unwrap(), index as u64);
        }
        let scan = builder
            .push(
                &crate::frame::decode(&encode(
                    0.0,
                    2.0,
                    3600.0,
                    0,
                    &[0; POINTS_PER_FRAME],
                    &[0; POINTS_PER_FRAME],
                ))
                .unwrap(),
                0,
            )
            .expect("scan");

        // Raw 90 degrees (right of forward, clockwise) is 270 degrees in the
        // counter-clockwise frame, i.e. bin 540 of 720.
        assert_eq!(scan.ranges_mm[540], 1500);
        assert_eq!(scan.covered(), 1);
    }

    #[test]
    fn applies_the_mount_yaw_after_mirroring() {
        let mut builder = ScanBuilder::new(ScanConfig {
            mount_yaw_deg: -90.0,
            ..ScanConfig::default()
        })
        .unwrap();
        let frames = revolution(|frame, point| match (frame, point) {
            (0, 0) => 1500,
            (45, 0) => 1200,
            _ => 0,
        });
        let scan = push_revolution(&mut builder, &frames);

        // Raw 0 degrees is the sensor arrow, which points right: bin 540 is
        // 270 degrees counter-clockwise from robot forward. Raw 90 degrees is
        // 90 degrees clockwise from the arrow, i.e. behind the robot: bin 360.
        assert_eq!(scan.ranges_mm[540], 1500);
        assert_eq!(scan.ranges_mm[360], 1200);
        assert_eq!(scan.covered(), 2);
    }

    #[test]
    fn can_keep_the_sensor_angle() {
        let mut builder = ScanBuilder::new(ScanConfig {
            mirror: false,
            ..ScanConfig::default()
        })
        .unwrap();
        let frames = revolution(
            |frame, point| {
                if frame == 45 && point == 0 {
                    1500
                } else {
                    0
                }
            },
        );
        let scan = push_revolution(&mut builder, &frames);

        assert_eq!(scan.ranges_mm[180], 1500);
    }

    #[test]
    fn nearest_return_wins_a_bin() {
        let mut builder = builder();
        let frames = revolution(|frame, point| match (frame, point) {
            (45, 0) => 1500,
            (45, 1) => 900,
            _ => 2000,
        });
        let scan = push_revolution(&mut builder, &frames);

        assert_eq!(scan.ranges_mm[540], 900);
        assert_eq!(scan.ranges_mm[541], 2000);
    }

    #[test]
    fn range_limits_drop_points_and_empty_turns() {
        let mut builder = builder();
        let frames = revolution(|_, point| if point == 0 { 20 } else { 9000 });
        let mut decoded: Vec<_> = frames
            .iter()
            .map(|bytes| crate::frame::decode(bytes).unwrap())
            .collect();
        decoded.push(
            crate::frame::decode(&encode(
                0.0,
                2.0,
                3600.0,
                0,
                &[0; POINTS_PER_FRAME],
                &[0; POINTS_PER_FRAME],
            ))
            .unwrap(),
        );

        let mut completed = None;
        for (index, frame) in decoded.iter().enumerate() {
            if let Some(scan) = builder.push(frame, index as u64) {
                completed = Some(scan);
            }
        }
        assert!(completed.is_none());
        assert_eq!(builder.stats().revolutions, 0);
        assert_eq!(builder.stats().range_rejected, 180 * 12);
        assert_eq!(builder.stats().points, 0);
    }

    #[test]
    fn a_backward_jitter_does_not_split_the_revolution() {
        let mut builder = builder();
        let frame = crate::frame::decode(&encode(
            10.0,
            2.0,
            3600.0,
            0,
            &[2000; POINTS_PER_FRAME],
            &[0; POINTS_PER_FRAME],
        ))
        .unwrap();
        let back = crate::frame::decode(&encode(
            8.0,
            2.0,
            3600.0,
            0,
            &[2000; POINTS_PER_FRAME],
            &[0; POINTS_PER_FRAME],
        ))
        .unwrap();

        assert!(builder.push(&frame, 0).is_none());
        assert!(builder.push(&back, 1).is_none());
    }

    #[test]
    fn rejects_unusable_configurations() {
        assert_eq!(
            ScanBuilder::new(ScanConfig {
                bins: 4,
                ..ScanConfig::default()
            })
            .err(),
            Some(ScanConfigError::Bins)
        );
        assert_eq!(
            ScanBuilder::new(ScanConfig {
                min_range_mm: 5000,
                max_range_mm: 5000,
                ..ScanConfig::default()
            })
            .err(),
            Some(ScanConfigError::Range)
        );
        assert_eq!(
            ScanBuilder::new(ScanConfig {
                mount_yaw_deg: f64::NAN,
                ..ScanConfig::default()
            })
            .err(),
            Some(ScanConfigError::MountYaw)
        );
    }

    #[test]
    fn bins_cover_the_turn() {
        let mut builder = builder();
        let scan = push_revolution(&mut builder, &revolution(|_, _| 1234));
        assert_eq!(scan.coverage(), 1.0);
        assert!((scan.bin_angle_deg(1) - 0.5).abs() < 1e-3);
        assert!((scan.bin_angle_deg(719) - 359.5).abs() < 1e-3);
    }

    fn push_revolution(builder: &mut ScanBuilder, frames: &[[u8; crate::FRAME_LEN]]) -> Scan {
        let mut decoded: Vec<_> = frames
            .iter()
            .map(|bytes| crate::frame::decode(bytes).unwrap())
            .collect();
        decoded.push(
            crate::frame::decode(&encode(
                0.0,
                2.0,
                3600.0,
                0,
                &[0; POINTS_PER_FRAME],
                &[0; POINTS_PER_FRAME],
            ))
            .unwrap(),
        );

        let mut last = None;
        for (index, frame) in decoded.iter().enumerate() {
            if let Some(scan) = builder.push(frame, index as u64) {
                last = Some(scan);
            }
        }
        last.expect("one completed revolution")
    }
}
