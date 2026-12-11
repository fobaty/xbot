//! Replaying a recording into an occupancy map.
//!
//! The mission service and this replay must agree on the odometry policy, or a
//! map is drawn at poses the robot never held. The policy is therefore the same
//! one `xbot-mission/src/odometry.rs` applies: the first wheel sample only sets
//! the baseline, a gap over 500 ms or a step over 1 m is a lost link or a
//! counter reset, and translation comes from the wheels while heading comes
//! from the gyro.
//!
//! Scans and wheel samples are recorded by different tasks, so a scan may be
//! written before the wheel sample that ends its interval. The replay uses the
//! newest pose at or before the scan, which loses at most one 10 Hz wheel
//! sample, about a millimetre at mapping speed.

use xbot_nav_core::{
    points_from_ranges, GeometryError, GridSpec, MapConfig, MapError, OccupancyMap, Odometry, Pose,
    WheelGeometry,
};
use xbot_record::{OdomInfo, Record, ScanInfo};

/// A wheel sample older than this is a lost link, not one interval.
const MAX_STEP_MS: u64 = 500;

/// The furthest one step may claim. No wheel covers a metre between two DETAIL
/// frames; a larger delta is a counter reset or a reboot.
const MAX_STEP_M: f64 = 1.0;

/// Where the map lives and where the robot started.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReplayConfig {
    /// Grid the map is accumulated on.
    pub grid: GridSpec,
    /// Hit and pass weights.
    pub map: MapConfig,
    /// Pose at the start of the recording. A run that began at a known
    /// reference point keeps that point as the map origin.
    pub start: Pose,
}

/// What the replay did, for the operator.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReplayStats {
    /// Scan records read.
    pub scans: u64,
    /// Wheel samples integrated as motion.
    pub odom_samples: u64,
    /// Wheel samples refused because the gap or the step was impossible.
    pub rejected_steps: u64,
    pub rays: u64,
    pub free_updates: u64,
    pub occupied_updates: u64,
    /// Beams whose endpoint fell outside the grid; the visible part of the
    /// path was still marked free.
    pub outside: u64,
    /// Pose after the last integrated sample.
    pub pose: Pose,
}

/// Why a run cannot be replayed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ReplayError {
    /// The meta line lacks a complete wheel geometry, so no metric pose can be
    /// recomputed. A run recorded before the bench measurements is readable but
    /// not mappable.
    Uncalibrated,
    /// The start pose is not finite.
    Start,
    /// The geometry in the meta line cannot be used.
    Geometry(GeometryError),
    /// A scan's bin count differs from the meta line.
    Bins { expected: usize, found: usize },
    /// The grid or the map configuration is unusable.
    Map(MapError),
}

impl core::fmt::Display for ReplayError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            ReplayError::Uncalibrated => formatter.write_str(
                "the run has no complete wheel geometry; record it after the bench calibration",
            ),
            ReplayError::Start => formatter.write_str("the start pose must be finite"),
            ReplayError::Geometry(error) => write!(formatter, "odometry geometry: {error:?}"),
            ReplayError::Bins { expected, found } => write!(
                formatter,
                "scan has {found} bins but the run declares {expected}"
            ),
            ReplayError::Map(error) => write!(formatter, "occupancy map: {error}"),
        }
    }
}

impl std::error::Error for ReplayError {}

/// A recording replayed into a map.
#[derive(Clone, Debug)]
pub struct Replay {
    odometry: Odometry,
    map: OccupancyMap,
    bins: usize,
    last: Option<(u64, i32, i32)>,
    stats: ReplayStats,
}

impl Replay {
    /// Builds a replay from the meta line. The geometry is the one the run was
    /// recorded with, not the one this build has today.
    pub fn new(scan: ScanInfo, odom: OdomInfo, config: ReplayConfig) -> Result<Self, ReplayError> {
        if !config.start.is_finite() {
            return Err(ReplayError::Start);
        }
        let (Some(radius), Some(wheelbase), Some(ticks)) =
            (odom.wheel_radius_m, odom.wheelbase_m, odom.ticks_per_rev)
        else {
            return Err(ReplayError::Uncalibrated);
        };
        let geometry =
            WheelGeometry::new(radius, wheelbase, ticks).map_err(ReplayError::Geometry)?;
        let map = OccupancyMap::new(config.grid, config.map).map_err(ReplayError::Map)?;
        let mut odometry = Odometry::new(geometry);
        odometry.reset(config.start);
        Ok(Self {
            odometry,
            map,
            bins: scan.bins,
            last: None,
            stats: ReplayStats {
                scans: 0,
                odom_samples: 0,
                rejected_steps: 0,
                rays: 0,
                free_updates: 0,
                occupied_updates: 0,
                outside: 0,
                pose: config.start,
            },
        })
    }

    /// Feeds one record. Health and event lines carry no map information.
    pub fn push(&mut self, record: &Record) -> Result<(), ReplayError> {
        match record {
            Record::Scan { ranges_mm, .. } => {
                if ranges_mm.len() != self.bins {
                    return Err(ReplayError::Bins {
                        expected: self.bins,
                        found: ranges_mm.len(),
                    });
                }
                let points = points_from_ranges(ranges_mm);
                let report = self
                    .map
                    .integrate(self.odometry.pose(), &points)
                    .map_err(ReplayError::Map)?;
                self.stats.scans += 1;
                self.stats.rays += report.rays as u64;
                self.stats.free_updates += report.free_updates as u64;
                self.stats.occupied_updates += report.occupied_updates as u64;
                self.stats.outside += report.outside as u64;
            }
            Record::Odom {
                stamp_ms,
                pos_l,
                pos_r,
                gyro_z_dps,
                ..
            } => self.observe_odom(*stamp_ms, *pos_l, *pos_r, *gyro_z_dps),
            Record::Meta { .. } | Record::Health { .. } | Record::Event { .. } => {}
        }
        Ok(())
    }

    fn observe_odom(&mut self, stamp_ms: u64, pos_l: i32, pos_r: i32, gyro_z_dps: f32) {
        let Some((at, left, right)) = self.last else {
            // The first sample only sets the baseline; no motion is claimed for
            // the interval that ended before the recording started.
            self.last = Some((stamp_ms, pos_l, pos_r));
            return;
        };

        let dt_ms = stamp_ms.saturating_sub(at);
        if dt_ms == 0 || dt_ms > MAX_STEP_MS {
            self.last = Some((stamp_ms, pos_l, pos_r));
            self.stats.rejected_steps += 1;
            return;
        }

        let left_ticks = i64::from(pos_l.wrapping_sub(left));
        let right_ticks = i64::from(pos_r.wrapping_sub(right));
        let travel = left_ticks.unsigned_abs().max(right_ticks.unsigned_abs()) as f64
            * self.odometry.geometry().meters_per_tick();
        if travel > MAX_STEP_M {
            self.last = Some((stamp_ms, pos_l, pos_r));
            self.stats.rejected_steps += 1;
            return;
        }

        let yaw_delta = f64::from(gyro_z_dps).to_radians() * dt_ms as f64 / 1000.0;
        self.odometry
            .drive_with_yaw(left_ticks, right_ticks, yaw_delta);
        self.last = Some((stamp_ms, pos_l, pos_r));
        self.stats.odom_samples += 1;
        self.stats.pose = self.odometry.pose();
    }

    /// Ends the replay and yields the map with its counters.
    pub fn finish(self) -> (OccupancyMap, ReplayStats) {
        (self.map, self.stats)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::f64::consts::TAU;
    use xbot_nav_core::Point;
    use xbot_record::ScanInfo;

    const BINS: usize = 720;

    fn scan_info() -> ScanInfo {
        ScanInfo {
            bins: BINS,
            min_range_mm: 30,
            max_range_mm: 8000,
            mirror: true,
        }
    }

    fn odom_info() -> OdomInfo {
        OdomInfo {
            wheel_radius_m: Some(0.0825),
            wheelbase_m: Some(0.4),
            ticks_per_rev: Some(1024),
        }
    }

    fn config() -> ReplayConfig {
        ReplayConfig {
            grid: GridSpec::new(Point::new(-4.0, -3.0), 0.05, 160, 120).expect("grid"),
            map: MapConfig::default(),
            start: Pose::ZERO,
        }
    }

    fn replay() -> Replay {
        Replay::new(scan_info(), odom_info(), config()).expect("replay")
    }

    fn ticks_for(meters: f64) -> i32 {
        let geometry = WheelGeometry::new(0.0825, 0.4, 1024).expect("geometry");
        (meters / geometry.meters_per_tick()).round() as i32
    }

    /// One revolution with a single return straight ahead, so the endpoint
    /// tells exactly where the replay thinks the robot is.
    fn forward_scan(range_mm: u16) -> Record {
        let mut ranges = vec![0u16; BINS];
        ranges[0] = range_mm;
        Record::scan(200, 0, 1, 1, ranges, vec![0])
    }

    #[test]
    fn a_straight_step_moves_the_pose_without_a_gyro() {
        let mut replay = replay();
        replay.push(&Record::odom(0, 0, 0, 0.0)).expect("baseline");
        let ticks = ticks_for(0.2);
        replay
            .push(&Record::odom(100, ticks, ticks, 0.0))
            .expect("step");

        let (_, stats) = replay.finish();
        assert_eq!(stats.odom_samples, 1);
        assert!((stats.pose.x_m - 0.2).abs() < 1e-4);
        assert!(stats.pose.y_m.abs() < 1e-9);
        assert!(stats.pose.yaw_rad.abs() < 1e-9);
    }

    #[test]
    fn heading_comes_from_the_gyro() {
        let mut replay = replay();
        replay.push(&Record::odom(0, 0, 0, 0.0)).expect("baseline");
        // 90 degrees per second for 100 ms is 9 degrees.
        replay.push(&Record::odom(100, 0, 0, 90.0)).expect("turn");

        let (_, stats) = replay.finish();
        let expected = core::f64::consts::PI / 20.0;
        assert!((stats.pose.yaw_rad - expected).abs() < 1e-9);
    }

    #[test]
    fn an_impossible_gap_is_rejected_and_rebaselined() {
        let mut replay = replay();
        replay.push(&Record::odom(0, 0, 0, 0.0)).expect("baseline");
        replay
            .push(&Record::odom(600, 1000, 1000, 0.0))
            .expect("gap");
        replay
            .push(&Record::odom(700, 1000, 1000, 0.0))
            .expect("still");

        let (_, stats) = replay.finish();
        assert_eq!(stats.rejected_steps, 1);
        // The zero-distance sample after the gap is a valid step: it claims no
        // motion, so it must not be counted as a rejection.
        assert_eq!(stats.odom_samples, 1);
        assert!(stats.pose.x_m.abs() < 1e-9);
    }

    #[test]
    fn a_scan_lands_at_the_replayed_pose() {
        let mut replay = replay();
        replay.push(&Record::odom(0, 0, 0, 0.0)).expect("baseline");
        let ticks = ticks_for(0.5);
        replay
            .push(&Record::odom(100, ticks, ticks, 0.0))
            .expect("step");
        // Three revolutions: the default map needs 0.9 of evidence to call a
        // cell occupied, and one hit is 0.4.
        for _ in 0..3 {
            replay.push(&forward_scan(2000)).expect("scan");
        }

        let (map, stats) = replay.finish();
        assert_eq!(stats.scans, 3);
        assert!(stats.rays >= 1);
        // The return is two metres ahead of the replayed pose, not of the
        // origin: a map drawn at the wrong pose would fail here.
        let expected = Point::new(0.5 + 2.0, 0.0);
        assert_eq!(
            map.state(expected),
            Some(xbot_nav_core::CellState::Occupied)
        );
        assert_ne!(
            map.state(Point::new(2.0, 0.0)),
            Some(xbot_nav_core::CellState::Occupied)
        );
    }

    #[test]
    fn a_scan_with_the_wrong_bin_count_is_refused() {
        let mut replay = replay();
        let record = Record::scan(0, 0, 1, 1, vec![1000; BINS / 2], vec![0; BINS / 2]);
        assert_eq!(
            replay.push(&record),
            Err(ReplayError::Bins {
                expected: BINS,
                found: BINS / 2,
            })
        );
    }

    #[test]
    fn health_and_events_change_nothing() {
        let mut replay = replay();
        replay
            .push(&Record::health(0, 1, 2, 3, 10, 1, 0.5))
            .expect("health");
        replay
            .push(&Record::event(0, "armed".to_owned()))
            .expect("event");
        let (_, stats) = replay.finish();
        assert_eq!(stats.scans, 0);
        assert_eq!(stats.odom_samples, 0);
    }

    #[test]
    fn an_uncalibrated_or_unusable_run_is_refused() {
        let mut odom = odom_info();
        odom.wheelbase_m = None;
        assert_eq!(
            Replay::new(scan_info(), odom, config()).unwrap_err(),
            ReplayError::Uncalibrated
        );

        let mut odom = odom_info();
        odom.ticks_per_rev = Some(0);
        assert_eq!(
            Replay::new(scan_info(), odom, config()).unwrap_err(),
            ReplayError::Geometry(GeometryError::Ticks)
        );

        let config = ReplayConfig {
            start: Pose {
                x_m: f64::NAN,
                ..Pose::ZERO
            },
            ..config()
        };
        assert_eq!(
            Replay::new(scan_info(), odom_info(), config).unwrap_err(),
            ReplayError::Start
        );
    }

    #[test]
    fn a_full_revolution_marks_the_walls_of_a_room() {
        // A hand-built corridor: every beam sees a wall 1 m away. A full
        // revolution must fill the ring at radius 1 and leave the centre free.
        let mut replay = replay();
        replay.push(&Record::odom(0, 0, 0, 0.0)).expect("baseline");
        let ranges: Vec<u16> = (0..BINS).map(|_| 1000).collect();
        let record = Record::scan(100, 0, 1, BINS as u32, ranges, vec![0; BINS]);
        for _ in 0..3 {
            replay.push(&record).expect("scan");
        }

        let (map, stats) = replay.finish();
        assert_eq!(stats.scans, 3);
        for step in 0..8 {
            let angle = step as f64 * TAU / 8.0;
            let wall = Point::new(angle.cos(), angle.sin());
            assert_eq!(
                map.state(wall),
                Some(xbot_nav_core::CellState::Occupied),
                "beam {step}"
            );
            let inside = Point::new(0.5 * angle.cos(), 0.5 * angle.sin());
            assert_eq!(
                map.state(inside),
                Some(xbot_nav_core::CellState::Free),
                "inside {step}"
            );
        }
    }
}
