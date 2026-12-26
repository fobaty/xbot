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
    project_scan, scan_period_s, Attitude, GeometryError, GridSpec, HandheldTracker, KeyframeError,
    MapConfig, MapError, OccupancyMap, Odometry, Point, Pose, WheelGeometry,
};
use xbot_record::{OdomInfo, Record, ScanInfo};

/// A wheel sample older than this is a lost link, not one interval.
const MAX_STEP_MS: u64 = 500;

/// The furthest one step may claim. No wheel covers a metre between two DETAIL
/// frames; a larger delta is a counter reset or a reboot.
const MAX_STEP_M: f64 = 1.0;

/// How the recording's poses are obtained.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ReplayMode {
    /// Recompute the pose from wheel ticks and the gyro, as the robot does.
    Wheel,
    /// Wheel + gyro odometry corrected by scan matching against the last
    /// keyframe. Falls back to the odometry pose when a match is weak, so tilt
    /// or clutter skips correction instead of dropping the revolution.
    WheelMatched,
    /// Match consecutive revolutions when no wheel odometry is available.
    Handheld,
    /// Integrate every revolution at the start pose for a single-point scan.
    Stationary,
}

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
    /// How poses are recovered from the recording.
    pub mode: ReplayMode,
}

/// What the replay did, for the operator.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReplayStats {
    /// Scan records integrated into the map.
    pub scans: u64,
    /// Scans ignored because a hand-carried match had too little support.
    pub skipped_scans: u64,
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
    /// not mappable in wheel mode.
    Uncalibrated,
    /// The start pose is not finite.
    Start,
    /// The geometry in the meta line cannot be used.
    Geometry(GeometryError),
    /// A keyframe could not be built for a hand-carried scan.
    Keyframe(KeyframeError),
    /// A scan's bin count differs from the meta line.
    Bins { expected: usize, found: usize },
    /// The grid or the map configuration is unusable.
    Map(MapError),
}

impl core::fmt::Display for ReplayError {
    fn fmt(&self, formatter: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            ReplayError::Uncalibrated => formatter.write_str(
                "the run has no complete wheel geometry; record it after the bench calibration \
                 or replay with --handheld/--stationary",
            ),
            ReplayError::Start => formatter.write_str("the start pose must be finite"),
            ReplayError::Geometry(error) => write!(formatter, "odometry geometry: {error:?}"),
            ReplayError::Keyframe(error) => write!(formatter, "keyframe: {error}"),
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
    mode: ReplayMode,
    odometry: Option<Odometry>,
    map: OccupancyMap,
    bins: usize,
    mirror: bool,
    mount_yaw_deg: f64,
    mount_z_m: f64,
    tracker: Option<HandheldTracker>,
    pose: Pose,
    last: Option<(u64, i32, i32)>,
    last_scan_stamp_ms: Option<u64>,
    last_gyro_rad_s: f64,
    stats: ReplayStats,
}

impl Replay {
    /// Builds a replay from the meta line. Wheel mode uses the geometry the
    /// run was recorded with, not the one this build has today. Handheld and
    /// stationary mode do not require calibrated geometry.
    pub fn new(scan: ScanInfo, odom: OdomInfo, config: ReplayConfig) -> Result<Self, ReplayError> {
        if !config.start.is_finite() {
            return Err(ReplayError::Start);
        }
        let map = OccupancyMap::new(config.grid, config.map).map_err(ReplayError::Map)?;
        let odometry = match config.mode {
            ReplayMode::Wheel | ReplayMode::WheelMatched => {
                let (Some(radius), Some(wheelbase), Some(ticks)) =
                    (odom.wheel_radius_m, odom.wheelbase_m, odom.ticks_per_rev)
                else {
                    return Err(ReplayError::Uncalibrated);
                };
                let geometry =
                    WheelGeometry::new(radius, wheelbase, ticks).map_err(ReplayError::Geometry)?;
                let mut odometry = Odometry::new(geometry);
                odometry.reset(config.start);
                Some(odometry)
            }
            ReplayMode::Handheld | ReplayMode::Stationary => None,
        };
        let tracker = matches!(config.mode, ReplayMode::Handheld | ReplayMode::WheelMatched)
            .then(|| HandheldTracker::new(config.start, scan.bins, config.grid.resolution_m()));
        Ok(Self {
            mode: config.mode,
            odometry,
            map,
            bins: scan.bins,
            mirror: scan.mirror,
            mount_yaw_deg: scan.mount_yaw_deg,
            mount_z_m: scan.mount_z_m,
            tracker,
            pose: config.start,
            last: None,
            last_scan_stamp_ms: None,
            last_gyro_rad_s: 0.0,
            stats: ReplayStats {
                scans: 0,
                skipped_scans: 0,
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
            Record::Scan {
                stamp_ms,
                ranges_mm,
                attitude,
                ..
            } => {
                if ranges_mm.len() != self.bins {
                    return Err(ReplayError::Bins {
                        expected: self.bins,
                        found: ranges_mm.len(),
                    });
                }
                let period_s = scan_period_s(self.last_scan_stamp_ms, *stamp_ms);
                self.last_scan_stamp_ms = Some(*stamp_ms);
                let attitude = attitude.map(|attitude| Attitude {
                    pitch_rad: attitude.pitch_rad,
                    roll_rad: attitude.roll_rad,
                });
                let points = {
                    let projected =
                        if matches!(self.mode, ReplayMode::Wheel | ReplayMode::WheelMatched) {
                            project_scan(
                                ranges_mm,
                                self.last_gyro_rad_s,
                                period_s,
                                self.mount_yaw_deg,
                                self.mirror,
                                self.mount_z_m,
                                attitude,
                            )
                        } else {
                            project_scan(ranges_mm, 0.0, 0.0, 0.0, true, self.mount_z_m, attitude)
                        };
                    projected.points
                };
                match self.mode {
                    ReplayMode::Wheel => {
                        let pose = self
                            .odometry
                            .as_ref()
                            .expect("wheel replay has odometry")
                            .pose();
                        self.integrate(pose, &points)?;
                    }
                    ReplayMode::WheelMatched => {
                        let prior = self
                            .odometry
                            .as_ref()
                            .expect("matched wheel replay has odometry")
                            .pose();
                        let tracker = self
                            .tracker
                            .as_mut()
                            .expect("matched wheel replay has a tracker");
                        let Some(pose) = tracker
                            .update_with_prior(&points, prior)
                            .map_err(ReplayError::Keyframe)?
                        else {
                            self.stats.skipped_scans += 1;
                            return Ok(());
                        };
                        self.pose = pose;
                        self.integrate(pose, &points)?;
                        self.stats.pose = pose;
                    }
                    ReplayMode::Handheld => self.push_handheld(&points)?,
                    ReplayMode::Stationary => {
                        let pose = self.pose;
                        self.integrate(pose, &points)?;
                    }
                }
            }
            Record::Odom {
                stamp_ms,
                pos_l,
                pos_r,
                gyro_z_dps,
                ..
            } if matches!(self.mode, ReplayMode::Wheel | ReplayMode::WheelMatched) => {
                if gyro_z_dps.is_finite() {
                    self.last_gyro_rad_s = f64::from(*gyro_z_dps).to_radians();
                }
                self.observe_odom(*stamp_ms, *pos_l, *pos_r, *gyro_z_dps);
            }
            Record::Meta { .. }
            | Record::Odom { .. }
            | Record::Health { .. }
            | Record::Event { .. } => {}
        }
        Ok(())
    }

    fn integrate(&mut self, pose: Pose, points: &[Point]) -> Result<(), ReplayError> {
        let report = self.map.integrate(pose, points).map_err(ReplayError::Map)?;
        self.stats.scans += 1;
        self.stats.rays += report.rays as u64;
        self.stats.free_updates += report.free_updates as u64;
        self.stats.occupied_updates += report.occupied_updates as u64;
        self.stats.outside += report.outside as u64;
        Ok(())
    }

    fn push_handheld(&mut self, points: &[Point]) -> Result<(), ReplayError> {
        let tracker = self
            .tracker
            .as_mut()
            .expect("handheld replay has a tracker");
        let Some(pose) = tracker.update(points).map_err(ReplayError::Keyframe)? else {
            self.stats.skipped_scans += 1;
            return Ok(());
        };
        self.pose = pose;
        self.integrate(pose, points)?;
        self.stats.pose = pose;
        Ok(())
    }

    fn observe_odom(&mut self, stamp_ms: u64, pos_l: i32, pos_r: i32, gyro_z_dps: f32) {
        let Some(odometry) = self.odometry.as_mut() else {
            return;
        };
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
            * odometry.geometry().meters_per_tick();
        if travel > MAX_STEP_M {
            self.last = Some((stamp_ms, pos_l, pos_r));
            self.stats.rejected_steps += 1;
            return;
        }

        let yaw_delta = f64::from(gyro_z_dps).to_radians() * dt_ms as f64 / 1000.0;
        odometry.drive_with_yaw(left_ticks, right_ticks, yaw_delta);
        self.last = Some((stamp_ms, pos_l, pos_r));
        self.stats.odom_samples += 1;
        if self.mode == ReplayMode::Wheel {
            self.stats.pose = odometry.pose();
        }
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
    use xbot_record::{ScanAttitude, ScanInfo};

    const BINS: usize = 720;

    fn scan_info() -> ScanInfo {
        ScanInfo {
            bins: BINS,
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
            wheelbase_m: Some(0.4),
            ticks_per_rev: Some(1024),
        }
    }

    fn config() -> ReplayConfig {
        ReplayConfig {
            grid: GridSpec::new(Point::new(-4.0, -3.0), 0.05, 160, 120).expect("grid"),
            map: MapConfig::default(),
            start: Pose::ZERO,
            mode: ReplayMode::Wheel,
        }
    }

    fn config_with_mode(mode: ReplayMode) -> ReplayConfig {
        ReplayConfig { mode, ..config() }
    }

    fn uncalibrated_odom_info() -> OdomInfo {
        OdomInfo {
            wheel_radius_m: Some(0.0825),
            wheelbase_m: None,
            ticks_per_rev: None,
        }
    }

    fn room_scan(pose: Pose) -> Record {
        let room =
            xbot_nav_core::synthetic::Room::new(Point::new(-3.0, -2.0), Point::new(3.0, 2.0))
                .expect("room");
        let origin = Point::new(pose.x_m, pose.y_m);
        let ranges: Vec<u16> = (0..BINS)
            .map(|beam| {
                let angle = pose.yaw_rad + beam as f64 * TAU / BINS as f64;
                (room.range(origin, angle) * 1000.0).round() as u16
            })
            .collect();
        Record::scan(0, 0, 1, BINS as u32, ranges, vec![0; BINS])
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
    fn wheel_replay_deskews_returns_by_the_gyro_rate() {
        let mut scan = scan_info();
        scan.mount_yaw_deg = 0.0;
        let mut replay = Replay::new(scan, odom_info(), config()).expect("replay");
        replay.push(&Record::odom(0, 0, 0, 90.0)).expect("baseline");
        // Side return at bin 360 (half a turn before the stamped end under
        // mirrored bins): 9 degrees of CCW yaw over 100 ms moves it 4.5
        // degrees clockwise in the end-of-revolution frame.
        let mut ranges = vec![0u16; BINS];
        ranges[360] = 1000;
        for index in 1..=5 {
            replay
                .push(&Record::scan(
                    index * 100,
                    0,
                    1,
                    1,
                    ranges.clone(),
                    vec![0; BINS],
                ))
                .expect("scan");
        }
        let (map, _) = replay.finish();
        let occupied = map.occupied_points();
        assert!(
            occupied
                .iter()
                .any(|point| (point.x_m + 0.975).abs() < 0.04 && (point.y_m - 0.075).abs() < 0.04),
            "{occupied:?}"
        );
        assert!(
            !occupied.iter().any(|point| point.y_m.abs() < 0.02),
            "undeskewed endpoint: {occupied:?}"
        );
    }

    #[test]
    fn replay_projects_recorded_tilt_and_drops_floor_returns() {
        let mut tilted_scan_info = scan_info();
        tilted_scan_info.mount_z_m = 0.375;
        let mut ranges = vec![0u16; BINS];
        ranges[0] = 3000;
        let attitude = ScanAttitude {
            pitch_rad: 10.0_f64.to_radians(),
            roll_rad: 0.0,
        };
        let tilted =
            Record::scan_with_attitude(200, 0, 1, 1, ranges.clone(), vec![0; BINS], Some(attitude));

        let mut tilted_replay =
            Replay::new(tilted_scan_info, odom_info(), config()).expect("tilted replay");
        tilted_replay
            .push(&Record::odom(0, 0, 0, 0.0))
            .expect("baseline");
        for _ in 0..3 {
            tilted_replay.push(&tilted).expect("tilted scan");
        }
        let (tilted_map, _) = tilted_replay.finish();
        assert!(
            tilted_map.occupied_points().is_empty(),
            "floor hit survived: {:?}",
            tilted_map.occupied_points()
        );

        let level = Record::scan(200, 0, 1, 1, ranges, vec![0; BINS]);
        let mut level_replay =
            Replay::new(tilted_scan_info, odom_info(), config()).expect("level replay");
        level_replay
            .push(&Record::odom(0, 0, 0, 0.0))
            .expect("baseline");
        for _ in 0..3 {
            level_replay.push(&level).expect("level scan");
        }
        let (level_map, _) = level_replay.finish();
        assert!(
            !level_map.occupied_points().is_empty(),
            "level scan should mark the wall"
        );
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
    fn wheel_matching_corrects_a_small_odometry_error() {
        let mut replay = Replay::new(
            scan_info(),
            odom_info(),
            config_with_mode(ReplayMode::WheelMatched),
        )
        .expect("matched replay");
        replay.push(&Record::odom(0, 0, 0, 0.0)).expect("baseline");
        replay.push(&room_scan(Pose::ZERO)).expect("first scan");
        // The wheels over-report the step: scan matching should pull the pose
        // back from 0.2 m to the true 0.12 m.
        let ticks = ticks_for(0.08);
        replay
            .push(&Record::odom(100, ticks, ticks, 0.0))
            .expect("odometry");
        let truth = Pose {
            x_m: 0.12,
            y_m: 0.0,
            yaw_rad: 0.0,
        };
        replay.push(&room_scan(truth)).expect("second scan");

        let (_, stats) = replay.finish();
        assert_eq!(stats.scans, 2);
        assert!(stats.pose.x_m > 0.10, "{:?}", stats.pose);
        assert!(stats.pose.distance_to(&truth) < 0.03, "{:?}", stats.pose);
    }

    #[test]
    fn handheld_matching_needs_no_wheel_geometry_and_ignores_odometry() {
        let mut replay = Replay::new(
            scan_info(),
            uncalibrated_odom_info(),
            config_with_mode(ReplayMode::Handheld),
        )
        .expect("handheld replay");
        // A wild odometry sample must not move a hand-carried replay.
        replay
            .push(&Record::odom(100, 10_000, 10_000, 90.0))
            .expect("odom ignored");

        let truth = Pose {
            x_m: 0.12,
            y_m: 0.0,
            yaw_rad: 0.03,
        };
        replay.push(&room_scan(Pose::ZERO)).expect("first scan");
        replay.push(&room_scan(truth)).expect("second scan");
        replay.push(&room_scan(truth)).expect("third scan");

        let (map, stats) = replay.finish();
        assert_eq!(stats.odom_samples, 0);
        assert_eq!(stats.skipped_scans, 0);
        assert_eq!(stats.scans, 3);
        assert!(stats.pose.distance_to(&truth) < 0.02, "{:?}", stats.pose);
        assert!(
            stats.pose.turn_to(&truth).abs() < 1.0_f64.to_radians(),
            "{:?}",
            stats.pose
        );
        assert_eq!(
            map.state(Point::new(3.0, 0.0)),
            Some(xbot_nav_core::CellState::Occupied)
        );
    }

    #[test]
    fn handheld_mode_skips_a_partial_first_revolution() {
        let mut replay = Replay::new(
            scan_info(),
            uncalibrated_odom_info(),
            config_with_mode(ReplayMode::Handheld),
        )
        .expect("handheld replay");
        let mut partial = room_scan(Pose::ZERO);
        if let Record::Scan { ranges_mm, .. } = &mut partial {
            for range in &mut ranges_mm[BINS / 2..] {
                *range = 0;
            }
        }
        replay.push(&partial).expect("partial first scan");
        for _ in 0..3 {
            replay.push(&room_scan(Pose::ZERO)).expect("full scan");
        }
        let (map, stats) = replay.finish();
        assert_eq!(stats.skipped_scans, 1);
        assert_eq!(stats.scans, 3);
        assert_eq!(
            map.state(Point::new(3.0, 0.0)),
            Some(xbot_nav_core::CellState::Occupied)
        );
        assert_eq!(
            map.state(Point::new(-3.0, 0.0)),
            Some(xbot_nav_core::CellState::Occupied)
        );
    }

    #[test]
    fn handheld_mode_skips_scans_with_too_few_returns() {
        let mut replay = Replay::new(
            scan_info(),
            uncalibrated_odom_info(),
            config_with_mode(ReplayMode::Handheld),
        )
        .expect("handheld replay");
        replay.push(&room_scan(Pose::ZERO)).expect("first scan");
        let empty = Record::scan(100, 0, 1, 0, vec![0; BINS], vec![0; BINS]);
        replay.push(&empty).expect("empty scan");
        let (_, stats) = replay.finish();
        assert_eq!(stats.scans, 1);
        assert_eq!(stats.skipped_scans, 1);
    }

    #[test]
    fn stationary_mode_integrates_every_revolution_at_the_start_pose() {
        let start = Pose {
            x_m: 0.5,
            y_m: 0.0,
            yaw_rad: 0.0,
        };
        let config = ReplayConfig {
            start,
            mode: ReplayMode::Stationary,
            ..config()
        };
        let mut replay =
            Replay::new(scan_info(), uncalibrated_odom_info(), config).expect("stationary replay");
        replay
            .push(&Record::odom(0, 0, 0, 90.0))
            .expect("odom ignored");
        // In stationary mode the pose never moves: every revolution belongs to
        // the point where the operator set the sensor down.
        for _ in 0..3 {
            replay.push(&room_scan(start)).expect("scan");
        }
        let (map, stats) = replay.finish();
        assert_eq!(stats.odom_samples, 0);
        assert_eq!(stats.scans, 3);
        assert_eq!(stats.pose, start);
        assert_eq!(
            map.state(Point::new(3.0, 0.0)),
            Some(xbot_nav_core::CellState::Occupied)
        );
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
